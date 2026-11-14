"""Push-around behaviour: repulsion controller, flight state machine and safety rules.

Setpoints are sent directly with `send_hover_setpoint` (the same setpoint
MotionCommander uses) from a non-blocking 10 Hz loop. Unlike MotionCommander,
this does not reset the position estimator on every take-off, so the position
(and with it the map) stays consistent across land/take-off cycles.
"""
import logging
import math
import threading
import time
from typing import Callable

from rich.console import Console
from rich.live import Live

from . import config
from .drone import Drone, DroneState
from .keys import KeyReader
from .status import StatusView

logger = logging.getLogger(__name__)

IN_AIR = ('TAKING OFF', 'FLYING', 'LANDING')

# Keyboard navigation, body frame (x forward, y left; yaw + = left)
NAV_KEYS = {'w': (1, 0), 's': (-1, 0), 'a': (0, 1), 'd': (0, -1)}
TURN_KEYS = {'q': 1, 'e': -1}
HEIGHT_KEYS = tuple('123456789')

# Called with a fresh state at LOOP_HZ in a background thread. May return a
# dict of extra status rows (e.g. map statistics).
Observer = Callable[[DroneState], dict | None]


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def _wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _near(distance: float | None) -> bool:
    return distance is not None and distance < config.MIN_DISTANCE


def _away(distance: float | None) -> float:
    """Speed away from an obstacle, proportional to how far it intrudes."""
    if not _near(distance):
        return 0.0
    return min(config.PUSH_GAIN * (config.MIN_DISTANCE - distance), config.VMAX)


def repulsion(front: float | None, back: float | None,
              left: float | None, right: float | None) -> tuple[float, float]:
    """Body-frame velocity (vx forward, vy left) away from close obstacles."""
    return _away(back) - _away(front), _away(right) - _away(left)


def steer(vx: float, vy: float, front: float | None, back: float | None,
          left: float | None, right: float | None) -> tuple[float, float]:
    """Keyboard velocity without the parts heading into something already too close."""
    if _near(front if vx > 0 else back):
        vx = 0.0
    if _near(left if vy > 0 else right):
        vy = 0.0
    return vx, vy


def yaw_rate(target: float, yaw: float) -> float:
    """Yaw rate (deg/s, + = left) towards the target heading, the short way round."""
    return _clamp(config.YAW_GAIN * _wrap180(target - yaw), config.YAW_RATE_MAX)


class HoldDetector:
    """True once a condition has been active for `hold_s` seconds without a break."""

    def __init__(self, hold_s: float):
        self.hold_s = hold_s
        self._since: float | None = None

    def update(self, active: bool, now: float) -> bool:
        if not active:
            self._since = None
            return False
        if self._since is None:
            self._since = now
        return now - self._since >= self.hold_s

    def reset(self) -> None:
        self._since = None


class PushDemo:
    def __init__(self, uri: str, fly: bool = True, observer: Observer | None = None,
                 title: str = 'Crazyflie push demo'):
        self.uri = uri
        self.fly = fly
        self.observer = observer
        self.title = title
        self.console = Console()
        self.drone: Drone | None = None
        self.phase = 'CONNECTING'
        self._phase_t = 0.0
        self._z_cmd = 0.0
        self._z_target = config.HEIGHT      # number keys; kept across landings
        self._yaw_target = 0.0              # deg, Q/E
        self._nav = (0.0, 0.0)              # W/A/S/D velocity, active until _nav_until
        self._nav_until = 0.0
        self._quit = False
        self._hand = HoldDetector(config.HAND_HOLD_TIME)
        self._observer_stop = threading.Event()
        self._now = time.monotonic          # clock, replaceable in tests
        self._ground_pose = (0.0, 0.0, 0.0) # last trusted x, y, yaw (estimator reset at start)
        self._was_on_ground = True
        self._settle_until = 0.0
        self._reset_done = False

    # --- main entry ---------------------------------------------------------------
    def run(self) -> None:
        logging.basicConfig(level=logging.ERROR)
        self.drone = drone = self._connect()
        try:
            with self.console.status('Reading parameters, checking decks, resetting estimator ...'):
                drone.prepare()
            self._set_phase('LANDED', 'ready - press Enter to take off' if self.fly
                            else '--no-fly: motors disabled, telemetry only')
            self._set_height(self._z_target)
            self._start_observer()
            try:
                with KeyReader() as keys, Live(StatusView(drone.snapshot, self.title),
                                               console=self.console, refresh_per_second=10):
                    self._loop(keys)
            except KeyboardInterrupt:
                self.console.print('[bold yellow]Ctrl-C[/] - landing (press again to cut motors)')
            finally:
                self._shutdown()
                self._observer_stop.set()
        finally:
            drone.close()
        self.console.print('Demo finished.')

    def _connect(self) -> Drone:
        self.console.print(f'Connecting to [bold]{self.uri}[/] ...')
        cflib_log = logging.getLogger('cflib')
        cflib_log.setLevel(logging.CRITICAL)    # cflib logs driver tracebacks; we report below
        try:
            drone = Drone(self.uri)
            drone.open()
            return drone
        except Exception as exc:
            reason = str(exc).splitlines()[0] if str(exc) else type(exc).__name__
            self.console.print(
                f'[bold red]Could not connect:[/] {reason}\n'
                'Check that the Crazyradio is plugged in (Windows: libusb-win32 driver '
                'installed with Zadig), the Crazyflie is switched on and the URI is right.')
            raise SystemExit(1) from None
        finally:
            cflib_log.setLevel(logging.NOTSET)

    def _loop(self, keys: KeyReader) -> None:
        period = 1.0 / config.LOOP_HZ
        last = self._now()
        while not self._quit:
            s = self.drone.snapshot()
            if not s.connected:
                self.console.print(f'[bold red]{s.message}[/]')
                return
            for key in keys.read():
                self._on_key(key.lower(), s)
            now = self._now()
            self._track_ground(s, now)
            self._step(s, now, now - last)
            last = now
            time.sleep(max(0.0, period - (self._now() - now)))

    def _track_ground(self, s: DroneState, now: float) -> None:
        """The Flow deck cannot track this close to the ground, so the estimate drifts
        there. Drone holds x/y while on the ground; here we remember that pose and
        restart the estimator from it when the drone is lifted by hand."""
        if s.on_ground:
            self._ground_pose = (s.x, s.y, s.yaw)
        elif self._was_on_ground and self.phase == 'LANDED':
            self._restart_estimator(now, z=s.z)
        self._was_on_ground = s.on_ground
        pose_ok = not s.on_ground and now >= self._settle_until
        if pose_ok != s.pose_ok:
            self.drone.update(pose_ok=pose_ok)

    def _restart_estimator(self, now: float, z: float = 0.0) -> None:
        x, y, yaw = self._ground_pose
        self.drone.reset_estimator(x, y, yaw, z)
        self._settle_until = now + config.SETTLE_TIME

    # --- keys -----------------------------------------------------------------------
    def _on_key(self, key: str, s: DroneState) -> None:
        if key in ('\r', '\n', ' ', 't'):
            self._request_takeoff(s)
        elif key in ('l', '0'):
            if self.phase in ('TAKING OFF', 'FLYING'):
                self._begin_landing('landing (key)')
            elif self.phase == 'ARMING':
                self.drone.arm(False)
                self._set_phase('LANDED', 'take-off cancelled')
        elif key == '\x1b':                 # Esc
            self._quit = True
        elif key in HEIGHT_KEYS:            # any phase: while landed it sets the take-off height
            self._set_height(round(int(key) * config.HEIGHT_STEP, 2))
        elif key in NAV_KEYS and self.phase == 'FLYING':
            fx, fy = NAV_KEYS[key]
            self._nav = (fx * config.NAV_SPEED, fy * config.NAV_SPEED)
            self._nav_until = self._now() + config.NAV_PULSE
        elif key in TURN_KEYS and self.phase == 'FLYING':
            # adds TURN_STEP, but never more than two steps outstanding: holding
            # the key (auto-repeat) keeps turning and stops soon after release
            pending = _wrap180(self._yaw_target - s.yaw) + TURN_KEYS[key] * config.TURN_STEP
            self._yaw_target = s.yaw + _clamp(pending, 2 * config.TURN_STEP)

    def _set_height(self, z: float) -> None:
        self._z_target = z
        self.drone.update(z_target=z)

    def _request_takeoff(self, s: DroneState) -> None:
        if self.phase != 'LANDED':
            return
        problem = self._takeoff_problem(s)
        if problem:
            self.drone.update(message=f'take-off refused: {problem}')
            return
        self.drone.arm(True)
        self._reset_done = False
        self._set_phase('ARMING', 'arming ...')

    def _takeoff_problem(self, s: DroneState) -> str | None:
        if not self.fly:
            return '--no-fly mode'
        if not s.decks_ok:
            return 'Flow/Multiranger deck missing'
        if math.isnan(s.vbat) or s.vbat < config.VBAT_MIN_TAKEOFF:
            return f'battery low ({s.vbat:.2f} V < {config.VBAT_MIN_TAKEOFF} V) - charge it'
        return self.drone.safety_problem()

    # --- state machine ------------------------------------------------------------------
    def _step(self, s: DroneState, now: float, dt: float) -> None:
        if self.phase == 'ARMING':
            elapsed = now - self._phase_t
            if not self._reset_done and elapsed >= config.ARM_TIME:
                # fresh filter right before the ramp, so no ground drift builds up,
                # started at the held pose so the map frame does not jump
                self._restart_estimator(now)
                self._reset_done = True
            elif self._reset_done and elapsed >= config.ARM_TIME + config.SETTLE_TIME:
                self._z_cmd = 0.0
                self._set_phase('TAKING OFF', 'taking off ...')

        elif self.phase == 'TAKING OFF':
            self._ramp_z(self._z_target, dt)
            self.drone.hover(0.0, 0.0, self._z_cmd)
            if self._z_cmd >= self._z_target:
                self._hand.reset()
                self._nav_until = 0.0
                self._yaw_target = s.yaw
                self._set_phase('FLYING', 'push me around - hold a hand on top to land')
            self._check_battery(s)

        elif self.phase == 'FLYING':
            # height: towards the target, but never climb towards something above
            self._ramp_z(min(self._z_target, self._z_cmd) if _near(s.up) else self._z_target, dt)
            # horizontal: push repulsion plus keyboard motion
            rx, ry = repulsion(s.front, s.back, s.left, s.right)
            nav = self._nav if now < self._nav_until else (0.0, 0.0)
            kx, ky = steer(*nav, s.front, s.back, s.left, s.right)
            self.drone.hover(_clamp(rx + kx, config.VMAX), _clamp(ry + ky, config.VMAX),
                             self._z_cmd, yaw_rate(self._yaw_target, s.yaw))
            hand_on_top = s.up is not None and s.up < config.HAND_DISTANCE
            if self._hand.update(hand_on_top, now):
                self._begin_landing('hand on top - landing')
            self._check_battery(s)

        elif self.phase == 'LANDING':
            self._ramp_z(0.0, dt)
            self.drone.hover(0.0, 0.0, self._z_cmd)
            if self._z_cmd <= config.LAND_CUTOFF:
                self.drone.stop_motors()
                self.drone.arm(False)
                self._set_phase('LANDED', 'landed - press Enter to take off again')

    def _ramp_z(self, target: float, dt: float) -> None:
        """Move the height setpoint towards target at take-off / landing speed."""
        if target > self._z_cmd:
            self._z_cmd = min(target, self._z_cmd + config.TAKEOFF_SPEED * dt)
        else:
            self._z_cmd = max(target, self._z_cmd - config.LAND_SPEED * dt)

    def _check_battery(self, s: DroneState) -> None:
        if s.pm_state == config.PM_STATE_LOW_POWER or s.vbat < config.VBAT_MIN_FLIGHT:
            self._begin_landing('battery low - landing')

    def _begin_landing(self, message: str) -> None:
        if self.phase != 'LANDING':
            self._set_phase('LANDING', message)

    def _set_phase(self, phase: str, message: str = '') -> None:
        self.phase = phase
        self._phase_t = self._now()
        self.drone.update(phase=phase, message=message)

    # --- shutdown --------------------------------------------------------------------------
    def _shutdown(self) -> None:
        """Land if airborne (blocking). A second Ctrl-C cuts the motors."""
        try:
            if self.phase in IN_AIR and self.drone.snapshot().connected:
                self._begin_landing('landing before exit ...')
                last = self._now()
                while self.phase == 'LANDING' and self.drone.snapshot().connected:
                    time.sleep(1.0 / config.LOOP_HZ)
                    now = self._now()
                    self._step(self.drone.snapshot(), now, now - last)
                    last = now
        except KeyboardInterrupt:
            self.console.print('[bold red]Motors off![/]')
        finally:
            try:
                self.drone.stop_motors()
                self.drone.arm(False)
            except Exception:           # link already gone: firmware watchdog stops the drone
                pass

    # --- observer (GUI / mapping) ------------------------------------------------------------
    def _start_observer(self) -> None:
        if self.observer is None:
            return

        def run() -> None:
            while not self._observer_stop.wait(1.0 / config.LOOP_HZ):
                try:
                    extra = self.observer(self.drone.snapshot())
                    if extra:
                        self.drone.update(extra=extra)
                except Exception as exc:    # never let the GUI take down the flight loop
                    logger.exception('observer failed')
                    self.drone.update(message=f'GUI error: {exc}')

        threading.Thread(target=run, name='observer', daemon=True).start()
