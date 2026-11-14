"""Connection to the Crazyflie and live telemetry as one shared DroneState."""
import dataclasses
import logging
import math
import threading
import time
import warnings
from dataclasses import dataclass

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

from . import config

logger = logging.getLogger(__name__)
# Older firmware (CRTP protocol < 12): cflib falls back to legacy arming and warns
# on every call. We show the firmware state in the status panel instead.
warnings.filterwarnings('ignore', message='The supervisor subsystem requires')
SUPERVISOR_PROTOCOL = 12
MAX_TILT_DEG = 60.0             # more tilt than this on the ground = tumbled

NAN = float('nan')
RANGE_NAMES = ('front', 'back', 'left', 'right', 'up', 'down')

# name -> list of log variables; each block must stay below 26 bytes
LOG_BLOCKS = {
    'ranges': (100, ['range.front', 'range.back', 'range.left',
                     'range.right', 'range.up', 'range.zrange']),
    'pose': (100, ['stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z',
                   'stabilizer.roll', 'stabilizer.pitch', 'stabilizer.yaw']),
    'power': (500, ['pm.vbat', 'pm.batteryLevel', 'pm.state',
                    'kalman.varPX', 'kalman.varPY']),
}


@dataclass
class DroneState:
    t: float = 0.0                  # s since connect
    connected: bool = False
    # power
    battery: float = NAN            # %
    vbat: float = NAN               # V
    pm_state: int = -1
    # link
    link_quality: float = NAN       # %
    latency_ms: float = NAN
    # pose (stateEstimate / stabilizer)
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    roll: float = 0.0               # deg
    pitch: float = 0.0              # deg, Crazyflie sign convention
    yaw: float = 0.0                # deg
    var_x: float = NAN              # m^2, Kalman position variance
    var_y: float = NAN
    # Multiranger + flow deck, metres or None (= out of range)
    front: float | None = None
    back: float | None = None
    left: float | None = None
    right: float | None = None
    up: float | None = None
    down: float | None = None
    # set by the demo
    phase: str = 'CONNECTING'
    message: str = ''
    z_target: float = NAN           # m, hover height selected with the number keys
    decks_ok: bool = False
    protocol: int = -1              # CRTP protocol version of the firmware
    on_ground: bool = True          # too low for the flow deck: x/y are held
    pose_ok: bool = False           # airborne and settled: pose usable for mapping
    extra: dict = dataclasses.field(default_factory=dict)  # e.g. map stats

    @property
    def pos_std(self) -> float:
        """Horizontal position standard deviation (m), 0 if unknown."""
        var = max(self.var_x, self.var_y)
        return math.sqrt(var) if var > 0 else 0.0


def mm_to_m(value: int) -> float | None:
    """Same conversion as cflib.utils.multiranger: >= 8 m means no return."""
    return None if value >= 8000 else value / 1000.0


class Drone:
    """Opens the link, streams telemetry into a DroneState, closes cleanly."""

    def __init__(self, uri: str):
        self.uri = uri
        cflib.crtp.init_drivers()
        self.cf = Crazyflie(rw_cache=str(config.CACHE_DIR))
        self.scf = SyncCrazyflie(uri, cf=self.cf)
        self._state = DroneState()
        self._lock = threading.Lock()
        self._t0 = time.monotonic()
        self._logs: list[LogConfig] = []

    # --- lifecycle --------------------------------------------------------------
    def __enter__(self) -> 'Drone':
        self.open()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def open(self) -> None:
        self.cf.connection_lost.add_callback(self._on_link_down)
        self.cf.disconnected.add_callback(self._on_link_down)
        self.scf.open_link()            # raises if the Crazyflie is not reachable
        self._t0 = time.monotonic()
        self.update(connected=True, phase='CONNECTED')
        self.cf.link_statistics.link_quality_updated.add_callback(
            lambda q: self.update(link_quality=q))
        self.cf.link_statistics.latency.latency_updated.add_callback(
            lambda ms: self.update(latency_ms=ms))
        for name, (period, variables) in LOG_BLOCKS.items():
            self._start_log(name, period, variables)

    def prepare(self) -> None:
        """Wait for parameters, check the decks and reset the position estimator."""
        self.scf.wait_for_params()
        decks_ok = self._deck_attached('bcFlow2', 'bcFlow') and self._deck_attached('bcMultiranger')
        self.update(decks_ok=decks_ok, protocol=self.cf.platform.get_protocol_version())
        if not decks_ok:
            self.update(message='Flow deck and/or Multiranger deck not detected!')
            return
        self.reset_estimator()

    def reset_estimator(self, x: float = 0.0, y: float = 0.0, yaw_deg: float = 0.0,
                        z: float = 0.0) -> None:
        """Restart the Kalman filter at the given pose.

        Not cflib's reset_estimator(): that waits for the position variance to
        settle, which never happens with only a Flow deck (it measures velocity,
        not position). Starting from the last pose keeps the map frame fixed
        across take-offs.
        """
        param = self.cf.param
        try:
            for name, value in (('initialX', x), ('initialY', y), ('initialZ', z),
                                ('initialYaw', math.radians(yaw_deg))):
                param.set_value(f'kalman.{name}', f'{value:.4f}')
        except KeyError:                # very old firmware without initial pose params
            pass
        param.set_value('kalman.resetEstimation', '1')
        time.sleep(0.1)
        param.set_value('kalman.resetEstimation', '0')

    def close(self) -> None:
        for log in self._logs:
            try:
                log.stop()
            except Exception:           # link may already be gone
                pass
        if self.scf.is_link_open():
            # closing the radio link discards queued packets: give the last
            # commands (stop setpoint, disarm) time to go out first
            time.sleep(0.3)
            self.scf.close_link()

    # --- state access -------------------------------------------------------------
    def snapshot(self) -> DroneState:
        with self._lock:
            self._state.t = time.monotonic() - self._t0
            return dataclasses.replace(self._state, extra=dict(self._state.extra))

    def update(self, **fields) -> None:
        with self._lock:
            for key, value in fields.items():
                setattr(self._state, key, value)

    # --- commands -------------------------------------------------------------------
    def arm(self, on: bool) -> None:
        self.cf.supervisor.send_arming_request(on)

    def hover(self, vx: float, vy: float, z: float, yaw_rate: float = 0.0) -> None:
        """Body-frame velocity (m/s) at absolute height z (m), yaw rate in deg/s
        (+ = left/counter-clockwise, like stabilizer.yaw; cflib fixes the sign
        for old firmware)."""
        self.cf.commander.send_hover_setpoint(vx, vy, yaw_rate, z)

    def stop_motors(self) -> None:
        self.cf.commander.send_stop_setpoint()
        # hand over to the high-level commander, avoids the setpoint timeout
        self.cf.commander.send_notify_setpoint_stop()

    def safety_problem(self) -> str | None:
        """Check before take-off. Returns a reason or None."""
        s = self.snapshot()
        if abs(s.roll) > MAX_TILT_DEG or abs(s.pitch) > MAX_TILT_DEG:
            return 'drone is tilted or upside down'
        if s.protocol >= SUPERVISOR_PROTOCOL:
            sup = self.cf.supervisor
            if sup.is_crashed or sup.is_locked:
                return 'drone reports crashed/locked - restart it'
        return None

    # --- internals ------------------------------------------------------------------
    def _deck_attached(self, *names: str) -> bool:
        for name in names:
            try:
                if int(self.cf.param.get_value(f'deck.{name}')):
                    return True
            except (KeyError, ValueError):
                pass
        return False

    def _start_log(self, name: str, period_ms: int, variables: list[str]) -> None:
        log = LogConfig(name=name, period_in_ms=period_ms)
        toc = self.cf.log.toc
        for var in variables:
            if toc.get_element(*var.split('.')) is not None:
                log.add_variable(var)
            else:
                logger.warning('log variable %s not in TOC, skipped', var)
        self.cf.log.add_config(log)
        log.data_received_cb.add_callback(self._on_log)
        log.start()
        self._logs.append(log)

    def _on_log(self, _timestamp, data: dict, _logconf) -> None:
        fields = {}
        for name, key in zip(RANGE_NAMES, ('range.front', 'range.back', 'range.left',
                                           'range.right', 'range.up', 'range.zrange')):
            if key in data:
                fields[name] = mm_to_m(data[key])
        mapping = {
            'stateEstimate.x': 'x', 'stateEstimate.y': 'y', 'stateEstimate.z': 'z',
            'stabilizer.roll': 'roll', 'stabilizer.pitch': 'pitch', 'stabilizer.yaw': 'yaw',
            'pm.vbat': 'vbat', 'pm.batteryLevel': 'battery', 'pm.state': 'pm_state',
            'kalman.varPX': 'var_x', 'kalman.varPY': 'var_y',
        }
        for key, attr in mapping.items():
            if key in data:
                fields[attr] = data[key]
        if 'z' in fields:
            # Below ~8 cm the flow sensor is out of focus, no flow is fused and the
            # estimate drifts (accelerometer bias). Hold x/y there; hysteresis.
            limit = config.GROUND_Z_HIGH if self._state.on_ground else config.GROUND_Z_LOW
            fields['on_ground'] = fields['z'] < limit
            if fields['on_ground']:
                fields.pop('x', None)
                fields.pop('y', None)
        self.update(**fields)

    def _on_link_down(self, uri, *args) -> None:
        self.update(connected=False, phase='DISCONNECTED',
                    message=f'Link lost: {args[0]}' if args else 'Disconnected')
