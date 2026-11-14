"""Flight state machine against a fake drone (no radio needed)."""
import dataclasses
import time

from cfdemo import config
from cfdemo.drone import DroneState
from cfdemo.push import PushDemo

DT = 0.1


class FakeDrone:
    def __init__(self, **state):
        self.state = DroneState(**{'connected': True, 'decks_ok': True, 'vbat': 4.0, **state})
        self.calls = []

    def snapshot(self):
        return dataclasses.replace(self.state)

    def update(self, **fields):
        for key, value in fields.items():
            setattr(self.state, key, value)

    def arm(self, on):
        self.calls.append(('arm', on))

    def hover(self, vx, vy, z, yaw_rate=0.0):
        self.calls.append(('hover', vx, vy, z, yaw_rate))

    def stop_motors(self):
        self.calls.append(('stop',))

    def reset_estimator(self, x=0.0, y=0.0, yaw_deg=0.0, z=0.0):
        self.calls.append(('reset', x, y, yaw_deg, z))

    def safety_problem(self):
        return None


def make_demo(fly=True, **state):
    demo = PushDemo('radio://fake', fly=fly)
    demo.drone = FakeDrone(**state)
    demo._clock = 0.0
    demo._now = lambda: demo._clock
    demo._set_phase('LANDED')
    return demo


def run(demo, seconds):
    """Same per-tick calls as PushDemo._loop, on a simulated clock."""
    for _ in range(round(seconds / DT)):
        demo._clock += DT
        s = demo.drone.snapshot()
        demo._track_ground(s, demo._clock)
        demo._step(s, demo._clock, DT)


def last_hover(demo):
    return [c for c in demo.drone.calls if c[0] == 'hover'][-1]


def press(demo, *keys):
    for key in keys:
        demo._on_key(key, demo.drone.snapshot())


def fly_up(demo, height=config.HEIGHT):
    press(demo, '\r')
    assert demo.phase == 'ARMING' and ('arm', True) in demo.drone.calls
    run(demo, config.ARM_TIME + config.SETTLE_TIME + DT)
    assert demo.phase == 'TAKING OFF'
    run(demo, height / config.TAKEOFF_SPEED + DT)
    assert demo.phase == 'FLYING'


def test_takeoff_push_and_hand_landing():
    demo = make_demo()
    fly_up(demo)
    assert last_hover(demo)[3] == config.HEIGHT

    demo.drone.state.front = 0.2
    run(demo, DT)
    assert last_hover(demo)[1] < 0                  # pushed backwards

    demo.drone.state.up = 0.1                       # hand on top
    run(demo, config.HAND_HOLD_TIME + 2 * DT)
    assert demo.phase == 'LANDING'
    run(demo, config.HEIGHT / config.LAND_SPEED + DT)
    assert demo.phase == 'LANDED'
    assert demo.drone.calls[-2:] == [('stop',), ('arm', False)]

    demo.drone.state.up = None                      # restart works
    fly_up(demo)


def test_takeoff_refused_on_low_battery_or_no_fly():
    demo = make_demo(vbat=3.4)
    demo._on_key('\r', demo.drone.snapshot())
    assert demo.phase == 'LANDED' and 'battery' in demo.drone.state.message

    demo = make_demo(fly=False)
    demo._on_key(' ', demo.drone.snapshot())
    assert demo.phase == 'LANDED' and not demo.drone.calls


def test_takeoff_resets_estimator_at_held_ground_pose():
    demo = make_demo(x=0.5, y=-0.2, yaw=30.0)
    fly_up(demo)
    assert ('reset', 0.5, -0.2, 30.0, 0.0) in demo.drone.calls


def test_lifted_by_hand_restarts_estimator_from_ground_pose():
    demo = make_demo(x=0.3, y=0.4, yaw=10.0)
    run(demo, 0.5)                                              # resting: pose remembered
    demo.drone.update(on_ground=False, x=5.0, y=7.0, z=0.3)     # lifted, estimate had drifted
    run(demo, DT)
    assert ('reset', 0.3, 0.4, 10.0, 0.3) in demo.drone.calls
    assert not demo.drone.state.pose_ok                         # settling
    run(demo, config.SETTLE_TIME + DT)
    assert demo.drone.state.pose_ok


def test_low_battery_in_flight_lands():
    demo = make_demo()
    fly_up(demo)
    demo.drone.state.pm_state = config.PM_STATE_LOW_POWER
    run(demo, DT)
    assert demo.phase == 'LANDING'


def test_shutdown_lands_when_flying():
    demo = make_demo()
    fly_up(demo)
    demo._now = time.monotonic          # _shutdown() lands in real time
    demo._shutdown()
    assert demo.phase == 'LANDED'
    assert demo.drone.calls[-1] == ('arm', False)


def test_wasd_moves_in_body_frame_for_a_short_pulse():
    demo = make_demo()
    press(demo, 'w')                                # ignored on the ground
    fly_up(demo)
    assert last_hover(demo)[1:3] == (0.0, 0.0)

    press(demo, 'w')
    run(demo, DT)
    assert last_hover(demo)[1:3] == (config.NAV_SPEED, 0.0)
    press(demo, 'd')                                # replaces the previous key
    run(demo, DT)
    assert last_hover(demo)[1:3] == (0.0, -config.NAV_SPEED)
    run(demo, config.NAV_PULSE)
    assert last_hover(demo)[1:3] == (0.0, 0.0)      # pulse over


def test_wasd_never_drives_into_an_obstacle():
    demo = make_demo()
    fly_up(demo)
    demo.drone.state.left = 0.3
    press(demo, 'a')
    run(demo, DT)
    assert last_hover(demo)[2] < 0                  # only the push away, no keyboard motion


def test_turn_keys_step_45_degrees_and_cap_held_key():
    demo = make_demo()
    fly_up(demo)
    press(demo, 'q')
    run(demo, DT)
    assert last_hover(demo)[4] > 0                  # turning left
    demo.drone.state.yaw = config.TURN_STEP
    run(demo, DT)
    assert last_hover(demo)[4] == 0                 # arrived

    press(demo, 'e', 'e', 'e', 'e')                 # held key: at most two steps queued
    assert demo._yaw_target == config.TURN_STEP - 2 * config.TURN_STEP
    run(demo, DT)
    assert last_hover(demo)[4] == -config.YAW_RATE_MAX


def test_number_keys_set_height_and_zero_lands():
    demo = make_demo()
    press(demo, '3')                                # while landed: take-off height
    assert demo.drone.state.z_target == 0.6
    fly_up(demo, height=0.6)
    assert last_hover(demo)[3] == 0.6

    press(demo, '1')
    run(demo, 0.4 / config.LAND_SPEED + DT)
    assert last_hover(demo)[3] == 0.2

    demo.drone.state.up = 0.3                       # something above: no climbing
    press(demo, '9')
    run(demo, 1.0)
    assert last_hover(demo)[3] == 0.2
    demo.drone.state.up = None
    run(demo, 1.6 / config.TAKEOFF_SPEED + DT)
    assert last_hover(demo)[3] == 1.8

    press(demo, '0')
    assert demo.phase == 'LANDING'


def test_escape_quits_and_q_no_longer_does():
    demo = make_demo()
    press(demo, 'q')
    assert not demo._quit
    press(demo, '\x1b')
    assert demo._quit
