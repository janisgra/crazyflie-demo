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

    def hover(self, vx, vy, z):
        self.calls.append(('hover', vx, vy, z))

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


def fly_up(demo):
    demo._on_key('\r', demo.drone.snapshot())
    assert demo.phase == 'ARMING' and ('arm', True) in demo.drone.calls
    run(demo, config.ARM_TIME + config.SETTLE_TIME + DT)
    assert demo.phase == 'TAKING OFF'
    run(demo, config.HEIGHT / config.TAKEOFF_SPEED + DT)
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
