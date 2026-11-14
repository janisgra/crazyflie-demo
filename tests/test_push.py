from cfdemo import config
from cfdemo.push import HoldDetector, repulsion, steer, yaw_rate


def test_steer_drops_only_motion_into_close_obstacles():
    assert steer(0.3, 0.0, 0.2, None, None, None) == (0.0, 0.0)      # front too close
    assert steer(-0.3, 0.0, 0.2, None, None, None) == (-0.3, 0.0)    # backing away is fine
    assert steer(0.0, 0.3, None, None, 0.2, None) == (0.0, 0.0)      # left too close
    assert steer(0.3, -0.3, 1.0, None, None, 1.0) == (0.3, -0.3)     # all clear


def test_yaw_rate_turns_the_short_way_and_is_capped():
    assert yaw_rate(10.0, 0.0) > 0                  # target to the left
    assert yaw_rate(-170.0, 170.0) > 0              # across +-180: 20 deg left, not 340 right
    assert yaw_rate(0.0, 90.0) == -config.YAW_RATE_MAX
    assert yaw_rate(30.0, 30.0) == 0


def test_no_obstacle_no_motion():
    assert repulsion(None, None, None, None) == (0.0, 0.0)
    assert repulsion(2.0, 2.0, 2.0, 2.0) == (0.0, 0.0)


def test_pushes_away_from_each_side():
    assert repulsion(0.2, None, None, None)[0] < 0     # front close -> back
    assert repulsion(None, 0.2, None, None)[0] > 0     # back close  -> forward
    assert repulsion(None, None, 0.2, None)[1] < 0     # left close  -> right
    assert repulsion(None, None, None, 0.2)[1] > 0     # right close -> left


def test_speed_grows_with_intrusion_and_is_capped():
    near = abs(repulsion(0.25, None, None, None)[0])
    far = abs(repulsion(0.35, None, None, None)[0])
    assert near > far > 0
    assert abs(repulsion(0.0, None, None, None)[0]) == config.VMAX


def test_hold_detector_needs_uninterrupted_hold():
    hold = HoldDetector(0.5)
    assert not hold.update(True, 0.0)
    assert not hold.update(True, 0.4)
    assert hold.update(True, 0.5)
    assert not hold.update(False, 0.6)
    assert not hold.update(True, 0.7)
    assert hold.update(True, 1.2)
