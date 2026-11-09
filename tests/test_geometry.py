import numpy as np

from cfdemo import config
from cfdemo.drone import DroneState
from cfdemo.geometry import rotation_matrix, sensor_rays


def test_zero_attitude_is_identity():
    np.testing.assert_allclose(rotation_matrix(0, 0, 0), np.eye(3), atol=1e-12)


def test_yaw_rotates_sensors():
    s = DroneState(x=1.0, y=2.0, z=0.5, yaw=90.0, front=1.0, left=None)
    rays = sensor_rays(s, names=('front', 'left'))
    np.testing.assert_allclose(rays.ends[0], [1.0, 3.0, 0.5], atol=1e-9)    # front -> +y
    np.testing.assert_allclose(rays.ends[1], [1.0 - config.MAP_MAX_RANGE, 2.0, 0.5], atol=1e-9)
    assert rays.hit.tolist() == [True, False]


def test_reading_beyond_max_range_is_no_return():
    rays = sensor_rays(DroneState(front=config.MAP_MAX_RANGE + 1.0), names=('front',))
    assert not rays.hit[0]
    assert rays.dist[0] == config.MAP_MAX_RANGE


def test_positive_crazyflie_pitch_is_nose_up():
    rays = sensor_rays(DroneState(pitch=30.0, front=1.0), names=('front',))
    assert rays.ends[0][2] > 0.4
