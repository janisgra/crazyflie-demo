import numpy as np

from cfdemo import config
from cfdemo.drone import DroneState
from cfdemo.geometry import sensor_rays
from cfdemo.mapping import FREE, OCCUPIED, UNKNOWN, OccupancyMap

# keep the drone off cell boundaries so expected cells are unambiguous
X0, Y0 = 0.01, 0.01


def scan(omap, n=10, t0=0.0, z=0.3, **ranges):
    s = DroneState(x=X0, y=Y0, z=z, **ranges)
    for i in range(n):
        omap.update(sensor_rays(s, names=('front',)), t=t0 + i * 0.1)


def cell_class(omap, x, y, layer=0):
    ix, iy = omap.to_cells(np.array([[x, y]]))[0]
    return omap.classify(layer)[iy, ix]


def test_wall_is_occupied_path_free_behind_unknown():
    omap = OccupancyMap()
    scan(omap, front=1.0)
    assert cell_class(omap, X0 + 1.0, Y0) == OCCUPIED
    assert cell_class(omap, X0 + 0.5, Y0) == FREE
    assert cell_class(omap, X0 + 1.5, Y0) == UNKNOWN
    assert omap.last_hit_t[0][omap.logodds[0] > config.L_OCC_TH].max() > 0


def test_no_return_clears_up_to_max_range():
    omap = OccupancyMap()
    scan(omap, front=None)
    assert cell_class(omap, X0 + 2.5, Y0) == FREE
    assert cell_class(omap, X0 + config.MAP_MAX_RANGE + 0.5, Y0) == UNKNOWN


def test_removed_object_is_cleared_again():
    omap = OccupancyMap()
    scan(omap, front=1.0)
    scan(omap, n=40, t0=1.0, front=None)
    assert cell_class(omap, X0 + 1.0, Y0) == FREE


def test_layers_follow_flight_height():
    omap = OccupancyMap()
    assert omap.layer_of(-0.02) == 0
    assert omap.layer_of(0.3) == 0
    assert omap.layer_of(0.7) == 1
    assert omap.layer_of(10.0) is None
    scan(omap, z=0.7, front=1.0)
    assert cell_class(omap, X0 + 1.0, Y0, layer=1) == OCCUPIED
    assert cell_class(omap, X0 + 1.0, Y0, layer=0) == UNKNOWN


def test_image_has_plus_y_up():
    omap = OccupancyMap()
    s = DroneState(x=X0, y=Y0, z=0.3, yaw=90.0, front=1.0)      # looking along +y
    for i in range(10):
        omap.update(sensor_rays(s, names=('front',)), t=i * 0.1)
    col, row = omap.to_pixel(X0, Y0 + 1.0)
    img = omap.image(0)
    assert row < omap.n / 2
    assert img[int(row), int(col)] == OCCUPIED


def test_occupied_boxes_are_extruded_over_layer_band():
    omap = OccupancyMap()
    scan(omap, front=1.0)
    centers, probs, classes = omap.occupied_boxes()
    assert len(centers) >= 1
    np.testing.assert_allclose(centers[:, 2], config.LAYER_HEIGHT / 2)
    assert (probs > 0.7).all() and (classes == OCCUPIED).all()
    assert omap.box_half_size[2] == config.LAYER_HEIGHT / 2


def test_weight_drops_with_range_and_pose_uncertainty():
    np.testing.assert_allclose(OccupancyMap.weight(np.array([0.0, config.MAP_MAX_RANGE]), 0.0),
                               [1.0, config.W_RANGE_MIN])
    np.testing.assert_allclose(OccupancyMap.weight(np.array([0.0]), 10.0), [config.W_POSE_MIN])
