"""Telemetry handling of Drone without a radio link."""
import threading

from cfdemo.drone import Drone, DroneState


def make_drone():
    drone = object.__new__(Drone)       # skip __init__: no cflib link needed
    drone._state = DroneState()
    drone._lock = threading.Lock()
    drone._t0 = 0.0
    return drone


def pose(drone, x, y, z):
    drone._on_log(0, {'stateEstimate.x': x, 'stateEstimate.y': y, 'stateEstimate.z': z}, None)
    return drone.snapshot()


def test_xy_held_on_ground_with_hysteresis():
    drone = make_drone()
    s = pose(drone, 1.0, 2.0, 0.02)
    assert s.on_ground and (s.x, s.y) == (0.0, 0.0)     # drifting estimate ignored
    s = pose(drone, 1.0, 2.0, 0.08)
    assert s.on_ground                                   # below the upper threshold
    s = pose(drone, 1.0, 2.0, 0.12)
    assert not s.on_ground and (s.x, s.y) == (1.0, 2.0)
    s = pose(drone, 1.5, 2.5, 0.08)
    assert not s.on_ground                               # above the lower threshold
    s = pose(drone, 9.0, 9.0, 0.03)
    assert s.on_ground and (s.x, s.y) == (1.5, 2.5)     # held at the last airborne pose


def test_ranges_converted_to_metres():
    drone = make_drone()
    drone._on_log(0, {'range.front': 450, 'range.up': 8000, 'range.zrange': 20}, None)
    s = drone.snapshot()
    assert s.front == 0.45 and s.up is None and s.down == 0.02
