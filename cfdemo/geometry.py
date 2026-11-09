"""Multiranger readings + drone pose -> world-frame sensor rays."""
from dataclasses import dataclass

import numpy as np

from . import config
from .drone import DroneState

# Sensor viewing directions in the body frame (x forward, y left, z up).
SENSOR_DIRS = {
    'front': (1.0, 0.0, 0.0),
    'back': (-1.0, 0.0, 0.0),
    'left': (0.0, 1.0, 0.0),
    'right': (0.0, -1.0, 0.0),
    'up': (0.0, 0.0, 1.0),
}
HORIZONTAL = ('front', 'back', 'left', 'right')


@dataclass
class Rays:
    origin: np.ndarray      # (3,) sensor origin = drone position
    ends: np.ndarray        # (N, 3) hit point, or point at max range if no return
    dist: np.ndarray        # (N,) length of each ray
    hit: np.ndarray         # (N,) bool, True if the ray ended on a surface
    names: tuple[str, ...]


def rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Body -> world rotation, R = Rz(yaw) Ry(pitch) Rx(roll), angles in degrees.

    Pass the Crazyflie's stabilizer.pitch negated (its sign convention is
    inverted, as in Bitcraze's multiranger_pointcloud example).
    """
    r, p, y = np.radians([roll, pitch, yaw])
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def drone_rotation(s: DroneState) -> np.ndarray:
    return rotation_matrix(s.roll, -s.pitch, s.yaw)


def sensor_rays(s: DroneState, names: tuple[str, ...] = HORIZONTAL,
                max_range: float = config.MAP_MAX_RANGE) -> Rays:
    origin = np.array([s.x, s.y, s.z])
    dirs_body = np.array([SENSOR_DIRS[n] for n in names])
    dirs = dirs_body @ drone_rotation(s).T
    readings = [getattr(s, n) for n in names]
    hit = np.array([d is not None and d <= max_range for d in readings])
    dist = np.array([d if h else max_range for d, h in zip(readings, hit)], dtype=float)
    ends = origin + dirs * dist[:, None]
    return Rays(origin, ends, dist, hit, names)
