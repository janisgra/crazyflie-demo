"""Uncertainty-aware 2.5D occupancy map.

The drone flies at one or two heights, so the world is stored as a few
stacked 2D log-odds layers (one per LAYER_HEIGHT band). Each Multiranger ray
marks the cells it passes as free and the cell it hits as occupied, weighted by
how much the reading can be trusted (range noise, position drift). Clamping
the log-odds keeps the map adaptive: cells can change when objects move.
"""
import numpy as np

from . import config
from .geometry import Rays

# Cell classes, shared by the 2D image and the 3D boxes.
UNKNOWN, FREE, OCCUPIED, MOVING, VACATED = range(5)
CLASSES = {
    UNKNOWN: ('unknown', (90, 90, 90)),
    FREE: ('free', (235, 235, 235)),
    OCCUPIED: ('occupied', (40, 90, 200)),
    MOVING: ('moving', (255, 140, 0)),        # planned: static/moving detection
    VACATED: ('vacated', (255, 205, 150)),    # planned: static/moving detection
}


class OccupancyMap:
    def __init__(self, size: float = config.MAP_SIZE, cell: float = config.CELL,
                 layer_height: float = config.LAYER_HEIGHT, n_layers: int = config.N_LAYERS):
        self.cell = cell
        self.layer_height = layer_height
        self.n_layers = n_layers
        self.n = int(round(size / cell))
        self.origin = -size / 2.0                 # world x/y of the grid corner
        shape = (n_layers, self.n, self.n)        # [layer, iy, ix]
        self.logodds = np.zeros(shape, np.float32)
        self.observed = np.zeros(shape, bool)
        # per-cell history for the static/moving classification
        self.first_hit_t = np.full(shape, np.nan)
        self.last_hit_t = np.full(shape, np.nan)
        self.flips = np.zeros(shape, np.uint16)
        self.current_layer = 0

    # --- coordinates ---------------------------------------------------------------------
    def layer_of(self, z: float) -> int | None:
        layer = int(max(z, 0.0) // self.layer_height)
        return layer if layer < self.n_layers else None

    def to_cells(self, xy: np.ndarray) -> np.ndarray:
        """(N, 2) world x/y -> (N, 2) integer cell indices [ix, iy]."""
        return np.floor((np.asarray(xy) - self.origin) / self.cell).astype(int)

    def _inside(self, cells: np.ndarray) -> np.ndarray:
        return np.all((cells >= 0) & (cells < self.n), axis=1)

    def to_pixel(self, x: float, y: float) -> tuple[float, float]:
        """World x/y -> (column, row) in `image()` (row 0 = largest y)."""
        return (x - self.origin) / self.cell, self.n - (y - self.origin) / self.cell

    # --- update ------------------------------------------------------------------------------
    @staticmethod
    def weight(dist: np.ndarray, pos_std: float) -> np.ndarray:
        """Confidence of a reading in [0, 1]: lower for long ranges and drifted poses."""
        frac = np.clip(np.asarray(dist) / config.MAP_MAX_RANGE, 0.0, 1.0)
        w_range = 1.0 - (1.0 - config.W_RANGE_MIN) * frac
        w_pose = np.clip(config.POSE_STD_REF / max(pos_std, config.POSE_STD_REF),
                         config.W_POSE_MIN, 1.0)
        return w_range * w_pose

    def update(self, rays: Rays, t: float, pos_std: float = 0.0) -> None:
        layer = self.layer_of(rays.origin[2])
        if layer is None:
            return
        self.current_layer = layer
        L, seen = self.logodds[layer], self.observed[layer]
        origin = rays.origin[:2]
        weights = self.weight(rays.dist, pos_std)

        for end, hit, w in zip(rays.ends, rays.hit, weights):       # free space first
            free = self._free_cells(origin, end[:2], hit)
            L[free[:, 1], free[:, 0]] += config.L_FREE * w
            seen[free[:, 1], free[:, 0]] = True

        for end, hit, w in zip(rays.ends, rays.hit, weights):       # then the hits
            if not hit:
                continue
            ix, iy = self.to_cells(end[None, :2])[0]
            if not (0 <= ix < self.n and 0 <= iy < self.n):
                continue
            L[iy, ix] += config.L_OCC * w
            seen[iy, ix] = True
            if np.isnan(self.first_hit_t[layer, iy, ix]):
                self.first_hit_t[layer, iy, ix] = t
            self.last_hit_t[layer, iy, ix] = t

        np.clip(L, -config.L_CLAMP, config.L_CLAMP, out=L)

    def _free_cells(self, origin: np.ndarray, end: np.ndarray, hit: bool) -> np.ndarray:
        """Unique cells along the 2D ray; a hit ray stops one cell short of the surface."""
        vec = end - origin
        length = float(np.hypot(*vec))
        free_len = length - self.cell if hit else length
        step = self.cell * 0.5
        if free_len <= 0:
            return np.empty((0, 2), int)
        ts = np.arange(0.0, free_len, step) / length
        cells = self.to_cells(origin + ts[:, None] * vec)
        cells = cells[self._inside(cells)]
        if hit:
            cells = cells[np.any(cells != self.to_cells(end[None])[0], axis=1)]
        return np.unique(cells, axis=0)

    # --- read-out --------------------------------------------------------------------------------
    def classify(self, layer: int) -> np.ndarray:
        """(n, n) uint8 class per cell, indexed [iy, ix]."""
        L = self.logodds[layer]
        cls = np.full(L.shape, UNKNOWN, np.uint8)
        cls[self.observed[layer] & (L < config.L_FREE_TH)] = FREE
        cls[L > config.L_OCC_TH] = OCCUPIED
        return cls

    def image(self, layer: int | None = None) -> np.ndarray:
        """Class image of one layer, oriented for display (+y up, +x right)."""
        return self.classify(self.current_layer if layer is None else layer)[::-1]

    def occupied_boxes(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Occupied cells of all layers, extruded over their height band.

        Returns centers (M, 3), occupancy probability (M,) and class (M,).
        """
        centers, probs, classes = [], [], []
        for layer in range(self.n_layers):
            L = self.logodds[layer]
            iy, ix = np.nonzero(L > config.L_OCC_TH)
            if ix.size == 0:
                continue
            z = (layer + 0.5) * self.layer_height
            centers.append(np.column_stack([self.origin + (ix + 0.5) * self.cell,
                                            self.origin + (iy + 0.5) * self.cell,
                                            np.full(ix.size, z)]))
            probs.append(1.0 / (1.0 + np.exp(-L[iy, ix])))
            classes.append(self.classify(layer)[iy, ix])
        if not centers:
            return np.empty((0, 3)), np.empty(0), np.empty(0, np.uint8)
        return np.concatenate(centers), np.concatenate(probs), np.concatenate(classes)

    @property
    def box_half_size(self) -> tuple[float, float, float]:
        return self.cell / 2, self.cell / 2, self.layer_height / 2

    def stats(self) -> dict:
        occupied = int((self.logodds > config.L_OCC_TH).sum())
        z0 = self.current_layer * self.layer_height
        return {'Map': f'{occupied} occupied cells, layer {self.current_layer} '
                       f'({z0:.1f}-{z0 + self.layer_height:.1f} m)'}
