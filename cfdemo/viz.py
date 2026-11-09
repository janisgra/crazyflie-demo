"""Rerun viewer: window layout (blueprint) and logging of drone, map and telemetry."""
import math
import time
from collections import deque

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from .drone import DroneState
from .geometry import Rays, drone_rotation
from .mapping import CLASSES, OccupancyMap
from .status import status_markdown

PLOT_WINDOW_S = 30          # visible history of the telemetry plots
SLOW_PERIOD_S = 0.5         # map, trail and status refresh
DRONE_COLOR = (220, 40, 40)
PALETTE = np.array([CLASSES[i][1] for i in range(len(CLASSES))], np.uint8)


def blueprint() -> rrb.Blueprint:
    """Left 2/3: 3D/2D map tabs, right 1/3: status, bottom 1/3: telemetry plots."""
    recent = rrb.VisibleTimeRange(
        'time',
        start=rrb.TimeRangeBoundary.cursor_relative(seconds=-PLOT_WINDOW_S),
        end=rrb.TimeRangeBoundary.cursor_relative())

    def plot(name: str, origin: str) -> rrb.TimeSeriesView:
        return rrb.TimeSeriesView(name=name, origin=origin, time_ranges=recent)

    return rrb.Blueprint(
        rrb.Vertical(
            rrb.Horizontal(
                rrb.Tabs(rrb.Spatial3DView(name='3D map', origin='world'),
                         rrb.Spatial2DView(name='2D map', origin='map')),
                rrb.TextDocumentView(name='Status', origin='status'),
                column_shares=[2, 1]),
            rrb.Horizontal(
                plot('Ranges [m]', 'plots/ranges'),
                plot('Height [m]', 'plots/height'),
                plot('Battery [V]', 'plots/battery'),
                plot('Link quality [%]', 'plots/link')),
            row_shares=[2, 1]),
        collapse_panels=True)


class RerunViz:
    def __init__(self, omap: OccupancyMap, memory_limit: str = '25%'):
        self.omap = omap
        self._trail: deque = deque(maxlen=5000)
        self._hits: deque = deque(maxlen=600)
        self._last_slow = -math.inf
        rr.init('crazyflie_demo')
        # memory_limit makes the viewer drop old data in long demo sessions
        rr.spawn(memory_limit=memory_limit, hide_welcome_screen=True,
                 default_blueprint=blueprint())
        rr.log('world', rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        rr.log('world/drone/body', rr.Boxes3D(half_sizes=[0.05, 0.05, 0.015],
                                              colors=[DRONE_COLOR], fill_mode='solid'),
               static=True)
        rr.log('map', rr.AnnotationContext(
            [(cid, name, color) for cid, (name, color) in CLASSES.items()]), static=True)

    def log(self, s: DroneState, rays: Rays) -> None:
        rr.set_time('time', duration=s.t)
        pos = np.array([s.x, s.y, s.z])
        if s.pose_ok:
            self._trail.append(pos)
            self._hits.extend(rays.ends[rays.hit])

        # drone, beams and recent raw hits (10 Hz)
        rr.log('world/drone', rr.Transform3D(translation=pos, mat3x3=drone_rotation(s)))
        beam_colors = np.where(rays.hit[:, None], [0, 200, 80], [160, 160, 160]).astype(np.uint8)
        strips = np.stack([np.broadcast_to(rays.origin, rays.ends.shape), rays.ends], axis=1)
        rr.log('world/rays', rr.LineStrips3D(strips, colors=beam_colors, radii=0.004))
        rr.log('world/hits', rr.Points3D(np.array(self._hits).reshape(-1, 3),
                                         radii=0.008, colors=[(30, 30, 30)]))
        col, row = self.omap.to_pixel(s.x, s.y)
        yaw = math.radians(s.yaw)
        ends_px = [self.omap.to_pixel(x, y) for x, y in rays.ends[:, :2]]
        rr.log('map/rays', rr.LineStrips2D([[(col, row), e] for e in ends_px],
                                           colors=beam_colors, radii=0.5))
        rr.log('map/drone', rr.Points2D([(col, row)], radii=3, colors=[DRONE_COLOR]))
        rr.log('map/heading', rr.Arrows2D(origins=[(col, row)],
                                          vectors=[(8 * math.cos(yaw), -8 * math.sin(yaw))],
                                          colors=[DRONE_COLOR]))
        self._log_plots(s)

        # map, trail and status (2 Hz)
        now = time.monotonic()
        if now - self._last_slow >= SLOW_PERIOD_S:
            self._last_slow = now
            self._log_map()
            if self._trail:
                rr.log('world/trajectory', rr.LineStrips3D([np.array(self._trail)],
                                                           colors=[(120, 120, 220)], radii=0.003))
            rr.log('status', rr.TextDocument(status_markdown(s), media_type=rr.MediaType.MARKDOWN))

    def _log_map(self) -> None:
        centers, probs, classes = self.omap.occupied_boxes()
        alpha = (60 + 195 * np.clip((probs - 0.7) / 0.3, 0.0, 1.0)).astype(np.uint8)
        colors = np.column_stack([PALETTE[classes], alpha]) if len(centers) else np.empty((0, 4), np.uint8)
        half_sizes = np.tile(self.omap.box_half_size, (len(centers), 1))
        rr.log('world/voxels', rr.Boxes3D(centers=centers, half_sizes=half_sizes,
                                          colors=colors, fill_mode='solid'))
        rr.log('map/grid', rr.SegmentationImage(self.omap.image()))

    @staticmethod
    def _log_plots(s: DroneState) -> None:
        for name in ('front', 'back', 'left', 'right', 'up'):
            value = getattr(s, name)
            if value is not None:
                rr.log(f'plots/ranges/{name}', rr.Scalars(value))
        rr.log('plots/height/estimate', rr.Scalars(s.z))
        if s.down is not None:
            rr.log('plots/height/zrange', rr.Scalars(s.down))
        if not math.isnan(s.vbat):
            rr.log('plots/battery/vbat', rr.Scalars(s.vbat))
        if not math.isnan(s.link_quality):
            rr.log('plots/link/quality', rr.Scalars(s.link_quality))
