"""Demo 2: the push demo plus a live Multiranger map (3D voxels + 2D grid) in Rerun.

Hardware: Crazyflie 2.x + Crazyradio + Flow deck + Multiranger deck.
Usage:    uv run push_gui.py [URI] [--no-fly]
"""
from cfdemo.config import parse_args
from cfdemo.drone import DroneState
from cfdemo.geometry import sensor_rays
from cfdemo.mapping import OccupancyMap
from cfdemo.push import PushDemo
from cfdemo.viz import RerunViz


def main() -> None:
    args = parse_args(__doc__.splitlines()[0])
    omap = OccupancyMap()
    viz = RerunViz(omap)

    def observe(s: DroneState) -> dict:
        rays = sensor_rays(s)
        if s.pose_ok:                   # not on the ground / right after an estimator reset
            omap.update(rays, s.t, s.pos_std)
        viz.log(s, rays)
        return omap.stats()

    PushDemo(args.uri, fly=not args.no_fly, observer=observe,
             title='Crazyflie push demo + map').run()


if __name__ == '__main__':
    main()
