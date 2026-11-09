"""Demo 1: push the hovering Crazyflie around with your hands, live status in the terminal.

Hardware: Crazyflie 2.x + Crazyradio + Flow deck + Multiranger deck.
Usage:    uv run push_cli.py [URI] [--no-fly]
"""
from cfdemo.config import parse_args
from cfdemo.push import PushDemo


def main() -> None:
    args = parse_args(__doc__.splitlines()[0])
    PushDemo(args.uri, fly=not args.no_fly).run()


if __name__ == '__main__':
    main()
