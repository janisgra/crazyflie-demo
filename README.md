# crazyflie-demo

A quick showcase demo for the Crazyflie. The drone hovers, and it can be pushed around manually: it always keeps a minimum distance (0.4 m) to everything around it. It can also be flown with the keyboard. To land it, hold a hand on top of it. To take off again, press Enter.

There are two scripts:

| Script        | What it shows                                                                                                                                                                                         |
| ------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `push_cli.py` | Push-around demo with live status in the terminal (battery, link quality, latency, position, ranges).                                                                                                 |
| `push_gui.py` | The same demo, plus a live map of the room built from the Multiranger. It runs in a [Rerun](https://rerun.io) window: a 3D/2D map on the left, status on the right and telemetry plots at the bottom. |

### Contents

- [push_cli.py](push_cli.py), [push_gui.py](push_gui.py): the two demos
- [cfdemo/](cfdemo/): shared code
  - [config.py](cfdemo/config.py): all tunable parameters (height, distances, speeds, battery limits, map)
  - [drone.py](cfdemo/drone.py): connection, deck check and telemetry
  - [push.py](cfdemo/push.py): push controller, flight state machine and safety rules
  - [geometry.py](cfdemo/geometry.py), [mapping.py](cfdemo/mapping.py): sensor rays and the 2.5D occupancy map
  - [status.py](cfdemo/status.py), [viz.py](cfdemo/viz.py): terminal status panel and Rerun viewer
- [tests/](tests/): hardware-free unit tests
- [reference/](reference/): Bitcraze examples and cflib source, as git submodules (reference only)

### Hardware

- Crazyflie 2.x with the latest firmware release
- Crazyradio (2.0 or PA)
- Flow deck v2
- Multiranger deck

### Installation

1. Install [uv](https://docs.astral.sh/uv/getting-started/installation/).
2. Set up the Crazyradio USB driver:
   - **Windows:** install the **libusb-win32** driver for the Crazyradio with [Zadig](https://www.bitcraze.io/documentation/repository/crazyradio-firmware/master/building/usbwindows/). cflib needs that driver specifically.
   - **Linux:** add the [udev rules](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/installation/usb_permissions/).
3. Install the dependencies (uv also installs Python 3.12 if needed):

   ```bash
   uv sync
   ```

### Usage

```bash
uv run push_cli.py                 # terminal-only demo
uv run push_gui.py                 # demo + Rerun map window
uv run push_gui.py --no-fly        # motors stay off: carry the drone around to map the room
uv run push_cli.py radio://0/80/2M/E7E7E7E7E7   # other URI (or set CFLIB_URI)
```

| Key / gesture | Action |
| --- | --- |
| `Enter` / `Space` | Take off (refused if the battery is low, a deck is missing or the drone is upside down) |
| Hand near a side | The drone moves away from it |
| Hand on top, held for 0.5 s | Land |
| `W` / `A` / `S` / `D` | Move forward / left / back / right (relative to the drone). A tap moves about 20 cm; hold the key to keep moving |
| `Q` / `E` | Turn 45° left / right |
| `1` … `9` | Fly at 0.2 … 1.8 m (`2` = 0.4 m, the start height). While landed, this sets the take-off height |
| `0` / `L` | Land |
| `Esc` | Land (if flying) and quit |
| `Ctrl-C` | Land and quit; press it **again to cut the motors** immediately |

Keys are read from the terminal, so with `push_gui.py` the terminal window needs focus, not the Rerun window. Keyboard motion stops at the same 0.4 m minimum distance as pushing, and the drone won't climb while something is less than 0.4 m above it.

The drone also lands by itself when the battery runs low. If the radio link is lost, the firmware stops the drone.

**Map (GUI):** the room is stored as a few stacked 2D grids, one per 0.5 m height band. Walls show up as voxel columns in the 3D tab and as a top-down grid in the 2D tab. Readings at long range, or taken while the position estimate is uncertain, count less. Cells clear again when an object moves away. The map is relative to the take-off spot, and the Flow deck position drifts slowly over time. The map only updates while the drone is more than about 10 cm off the ground, in flight or carried by hand. Lower than that, the Flow deck can't track the floor, so the position is held where it was.

Run the tests (no hardware needed):

```bash
uv run pytest
```

### Safety

- Fly in an open space with at least 1 m clearance and a soft floor if possible.
- Keep hands and faces away from the propellers. Push from the side; hold your hand **above** the drone to land it.
- Try `--no-fly` first to check the decks, link and battery.

## Authors and acknowledgment

|                 | Name                | link                                      | email                                |
| --------------- | ------------------- | ----------------------------------------- | ------------------------------------ |
| Author/Contact: | Janis Graf          | [@janisgraf](https://gitlab.com/janisgra) | janis.graf@st.oth-regensburg.de      |

Based on the [Bitcraze crazyflie-demos](https://github.com/bitcraze/crazyflie-demos) examples (multiranger push, multiranger pointcloud, link latency) and [cflib](https://github.com/bitcraze/crazyflie-lib-python).
