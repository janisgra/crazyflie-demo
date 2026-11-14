"""Tunable parameters shared by both demos."""
import argparse
from pathlib import Path

from cflib.utils import uri_helper

DEFAULT_URI = 'radio://0/80/2M/E7E7E7E7E7'
CACHE_DIR = Path(__file__).resolve().parent.parent / 'cache'  # cflib TOC cache

# --- Flight -----------------------------------------------------------------
LOOP_HZ = 10                # control / setpoint rate (firmware watchdog: 500 ms)
HEIGHT = 0.4                # m, initial hover height (number keys change it)
TAKEOFF_SPEED = 0.3         # m/s
LAND_SPEED = 0.25           # m/s
LAND_CUTOFF = 0.05          # m, motors stop below this commanded height
ARM_TIME = 1.0              # s, wait after the arming request, then reset the estimator
SETTLE_TIME = 0.3           # s, after an estimator reset before trusting/using the pose
GROUND_Z_LOW = 0.06         # m, below: on the ground (flow deck can't track, x/y held)
GROUND_Z_HIGH = 0.10        # m, above: airborne again (hysteresis)

# --- Push behaviour -----------------------------------------------------------
MIN_DISTANCE = 0.4          # m, keep at least this far from everything
PUSH_GAIN = 2.5             # (m/s)/m, velocity per metre of intrusion
VMAX = 0.5                  # m/s, per axis
HAND_DISTANCE = 0.2         # m, up-sensor closer than this = hand on top
HAND_HOLD_TIME = 0.5        # s, hold the hand that long to land

# --- Keyboard navigation --------------------------------------------------------
NAV_SPEED = 0.3             # m/s, W/A/S/D
NAV_PULSE = 0.6             # s of motion per key press (a tap moves ~20 cm);
                            # key auto-repeat keeps it going while held
TURN_STEP = 45.0            # deg per Q/E press
YAW_GAIN = 2.0              # (deg/s)/deg, heading controller
YAW_RATE_MAX = 90.0         # deg/s
HEIGHT_STEP = 0.2           # m per number key: 1 = 0.2 m ... 9 = 1.8 m

# --- Battery ----------------------------------------------------------------
VBAT_MIN_TAKEOFF = 3.6      # V, refuse take-off below (unloaded)
VBAT_MIN_FLIGHT = 3.1       # V, auto-land below (under load)
PM_STATE_LOW_POWER = 3      # firmware pm.state value

# --- Mapping (GUI demo) ---------------------------------------------------------
MAP_SIZE = 10.0             # m, square map centred on the start position
CELL = 0.05                 # m, grid resolution
LAYER_HEIGHT = 0.5          # m, height band per map layer
N_LAYERS = 4                # layers cover 0 .. N_LAYERS * LAYER_HEIGHT
MAP_MAX_RANGE = 3.0         # m, readings beyond count as "no return"
L_OCC = 0.85                # log-odds added for a hit
L_FREE = -0.4               # log-odds added for a pass-through
L_CLAMP = 3.5               # |log-odds| limit, keeps the map adaptive
L_OCC_TH = 1.0              # occupied above (p ~ 0.73)
L_FREE_TH = -1.0            # free below (p ~ 0.27)
W_RANGE_MIN = 0.3           # weight of a reading at MAP_MAX_RANGE (1.0 at 0 m)
POSE_STD_REF = 0.1          # m, position std where the pose weight starts to drop
W_POSE_MIN = 0.5            # lower bound of the pose weight


def parse_args(description: str) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument(
        'uri', nargs='?', default=uri_helper.uri_from_env(default=DEFAULT_URI),
        help=f'Crazyflie URI (default: $CFLIB_URI or {DEFAULT_URI})')
    parser.add_argument(
        '--no-fly', action='store_true',
        help='telemetry/mapping only, motors are never armed')
    return parser.parse_args()
