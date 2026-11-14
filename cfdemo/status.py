"""Human-readable drone status: rich panel for the terminal, markdown for Rerun."""
import math
from typing import Callable

from rich.console import Group
from rich.panel import Panel
from rich.table import Table
from rich.text import Text

from . import config
from .drone import DroneState

KEYS_HELP = ('[Enter]/[Space] take off   [0]/[L] land   [Esc] quit   '
             '[Ctrl-C] land & quit (twice: motors off)\n'
             '[W/A/S/D] move   [Q/E] turn 45°   [1]-[9] height 0.2-1.8 m')

PHASE_STYLE = {
    'FLYING': 'bold green', 'LANDED': 'bold cyan', 'CONNECTED': 'cyan',
    'ARMING': 'bold yellow', 'TAKING OFF': 'bold yellow', 'LANDING': 'bold yellow',
    'DISCONNECTED': 'bold red',
}


def _fmt(value, spec: str, unit: str = '') -> str:
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return '—'
    return f'{value:{spec}}{unit}'


def _range(value: float | None) -> tuple[str, str]:
    style = 'bold red' if value is not None and value < config.MIN_DISTANCE else ''
    return _fmt(value, '4.2f', ' m'), style


def status_rows(s: DroneState) -> list[tuple[str, str, str]]:
    """(label, value, rich style) rows shared by the CLI and the GUI."""
    low_bat = not math.isnan(s.vbat) and s.vbat < config.VBAT_MIN_TAKEOFF
    rows = [
        ('Phase', s.phase, PHASE_STYLE.get(s.phase, '')),
        ('Time', _fmt(s.t, '6.1f', ' s'), ''),
        ('Battery', f'{_fmt(s.battery, "3.0f", " %")}  ({_fmt(s.vbat, "4.2f", " V")})',
         'bold red' if low_bat else ''),
        ('Link quality', _fmt(s.link_quality, '3.0f', ' %'),
         'yellow' if s.link_quality < 80 else ''),
        ('Latency (p95)', _fmt(s.latency_ms, '5.1f', ' ms'), ''),
        ('Position', f'x {s.x:+5.2f}  y {s.y:+5.2f}  z {s.z:4.2f} m'
                     + ('  (on ground: x/y held)' if s.on_ground else ''), ''),
        ('Target height', _fmt(s.z_target, '4.2f', ' m'), ''),
        ('Attitude', f'roll {s.roll:+5.1f}  pitch {s.pitch:+5.1f}  yaw {s.yaw:+6.1f} °', ''),
        ('Pos. std', _fmt(s.pos_std * 100, '4.1f', ' cm') if s.pos_std else '—', ''),
    ]
    for name in ('front', 'back', 'left', 'right', 'up', 'down'):
        rows.append((f'Range {name}', *_range(getattr(s, name))))
    if not s.decks_ok and s.phase != 'CONNECTING':
        rows.append(('Decks', 'Flow + Multiranger NOT detected', 'bold red'))
    if 0 <= s.protocol < 12:
        rows.append(('Firmware', f'old (protocol {s.protocol}) - update with cfclient', 'yellow'))
    for key, value in s.extra.items():
        rows.append((key, str(value), ''))
    if s.message:
        rows.append(('Message', s.message, 'bold'))
    return rows


class StatusView:
    """Rich renderable that re-reads the state on every refresh of `Live`."""

    def __init__(self, get_state: Callable[[], DroneState], title: str):
        self._get_state = get_state
        self._title = title

    def __rich__(self):
        table = Table.grid(padding=(0, 2))
        table.add_column(style='bold', no_wrap=True)
        table.add_column()
        for label, value, style in status_rows(self._get_state()):
            table.add_row(label, Text(value, style=style))
        return Group(Panel(table, title=self._title, expand=False),
                     Text(KEYS_HELP, style='dim'))


def status_markdown(s: DroneState) -> str:
    lines = ['| | |', '|---|---|']
    for label, value, style in status_rows(s):
        lines.append(f'| {label} | **{value}** |' if 'red' in style else f'| {label} | {value} |')
    return '\n'.join(lines)
