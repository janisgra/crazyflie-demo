"""Non-blocking single-key input (no Enter needed) for Windows and POSIX terminals."""
import os
import re
import sys

if sys.platform == 'win32':
    import msvcrt
else:
    import select
    import termios
    import tty

# POSIX terminals send arrow/function keys as escape sequences (Up = ESC [ A) and
# Alt+key as ESC key. Dropped whole so their letters do not trigger W/A/S/D.
# An ESC with nothing after it is the Esc key itself and is kept.
_ESCAPE_SEQ = re.compile(r'\x1b(\[[0-?]*[ -/]*[@-~]|O.|[^\x1b])')


def split_keys(data: str) -> list[str]:
    """Typed characters with terminal escape sequences removed."""
    return list(_ESCAPE_SEQ.sub('', data))


class KeyReader:
    """`with KeyReader() as keys: for key in keys.read(): ...`

    `read()` never blocks and returns every key typed since the last call, so
    key auto-repeat cannot pile up a backlog that keeps acting after release.
    """

    def __init__(self):
        self._old_attrs = None
        self.available = sys.stdin is not None and sys.stdin.isatty()

    def __enter__(self) -> 'KeyReader':
        if self.available and sys.platform != 'win32':
            fd = sys.stdin.fileno()
            self._old_attrs = termios.tcgetattr(fd)
            tty.setcbreak(fd)
        return self

    def __exit__(self, *exc) -> None:
        if self._old_attrs is not None:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self._old_attrs)

    def read(self) -> list[str]:
        if not self.available:
            return []
        if sys.platform == 'win32':
            keys = []
            while msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in ('\x00', '\xe0'):  # arrow/function key: prefix + code, skip both
                    msvcrt.getwch()
                else:
                    keys.append(ch)
            return keys
        # os.read, not sys.stdin.read: Python's own buffer would hide bytes from select
        fd = sys.stdin.fileno()
        data = b''
        while select.select([fd], [], [], 0)[0]:
            chunk = os.read(fd, 1024)
            if not chunk:                   # EOF
                break
            data += chunk
        return split_keys(data.decode(errors='ignore'))
