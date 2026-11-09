"""Non-blocking single-key input (no Enter needed) for Windows and POSIX terminals."""
import sys

if sys.platform == 'win32':
    import msvcrt
else:
    import select
    import termios
    import tty


class KeyReader:
    """`with KeyReader() as keys: key = keys.get()` returns one char or None."""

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

    def get(self) -> str | None:
        if not self.available:
            return None
        if sys.platform == 'win32':
            if not msvcrt.kbhit():
                return None
            ch = msvcrt.getwch()
            if ch in ('\x00', '\xe0'):      # arrow/function key prefix
                msvcrt.getwch()
                return None
            return ch
        readable, _, _ = select.select([sys.stdin], [], [], 0)
        return sys.stdin.read(1) if readable else None
