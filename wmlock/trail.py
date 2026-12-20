"""What was done in the window, of late, kept in the crash log (...-crash.log, next to the settings).

Were the interpreter itself to die (an access violation inside Qt, say), faulthandler writes where each thread was
into that file, and nothing else: not when, not what was being done. So what is done in the window is noted there as
it is done (a menu's entry chosen, a dialog opened and how it was closed, the rows shown changing), each with its
time, written through at once: a crash's dump then follows what led to it. Without the file (no settings folder to
write to) nothing is noted.
"""
from __future__ import annotations

import os
import time

KEEP = 400_000   # bytes of the file kept when the program starts...
TRIM = 1_000_000  # ...once it has grown beyond this
_file = None


def trim(path, keep: int = KEEP, limit: int = TRIM):
    """The crash log at `path` cut down to its last `keep` bytes (from a line's beginning), if it is over `limit`."""
    try:
        if os.path.getsize(path) <= limit:
            return
        with open(path, "rb") as f:
            f.seek(-keep, os.SEEK_END)
            tail = f.read()
        tail = tail[tail.find(b"\n") + 1:]
        with open(path, "wb") as f:
            f.write(b"(older entries dropped)\n" + tail)
    except OSError:
        pass


def to(file):
    """Notes go to `file` from now on (the crash log, open for appending; None: nowhere)."""
    global _file
    _file = file


def note(text: str):
    """One line, with its time, written through at once. Never raises."""
    f = _file
    if f is None:
        return
    try:
        f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {' '.join(str(text).split())}\n")
        f.flush()
    except (OSError, ValueError):
        pass
