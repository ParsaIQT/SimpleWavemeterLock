"""A DLC pro's feedforward from its laser's piezo to its current (dl:cc:feedforward-enabled, -factor: mA a volt):
switched off while this program holds that laser, or recovers it, and on again after (Engine._take_ff, _give_ff).

A feedforward is made for scanning. Its piezo tuning a laser to other frequencies, the band of currents its mode lases
over moves along, and so should its current. Held on one frequency, that band stays where it is: what the lock moves the
piezo for is the cavity's length drifting, and a feedforward then carries the current out of the band. (The lab's 739 nm
DL pro, held by its wavemeter lock, 22 December: its piezo went up 1.8 V overnight, its feedforward took its current
from 70.62 to 70.36 mA with it, off the low end of its mode.) So this program moves the current along itself, by the
same factor, where it tunes the laser (engine.Follow, modehop.Recenter.ff_soft), and leaves it alone where it holds it.

What a DL pro's feedforward does is not the same on all of them:
  it moves the set current itself as the piezo moves (that 739 nm laser). Switched off, the current stays where it is.
  it follows the scan alone, and adds nothing as the scan's offset moves the piezo (the lab's 493 and 650 nm DL pros;
    seen by a recovery: Recenter.check_ff). It is left on: it does no harm, and its scans go on with it.
  it adds to the measured current, the set current as it was (not seen on a laser yet). Switched off, the current would
    step by all it adds: a step within ADDS is put back by the set current; one that may be bigger is not made: that
    feedforward is left on, and reckoned with.
Its factor is only read, never written.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

from . import modehop as mh  # (it imports this one too, by way of relock)
from .dlcpro import DecopError

ON, FACTOR, ACT = "dl:cc:feedforward-enabled", "dl:cc:feedforward-factor", "dl:cc:current-act"

SETTLE = 0.2   # s: the current is read again this long after a switch (and this long before it)
STEP = 0.02    # mA: a step of the measured current that a switch made is put back if it is bigger than this, and than
OWN = 3.0      # this many times what the current moved by itself just before
ADDS = 0.3     # mA: measured and set current further apart than this, the feedforward may be what is between them
NUDGE = 0.05   # V: ...unless it is seen to move the set current itself, the piezo moved this far and back


@dataclass
class State:
    on: bool       # as its DLC pro has it (False too if it has none)
    factor: float  # mA/V
    i: float       # mA: its set current...
    act: float     # ...and its measured one

    @property
    def works(self) -> bool:
        return self.on and bool(self.factor)


def read(client, laser: int, cc: str) -> State:
    """Its feedforward and its currents now (cc: the parameter that sets its current)."""
    p = f"laser{laser}:"
    try:
        on, factor = client.get_bool(p + ON), client.get_float(p + FACTOR)
    except DecopError:  # (it has none)
        on, factor = False, 0.0
    return State(on, factor if math.isfinite(factor) else 0.0, client.get_float(p + cc), client.get_float(p + ACT))


def switch(client, laser: int, cc: str, on: bool, settle: float = SETTLE) -> tuple:
    """Switched on or off, its current left where it runs: a step of the measured current that the switch made is put
    back by the set current, STEP_MAX a write at most (settle 0: not looked for, where something else moves the measured
    current: the fast output of an SLS PLL that holds the laser). Returns its set and its measured current then, and
    what was put right ('': nothing). DecopError: its DLC pro refused; nothing has changed."""
    p, own = f"laser{laser}:", 0.0
    a0 = client.get_float(p + ACT)
    if settle > 0:  # (what else moves it meanwhile, its DLC pro's lock, say, is not the switch's doing)
        time.sleep(settle)
        was, a0 = a0, client.get_float(p + ACT)
        own = abs(a0 - was)
    client.set(p + ON, bool(on))
    if settle > 0:
        time.sleep(settle)
    i, act = client.get_float(p + cc), client.get_float(p + ACT)
    d = a0 - act
    if settle <= 0 or abs(d) <= max(STEP, OWN * own):
        return i, act, ""
    said = f"that moved its current {-d:+.3f} mA"
    try:
        n = math.ceil(abs(d) / mh.STEP_MAX - 1e-9)
        for k in range(1, n + 1):
            client.set(p + cc, round(i + d * k / n, 6))
    except DecopError as exc:
        return client.get_float(p + cc), client.get_float(p + ACT), f"{said}, not put back: {exc}"
    time.sleep(settle)
    i, act = client.get_float(p + cc), client.get_float(p + ACT)
    return i, act, f"{said}, put back" + (f" to {a0 - act:+.3f} mA" if abs(a0 - act) > STEP else "")


def moves_set(client, laser: int, piezo: str, cc: str, factor: float) -> bool:
    """Whether it moves the set current itself as the piezo moves: the piezo (piezo: the parameter that sets it) NUDGE V
    and back, the set current read before and there (as soon as it has gone along, SETTLE at most)."""
    p = f"laser{laser}:"
    v, i0 = client.get_float(p + piezo), client.get_float(p + cc)
    dv = -NUDGE if v > 70.0 else NUDGE
    along = False
    client.set(p + piezo, round(v + dv, 6))
    try:
        for _ in range(4):
            time.sleep(0.25 * SETTLE)
            along = abs(client.get_float(p + cc) - i0 - factor * dv) <= 0.3 * abs(factor * dv)
            if along:
                break
    finally:
        client.set(p + piezo, v)
        time.sleep(0.25 * SETTLE)
    return along
