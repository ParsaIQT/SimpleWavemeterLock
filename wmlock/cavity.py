"""Reading a DLC pro's own diagnostics the way you would by eye.

  SHG sweep        with the master laser parked and the SHG cavity scanned, the intra-cavity
                   signal shows one resonance per free spectral range for each frequency the
                   master emits. A single-mode master gives one tall peak per FSR (plus small
                   transverse-mode bumps from imperfect mode matching, always the same); a
                   multimode one gives a second family of peaks, and the main peaks lose
                   what the other mode takes. sweep() measures the peaks, judge() compares
                   them with what a single-mode laser looks like on this system.
  cavity scan      with the master scanned, the reference cavity's transmission shows its
                   resonances: TEM00 peaks one FSR apart, weaker transverse modes between.
                   The DLC pro marks lockpoint candidates on them; choose_peak() picks the
                   TEM00 peak where the wavemeter says the target is.
  error signal     the PDH error signal should have no DC level away from the resonances;
                   the FALC pro's input offset cancels one. dc_level() measures it.

Peaks are characterised by their area (the sum of the samples above the floor) as well as their
height: a resonance only a few samples wide can be sampled anywhere between its top and its
flank, which changes its height a lot and its area little. Its true height (its top, between
samples) is had from its highest sample and its two neighbours (peak_top): what the SHG cavity
locked to the laser would show, its intra-cavity signal's maximum. But a scope may keep its peaks,
each of its samples the most there was since the last (a DLC pro's does): then the highest sample
is that height, to a per cent, and what is made of its neighbours, as high as the flanks beside
them, is anything up to twice it. Which it is, the sweep's own main resonances tell, all of one
height: scope_keeps(). Where the scan turns, a resonance
can show cut short, or as two crossings run into one: such peaks are left out, where the scan
voltage shows where it turns, and peaks that do not recur in the sweep are not taken for a
second mode (each resonance is crossed sweeping up and again sweeping down, once per FSR).

Pure functions on plain lists: no Qt, no I/O.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field


def _median(xs) -> float:
    xs = sorted(xs)
    n = len(xs)
    if not n:
        return math.nan
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])


def floor_level(y) -> float:
    """The level between resonances: the 10th percentile."""
    s = sorted(y)
    return s[len(s) // 10] if s else math.nan


def noise(y) -> float:
    """rms of the sample-to-sample noise (resonances are few, so the median ignores them)."""
    if len(y) < 3:
        return 0.0
    return _median([abs(b - a) for a, b in zip(y, y[1:])]) / 0.6745 / math.sqrt(2)


@dataclass
class Peak:
    i: int        # index of its top
    h: float      # height of the top above the floor
    w: float      # area: the sum of its samples above the floor
    lo: int       # its extent, indices
    hi: int


def find_peaks(y, rel: float = 0.03) -> list:
    """Resonances in y: local maxima standing out by more than `rel` of the full range (and well
    above the noise) from what lies between them and any higher sample, either side."""
    n = len(y)
    if n < 3:
        return []
    base = floor_level(y)
    top = max(y)
    span = top - base
    sigma = noise(y)
    if span <= 0 or span < 10 * sigma:  # (noise alone: never that much, even over thousands of samples)
        return []
    need = max(rel * span, 4 * sigma)
    edge = max(0.02 * span, 3 * sigma)  # a peak's extent: down to this above the floor
    peaks = []
    for i in range(n):
        v = y[i]
        if v - base < need:
            continue
        left = y[i - 1] if i > 0 else -math.inf
        right = y[i + 1] if i < n - 1 else -math.inf
        if not (v > left and v >= right):
            continue
        lo_min, j = v, i - 1  # prominence: the deepest dip before a higher sample, each side
        while j >= 0 and y[j] <= v:
            lo_min = min(lo_min, y[j])
            j -= 1
        hi_min, k = v, i + 1
        while k < n and y[k] <= v:
            hi_min = min(hi_min, y[k])
            k += 1
        if v - max(lo_min if j >= 0 else base, hi_min if k < n else base) < need:
            continue
        lo = i
        while lo > 0 and y[lo - 1] - base > edge and y[lo - 1] <= y[lo] + 3 * sigma:
            lo -= 1
        hi = i
        while hi < n - 1 and y[hi + 1] - base > edge and y[hi + 1] <= y[hi] + 3 * sigma:
            hi += 1
        peaks.append(Peak(i, v - base, sum(y[m] - base for m in range(lo, hi + 1)), lo, hi))
    out = []
    for p in peaks:  # a noisy top can count twice: keep the higher of overlapping peaks
        if out and p.lo <= out[-1].hi + 1:
            if p.h > out[-1].h:
                out[-1] = p
            continue
        out.append(p)
    return out


# ------------------------------------------------------------------ SHG sweep
@dataclass
class ModeRef:
    """What the SHG sweep of this laser looks like when it is single-mode."""
    area: float = 0.0   # area of a main peak
    side: float = 0.0   # side-peak ratio (transverse modes: always there)
    n_main: int = 0     # main peaks in one sweep, with these scan settings

    @property
    def known(self) -> bool:
        return self.area > 0


@dataclass
class ModeCheck:
    seen: bool = False     # any resonance at all
    area: float = 0.0      # of the biggest peak
    height: float = 0.0    # of the biggest peak, above the floor
    floor: float = 0.0     # the level between resonances
    peaks: list = field(default_factory=list)  # [(index, height, area)], whole peaks only
    top: float = 0.0       # the tallest peak's true height above the floor: between its samples (peak_top)...
    between: float = 0.0   # ...(that height; top is the one below where the scope is known to keep its peaks)...
    kept: float = 0.0      # ...or its highest sample
    keeps: bool | None = None  # does the scope keep its peaks, by this sweep (scope_keeps; None: no telling)

    def split(self, area: float = 0.0):
        """(side, n_main): main peaks have at least MAIN of `area` (by default the biggest one's);
        side is the biggest of the others that recurs, over the biggest main one that does (a
        second mode makes one such peak per FSR, all alike; transverse-mode bumps stay small)."""
        cut = MAIN * (area or self.area)
        main = [w for _, _, w in self.peaks if w >= cut]
        side = recurring([w for _, _, w in self.peaks if w < cut])
        if not main:
            return math.inf, 0
        return (max(side) / max(recurring(main) or main) if side else 0.0), len(main)


MAIN = 0.6   # a peak with at least this fraction of a main peak's area is one too
RECUR = 1.5  # peaks within this factor of each other's area are alike


def recurring(areas) -> list:
    """The areas that recur: another one is alike (within RECUR)."""
    return [w for k, w in enumerate(areas)
            if w > 0 and any(1 / RECUR <= v / w <= RECUR for j, v in enumerate(areas) if j != k)]


def turnarounds(scan) -> list:
    """Where a scan voltage trace turns (indices): its extremes between rising and falling."""
    n = len(scan)
    if n < 20:
        return []
    span = max(scan) - min(scan)
    if span <= 0:
        return []
    k = max(2, n // 200)
    out, sign, last = [], 0, 0
    for i in range(n):
        d = scan[min(i + k, n - 1)] - scan[max(i - k, 0)]
        s = 1 if d > 0.01 * span else (-1 if d < -0.01 * span else 0)
        if s and sign and s != sign:  # turned between last and i: at the extreme there
            seg = range(max(last - k, 0), min(i + k, n - 1) + 1)
            out.append(max(seg, key=lambda j: scan[j]) if sign > 0 else min(seg, key=lambda j: scan[j]))
        if s:
            sign, last = s, i
    return out


def peak_top(y, i: int, base: float) -> float:
    """The height above base of the resonance whose highest sample is y[i], between samples: near its top a
    resonance is a Lorentzian, whose reciprocal is a parabola; through the reciprocals of y[i] and its two
    neighbours (above base), the parabola's lowest point. y[i] - base if that does not work (at an edge, or
    in the noise)."""
    h = y[i] - base
    if not 0 < i < len(y) - 1 or h <= 0:
        return max(h, 0.0)
    a, c = y[i - 1] - base, y[i + 1] - base
    if a <= 0 or c <= 0 or a > h or c > h:
        return h
    u0, um, up = 1.0 / h, 1.0 / a, 1.0 / c
    curv, slope = 0.5 * (um + up) - u0, 0.5 * (up - um)  # 1/y = curv x^2 + slope x + u0, x in samples from i
    if curv <= 0 or abs(slope) > 2 * curv:  # (its lowest point more than a sample away: not a top)
        return h
    lowest = u0 - slope * slope / (4 * curv)
    return min(1.0 / lowest, 2.0 * h) if lowest > 0 else h


def scope_keeps(plain, between) -> bool | None:
    """Does the scope keep its peaks (each sample the most there was since the last)? By resonances all as tall as each
    other (one sweep's main ones, or the same one of two sweeps, nothing changed in between): their highest samples
    (plain) and their tops between samples (between), above the floor. True: the plain ones agree, and what is made of
    their neighbours does not; False: the other way round (it samples at points, a narrow resonance anywhere between
    its top and its flank); None: no telling (one of them only, or neither way clearly better: wide resonances, say,
    sampled well either way)."""
    if len(plain) < 2 or min(plain) <= 0 or min(between) <= 0:
        return None
    a, b = ((max(h) - min(h)) / _median(h) for h in (plain, between))
    return True if b > max(TOPS_APART, 3 * a) else False if a > max(PLAIN_APART, 3 * b) else None


# resonances all of one height read as far apart as this (a part of it), and three times as far as the other way: not
# the way to read them
PLAIN_APART = 0.05  # by their highest samples (sampled at points: anywhere from the top of a narrow one to its flank)
TOPS_APART = 0.10   # by their tops between samples (those scatter by 3 % or 4 % as it is; where the scope keeps its
#                     peaks they are made out anything from once to twice as tall)


def sweep(y, scan=None) -> ModeCheck:
    """Measure an SHG sweep (the intra-cavity signal, in acquisition order). Peaks cut off by
    the ends of the trace are left out, and with the scan voltage (scan: same samples) those
    where it turns. The biggest peak is the biggest that recurs (if any does)."""
    peaks = find_peaks(y)
    whole = [p for p in peaks if p.lo > 0 and p.hi < len(y) - 1] or peaks
    if scan is not None and len(scan) == len(y):
        turns = turnarounds(scan)
        whole = [p for p in whole if not any(p.lo - pad <= t <= p.hi + pad
                                             for t in turns for pad in (max(p.hi - p.lo + 1, 3),))] or whole
    if not whole:
        return ModeCheck()
    alike = recurring([p.w for p in whole])
    big = max((p for p in whole if p.w in alike), key=lambda p: p.w, default=None) or max(whole, key=lambda p: p.w)
    if big.w <= 0:
        return ModeCheck()
    base = floor_level(y)
    tops = [peak_top(y, p.i, base) for p in whole]
    main = [k for k, p in enumerate(whole) if p.w >= MAIN * big.w]
    return ModeCheck(True, big.w, big.h, base, [(p.i, p.h, p.w) for p in whole], max(tops), max(tops),
                     max(p.h for p in whole), scope_keeps([whole[k].h for k in main], [tops[k] for k in main]))


SIDE_DEFAULT = 0.2   # with nothing to compare to: a side peak bigger than this means multimode
SIDE_MARGIN = 0.1    # a side peak bigger than usual by this much: multimode
AREA_MIN = 0.8       # main peaks smaller than this fraction of usual: power is going elsewhere


def judge(m: ModeCheck, ref: ModeRef | None = None):
    """(ok, text): True single-mode, False multimode, None cannot tell (no resonance seen).

    Knowing the laser's single-mode look (ref) catches what a sweep alone cannot: two modes of
    about equal power look like one clean mode, but each main peak is about half as big."""
    if not m.seen:
        return None, "no resonance in the SHG sweep (is its scan wide enough?)"
    if ref is None or not ref.known:
        side, _ = m.split()
        pct = f"side peak {side * 100:.0f} %"
        return (False, f"multimode: {pct}") if side > SIDE_DEFAULT else (True, f"single mode: {pct}")
    side, _ = m.split(ref.area)
    usual = f"usually {ref.side * 100:.0f} %"
    if m.area < AREA_MIN * ref.area:
        return False, f"multimode: main peaks at {m.area / ref.area:.2f} of usual"
    if side > ref.side + SIDE_MARGIN:
        return False, f"multimode: side peak {side * 100:.0f} %, {usual}"
    return True, f"single mode: side peak {side * 100:.0f} %, {usual}"


def reference_from(checks) -> ModeRef | None:
    """The single-mode look of a laser from many sweeps across its modes (a map): where all of its
    power is in one mode, the main peaks are biggest. The quarter with the biggest are taken."""
    seen = sorted((c for c in checks if c.seen), key=lambda c: -c.area)
    if len(seen) < 6:
        return None
    best = seen[:max(3, len(seen) // 4)]
    area = _median([c.area for c in best])
    splits = [c.split(area) for c in best]
    return ModeRef(area, _median([s for s, _ in splits]), int(round(_median([n for _, n in splits]))))


def updated(ref: ModeRef | None, m: ModeCheck) -> ModeRef:
    """Learn from a sweep judged single-mode."""
    if ref is None or not ref.known:
        side, n = m.split()
        return ModeRef(m.area, side, n)
    side, n = m.split(ref.area)
    return ModeRef(0.7 * ref.area + 0.3 * m.area, 0.7 * ref.side + 0.3 * side, n)


# ---------------------------------------------------------------- cavity scan
@dataclass
class PeakChoice:
    ok: bool
    x: float = math.nan    # the lockpoint candidate chosen (scan output, V)
    y: float = math.nan    # its level
    kind: str = ""         # its type, as the DLC pro marks it
    off: float = math.nan  # MHz: where the wavemeter puts it relative to the target
    text: str = ""
    tall: list = field(default_factory=list)  # [(x, y, off MHz)] of every tall peak seen


SAMPLED = 0.35  # a narrow peak sampled about a sample wide shows anything from about half its height (less, for
#                 narrower) to all of it: a scan's tallest at least this fraction of the usual height is a TEM00


def choose_peak(cands, x_pred: float, kv: float, window: float, y_ref: float = 0.0, kind: str = "",
                gap: float = 0.0) -> PeakChoice:
    """The lockpoint candidate on the right peak.

    cands: [(x, y, type)] from the DLC pro (from one scan, or several: each peak's tallest counts). x_pred:
    scan output (V) where the target frequency is, from the wavemeter; kv: MHz/V. The right peak is a tall one
    (at least half as tall as the tallest in the scan, and SAMPLED of the usual TEM00 peak, y_ref, if known) within
    +-window MHz of x_pred, and the only one there. Candidates of `kind` are preferred
    (the type of the lockpoint chosen by hand); candidates closer than `gap` V belong to one peak, whose
    highest is taken."""
    if kind and any(t == kind for _, _, t in cands):
        cands = [c for c in cands if c[2] == kind]
    if not cands:
        return PeakChoice(False, text="the DLC pro offers no lockpoint candidates (is the scan on?)")
    gap = gap or 0.25 * window / max(abs(kv), 1e-9)
    groups = []
    for c in sorted(cands):
        if groups and c[0] - groups[-1][-1][0] <= gap:
            groups[-1].append(c)
        else:
            groups.append([c])
    tops = [max(g, key=lambda c: c[1]) for g in groups]
    highest = max(y for _, y, _ in tops)
    if y_ref > 0 and highest < SAMPLED * y_ref:
        return PeakChoice(False, text=f"no TEM00 peak in the scan: the tallest is {highest / y_ref:.2f} "
                                      f"of the usual height")
    tall = [(x, y, t, (x - x_pred) * kv) for x, y, t in tops if y >= max(0.5 * highest, SAMPLED * y_ref)]
    seen = [(x, y, off) for x, y, _, off in tall]
    near = sorted((c for c in tall if abs(c[3]) <= window), key=lambda c: abs(c[3]))
    if not near:
        nearest = min(tall, key=lambda c: abs(c[3]))
        return PeakChoice(False, text=f"no tall peak within ±{window:.0f} MHz of the target "
                                      f"(nearest {nearest[3]:+.0f} MHz)", tall=seen)
    if len(near) > 1 and abs(near[1][3]) < 2 * abs(near[0][3]) + 0.25 * window:
        return PeakChoice(False, text=f"two tall peaks near the target ({near[0][3]:+.0f} and "
                                      f"{near[1][3]:+.0f} MHz): cannot tell which", tall=seen)
    x, y, t, off = near[0]
    return PeakChoice(True, x, y, t, off, f"peak at {x:.3f} V, {off:+.0f} MHz from the target", seen)


def same_peak(cands, x: float, kind: str, gap: float):
    """The candidate on the peak at x (V) in another scan: the nearest within gap/2, of `kind` if any is; None if
    there is none."""
    near = [c for c in cands if abs(c[0] - x) <= 0.5 * gap]
    if kind and any(t == kind for _, _, t in near):
        near = [c for c in near if c[2] == kind]
    return min(near, key=lambda c: abs(c[0] - x)) if near else None


def dc_level(err, trans=None, x=None) -> float:
    """The error signal's DC level: its level away from the resonances, which the FALC pro's input offset nulls.

    A PDH error signal's features (the dispersion at each line and at its sidebands, and any absorption there)
    are odd about their centers, and so are the tails between and beside them, which the transmission does not
    show: between a carrier and its sidebands some 0.04 of the signal's height, up on one side and down on the
    other. So the mean of the samples within a fraction (CLIP) of the biggest excursion from the level, three
    times over from the median: the features' lobes left out (a sample or so wide, sampled anywhere on them),
    their tails kept, to cancel. With the transmission and the scan voltage x (same samples), over a window
    symmetric about the carrier (the tallest transmission sample), if that holds a fifth of the trace or more:
    the tails cancel there exactly."""
    idx = range(len(err))
    if trans is not None and x is not None and len(trans) == len(err) == len(x) and err:
        c = max(idx, key=lambda k: trans[k])
        lo, hi = min(x), max(x)
        half = min(x[c] - lo, hi - x[c])
        inside = [k for k in idx if abs(x[k] - x[c]) <= half]
        if len(inside) >= len(err) // 5:
            idx = inside
    vals = [err[k] for k in idx if math.isfinite(err[k])]
    if not vals:
        return math.nan
    level = _median(vals)
    big = max(abs(v - level) for v in vals)
    floor = 6 * noise(err)
    for _ in range(3):
        cut = max(CLIP * big, floor)
        near = [v for v in vals if abs(v - level) <= cut]
        if not near:
            break
        level = sum(near) / len(near)
    return level


CLIP = 0.15  # dc_level: samples further than this fraction of the biggest excursion from the level are features


def decimate_xy(x, y, n: int = 400):
    """(x, y) cut down to about n points for a plot, keeping each bucket's highest y."""
    if len(y) <= n:
        return [round(v, 5) for v in x], [round(v, 5) for v in y]
    xs, ys, k = [], [], len(y) / n
    for b in range(n):
        lo, hi = int(b * k), max(int((b + 1) * k), int(b * k) + 1)
        j = max(range(lo, min(hi, len(y))), key=lambda m: y[m])
        xs.append(round(x[j], 5))
        ys.append(round(y[j], 5))
    return xs, ys


def decimate(y, n: int = 400) -> list:
    """At most about n points for a log or a plot, keeping narrow peaks: (min, max) per bucket."""
    if len(y) <= n:
        return [round(v, 5) for v in y]
    out, k = [], len(y) / (n / 2)
    for b in range(n // 2):
        chunk = y[int(b * k):max(int((b + 1) * k), int(b * k) + 1)]
        lo, hi = min(chunk), max(chunk)
        first = chunk.index(lo) < chunk.index(hi)
        out += [round(lo, 5), round(hi, 5)] if first else [round(hi, 5), round(lo, 5)]
    return out
