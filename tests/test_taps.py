"""The last of a laser's current as by hand (22 December): 0.001 mA at a time, with the arrow keys, its SHG scan
watched, to the highest current at which it is on its mode with a clean SHG signal (Recenter.tap_top). And locked, its
SHG signal watched: up a little first, and never down on suspicion (trim_locked: a keeping's, keep_by_hand; its SHG
cavity just relocked, ease_by_hand). Here on a laser as the lab's 739 nm one is at the two ends of its mode, a diode
made for 725 nm held at the far end of what it can: over the top end a second mode takes more of its power with every
0.001 mA, and gives it back; off the low end it is gone at once, 6350 GHz away, until its current is well up again."""
import math
import random
import time
from types import SimpleNamespace

import pytest

from wmlock import cavity, trials
from wmlock.engine import Engine
from wmlock.keep import Level, ModeWatch
from wmlock.lock import Lock, LockParams
from wmlock.modehop import HopParams, Recenter
from wmlock.sim import ECDL
from wmlock.trials import I0, V0

CURRENT = "laser1:dl:cc:current-set"
WIDE = 0.23    # mA: clean over this at its target
SLIP = 4.15    # GHz/mA: how its chip's mode moves with the current against its grating's
EDGE = 1.62 * SLIP * WIDE / 2  # GHz off its chip's mode, either way: where a second mode begins


class Narrow(ECDL):
    """The lab's 739 nm master, near enough."""
    over = 0.10    # mA over its top end it holds on to its mode
    scale = 0.03   # mA over it by which the second mode has most of its half
    gone = False   # off the low end of its mode: at its diode's own wavelength

    def __init__(self, seed=0, at=0.0):
        super().__init__(400.0, fsr=2.2, kv=0.27, ki=-1.265, ksv=0.27 - 0.133 * SLIP, ksi=-1.265 - SLIP, seed=seed,
                         v0=V0, i0=I0, mm_noise=0.004)
        self.shift = 0.0
        self.shift = self.misalignment(0, V0, I0) - at  # (at: GHz off its chip's mode where it begins)

    def limits(self):
        return -(EDGE + (0.02 if self.m == 0 else self.over) * SLIP), EDGE + self.over * SLIP

    def zone(self, a):
        return EDGE, (self.limits()[1] if a >= 0 else -self.limits()[0])

    def lase(self, v, i):
        if self.gone:
            if i < self.i0 + 1.0:
                return 0.0
            self.gone = False
            self.m -= round(self.misalignment(self.m, v, i) / self.fsr)
        if self.m == 0 and self.misalignment(0, v, i) < self.limits()[0]:
            self.gone = True
            return 0.0
        return super().lase(v, i)

    def mode_ghz(self, v, i):
        return 6350.0 + self.ki * (i - self.i0) if self.gone else super().mode_ghz(v, i)

    def components(self, v, i):
        if not self.lasing:
            return []
        a, f = self.misalignment(self.m, v, i), self.mode_ghz(v, i)
        if self.gone:
            return [(0.9, f)]
        x = (abs(a) - EDGE) / SLIP  # mA over the end of where it is clean
        p2 = 0.5 * (1 - math.exp(-x / self.scale)) if x > 0 else 0.0
        g = 1.0 - (0.03 * (1 - math.exp(-(EDGE - a) / SLIP / 0.03)) if a < EDGE else 0.0)  # (3 % taller at its top end)
        out = [((1.0 - p2) * g, f)]
        return out + [(p2 * g, f - math.copysign(self.fsr, a))] if p2 > 0 else out


def end_of(rig, at: float) -> float:
    """mA (measured): the current at which it is `at` GHz off its chip's mode, its piezo keeping it on its target."""
    las, ghz = rig.laser, (rig.target - rig.laser.f0) * 1e3
    lo, hi = rig.act - 1.5, rig.act + 1.5
    for _ in range(50):
        i = 0.5 * (lo + hi)
        v = las.v0 + (ghz - las.ki * (i - las.i0)) / las.kv
        lo, hi = (lo, i) if las.misalignment(0, v, i) > at else (i, hi)
    return 0.5 * (lo + hi)


def over_top(rig) -> float:
    """mA it is over the top end of its mode there (below it: less than 0)."""
    return rig.act - end_of(rig, EDGE)


def narrow_case(seed: int, hopped: bool = True, keeps: bool = True, jitter: float = 0.006, **hop) -> trials.Case:
    """That laser, held by the wavemeter alone, its SHG cavity its DLC pro's, whose scope keeps its peaks; hopped, one
    way or the other, or as it was."""
    rng = random.Random(seed)
    las = Narrow(seed=seed, at=rng.uniform(0.2, 0.95) * EDGE)
    rig = trials.Rig(las, las.freq(V0, I0), noise=rng.uniform(0.3, 2.0), seed=seed, scan=True)
    lock = rig.lock_it(seed=seed, shg=True, lockpoints=True)
    lock.shg_finesse, lock.shg_keeps, lock.shg_jitter = 270.0, keeps, jitter
    lock.settle()
    rig.shg_usual = lock._intra_now()
    lock._lock_enabled(False)
    rig.dlc.params["laser1:dl:lock:lock-enabled"] = rig.dlc.params["laser1:scan:enabled"] = False
    p = HopParams.from_dict({**dict(
        enabled=True, i_nom=I0, cavity=False, shg=True, step=0.02, fine=0.02, i_window=2.0, i_below=2.0, kv=270.0,
        reset_slow=0.1, opt_i=I0, opt_v=V0, opt_shg=rig.shg_usual, opt_t="2026-12-21 17:33", shg_lock=rig.shg_usual,
        seed_ok=las.power(I0), keep=True), **hop})
    if hopped:
        way = rng.choice((1, -1))
        while las.m == 0 and not las.gone:
            las.nudge(-0.02 * way)
            las.lase(V0, I0)
    lo, hi, i_top = trials._windows(p, I0)
    return trials.Case("narrow", seed, rig, p, (I0, V0, lo, hi, V0 - 35.0, V0 + 35.0),
                       {"i_top": i_top, "cavity": False, "ref": (V0, I0), "quick": hopped},
                       right=lambda: las.m == 0 and not las.gone, tol=100.0)


# ------------------------------------------------- how tall its SHG peak is
def test_a_scope_that_keeps_its_peaks_is_told_by_its_own_resonances():
    """All of one height, they are read alike the right way, and far apart the wrong one."""
    assert cavity.scope_keeps([0.229, 0.230, 0.229], [0.31, 0.24, 0.41]) is True
    assert cavity.scope_keeps([0.17, 0.229, 0.20], [0.230, 0.231, 0.229]) is False
    assert cavity.scope_keeps([0.229, 0.230], [0.233, 0.231]) is None  # (wide ones: either way will do)
    assert cavity.scope_keeps([0.229, 0.20], [0.31, 0.25]) is None     # (neither way: not all of one height)
    assert cavity.scope_keeps([0.17, 0.171], [0.225, 0.234]) is None   # (each sampled at the same place on its flank)
    assert cavity.scope_keeps([0.229], [0.31]) is None and cavity.scope_keeps([0.2, 0.0], [0.3, 0.1]) is None


@pytest.mark.parametrize("keeps", [True, False], ids=["keeps its peaks", "samples at points"])
def test_its_scopes_kind_is_learned_and_its_peaks_read_that_way(keeps):
    """Taken for one that samples at points, a DLC pro's scope had every clean sweep's height read anywhere between once
    and twice what it was: 22 of 42 of the lab's clean sweeps under 0.9 of the optimum's, whose own was read so too."""
    pytest.importorskip("numpy")
    case = narrow_case(3, hopped=False, keeps=keeps, jitter=0.0)
    rig, rec, tops = case.rig, Recenter(case.p, *case.args, **case.kwargs), []
    real = rec.true_top

    def true_top(m):
        real(m)
        comps = rig.laser.components(rig.V, rig.act)
        if len(comps) == 1:  # (alone on its mode: as tall as its power makes it)
            tops.append((rec.scope_votes, m.top / (rig.lock.shg_h * comps[0][0])))

    rec.true_top = true_top
    r = rig.run(rec)
    assert r.state == "done" and rec.learned["shg_keeps"] == (1 if keeps else -1), r.error
    known = [x for votes, x in tops if votes and (votes > 0) is keeps]
    assert len(known) >= 5 and all(abs(x - 1) < (0.02 if keeps else 0.04) for x in known), tops


def test_a_peak_taller_than_its_signal_is_locked_is_none():
    """Its kind not known yet, its first clean sweep was read 1.87 V tall, between samples, where its signal is 1.2 V
    locked: the scope keeps its peaks, then, and that one is 1.17 V. (Taken for what it read, every clean sweep after it
    fell short of it: its mode was not caught.)"""
    def one(kept, between, **hop):
        rec = Recenter(HopParams(enabled=True, i_nom=I0, shg=True, step=0.02, **hop), I0, V0, I0 - 1, I0 + 1, V0 - 5,
                       V0 + 5)
        m = Sweep(kept, between)
        rec.true_top(m)
        return m.keeps, m.top

    assert one(1.17, 1.87, shg_lock=1.2) == (True, 1.17) and one(1.17, 1.87, opt_shg=1.2) == (True, 1.17)
    assert one(1.17, 1.87) == (None, 1.87) and one(1.17, 1.4, shg_lock=1.2) == (None, 1.4)
    assert one(1.6, 1.87, shg_lock=1.2) == (None, 1.87)  # (it is stronger than it was: no telling)
    pytest.importorskip("numpy")
    o = trials.recover(narrow_case(6))
    assert o.ok and o.right and o.seconds < 60, o.error or o.summary


class Sweep:
    """An SHG sweep with one resonance: its highest sample, its top between samples (cavity.ModeCheck, as true_top has
    it)."""
    seen = True

    def __init__(self, kept, between, keeps=None):
        self.kept, self.between, self.top, self.keeps = kept, between, between, keeps


def test_sweeps_next_to_each_other_tell_it_too_and_the_old_ratio_goes():
    """Its resonances so narrow, or so few a sweep, that one sweep does not tell: two to four do, each a tap of the
    current from the one before, not a step or more (over the top end its peak is not as tall as it was). How its peak
    scanned compares with its signal locked was learned the other way: dropped."""
    p = HopParams(enabled=True, i_nom=I0, shg=True, step=0.02, shg_ratio=1.76)

    def seen(rec, m, down=0.0):
        rec.I -= down
        rec.true_top(m)
        return m

    def new(**kw):
        return Recenter(HopParams.from_dict({**p.to_dict(), **kw}), I0, V0, I0 - 1, I0 + 1, V0 - 5, V0 + 5)

    rec = new()
    assert rec.ratio == 1.76 and rec.scope_votes == 0
    assert seen(rec, Sweep(0.229, 0.41)).top == 0.41  # (no telling yet)
    assert seen(rec, Sweep(0.228, 0.30), down=0.02).keeps is None and rec.ratio == 1.76  # (a step further)
    m = seen(rec, Sweep(0.229, 0.24), down=0.001)
    assert m.keeps is True and m.top == 0.229 and rec.ratio == 1.0 and rec.ratio_known == 0.0
    assert "shg_keeps" not in rec.learned  # (once may be chance; twice is not)
    assert seen(rec, Sweep(0.229, 0.33), down=0.001).keeps is True and rec.learned["shg_keeps"] == 1
    # a little more each time: two of them do not tell, three do
    rec = new()
    assert [seen(rec, Sweep(0.229, x), down=0.001).keeps for x in (0.300, 0.283, 0.264)] == [None, None, True]
    rec = new()
    assert [seen(rec, Sweep(x, 0.23), down=0.001).keeps for x in (0.200, 0.193, 0.185)] == [None, None, False]
    assert rec.scope_votes == -1 and rec.last_sweep is None
    # known from an earlier recovery: read so from the first sweep, its ratio with it; one odd sweep does not change it
    rec = new(shg_keeps=1, shg_ratio=1.02)
    assert seen(rec, Sweep(0.229, 0.41)).top == 0.229 and rec.ratio == 1.02
    assert seen(rec, Sweep(0.15, 0.23, keeps=False)).top == 0.15 and rec.ratio == 1.02
    assert "shg_keeps" not in rec.learned


# --------------------------------------------- the last of it, tap by tap
def test_it_is_left_a_few_taps_below_the_highest_clean_current_of_its_mode():
    """However it hopped, on target: 0.001 mA at a time down from where a second mode shows, to the highest current at
    which its SHG peak is at its best, and 0.005 mA below that. (Before: up to 0.18 mA below it, or 0.02 over.)"""
    pytest.importorskip("numpy")
    for seed in range(16):
        case = narrow_case(seed)
        o = trials.recover(case)
        rig = case.rig
        assert o.ok and o.right and o.second == 0.0 and abs(rig.off_mhz()) < 20.0, (seed, o.error or o.summary)
        assert -0.016 < over_top(rig) < -0.001, (seed, over_top(rig), o.notes)
        said = [n for n in o.notes if n.startswith("its current as by hand: up to ")]
        assert len(said) == 1 and "down 0.001 mA at a time" in said[0] and "the top end of its mode" in said[0]


def test_recenter_now_parks_it_there_too():
    pytest.importorskip("numpy")
    for seed in range(4):
        case = narrow_case(seed, hopped=False)
        o = trials.recover(case)
        assert o.ok and o.right and o.second == 0.0 and abs(case.rig.off_mhz()) < 20.0, (seed, o.error or o.summary)
        assert -0.016 < over_top(case.rig) < -0.001, (seed, over_top(case.rig), o.notes)


def test_a_tap_goes_with_the_steps_its_current_is_trimmed_in():
    """0.001 mA for the lab's, trimmed in steps of 0.02; a laser whose modes are wide in current, in steps of 0.1:
    0.005, or it would be at it for an hour."""
    assert HopParams(step=0.02).tap == pytest.approx(0.001) and HopParams(step=0.1).tap == pytest.approx(0.005)
    assert HopParams(step=0.02, ease_step=0.002).tap == pytest.approx(0.002)
    assert HopParams(step=0.02, ease_step=0.0).tap == pytest.approx(0.001)  # (no easing after a relock: tapped still)


def tapped_top(case):
    """Its recovery's own word on the last of its current: (its record of the taps, what it said of it)."""
    seen, real = [], Recenter.tap_top

    def tap_top(self):
        ok = yield from real(self)
        seen.append((ok, dict(self.record["taps"]), self.notes[-1]))
        return ok

    with pytest.MonkeyPatch.context() as m:
        m.setattr(Recenter, "tap_top", tap_top)
        o = trials.recover(case)
    return o, seen


def test_a_second_mode_beginning_is_not_taken_for_a_hop():
    """Where a second mode has just begun, the wavemeter may read that one: 2.2 GHz off, its SHG sweep clean still. It
    has not hopped, if it is as it was a step further down: down from there tap by tap, not onto its mode afresh."""
    pytest.importorskip("numpy")
    case = narrow_case(1, hopped=False)
    rig = case.rig
    freq = rig.laser.freq

    def second(v, i, extra_mhz=0.0):  # (any trace of a second mode: that one is read)
        comps = rig.laser.components(v, i)
        return freq(v, i, extra_mhz) if len(comps) < 2 or rig.laser.gone else (
            rig.laser.f0 + comps[1][1] * 1e-3 + extra_mhz * 1e-6)

    rig.laser.freq = second
    o, seen = tapped_top(case)
    assert o.ok and o.right and -0.016 < over_top(rig) < 0.0, (o.error or o.summary, over_top(rig))
    assert seen and all(ok and t["to"] is not None for ok, t, _ in seen), seen


def test_gone_over_the_top_at_once_it_comes_down_onto_its_mode_afresh():
    """No second mode before it hops: up to see, it has left its mode, and is not back on it a step further down. Down
    onto it as before, and left there."""
    pytest.importorskip("numpy")
    case = narrow_case(2, hopped=False)
    case.rig.laser.scale = math.inf  # (over the end of where it was clean, it is clean still, and then it hops)
    o, seen = tapped_top(case)
    assert any("it left its mode at once, no second one before" in said for _, _, said in seen), seen
    assert o.ok and o.right and abs(case.rig.off_mhz()) < 20.0 and o.second == 0.0, o.error or o.summary


def test_looks_too_far_apart_leave_it_where_it_is():
    """Its SHG peak read anywhere from one look to the next (something else moves it): nothing to go by, so nothing is
    done by it."""
    pytest.importorskip("numpy")
    case = narrow_case(2, hopped=False, jitter=0.12)
    o, seen = tapped_top(case)
    assert any("one look to the next, too far apart for the last of its current" in said for _, _, said in seen), seen


def test_it_was_left_twenty_microamps_below_and_is_left_five_now():
    """Settings kept from before (their scope's kind not looked at yet), as the program put them: moved along. As anyone
    set them, or for the ways that go down 0.02 mA at a time: as they are."""
    old = {k: v for k, v in HopParams(enabled=True, shg=True, upkeep_back=0.02).to_dict().items() if k != "shg_keeps"}
    assert HopParams().upkeep_back == 0.005 and HopParams.from_dict(old).upkeep_back == 0.005
    assert HopParams.from_dict({**old, "upkeep_back": 0.03}).upkeep_back == 0.03
    assert HopParams.from_dict({**old, "probe": True}).upkeep_back == 0.02
    assert HopParams.from_dict({**old, "shg": False}).upkeep_back == 0.02
    assert HopParams.from_dict({**old, "shg_keeps": 0}).upkeep_back == 0.02  # (set to that since)


# ------------------------------------------------------------- kept, locked
class Held:
    """That laser held by this program's lock (its piezo), its SHG cavity locked, its signal as noisy as the lab's (4 %
    a reading), its current `off` mA from the top (or the low) end of its mode; a keeping of it, as the engine would."""

    def __init__(self, seed, end="top", off=0.0, weak=1.0, **hop):
        case = narrow_case(seed, hopped=False, **hop)
        self.rig, self.p, self.weak = case.rig, case.p, weak
        rig, lock = self.rig, self.rig.lock
        self.top, self.low = end_of(rig, EDGE), end_of(rig, rig.laser.limits()[0])
        self.there(0.5 * (self.top + self.low))
        self.usual = lock._intra_now()
        self.there((self.top if end == "top" else self.low) + off)
        lock.shg_noise, lock.shg_least, lock.shg_h = 0.038 * self.usual, 0.5, lock.shg_h * weak
        wm = Lock(LockParams(ki=0.3 / rig.laser.kv, excursion=0.0))
        wm.engage(rig.V)
        self.gone, self.lowest, self.highest = False, rig.act, rig.act

        def also(t, e):
            self.gone = self.gone or rig.laser.gone or rig.laser.m != 0
            self.lowest, self.highest = min(self.lowest, rig.act), max(self.highest, rig.act)
            u = wm.update(e) if math.isfinite(e) and abs(e) <= self.p.tolerance else None
            if u is not None:
                rig.set(offset=u)

        self.dt, rig.dt, rig.also = rig.dt, 0.3, also

    def there(self, i):
        """Its current to i (measured), by small steps, on target all the way."""
        rig = self.rig
        for k in range(1, (n := max(int(abs(i - rig.act) / 0.004), 1)) + 1):
            to = rig.act + (i - rig.act) / (n + 1 - k)
            for _ in range(3):
                rig.set(current=rig.I + (to - rig.act))
                rig.set(offset=rig.V - rig.off_mhz() / 1e3 / rig.laser.kv)
        rig.dlc.log.clear()

    def keep(self, base=None, **alarm):
        """What its watch would say, and the keeping: (runner, rec). alarm: more of what it says (again, soon), or its
        window (lo, hi: set mA)."""
        rig, p = self.rig, self.p
        base = base or 1.008 * self.usual
        now = sum(rig.lock._intra_now() for _ in range(20)) / 20
        alarm = {"signal": "shg", "base": base, "level": now, "noise": 0.038 * self.usual, "dip": 1 - now / base,
                 "trend": 0.0, "way": 0, "again": False, "soon": 0, **alarm}
        lo, hi, i_top = trials._windows(p, I0)
        rec = Recenter(p, rig.I, rig.V, alarm.pop("lo", lo), alarm.pop("hi", hi), rig.V - 30, rig.V + 30, cavity=False,
                       i_top=i_top, keep=alarm)
        self.start, self.t0, rig.due = rig.act, rig.t, rig.t + rig.dt
        r = rig.run(rec)
        self.gone = self.gone or rig.laser.gone or rig.laser.m != 0
        return r, rec

    def moves(self):
        """Its set current's writes, against where it began, mA."""
        return [round(x - self.i0, 4) for x in self.rig.dlc.written(CURRENT)]

    @property
    def i0(self):
        return self.rig.I - (self.rig.act - self.start)


@pytest.mark.parametrize("off, below, took", [(0.004, 0.018, 30), (0.015, 0.018, 45), (0.03, 0.03, 60),
                                              (0.05, 0.03, 100)])
def test_over_the_top_end_of_its_mode_its_current_comes_down_to_just_below_it(off, below, took):
    """Up 0.005 mA first (its signal falls: over the top end), and down until it is back up, its locks on. (Before, it
    went down 0.005 mA at most, as it had taught itself, and took that for "the current makes no difference".) Far over
    that end, its signal nearly half gone, a step more says little: up and down of there in turn, until that does."""
    pytest.importorskip("numpy")
    for seed in range(8):
        h = Held(seed, off=off)
        r, rec = h.keep()
        assert r.state == "done" and not h.gone, (seed, r.error)
        k, w = rec.kept, h.moves()
        assert k["mended"] and k["way"] == -1 and w[0] > 0, (seed, k)
        assert -below < over_top(h.rig) < 0.0, (seed, over_top(h.rig), rec.notes)
        assert k["top"] - k["to"] >= 0.005 - 1e-6 and h.rig.t - h.t0 < took
        assert {name for name, _ in h.rig.dlc.log} <= {CURRENT, "laser1:scan:offset"}  # (its locks left as they are)
        assert "below the top end of its mode, and it is back up" in r.result.summary, r.result.summary
        kept = rec.record["keep"]
        assert kept["mended"] and kept["how"] == "top" and len(kept["looks"]) >= 3  # (and what it saw on the way)


def test_near_the_low_end_of_its_mode_it_is_brought_up_and_never_taken_down():
    """3 µA above where its light goes: that end gives hardly a sign before. A step down to see would be the end of it
    (the old one lost it 40 times of 40); up, its signal rises, and on to the top end of its mode."""
    pytest.importorskip("numpy")
    for seed in range(8):
        h = Held(seed, end="low", off=0.003)
        r, rec = h.keep()
        assert r.state == "done" and not h.gone, (seed, r.error)
        assert h.lowest >= h.start - 1e-6 and rec.kept["mended"] and rec.kept["way"] == 1, (seed, rec.kept)
        assert -0.018 < over_top(h.rig) < 0.0, (seed, over_top(h.rig), rec.notes)


@pytest.mark.parametrize("off", [-0.008, -0.05])
def test_low_for_another_reason_it_is_left_at_its_top_end_and_taken_for_what_it_is(off):
    """Its TA weaker, say: its signal 7 % low, its current where a recovery parked it, or further in. Up until its
    signal falls: its top end; left just below that, where it belongs, its signal taken for what it is there."""
    pytest.importorskip("numpy")
    for seed in range(6):
        h = Held(seed, off=off, weak=0.93)
        r, rec = h.keep()
        assert r.state == "done" and not h.gone and not rec.kept["mended"], (seed, r.error, rec.kept)
        assert rec.kept["top"] == pytest.approx(h.top, abs=0.006) and -0.018 < over_top(h.rig) < 0.0, (seed, rec.kept)
        assert h.lowest >= h.start - 0.018 and "not its mode's doing" in r.result.summary, (seed, h.lowest - h.start)


def test_the_current_making_no_difference_it_is_put_back_where_it_was():
    """The same, its window ending before the top end of its mode: no difference as far up as it may go, and nothing to
    be seen by going down."""
    pytest.importorskip("numpy")
    for weak in (0.95, 0.6):
        h = Held(1, off=-0.1, weak=weak)
        r, rec = h.keep(hi=h.rig.I + 0.04)
        k = rec.kept
        assert r.state == "done" and not h.gone, r.error
        assert not k["mended"] and k["why"] == "the current makes no difference" and k["way"] == 0, k
        assert h.rig.act == pytest.approx(h.start, abs=1e-6) and h.highest > h.start + 0.009
        assert h.lowest >= h.start - (1e-6 if weak == 0.95 else Recenter.PUSH_DEEP * rec.p.tap + 1e-6)
        assert ("not its mode's doing" if weak == 0.95 else "looked at again before long") in r.result.summary
        assert k["unsure"] == (weak == 0.6)


def test_far_over_its_top_end_where_a_little_more_current_says_nothing_it_is_looked_at_again():
    """0.046 mA over (its setpoint moved at once, say), its second mode has all it will take: up and down a little, the
    signal of a few stays as it is, nearly half gone. That is not taken for usual then (nothing would look at it again):
    a few minutes on, once more, and it is brought back."""
    pytest.importorskip("numpy")
    for seed in (36, 76, 107):
        h, w = Held(seed, off=0.046), ModeWatch()
        w.last, base = {"signal": "shg"}, 1.008 * h.usual
        w.signals["shg"].reset(base)
        r, rec = h.keep(base=base)
        k = rec.kept
        assert r.state == "done" and k["unsure"] and k["to"] == pytest.approx(k["from"], abs=1e-3), (seed, r.error, k)
        w.kept(0.0, False, k["way"], rebase=not k["unsure"], level=k["level"])
        assert w.signals["shg"].base() == base and w.next == ModeWatch.WAIT
        r, rec = h.keep(base=base)
        assert r.state == "done" and rec.kept["mended"] and not h.gone, (seed, r.error, rec.kept)
        assert -0.018 < over_top(h.rig) < 0.0, (seed, over_top(h.rig))


def test_no_room_up_in_its_window_a_step_down_tells():
    """Over the top end of its mode at the top of its window (that end come down onto it): down until its signal tells,
    and on to just below it. (It said its mode had walked out of its window, and left it there.)"""
    pytest.importorskip("numpy")
    for seed in range(6):
        for off in (0.004, 0.02):
            h = Held(seed, off=off)
            r, rec = h.keep(hi=h.rig.I)
            assert r.state == "done" and rec.kept["mended"] and not h.gone, (seed, off, r.error, rec.kept)
            assert h.highest <= h.start + 1e-6 and "edge" not in rec.kept, (seed, off, rec.kept)
            assert -0.03 < over_top(h.rig) < 0.0, (seed, off, over_top(h.rig), rec.notes)


def test_its_mode_walked_out_of_its_window_it_says_so():
    """Its low end at the top of its window: a step down tells, and it is back where it was. Its top end below the
    bottom of its window: left there."""
    pytest.importorskip("numpy")
    for seed in range(6):
        h = Held(seed, end="low", off=0.007)
        r, rec = h.keep(hi=h.rig.I)
        assert r.state == "done", (seed, r.error)
        k, text = rec.kept, r.result.summary
        assert k["edge"] == "top" and not k["mended"] and not h.gone, (seed, k)
        assert h.rig.act == pytest.approx(h.start, abs=1e-6) and h.lowest >= h.start - 0.006, (seed, h.moves())
        assert "at the top of its window" in text and "wants adjusting" in text, text
        h = Held(seed, off=0.02)
        r, rec = h.keep(lo=h.rig.I - 0.01)
        k, text = rec.kept, r.result.summary
        assert r.state == "done" and k["edge"] == "bottom" and not k["mended"] and not h.gone, (seed, r.error, k)
        assert h.rig.act == pytest.approx(h.start - 0.01, abs=1e-6), (seed, h.moves())
        assert "at the bottom of its window" in text and "wants adjusting" in text, text


def test_back_up_by_itself_it_is_left_unless_it_is_so_time_and_again():
    """A second mode comes and goes at the very edge. Looked at, it is back up: nothing is moved, the first time. Twice
    running: up a little to see, and it is at the edge of its mode, or it is not."""
    pytest.importorskip("numpy")
    h = Held(4, off=-0.002)
    base = 1.0 * h.rig.lock._intra_now()
    r, rec = h.keep(base=h.usual)
    assert r.state == "done" and rec.kept["why"] == "back up by itself" and h.moves() == [], (r.error, rec.kept, base)
    h = Held(4, off=-0.002)
    r, rec = h.keep(base=h.usual, again=True)
    assert r.state == "done" and rec.kept["mended"] and rec.kept["way"] == -1 and h.moves()[0] > 0, rec.kept
    assert -0.018 < over_top(h.rig) < -0.002
    h = Held(4, off=-0.04)
    r, rec = h.keep(base=h.usual, again=True, hi=h.rig.I + 0.02)
    assert r.state == "done" and rec.kept["way"] == 0 and h.rig.act == pytest.approx(h.start, abs=1e-6), rec.kept


def test_its_top_end_on_the_move_it_is_left_further_in_each_time():
    """Taken down again within the hour, its mode's top end is moving: twice as far below it, four times, keep_back at
    most."""
    pytest.importorskip("numpy")
    far = []
    for soon in (0, 1, 2, 9):
        h = Held(2, off=0.01, keep_back=0.03)
        r, rec = h.keep(soon=soon)
        assert r.state == "done" and rec.kept["mended"], (r.error, rec.kept)
        far.append(rec.kept["top"] - rec.kept["to"])
    assert far == pytest.approx([0.005, 0.010, 0.020, 0.030], abs=2e-4), far


def test_its_signal_falling_for_another_reason_it_stays_where_it_is_near_its_top_end():
    """Left 0.005 mA below its top end, its TA weaker by 3 % every ten minutes: every time its top end is found where it
    was. It is not on the move, and its current is not taken further below it each time."""
    pytest.importorskip("numpy")
    h, w, t = Held(2, off=-0.005), ModeWatch(), 0.0
    w.last, base, looked = {"signal": "shg"}, 1.008 * h.usual, 0
    for _ in range(6):
        h.rig.lock.shg_h *= 0.97
        t += 600.0
        if t < w.next:
            continue
        r, rec = h.keep(base=base, soon=w.soon)
        k = rec.kept
        assert r.state == "done" and not h.gone and not k.get("met") and w.soon == 0, (r.error, k)
        assert -0.012 < over_top(h.rig) < -0.001, (over_top(h.rig), rec.notes)
        w.kept(t, k["mended"], k["way"], rebase=not k["mended"], level=k.get("level"), met=bool(k.get("met")))
        base, looked = k.get("level") or base, looked + bool(k["way"])
    assert looked >= 4


def test_a_slow_second_mode_it_is_over_the_top_end_of_already_is_not_taken_for_clean():
    """Its second mode has a tenth of its power 0.15 mA over its top end only: a push up does not tell, and going on up,
    its signal falls from what it was, which was low already. Down until it is as it should be, not as it was."""
    pytest.importorskip("numpy")
    h = Held(1, off=0.0)
    las = h.rig.laser
    las.scale, las.over = 0.7, 0.6  # (its second mode comes on twenty times as slowly)
    h.there(h.top + 0.07)
    r, rec = h.keep(base=1.03 * h.usual)
    assert r.state == "done" and rec.kept["mended"] and not h.gone, (r.error, rec.kept)
    assert over_top(h.rig) < 0.02, (over_top(h.rig), rec.notes)


class Shape:
    """Its SHG signal locked over its current, in taps from the low end of its mode, where its light goes out: clean
    over `width`, a second mode taking up to half of it above that (its share grows with `scale`: steepest at once, or
    gradual), weaker for another reason (weak); a look at it (Recenter.shg_look) scatters by sd."""
    def __init__(self, seed, width, scale, sd=0.0, weak=1.0, gradual=False, says=()):
        self.width, self.scale, self.sd, self.weak, self.gradual = width, scale, sd, weak, gradual
        self.rng, self.says = random.Random(f"look {seed}"), list(says)
        self.dark, self.at = False, []

    def clean(self, x):
        """How much of its signal its own mode has."""
        far = max(x - self.width, 0.0) / self.scale
        return 1 - 0.5 * (1 - math.exp(-far * far if self.gradual else -far))

    def look(self, x):
        self.at.append(x)
        if self.says:  # (what the next looks read, whatever it is)
            return self.says.pop(0), max(self.sd, 1e-3)
        y = self.weak * self.clean(x) + self.rng.gauss(0.0, self.sd)
        return max(y, 1e-3), max(self.sd * self.rng.uniform(0.8, 1.25), 1e-3)

    def trim(self, start, soon=0, climb=True, room=2000.0):
        """Its current from there (taps), trimmed as by hand (its signal should be 1): what trim_locked says, or None:
        its light went out."""
        rec, tap = Recenter.__new__(Recenter), 0.001
        at = 70.0 + start * tap
        vars(rec).update(p=HopParams(enabled=True, shg=True, step=0.02), I=at,
                         window=lambda: (at - 2.0, at + room * tap, None))

        def go(to):
            vars(rec).update(I=to)
            self.dark = self.dark or to < 70.0 - 1e-9
            if self.dark:
                raise StopAsyncIteration
            yield
            return self.look((to - 70.0) / tap)

        trim = rec.trim_locked(1.0, self.look(start), go, climb=climb, soon=soon)
        try:
            while True:
                next(trim)
        except StopAsyncIteration:
            return None
        except StopIteration as e:
            self.end = (rec.I - 70.0) / tap
            return e.value


@pytest.mark.parametrize("scales, gradual", [((25, 37, 60), False), ((25, 50, 100), True), ((100, 150, 200), False)])
def test_wherever_it_is_on_whatever_mode_its_light_is_never_lost(scales, gradual):
    """Two thousand modes, 0.06 to 0.3 mA wide, their second mode coming on steeply, gradually or slowly, a look at
    their signal known to 0.4 to 1.2 %, low by itself or not: from their low end to 0.05 mA over their top end. None
    loses its light for being trimmed (one look in a few hundred reads low by chance, and a step down for that, near the
    low end, would lose it), and hardly any is left with a second mode that shows."""
    over, tops = 0, []
    for seed in range(2000):
        rng = random.Random(f"{scales} {seed}")
        width = rng.choice([60, 120, 180, 230, 300])
        m = Shape(seed, width, rng.choice(scales), rng.choice([0.004, 0.0075, 0.012]),
                  rng.choice([1.0, 1.0, 1.0, 0.97, 0.93]), gradual)
        start = {"low": rng.uniform(1, 12), "in": rng.uniform(12, width), "top": width + rng.uniform(-8, 3),
                 "over": width + rng.uniform(1, 20), "far": width + rng.uniform(20, 50)}[
                     rng.choice(["low", "low", "in", "top", "over", "over", "far"])]
        did = m.trim(start, soon=rng.choice([0, 0, 0, 0, 1, 2]), climb=rng.random() < 0.8)
        assert did is not None, (seed, width, start, m.at)
        if did["how"] == "top":
            tops.append(m.end - width)
            over += m.clean(m.end) < 0.97
    assert len(tops) > 1500 and over <= 0.02 * len(tops), (len(tops), over)
    assert -20 < sorted(tops)[len(tops) // 2] < -3, sorted(tops)[len(tops) // 2]


def test_one_look_that_reads_low_does_not_take_it_down():
    """8 taps above its low end, its signal 7 % low for another reason: the third step up reads 4 % less still, by
    chance. Back where it began it is no higher than up there: not over its top end, and on up."""
    m = Shape(1, 230, 37, 0.0075, 0.93, says=[0.945, 0.930, 0.942, 0.895, 0.928])
    did = m.trim(8.0)
    assert did["how"] == "top" and min(m.at) >= 8.0 - 1e-6 and -12 < m.end - m.width < 0, (did["how"], m.at)


def test_a_second_mode_that_comes_on_gradually_is_left_behind_all_the_same():
    """25 taps over its top end, its signal falling the less the nearer that is: every step down brings less than the
    one before, and still something. On down, until it is as it should be: hardly any is left with a second mode that
    shows (one in three was, taken for no longer rising where it still rose by less than half of what it had)."""
    left = []
    for seed in range(300):
        m = Shape(seed, 200, 50, 0.0075, gradual=True)
        did = m.trim(225.0)
        assert did is not None, seed
        left.append(m.clean(m.end) < 0.985)
    assert sum(left) < 36, sum(left)


def test_its_mode_narrower_than_the_margin_it_goes_back_to_where_it_was_good():
    """Clean over 6 taps only, a second mode on either side, and its top end on the move (left 20 taps below that): its
    signal is lower there: back to the highest it was seen to be as it should, not on up to where it was not."""
    m = Shape(1, 40, 20)
    both = m.clean
    m.clean = lambda x: both(x) - 0.004 * max(34.0 - x, 0.0)
    did = m.trim(47.0, soon=2)
    assert did["how"] == "top" and m.clean(m.end) > 0.97 and m.end <= 40.5, (m.end, m.clean(m.end), m.at)


def test_its_top_end_come_down_to_it_again_within_the_hour_is_counted():
    """Its mode's top end on the move: how many times running goes with the alarm. Long ago, or found where it was left
    below since: not. A dip that was not its mode's doing: what was just looked at is what its signal should be."""
    w = ModeWatch()

    def alarm(now):
        lv = w.signals["shg"]
        lv.reset(1.0)
        for k in range(int(Level.BLOCK_S * 2 * 2 / 0.5)):
            lv.feed(now + 0.5 * k, 0.95)
        return w.alarm(now + 0.5 * k, 0.02)

    assert alarm(0.0)["soon"] == 0
    w.kept(100.0, True, way=-1, level=1.0, met=True)
    assert alarm(1000.0)["soon"] == 1
    w.kept(1100.0, True, way=-1, level=1.0, met=True)
    assert alarm(2000.0)["soon"] == 2 and alarm(1100.0 + ModeWatch.SOON + 1000.0)["soon"] == 0  # (long ago by then)
    w.kept(2100.0, True, way=-1, level=1.0)  # (found where it was left below: another thing)
    assert w.soon == 0 and alarm(3000.0)["soon"] == 0
    w.kept(3100.0, False, rebase=True, level=0.93)
    assert w.signals["shg"].base() == 0.93 and w.wait == ModeWatch.WAIT


def test_left_at_its_top_end_and_still_low_it_need_not_wait_as_long():
    """The current made a difference, not all of it: its signal is taken for what it is there, but the mode may be on
    the move, and five minutes of not looking is long. Seconds at first; longer each time in a row; and taken down for
    it, it counts as that (its top end on the move)."""
    w = ModeWatch()
    w.last = {"signal": "shg"}
    waits = []
    for k in range(4):
        w.kept(1000.0 * k, False, way=-1, rebase=True, level=0.97, met=True)
        waits.append(w.next - 1000.0 * k)
    assert waits == [ModeWatch.GAP, 2 * ModeWatch.GAP, 4 * ModeWatch.GAP, 8 * ModeWatch.GAP] and w.soon == 4
    assert w.signals["shg"].base() == 0.97
    w.kept(5000.0, True, way=1, level=1.0)
    w.kept(6000.0, False, way=-1)  # (at the edge of its window: nowhere to go: as long as ever)
    assert w.next == 6000.0 + ModeWatch.WAIT and w.soon == 0


@pytest.mark.parametrize("kept, soon, usual, wait", [
    ({"mended": True, "way": -1, "met": True, "level": 0.99}, 1, 0.99, ModeWatch.GAP),
    ({"mended": False, "way": -1, "met": True, "level": 0.97}, 1, 0.97, ModeWatch.GAP),
    ({"mended": False, "way": 1, "met": False, "level": 0.97}, 0, 0.97, ModeWatch.GAP),
    ({"mended": False, "way": 0, "unsure": False, "level": 0.95}, 0, 0.95, ModeWatch.WAIT),
    ({"mended": False, "way": 0, "unsure": True, "level": 0.6}, 0, 1.0, ModeWatch.WAIT)])
def test_the_engine_tells_its_watch_how_it_went(kept, soon, usual, wait):
    """Its top end come down to it: counted. Its signal still low, and not its mode's doing: that is what it is from
    then on; but nearly half gone, with nothing to tell why: not."""
    w = ModeWatch()
    w.signals["shg"].reset(1.0)
    w.last = {"signal": "shg"}
    ch = SimpleNamespace(watch=w, hop=HopParams(), keep_edge="", keep_said="", keep_t=0.0)
    rec = SimpleNamespace(kept=kept, keep_lost=False, learned={})
    r = SimpleNamespace(state="done", error="", result=SimpleNamespace(summary="how it went"), rec=rec)
    now = time.monotonic()
    Engine._kept(SimpleNamespace(dirty=False), ch, r, {})
    assert w.soon == soon and w.signals["shg"].base() == usual and ch.keep_said == "how it went"
    assert w.next - now == pytest.approx(wait, abs=5.0)


# ------------------------------------------------- a laser with wide modes, drifting to and fro
@pytest.mark.parametrize("seed, noise", [(4, 1.0), (9, 1.0), (6, 1.0), (5, 12.0)])
def test_a_drifting_laser_is_kept_on_its_mode_for_hours(seed, noise):
    """Modes 0.6 to 1.5 mA wide, a second mode at both ends, its signal rising or falling slowly with its current all
    the way across: its low end comes up to it, or its top end down onto it, at the top of its window too. Brought up
    from its low end it is not taken back there for want of a top end that is sure; and its signal as noisy as the
    lab's (12: 4 % a reading), it is pushed on until it tells."""
    pytest.importorskip("numpy")
    o = trials.keep_trial("shg", seed, 6.0, noise=noise)
    assert o.hop is None and o.kept > 10 and o.failed == 0, (o.hop, o.kept, o.unmended, o.failed)


# ------------------------------------------ its SHG cavity relocked, on its mode
def relocked(seed, end, off, weak, **hop):
    """That laser still on its mode, its SHG cavity to be relocked, its signal `weak` of what it was."""
    h = Held(seed, end, off, weak=weak, **hop)
    rig, p = h.rig, h.p
    rig.also, rig.dt = None, h.dt
    p.opt_shg, p.shg_lock = h.usual, 0.985 * h.usual
    rig.dlc.params["laser1:nlo:shg:lock:lock-enabled"] = False
    lo, hi, i_top = trials._windows(p, I0)
    case = trials.Case("narrow", seed, rig, p, (rig.I, rig.V, lo, hi, V0 - 35.0, V0 + 35.0),
                       {"i_top": i_top, "cavity": False, "ref": None, "quick": True},
                       right=lambda: rig.laser.m == 0 and not rig.laser.gone, tol=100.0)
    return h, case


def test_its_shg_cavity_relocked_its_signal_low_it_is_not_walked_down_to_its_cliff():
    """5, 11 and 22 December: relocked, its signal a few per cent low, its current was eased down to see whether that
    brought it up, 0.001 mA at a time, on and on for each look that read a little higher: off the low end of its mode.
    Now up a little first: that makes no difference, and it is left where it was."""
    pytest.importorskip("numpy")
    for seed in range(6):
        h, case = relocked(seed, "low", 0.03, weak=0.93)
        rig, i0, lowest = case.rig, case.rig.act, [case.rig.act]
        rig.also = lambda t, e: lowest.append(rig.act)
        o = trials.recover(case)
        assert o.ok and o.right, (seed, o.error or o.summary)
        assert min(lowest) >= i0 - 1e-6 and rig.act >= i0 - 1e-6, (seed, rig.act - i0, o.notes)


def test_its_shg_cavity_relocked_over_its_top_end_it_is_brought_back_below_it():
    pytest.importorskip("numpy")
    for seed in range(6):
        h, case = relocked(seed, "top", 0.006, weak=1.0)
        o = trials.recover(case)
        assert o.ok and o.right and o.second == 0.0, (seed, o.error or o.summary)
        assert -0.025 < over_top(case.rig) < 0.0, (seed, over_top(case.rig), o.notes)


def test_its_signal_low_it_is_left_as_it_is_without_easing():
    """ease_step 0: its SHG cavity relocked, its current is not touched for its signal, over its top end or not."""
    pytest.importorskip("numpy")
    for easing in (0.001, 0.0):
        h, case = relocked(1, "top", 0.003, weak=1.0, ease_step=easing)
        rec = Recenter(case.p, *case.args, **case.kwargs)
        r = case.rig.run(rec)
        eased = [n for n in rec.notes if "% below usual: its current as by hand, up first" in n]
        assert r.state == "done" and len(eased) == (1 if easing else 0), (easing, r.error, rec.notes)
