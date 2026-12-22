"""A laser at the low end of its mode, brought back as by hand (22 December).

Overnight the wavemeter lock had raised the 739 nm laser's piezo 1.8 V for its cavity's drift, and its DLC pro's
feedforward had taken its current 0.25 mA down with it: off the low end of its mode, 6350 GHz away. Three recoveries in
two and a half minutes each went wrong in a way of its own: the first put it back at the sunken current; the second
lost its light easing its current, and called it relocked; the third took it for not lasing where it ran on two modes
at once, raised the floor of its current to there, and left it 2 mA high, unlocked. And the jumps between its chip's
modes, learned as the spacing of its cavity's, made any mode the right one. Each of these here, on the bench; and how
it is done by hand: the current up, slowly down watching the SHG scan, and left at the highest at which it is on its
mode with a clean SHG signal. (What its feedforward does meanwhile: test_feedforward.py.)"""
import math

import pytest

from test_gentle import CURRENT, OFFSET, comes_on_at, from_where_it_ran, gently
from test_modehop import I0, V0, near_bench, optimum, recover

from wmlock import modehop, trials
from wmlock.modehop import HopParams, Recenter

SPACING = 4474182.1  # MHz: what the lab's settings had it learned as


def free(b, **more) -> HopParams:
    """The settings of a laser with an SHG stage that only the wavemeter locks, on this bench: its cavity lock off."""
    b.lock._lock_enabled(False)
    b.dlc.params["laser1:dl:lock:lock-enabled"] = b.dlc.params["laser1:scan:enabled"] = False
    assert b.laser.m == 0 and abs(b.off_mhz()) < 1
    return gently(optimum(b, **{"cavity": False, "kv": 400.0, "i_window": 2.0, "i_below": 2.0,
                                "shg_lock": b.shg_usual, "seed_ok": b.laser.power(I0), **more}))  # (as learned)


def runs_at(b, i: float):
    """Its set current is there when the recovery begins."""
    b.dlc.params["laser1:dl:cc:current-set"] = i
    b.start = (i, b.V)
    b.laser.lase(b.V, b.act)


def sinks(b, by: float = 0.02) -> float:
    """Its current sinks until it hops off the low end of its mode; returns the last current it was on it at."""
    ok = i = b.I
    while b.laser.m == 0:
        ok, i = i, i - by
        runs_at(b, i)
    assert ok < I0 - 0.3 and b.off_mhz() > 1000  # (off the low end: up in frequency)
    return ok


def broad_between_modes(b):
    """Where it runs on two modes, its light is broad: the wavemeter reads nothing of it, and the SHG cavity resonates
    with none of it (near_bench's collapse), its seed power as ever."""
    freq = b.laser.freq

    def read(v, i, extra_mhz=0.0):
        f = freq(v, i, extra_mhz)
        return math.nan if len(b.laser.components(v, i)) > 1 else f

    b.laser.freq = read


def parked(b, far: float = 0.04):
    """On its right mode, alone and on target, its current just below the top end of it (as comes_on_at has that, to
    0.005 mA): a tap of its is 0.005 mA here, for its current is trimmed in steps of 0.1."""
    top = comes_on_at(b.laser, b.V)
    assert b.laser.m == 0 and b.single_mode() and top - far < b.act <= top + 0.005, (b.laser.m, b.act, top)
    return top


# ------------------------------------------------------------- as by hand
def test_its_current_sunk_it_is_brought_back_to_the_top_end_of_its_mode_not_to_where_it_sank():
    b, lock = near_bench(seed=41)
    p = free(b)
    ran = sinks(b)
    rec, r = from_where_it_ran(b, p, (V0, ran))
    assert r.state == "done", r.error
    assert abs(b.off_mhz()) < p.off_target() and lock.shg_state()[0] == 5
    parked(b)
    assert b.act > ran + 0.5  # (and where it hops, far)
    assert rec.hop_side() == 1 and rec.panics == 0


def test_it_goes_on_down_until_its_shg_sweep_is_clean():
    """Coming down onto its right mode it runs on a second one too for a while (the 2nd and 3rd peaks of the SHG scan):
    not left there, but where those are gone."""
    b, lock = near_bench(seed=42, multimode=0.7)
    b, rec, r = recover(b.laser, b.target, free(b), cavity=True, bench=b)  # (its single-mode look, learned)
    look = {k: r.result.learned[k] for k in ("shg_area", "shg_side", "shg_n")}
    b, lock = near_bench(seed=42, multimode=0.7)
    p = free(b, **look)
    rec, r = from_where_it_ran(b, p, (V0, sinks(b)))
    assert r.state == "done", r.error
    on = [i for i, e, *_ in r.result.record["reset"][0]["points"] if e is not None and abs(e) < 700]
    assert len(on) >= 2, on  # (on its mode before it was clean)
    parked(b)
    assert b.act < max(on) - 0.1


@pytest.mark.parametrize("where", [-0.3, 0.0], ids=["low on its mode", "in the middle of it"])
def test_recenter_now_parks_it_so_too(where):
    """On its right mode, on target: up until its SHG sweep is not clean any more, and slowly down onto it."""
    b, lock = near_bench(seed=43)
    p = free(b)
    runs_at(b, I0 + where)
    b, rec, r = recover(b.laser, b.target, p, bench=b, quick=False)
    assert r.state == "done", r.error
    assert abs(b.off_mhz()) < p.off_target()
    parked(b)
    assert b.act > I0 + 0.05
    assert any(n.startswith("parked as by hand: the current ") for n in rec.notes), rec.notes


def test_parked_far_from_its_target_it_is_parked_again_there():
    """Its reset begins where the piezo was 4 V ago: walked onto the target from there, the currents its mode holds over
    are not quite the same. Parked again, on target."""
    b, lock = near_bench(seed=44)
    p = free(b, opt_v=V0 - 4.0)
    sinks(b)
    b, rec, r = recover(b.laser, b.target, p, bench=b)
    assert r.state == "done", r.error
    assert abs(b.off_mhz()) < p.off_target() and rec.reparked >= 1
    parked(b)
    assert any("parked again here, as by hand" in n for n in rec.notes), rec.notes


def test_one_odd_step_does_not_say_how_its_current_tunes_it():
    """Its current's first step in a recovery can fall where it runs on two modes and is read anywhere between: its
    slope is not taken from that (a neighbour of its right mode's then passed for it)."""
    rec = Recenter(HopParams(enabled=True, i_nom=I0), I0, V0, I0 - 1, I0 + 1, V0 - 5, V0 + 5)
    rec.learn_slope(-0.1, 625.0)
    assert rec.slope == 0.0
    rec.learn_slope(-0.1, 25.0)
    rec.learn_slope(-0.1, 27.0)
    assert rec.slope == pytest.approx(-270.0)
    for seed in (65, 94):  # (two of the trials' lasers it happened to)
        o = trials.recover(trials.make_case("near", seed))
        assert o.on_target and o.right, (seed, o.summary)


def test_where_coming_down_did_not_catch_it_it_is_not_taken_over_the_top_of_its_mode():
    """Caught 30 V away, for coming down at the target did not catch it, and walked back onto the target: parked there
    again, but its current goes up no further than its sweep is clean. Over the top, it would not come back."""
    for seed in (50, 73, 163):
        o = trials.recover(trials.make_case("near", seed))
        notes = "\n".join(o.notes)
        assert "not from above its mode" in notes and "it did not come back onto the right mode" not in notes
        assert o.on_target and o.right and o.second < 0.01, (seed, o.summary)


def test_walked_to_the_low_end_of_its_mode_it_is_brought_up_to_its_top():
    """...walked back, its current trimmed up on the way only until its SHG peak would just do, it is at the low end of
    its mode, some of its power in a second one: the end not to be left at."""
    case = trials.make_case("near", 155, step=0.02, reset_slow=0.1, i_below=2.0)
    o = trials.recover(case)
    rig = case.rig
    assert o.on_target and o.right and o.second < 0.01, o.summary
    m, i = rig.laser.m, rig.act
    while rig.laser.m == m:  # (how far down it is to its hop)
        i -= 0.02
        rig.laser.lase(rig.V, i)
    assert rig.act - i > 1.0


def test_its_feedforward_switched_off_the_recovery_moves_its_current_along_as_it_tunes_it(monkeypatch):
    """Its DLC pro's feedforward is off while this program recovers it (Engine._take_ff; its factor told: ff): the piezo
    walked onto the target, the current goes along by the factor, as the feedforward is for: which currents its mode
    holds over goes with its frequency."""
    def left(self):  # (its walk alone: the last of its current, as by hand, left out)
        return True
        yield

    monkeypatch.setattr(Recenter, "tap_top", left)
    ends = {}
    for ff in (0.0, -0.1):
        b, lock = near_bench(seed=44)
        p = free(b, opt_v=V0 - 0.3)  # (not far enough to be parked again there)
        sinks(b)
        i_lo, i_hi, i_top = p.i_nom - p.i_below, p.i_nom + p.i_window, p.i_nom + p.jump_max
        rec = Recenter(p, b.I, b.V, i_lo, i_hi, V0 - 25, V0 + 25, i_top=i_top, ff=ff)
        r = b.run(rec)
        assert r.state == "done" and b.laser.m == 0, r.error
        w = [x for x in b.dlc.log if x[0].endswith((CURRENT, OFFSET))]
        walk = [v for n, v in w if n.endswith(OFFSET)]
        ends[ff] = b.act - rec.caught[1], b.V - rec.caught[0], walk
        assert any("feedforward" in n and "switched off by this program" in n for n in rec.notes) == bool(ff)
    (i0, v0, _), (i1, v1, _) = ends[0.0], ends[-0.1]
    assert v0 > 0.3 and v1 > 0.3 and i1 - i0 == pytest.approx(-0.1 * v1, abs=0.011)


# ------------------------------------------------- which mode, and which way
def test_a_jump_between_its_chips_modes_is_not_the_spacing_of_its_cavitys():
    """The 739 nm master went thousands of GHz coming down from the top of its window; learned as its spacing, anywhere
    within 1.8 THz was its right mode, and no hop to the next one was seen as one."""
    d = modehop.HopParams(enabled=True, i_nom=I0, spacing=SPACING).to_dict()
    assert modehop.HopParams.from_dict(d).spacing == 0.0  # (settings kept from before)
    assert modehop.HopParams.from_dict({**d, "spacing": 3550.0}).spacing == 3550.0
    rec = Recenter(HopParams.from_dict({**d, "spacing": 0.0}), I0, V0, I0 - 1, I0 + 1, V0 - 5, V0 + 5)
    rec.hop_seen(0.0, 6.35e6)
    assert not rec.hops and rec.spacing_now() == Recenter.SPACING_GUESS
    rec.hop_seen(0.0, 4100.0)
    assert rec.hops == [4100.0] and rec.spacing_now() == 4100.0
    assert Recenter.hop_size(20e3) == modehop.HOP_MOST and Recenter.hop_size(2200.0) == pytest.approx(880.0)


def test_the_way_it_moves_off_a_place_that_did_not_hold_goes_by_which_end_of_its_mode_it_left():
    """Off the low end a laser goes up in frequency, off the top end down (or nowhere: two modes): up with its current
    in the first case, whatever helped the last time; down in the others."""
    p = HopParams(enabled=True, i_nom=I0, shg=True, spacing=2200.0)
    for e0, way in ((6.35e6, 1), (2200.0, 1), (-2200.0, -1), (0.0, -1), (math.nan, -1)):
        rec = Recenter(p, I0, V0, I0 - 1, I0 + 1, V0 - 5, V0 + 5)
        rec.e0 = e0
        assert rec.shift_way() == way, e0


# ------------------------------------------------------- what went wrong then
def test_between_two_of_its_modes_it_is_not_taken_for_not_lasing():
    """Its light broad, the wavemeter reads nothing and the SHG sweep is flat, but its seed power is as ever: on the way
    down it is on one mode again a step further. (Taken for not lasing, its current was jumped 2 mA up, and the current
    it had been at made a floor it was never let under again: above its mode.)"""
    b, lock = near_bench(seed=41, collapse=True)
    p = free(b)
    ran = sinks(b)
    broad_between_modes(b)
    i_lo = p.i_nom - p.i_below
    rec, r = from_where_it_ran(b, p, (V0, ran))
    assert r.state == "done", r.error
    points = r.result.record["reset"][0]["points"]
    assert any(e is None for _, e, *_ in points), points  # (it went through there)
    assert rec.panics == 0 and rec.mA(rec.i_lo) == pytest.approx(i_lo)
    assert b.laser.m == 0 and b.single_mode() and abs(b.off_mhz()) < p.off_target()


def test_not_lasing_with_its_seed_photodiode_fooled_it_is_found_out_all_the_same():
    """Not lasing, a laser may send as much broadband light: its seed power as usual, nothing for the wavemeter to read,
    the SHG sweep flat, all the way down. Then it is taken for what it is, and brought back."""
    b, lock = near_bench(seed=41, i_stop=I0 - 1.0, i_start=I0 + 3.5)
    p = free(b)
    b.laser.ase = 0.97
    b.laser.stop()
    rec, r = from_where_it_ran(b, p, (V0, I0))
    assert b.laser.lasing and rec.panics == 1, rec.notes
    assert any("and its SHG sweep flat: it does not lase, though its seed power is as usual" in n for n in rec.notes)
    assert r.state == "done", r.error
    parked(b)  # (and its current, back down from up there, as by hand)


@pytest.mark.parametrize("how", ["dark", "hops"])
def test_its_light_lost_as_its_current_is_eased_it_is_not_relocked(how, monkeypatch):
    """Its SHG cavity locked, its current is eased down a little to see whether its signal rises; that lost it (0.002 V
    left of 0.21), and it was handed back as relocked. Now it is caught again, or it is said that it failed. (With
    probe: as it comes, it is not eased down any more, but up first, and not at all where its sweep has just said where
    to leave it.)"""
    b, lock = near_bench(seed=41)
    p = HopParams.from_dict({**free(b, opt_shg=b.shg_usual / 0.93).to_dict(), "probe": True})  # (its signal a little
    ran = sinks(b)  # low: eased, to see)
    rising, lost = Recenter.rising, []

    def loses(self, big, level=None):
        if not lost:
            lost.append(b.act)
            yield from self.fine_to(self.I - 0.004)
            if how == "dark":  # (its SHG lock gone, and it hopped)
                b.dlc.params["laser1:nlo:shg:lock:lock-enabled"] = False
            b.laser.nudge(-2.3)
            b.laser.lase(b.V, b.act)
        return (yield from rising(self, big, level))

    monkeypatch.setattr(Recenter, "rising", loses)
    rec, r = from_where_it_ran(b, p, (V0, ran))
    assert lost
    not_taken_for_relocked(b, lock, p, rec, r)


def not_taken_for_relocked(b, lock, p, rec, r):
    if r.state == "done":
        assert abs(b.off_mhz()) < p.off_target() and b.single_mode() and lock._intra_now() > 0.8 * b.shg_usual
    assert any("its light went as the current was eased off the top of its mode" in n or "it hopped meanwhile" in n
               for n in rec.notes), rec.notes


@pytest.mark.parametrize("how", ["dark", "hops"])
def test_its_light_lost_as_its_current_goes_up_a_little_to_see_it_is_not_relocked(how, monkeypatch):
    """The same as it comes: a laser still on its mode, its SHG cavity relocked, its signal low. Its current goes up
    first; if that loses it, it is caught again, or it is said that it failed."""
    b, lock = near_bench(seed=41)
    p = free(b, opt_shg=b.shg_usual / 0.93, shg_lock=b.shg_usual / 0.93)
    b.dlc.params["laser1:nlo:shg:lock:lock-enabled"] = False
    look, at = Recenter.shg_look, []

    def loses(self):
        at.append(self.I)
        if len(at) == 2:
            if how == "dark":
                b.dlc.params["laser1:nlo:shg:lock:lock-enabled"] = False
            b.laser.nudge(-2.3)
            b.laser.lase(b.V, b.act)
        return (yield from look(self))

    monkeypatch.setattr(Recenter, "shg_look", loses)
    b, rec, r = recover(b.laser, b.target, p, bench=b, quick=True)
    assert at[1] == pytest.approx(at[0] + Recenter.PUSH * rec.p.tap)
    not_taken_for_relocked(b, lock, p, rec, r)
