"""The recovery as it comes (HopParams.probe off): gently. A laser back on its right mode, single-mode and on target
is left as it is: its current is not parked at the top end of its mode, its margins are not tested by stepping its
current, an SHG peak that one sweep reads low is not trimmed for, and an SHG cavity locked with most of the
optimum's signal is handed back. The piezo is walked onto the target in moves that get smaller towards the end. A
reset goes back to the current it ran at where it was last on target, as its piezo does. And a keeping probes no
further than its laser has taught it. With probe, all is as it was (test_modehop.py runs so)."""
import pytest

from test_modehop import (HopParams, I0, V0, Bench, check_safety, hopped_laser, optimum, recover, stuck_bench)

from wmlock import modehop
from wmlock.keep import ModeWatch
from wmlock.modehop import Recenter

CURRENT, OFFSET = "dl:cc:current-set", "scan:offset"


def gently(p: HopParams, **more) -> HopParams:
    """The same settings, as they come: its mode's edges not looked for."""
    return HopParams.from_dict({**p.to_dict(), "probe": False, **more})


def test_as_it_comes_its_modes_edges_are_not_looked_for():
    assert modehop.HopParams().probe is False and modehop.HopParams().keep_probe == 0.0
    assert modehop.HopParams.from_dict({"enabled": True, "margin": 0.5}).probe is False  # (settings kept from before)


def test_back_on_its_right_mode_by_a_reset_it_is_left_there_not_parked_at_the_top_end_of_its_mode():
    """The reset lands it on its right mode, its SHG peak as the optimum's: relocked there. With probe, as before, its
    current went on up to where its SHG peak fell (here the top of its window, 0.7 mA further)."""
    b, lock = stuck_bench()
    b, rec, r = recover(b.laser, b.target, gently(optimum(b, kv=400.0, i_window=0.7)), cavity=True, bench=b)
    assert r.state == "done", r.error
    assert b.laser.m == 0 and lock.locked() and abs(b.off_mhz()) < 1 and b.single_mode()
    assert rec.resets_done == 1 and rec.tries == 0 and rec.topped is None
    assert b.act == pytest.approx(I0, abs=1e-6)  # (where the reset left it: the optimum's current)
    assert r.result.summary.startswith("relocked, back on its right mode by a reset (the piezo to 70.00 V, the current "
                                       "up 3 mA and down to 150.00 mA), the piezo 70.00 → "), r.result.summary
    assert not any("parked the current high" in n or "top end" in n for n in rec.notes)
    assert max(b.writes(CURRENT)) == pytest.approx(I0 + 3.0)  # (the reset's own way up, nothing else above nominal)
    after = b.writes(CURRENT)[b.writes(CURRENT).index(max(b.writes(CURRENT))):]
    assert min(after) == pytest.approx(I0, abs=1e-6)  # (down to nominal, and no further)


QUALITY = Recenter.quality
LOW = (0.7, 0.65, 0.8, 0.7, 0.75, 0.62, 0.7, 0.66, 0.8, 0.7, 0.75, 0.62)


def low_reads(monkeypatch, factors=LOW):
    """SHG sweeps whose peak reads low (its height, by these factors in turn; then as it is), their look (area, side
    peaks) as it is: a narrow peak sampled about a sample wide."""
    factors = list(factors)

    def read(self, why):
        q = yield from QUALITY(self, why)
        if q is not None and factors:
            self.q = q = q * factors.pop(0)
            walk = self.record.get("walk")
            if walk:
                walk[-1][3] = self.fair(q)
        return q

    monkeypatch.setattr(Recenter, "quality", read)


def test_a_peak_one_sweep_reads_low_is_not_trimmed_for_its_sweep_single_mode(monkeypatch):
    """The lab's 739 nm laser, December: on its right mode after the reset, its sweeps single-mode by their look, their
    peak read 0.61 to 1.04 of the optimum's in one place. Each look under 0.9 had the current trimmed a step (a
    hundred trims in three days), walking it off its mode. Now a sweep that looks single-mode (the laser's
    single-mode look known) is taken at its word: nothing is trimmed, and it is relocked where the reset left it.
    With probe, as before: trimmed for, or caught again."""
    b, lock = stuck_bench(ff=-0.145)
    b, rec, r = recover(b.laser, b.target, optimum(b, kv=400.0, i_window=0.7), cavity=True, bench=b)
    look = {k: r.result.learned[k] for k in ("shg_area", "shg_side", "shg_n")}  # (a recovery of it learns its look)
    assert look["shg_area"] > 0
    for probe in (False, True):
        b, lock = stuck_bench(ff=-0.145)
        p = gently(optimum(b, kv=400.0, i_window=0.7, opt_v=V0 - 2.4, **look), probe=probe)
        low_reads(monkeypatch)
        b, rec, r = recover(b.laser, b.target, p, cavity=True, bench=b)
        chased = (any("its SHG peak back up" in n or "would not come back" in n or "caught again" in n
                      for n in rec.notes) or rec.resets_done > 1 or rec.tries > 0)
        if probe:
            assert chased
            continue
        assert r.state == "done", r.error
        assert b.laser.m == 0 and lock.locked() and abs(b.off_mhz()) < 1 and b.single_mode()
        assert rec.resets_done == 1 and not chased, rec.notes
        w = b.writes(CURRENT)
        top = w.index(max(w))
        assert w[top:] == sorted(w[top:], reverse=True)  # (the reset's way down the last of its current: not trimmed)


def test_its_shg_cavity_locked_with_most_of_the_optimums_signal_is_handed_back_not_caught_again():
    """5 December, 23:42: on its right mode, on target, its SHG cavity locked 9 s after the hop, its signal 0.88 of an
    optimum taken two days before: thrown away for being under 0.9, and ten minutes of goes later, no recovery. Now:
    handed back as it is, and said."""
    b, lock = stuck_bench()
    b, rec, r = recover(b.laser, b.target, optimum(b, kv=400.0, i_window=0.7), cavity=True, bench=b)
    look = {k: r.result.learned[k] for k in ("shg_area", "shg_side", "shg_n")}  # (its single-mode look, learned)
    b, lock = stuck_bench()
    p = gently(optimum(b, kv=400.0, i_window=0.7, opt_shg=b.shg_usual / 0.85, **look))
    b, rec, r = recover(b.laser, b.target, p, cavity=True, bench=b)
    assert r.state == "done", r.error
    assert b.laser.m == 0 and lock.locked() and abs(b.off_mhz()) < 1 and b.single_mode()
    assert rec.resets_done == 1 and rec.tries == 0
    assert any("0.85 of the optimum's (short of 0.9: handed back as it is" in n for n in rec.notes), rec.notes
    assert not any("caught again" in n or "its SHG peak back up" in n for n in rec.notes)
    # under three quarters of it, it is not handed back so
    b, lock = stuck_bench()
    p = gently(optimum(b, kv=400.0, i_window=0.7, opt_shg=b.shg_usual / 0.6, **look))
    b, rec, r = recover(b.laser, b.target, p, cavity=True, bench=b)
    assert not any("handed back as it is" in n for n in rec.notes)


def test_the_reset_goes_back_to_the_current_it_ran_at_where_it_was_last_on_target():
    """Its optimum was taken at 150.00 mA; it ran on target 0.2 mA below of late (its keepings, its trims, moved
    it). The reset comes down to that, at the piezo voltage it ran at there: where its mode was; not to the optimum's
    current at that piezo voltage (on Sirius, 0.3 mA off its mode's best: its SHG peak 0.69 of the optimum's)."""
    b, lock = stuck_bench()
    p = gently(optimum(b, kv=400.0, i_window=0.7, shg_lock=b.shg_usual))
    i_lo, i_hi, i_top = p.i_nom - p.i_below, p.i_nom + p.i_window, p.i_nom + p.jump_max
    rec = Recenter(p, b.I, b.V, i_lo, i_hi, V0 - 25, V0 + 25, cavity=True, i_top=i_top, ref=(V0, I0 - 0.2))
    r = b.run(rec)
    check_safety(b, i_lo, i_top, p)
    reset = r.result.record["reset"][0]
    assert reset["v"] == pytest.approx(V0) and reset["points"][-1][0] == pytest.approx(I0 - 0.2, abs=1e-6)
    assert reset["points"][0][0] == pytest.approx(I0 - 0.2 + 2.0, abs=1e-6)  # (3 mA above it, down a mA at a time)


def test_the_piezo_is_walked_onto_the_target_in_moves_that_get_smaller_towards_the_end():
    """As by hand: far from the target, moves of two walk steps; then a part of what is left each time, and the last
    of it whole. With probe, a walk step each."""
    b, lock = stuck_bench(ff=-0.145)
    p = gently(optimum(b, kv=400.0, i_window=0.7, opt_v=V0 - 2.4))
    b, rec, r = recover(b.laser, b.target, p, cavity=True, bench=b)
    assert r.state == "done" and b.laser.m == 0 and lock.locked() and abs(b.off_mhz()) < 1, r.error
    vs = b.writes(OFFSET)
    vs = vs[vs.index(min(vs)):]  # (from the reset on: the optimum's piezo voltage)
    assert vs[0] == pytest.approx(V0 - 2.4)
    walk = [round(y - x, 4) for x, y in zip(vs, vs[1:]) if y - x > 1e-3]
    far = Recenter.WALK_FAR * p.walk_step
    assert walk[0] == pytest.approx(far) and max(walk) <= far + 1e-6
    assert walk == sorted(walk, reverse=True) and walk[-1] < 0.25 * p.walk_step  # (smaller and smaller)
    assert len(walk) <= 2.4 / p.walk_step + 2  # (and no more of them than a walk step each would have been)


def test_the_margins_are_not_tested_by_stepping_the_current():
    """The map parks it in the middle of the best mode it mapped, and tunes the piezo onto the target: done. Its
    current is not stepped half a mA either way to see whether it hops (a narrow mode does, and does not come
    back). With probe it is, as before."""
    laser, target = hopped_laser()
    p = modehop.HopParams(enabled=True, i_nom=I0, i_below=2.0)
    b, rec, r = recover(laser, target, p, quick=False)
    assert r.state == "done" and laser.m == 0 and abs(b.off_mhz()) < 5 and b.margin() > 0.4, r.error
    w = b.writes(CURRENT)
    assert abs(w[-1] - b.I) < 1e-9 and not any("hop within" in n for n in rec.notes)
    assert w[-5:] in (sorted(w[-5:]), sorted(w[-5:], reverse=True))  # (come to, a step at a time, and left there)
    laser, target = hopped_laser()
    b2, rec2, r2 = recover(laser, target, modehop.HopParams(enabled=True, i_nom=I0, i_below=2.0, probe=True),
                           quick=False)
    w2 = b2.writes(CURRENT)
    assert r2.state == "done" and w2[-5:] not in (sorted(w2[-5:]), sorted(w2[-5:], reverse=True))  # (stepped about)
    assert max(w2[-6:]) - min(w2[-6:]) > 0.4  # (a quarter of a mA either way of where it is, at the least)


# ------------------------------------------------------------------- keeping
def test_a_keeping_that_lost_its_signal_is_not_tried_again_for_an_hour_then_two():
    w = ModeWatch()
    w.kept(100.0, False, lost=True)
    assert w.next == pytest.approx(100.0 + ModeWatch.LOST) and w.alarm(200.0, 0.02) is None
    w.kept(5000.0, False, lost=True)
    assert w.next == pytest.approx(5000.0 + 2 * ModeWatch.LOST)
    for _ in range(8):
        w.kept(0.0, False, lost=True)
    assert w.wait == ModeWatch.LOST_MAX
    w.kept(0.0, True, way=1)  # (mended since: as ever)
    assert w.wait == 0.0


def test_a_keeping_probes_no_further_than_its_laser_has_taught_it():
    """Sirius's mode is 0.02 mA wide where it runs; a keeping moved its current 0.05 mA either way to see which way
    its signal came back up, and lost its signal for it 30 times in three days. What a keeping finds is kept
    (HopParams.keep_probe): its mode narrow, that wide; lost moving the current, half as far."""
    from test_keep import keeping, only_the_current, shg_bench

    rig, locked, p, alarm = shg_bench(1, way=1, keep=True, keep_probe=0.01)
    r, rec = keeping(rig, p, alarm)
    assert rec.KEEP_PROBE == pytest.approx(0.01) and rec.KEEP_PROBES == (1,)
    w = only_the_current(rig)
    assert r.state == "done", r.error
    if not (rec.kept or {}).get("mended"):  # (so small a probe did not tell: put back, nothing further tried)
        assert max(abs(x - I0) for x in w) <= 0.01 + 1e-9
    rig, locked, p, alarm = shg_bench(1, way=1, keep=True)
    r, rec = keeping(rig, p, alarm)
    assert rec.KEEP_PROBE == pytest.approx(Recenter.KEEP_PROBE)  # (nothing learned yet: as it comes)
    rig, locked, p, alarm = shg_bench(1, way=1, keep=True, probe=True)
    r, rec = keeping(rig, p, alarm)
    assert rec.KEEP_PROBES == Recenter.KEEP_PROBES  # (with probe: twice and four times as far, as before)


def test_a_keeping_that_loses_it_moving_the_current_has_the_next_ones_go_half_as_far():
    from test_keep import keeping, shg_bench

    rig, locked, p, alarm = shg_bench(1, way=1, keep=True)
    laser, state = rig.laser, {"n": 0}

    def also(t, e):  # (on the way, its mode gives way: it hops, its cavity lock catches another peak)
        state["n"] += 1
        if state["n"] == 30:
            laser.nudge(-2.0 * laser.fsr / 3)
            locked.frequency(0.0)
        return None

    rig.also = also
    r, rec = keeping(rig, p, alarm)
    assert r.state == "failed" and rec.keep_lost
    assert rec.learned["keep_probe"] == pytest.approx(0.5 * Recenter.KEEP_PROBE)
    rig, locked, p, alarm = shg_bench(1, way=1, keep=True)
    locked.knock(30.0)  # (not locked before anything was moved: not the keeping's doing)
    r, rec = keeping(rig, p, alarm)
    assert r.state == "failed" and not rec.keep_lost and "keep_probe" not in rec.learned


def test_bench_is_the_tests_own():
    assert Bench is not None  # (test_modehop's bench: its lasers, its fake DLC pro)
