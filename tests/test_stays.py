"""A place where it did not hold is not gone back to. Back on its right mode and on target a laser is left as it is
(test_gentle.py), so what tells whether a place holds is how long it stays there: its recoveries keep that
(modehop.Stays), and one that finds it where it hopped from again within minutes moves its current along its mode, its
piezo keeping it on target (Recenter.shift_off): another pair of current and piezo for the same wavelength, chosen by
which of its stays were longer. The lab's 493 nm laser, 13 December: put back at 66.57 mA, 54.47 V ten times in four
minutes, to hop again from there ten seconds later each time."""
import time

import pytest

from conftest import wait_for
from test_engine import hop_engine, quiet_demo  # noqa: F401 (a fixture)
from test_modehop import I0, V0, Bench, HopParams, hopped_laser

from wmlock.modehop import Recenter, Stays
from wmlock.sim import ECDL

LO, HI = 140.0, 160.0


def stays(*gone, at=None) -> Stays:
    """Its stays so far: (set mA, s it stayed) each, the piezo the same for all (soft 0: the current is the place)."""
    st = Stays()
    for i, held in gone:
        st.settled(0.0, i, V0)
        st.left(held)
    if at is not None:
        st.settled(0.0, at, V0)
    return st


def nxt(st: Stays, here: float, way: int = -1, step: float = 0.1, first: float = 0.0, lo=LO, hi=HI):
    return st.next(here, 0.0, step, way, lo, hi, first)


# ------------------------------------------------------------- what it keeps
def test_a_place_it_hopped_from_within_minutes_did_not_hold_and_one_it_stayed_at_did():
    st = Stays()
    assert st.left(5.0) is None and st.gone == []          # (no telling where it was left)
    st.settled(100.0, 150.0, 70.0)
    assert st.left(112.0) == pytest.approx(12.0) and st.gone == [[150.0, 70.0, pytest.approx(12.0)]]
    assert st.at is None and st.left(113.0) is None        # (once: a hop has it left)
    st.settled(120.0, 149.9, 69.9)
    assert st.left(130.0, where=(149.88, 69.95)) == pytest.approx(10.0)  # (its lock had moved it since: there)
    assert st.gone[-1][:2] == [149.88, 69.95]
    st.settled(140.0, 150.1, 70.1)
    assert st.left(140.0 + Stays.HELD_S) == pytest.approx(Stays.HELD_S) and st.gone == []  # (it held: another time)


def test_it_keeps_the_latest_few_places_only():
    st = Stays()
    for k in range(Stays.MOST + 5):
        st.settled(0.0, 150.0 + k, 70.0)
        st.left(1.0)
    assert len(st.gone) == Stays.MOST and st.gone[-1][0] == 150.0 + Stays.MOST + 4


def test_once_it_has_stayed_long_enough_what_did_not_hold_is_forgotten_and_how_far_it_was_moved_is_said_once():
    st = stays((150.0, 10.0))
    st.settled(1000.0, 149.9, 69.9, lean=-0.1)
    assert st.held(1000.0 + Stays.HELD_S - 1.0) is None and st.gone
    assert st.held(1000.0 + Stays.HELD_S) == pytest.approx(-0.1) and st.gone == []
    assert st.held(1000.0 + 2 * Stays.HELD_S) is None      # (said already)
    st.away()
    assert st.held(1e6) is None


def test_a_place_is_its_current_less_what_its_piezo_moves_it_by():
    """Its piezo following a drift, this program moving its current along (soft mA/V), leaves it where it was: one
    place, not two."""
    st = Stays()
    for v in (70.0, 71.0):
        st.settled(0.0, 150.0 - 0.6 * (v - 70.0), v)
        st.left(10.0 + v)
    assert len(st.places(-0.6, 0.1)) == 1 and st.places(-0.6, 0.1)[0][1] == pytest.approx(80.0)  # (its shortest)
    assert len(st.places(0.0, 0.1)) == 2                   # (a feedforward its DLC pro does: two)
    assert st.first(-0.6) == pytest.approx(150.0 + 0.6 * 70.0)


# ------------------------------------------------------------ where next
def test_nothing_that_did_not_hold_near_here_and_it_is_left_where_it_is():
    assert nxt(Stays(), 150.0) is None
    assert nxt(stays((150.0, 10.0)), 150.3) is None        # (somewhere new as it is)
    assert nxt(stays((150.0, 10.0)), 150.04) == pytest.approx(149.9)


def test_the_first_move_is_a_step_the_way_it_is_told_or_as_last_time_one_was_found_that_held():
    st = stays((150.0, 10.0))
    assert nxt(st, 150.0, way=-1) == pytest.approx(149.9)
    assert nxt(st, 150.0, way=+1) == pytest.approx(150.1)
    assert nxt(st, 150.0, way=-1, first=+0.25) == pytest.approx(150.25)   # (HopParams.lean)
    assert nxt(st, 150.0, way=-1, first=+0.02) == pytest.approx(149.9)    # (too little to be another place)
    assert nxt(st, 150.0, way=-1, first=+3.0) == pytest.approx(150.0 + Stays.FAR * 0.1)
    assert nxt(st, 150.0, way=-1, lo=149.97) == pytest.approx(150.1)      # (its window ends: the other way)
    assert nxt(st, 150.0, way=-1, lo=149.95) == pytest.approx(149.95)     # (half a step is another place)
    assert nxt(st, 150.0, way=-1, step=0.02) == pytest.approx(149.98)     # (a laser of small steps)


def test_it_goes_on_the_way_its_stays_get_longer_and_turns_round_where_they_get_shorter():
    assert nxt(stays((150.0, 10.0), (149.9, 40.0)), 149.9) == pytest.approx(149.8)   # longer: on
    assert nxt(stays((150.0, 10.0), (149.9, 4.0)), 149.9) == pytest.approx(150.1)    # shorter: the other side
    assert nxt(stays((150.0, 10.0), (149.9, 4.0), (150.1, 40.0)), 150.1) == pytest.approx(150.2)
    # a better place between two that did not hold as long: half way to the one of them that stayed longer
    st = stays((150.0, 10.0), (149.9, 4.0), (150.1, 40.0), (150.2, 3.0))
    assert nxt(st, 150.2) == pytest.approx(150.05)
    # ...with that tried too, half way to the other; and then nothing is left that is not within half a step of a
    # place tried: back to the best of them, and left there
    st = stays((150.0, 10.0), (149.9, 4.0), (150.1, 40.0), (150.2, 3.0), (150.05, 20.0))
    assert nxt(st, 150.05) == pytest.approx(150.15)
    st = stays((150.0, 10.0), (149.9, 4.0), (150.1, 40.0), (150.2, 3.0), (150.05, 20.0), (150.15, 5.0))
    assert nxt(st, 150.15) == pytest.approx(150.1)
    assert nxt(st, 150.1) is None                          # (there already: left)


def test_it_goes_no_further_than_a_few_steps_from_where_it_first_did_not_hold():
    gone = [(150.0 - 0.1 * k, 10.0 * (k + 1)) for k in range(int(Stays.FAR) + 1)]  # (each longer than the last)
    st = stays(*gone)
    assert nxt(st, gone[-1][0]) == pytest.approx(149.65)   # (FAR steps down already: not on, between its best two)


def test_where_it_hopped_on_the_way_counts_as_a_place_that_did_not_hold_at_all():
    st = stays((150.0, 10.0))
    st.edge(149.93, V0)                                    # (moved down, it hopped there)
    assert st.places(0.0, 0.1)[-1] == (149.93, 0.0)
    assert nxt(st, 150.0, way=-1) == pytest.approx(150.1)  # (not that way again: the other)


# ------------------------------------------------------------ the recovery
def gently(**more) -> HopParams:
    return HopParams.from_dict({**HopParams(enabled=True, i_nom=I0, i_below=2.0).to_dict(), "probe": False, **more})


def recover(st, p=None, laser=None, target=None, current=I0, offset=V0, quick=True):
    if laser is None:
        laser, target = hopped_laser()
    p = p or gently()
    b = Bench(laser, target, current=current, offset=offset)
    rec = Recenter(p, b.I, b.V, p.i_nom - p.i_below, p.i_nom + p.i_window, b.V - p.v_window, b.V + p.v_window,
                   quick=quick, stays=st)
    return b, rec, b.run(rec)


def test_left_where_it_hopped_from_again_ten_seconds_later_it_is_moved_along_its_mode_on_target():
    """The same hop, recovered four times. Where the first left it, it hopped again after 10 s: the second moves it a
    step down from there, its piezo with it (on target, on its mode). There it stayed 4 s only: the third, a step up
    from the first. There, a minute: the fourth, a step further up. Each time another pair of current and piezo for
    the same wavelength; never the same place twice."""
    st = Stays()
    b, rec, r = recover(st)
    assert r.state == "done" and rec.shifted is None and "moved along its mode" not in r.result.summary
    i1, v1 = rec.I, rec.V
    seen = [(i1, v1)]
    for held, want in ((10.0, i1 - 0.1), (4.0, i1 + 0.1), (60.0, i1 + 0.2)):
        st.settled(0.0, *seen[-1])
        st.left(held)
        b, rec, r = recover(st)
        assert r.state == "done", r.error
        assert b.laser.m == 0 and abs(b.off_mhz()) < 25 and b.single_mode()
        assert rec.I == pytest.approx(want, abs=1e-6)
        # (found again where the first left it each time: the same hop, the same way back; 10 s it had stayed there)
        assert rec.shifted["held"] == pytest.approx(10.0) and rec.shifted["lean"] == pytest.approx(want - i1, abs=1e-6)
        assert r.result.record["shift"] == rec.shifted
        # (its piezo with it, by what its current tunes it over what its piezo does: its wavelength as it was)
        assert rec.V - v1 == pytest.approx(-b.laser.ki / b.laser.kv * (rec.I - i1), abs=0.03)
        assert "it had hopped again from there after 10 s, so moved along its mode" in r.result.summary
        assert any("not left there again" in n for n in rec.notes)
        writes = [i1] + [x for x in b.writes("dl:cc:current-set") if abs(x - i1) < 0.35]
        assert all(abs(a - c) <= 0.1 + 1e-9 for a, c in zip(writes[-3:], writes[-2:]))  # (a step at a time)
        seen.append((rec.I, rec.V))
    assert len({round(i, 3) for i, _ in seen}) == 4


def test_what_found_a_place_that_held_the_last_time_is_what_is_tried_first():
    st = Stays()
    b, rec, r = recover(st)
    i1 = rec.I
    st.settled(0.0, rec.I, rec.V)
    st.left(10.0)
    b, rec, r = recover(st, gently(lean=0.25))
    assert r.state == "done" and rec.I == pytest.approx(i1 + 0.25, abs=1e-6) and abs(b.off_mhz()) < 25
    assert rec.shifted["lean"] == pytest.approx(0.25, abs=1e-6)


def test_somewhere_else_than_where_it_did_not_hold_it_is_left_as_it_is():
    st = stays((I0 - 1.0, 10.0))
    b, rec, r = recover(st)
    assert r.state == "done" and rec.shifted is None and rec.shifts == 0
    assert not any("not left there again" in n for n in rec.notes)


def near_its_edge(dv=0.2):
    """A laser on target 1.7 mA up its mode (which ends 2.06 mA up), its piezo a little off: the piezo alone brings
    it back (the quick way), where it is."""
    laser = ECDL(400.0, seed=1, multimode=0.0)
    target = laser.freq(V0, I0 + 1.7)
    assert laser.m == 0
    laser.freq(V0 + dv, I0 + 1.7)
    return laser, target


def test_hopping_on_the_way_it_is_found_again_and_that_way_is_not_gone_again():
    """Moved up along its mode (as it was told: what held last time), it hops 0.36 mA on, where its mode ends. That
    is kept as no place to be either; it is found again (the map's way, from there) and left on target."""
    laser, target = near_its_edge()
    p = gently(i_nom=I0 + 1.7, i_window=2.0, lean=0.4)
    st = Stays()
    b, rec, r = recover(st, p, laser, target, current=I0 + 1.7, offset=V0 + 0.2)
    assert r.state == "done" and rec.shifted is None and rec.I == pytest.approx(I0 + 1.7)  # (the piezo alone)
    st.settled(0.0, rec.I, rec.V)
    st.left(10.0)
    laser, target = near_its_edge()
    b, rec, r = recover(st, p, laser, target, current=I0 + 1.7, offset=V0 + 0.2)
    assert r.state == "done", r.error
    assert abs(b.off_mhz()) < 25 and b.single_mode()
    assert rec.shifts >= 1
    assert any("it hopped: no place to be either; found again" in n for n in rec.notes), rec.notes
    assert [g[2] for g in st.gone] == [10.0, 0.0] and I0 + 1.7 < st.gone[1][0] <= I0 + 2.1 + 1e-6
    # the next time it is found there: the other way (down), not into that edge again
    assert st.next(I0 + 1.7, 0.0, 0.1, +1, LO, HI, 0.4) == pytest.approx(I0 + 1.6)


def test_with_no_stays_kept_nothing_is_moved():
    """An upkeep, a keeping (the engine gives them none: they are no recoveries), a Recenter run by itself."""
    laser = ECDL(400.0, seed=1)
    b = Bench(laser, laser.freq(V0, I0))
    rec = Recenter(gently(), b.I, b.V, I0 - 2.0, I0 + 2.0, V0 - 25.0, V0 + 25.0)
    assert yield_all(rec.shift_off()) is True and rec.shifts == 0
    rec = Recenter(gently(), b.I, b.V, I0 - 2.0, I0 + 2.0, V0 - 25.0, V0 + 25.0, stays=Stays())
    assert yield_all(rec.shift_off()) is True and rec.shifts == 0  # (nothing that did not hold)


def yield_all(gen):
    """A generator that asks for nothing: what it returns."""
    try:
        next(gen)
    except StopIteration as stop:
        return stop.value
    raise AssertionError("it asked for something")


def test_the_493_put_back_where_it_was_is_not_put_back_there_again():
    """13 December, as its map's model has the laser: the same hop, three times over, each ten seconds after the
    last recovery. By its model each recovery finds the same way back; the second and third do not leave it where
    the one before did: three places, a step apart, each on its right mode and on target."""
    pytest.importorskip("numpy")
    import test_modelhop as t  # (its lasers, as their maps' models have them; skipped without scipy)

    st, places = Stays(), []
    for go in range(3):
        bench, laser, p, (i_nom, v_nom, target) = t.hopped(t.blue(), 1)
        p.smooth = True
        rec = Recenter(p, i_nom, v_nom, i_nom - 1.0, i_nom + 2.0, v_nom - 25.0, v_nom + 25.0, ref=(v_nom, i_nom),
                       model=t.blue(), target=target, stays=st)
        r = bench.run(rec)
        assert r.state == "done", r.error
        assert abs((laser.freq(bench.V, bench.act) - target) * 1e6) < 25
        assert (rec.shifted is not None) == (go > 0)
        if go:
            assert "so moved along its mode" in r.result.summary and abs(rec.shifted["to"] - rec.shifted["from"]) > 0.09
        places.append((rec.place(), rec.V))
        st.settled(0.0, rec.I, rec.V)
        st.left(10.0)
    us = sorted(u for u, _ in places)
    assert us[1] - us[0] >= 0.1 - 1e-6 and us[2] - us[1] >= 0.1 - 1e-6
    assert len({round(v, 2) for _, v in places}) == 3      # (its piezo another each time: the same wavelength)


# -------------------------------------------------------------- the engine
def said_hopped(e, ch, why="jumped +6.000 GHz"):
    """Its guard says it hopped (the laser itself is fine: back on target where it was, as after a recovery that put
    it back there)."""
    with e.lock:
        e._start_recovery(ch, why)
    assert wait_for(lambda: ch.state == "on" and ch.runner is None, 30), ch.message
    assert wait_for(lambda: abs(ch.error_mhz) < 5, 5)


def test_the_engine_times_its_stays_and_its_next_recovery_leaves_it_elsewhere(quiet_demo):  # noqa: F811
    demo, dlc = quiet_demo, quiet_demo.dlcs[0]
    e, ch = hop_engine(demo, 1, dlc.key, 1, dict(enabled=True, step=0.2, max_per_hour=10))
    try:
        e.engage(1)
        assert wait_for(lambda: ch.state == "on" and ch.guard.armed and ch.hop.i_nom == 150.0, 5)
        assert ch.stays.at is None and ch.stays.gone == []
        said_hopped(e, ch)                                 # put back where it was: left there, timed from now
        i1 = ch.current_set
        assert ch.stays.at is not None and ch.stays.at[0] == pytest.approx(i1) and ch.stays.gone == []
        assert "moved along its mode" not in ch.note
        said_hopped(e, ch)                                 # again within seconds: that place did not hold
        assert len(ch.stays.gone) == 1 and ch.stays.gone[0][2] < 30.0
        i2 = ch.current_set
        assert abs(i2 - i1) == pytest.approx(0.2, abs=0.02), (i1, i2)  # a step along its mode, its piezo with it
        assert "it had hopped again from there after" in ch.note and "so moved along its mode" in ch.note
        assert demo.laser(1).ecdl.m == 0 and dlc.current(1) == pytest.approx(i2, abs=1e-3)
        said_hopped(e, ch)                                 # and again: neither of the two
        i3 = ch.current_set
        assert len(ch.stays.gone) == 2 and min(abs(i3 - i1), abs(i3 - i2)) >= 0.1 - 1e-6
        # by hand (Recenter now): nothing is said of where it was, and it is timed afresh
        e.recenter(1)
        assert wait_for(lambda: ch.state == "on" and ch.runner is None, 60), ch.message
        assert len(ch.stays.gone) == 2 and ch.stays.at is not None
        # there it stays: what did not hold is forgotten, and how far it was moved is kept for the next time
        assert ch.hop.lean == 0.0
        with e.lock:
            ch.stays.settled(time.monotonic(), ch.current_set, ch.offset, lean=i3 - i1)
            e._stayed(ch, time.monotonic() + Stays.HELD_S + 1.0)
        assert ch.stays.gone == [] and ch.hop.lean == pytest.approx(i3 - i1, abs=1e-3)
        assert e.to_config()["channels"]["1"]["hop"]["lean"] == ch.hop.lean
    finally:
        e.stop()


def test_a_hop_it_is_not_recovered_from_is_a_place_that_did_not_hold_all_the_same(quiet_demo):  # noqa: F811
    """Its recoveries of the hour used up (the 493 nm laser's ten), the hop is still what it was: when it is recovered
    next (by hand, an hour later), that place is known not to hold."""
    demo, dlc = quiet_demo, quiet_demo.dlcs[0]
    e, ch = hop_engine(demo, 1, dlc.key, 1, dict(enabled=True, step=0.2, max_per_hour=1))
    try:
        e.engage(1)
        assert wait_for(lambda: ch.state == "on" and ch.guard.armed, 5)
        said_hopped(e, ch)
        with e.lock:
            e._start_recovery(ch, "jumped +6.000 GHz")
        assert ch.state == "off" and "1 recoveries within the hour" in ch.message
        assert len(ch.stays.gone) == 1 and ch.stays.at is None
        e.set_setpoint(1, ch.setpoint_nm)                  # (a new target: what did not hold was for the old one)
        assert ch.stays.gone == []
    finally:
        e.stop()
