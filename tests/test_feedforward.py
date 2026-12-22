"""A DLC pro's feedforward from the piezo to the current (feedforward.py): read by this program, switched off while it
holds the laser or recovers it, and on again after."""
import json
import logging
import subprocess
import sys
import time

import pytest

from conftest import wait_for
from test_engine import detune, ff_adds_nothing, hop_engine, quiet_demo  # noqa: F401 (quiet_demo: a fixture)
from wmlock import feedforward, view
from wmlock.dlcpro import DecopError
from wmlock.engine import Engine
from wmlock.modehop import HopParams, perform
from wmlock.sim import CommandError, FakeDLCPro

ON, FACTOR, SET = "laser1:dl:cc:feedforward-enabled", "laser1:dl:cc:feedforward-factor", "laser1:dl:cc:current-set"
RATE = -0.6  # mA/V


@pytest.mark.parametrize("module", ["modehop", "feedforward", "engine"])
def test_each_of_its_modules_can_be_imported_first(module):
    """(modehop, relock and feedforward import each other.)"""
    subprocess.run([sys.executable, "-c", f"import wmlock.{module}"], check=True, timeout=60)


class Client:
    """A DLCPro's calls, on the fake one's parameters (no socket)."""

    def __init__(self, dlc):
        self.dlc = dlc

    def _get(self, name):
        got = self.dlc._execute(f"(param-ref '{name})")
        if got.startswith("Error"):
            raise DecopError(f"{name}: {got}")
        return got

    def get_float(self, name):
        return float(self._get(name))

    def get_bool(self, name):
        return self._get(name) == "#t"

    def set(self, name, value):
        from wmlock.dlcpro import encode

        got = self.dlc._execute(f"(param-set! '{name} {encode(value)})")
        if got != "0":
            raise DecopError(f"set {name}: {got}")


def moves_the_set_current(dlc, laser=1, factor=RATE):
    """Its feedforward on, moving its set current as its piezo moves, as Sirius's does."""
    dlc.params[f"laser{laser}:dl:cc:feedforward-enabled"] = True
    dlc.params[f"laser{laser}:dl:cc:feedforward-factor"] = factor
    dlc.ff_sets[laser] = True


def drift(laser, mhz, step=5.0, every=0.05):
    """Its cavity drifts by mhz, slowly enough for the lock to hold it."""
    for _ in range(round(abs(mhz) / step)):
        laser.walk += step if mhz > 0 else -step
        time.sleep(every)


def bench(ff=RATE, sets=True, offset=70.0, act_offset=0.0, ff_from=0.0):
    dlc = FakeDLCPro("SN", "bench", {1: {"current": 70.6, "offset": offset, "feedforward": ff, "ff_sets": sets,
                                         "act_offset": act_offset, "ff_from": ff_from}}, serve=False)
    return dlc, Client(dlc)


# ------------------------------------------------------------- the switch itself
def test_the_simulated_one_moves_the_set_current_as_the_records_have_it():
    """Sirius, the night of 21 December: its set current went with its piezo, -0.133 mA a volt; one written stayed."""
    dlc, c = bench(ff=-0.13)
    c.set("laser1:scan:offset", 71.8)
    assert dlc.params[SET] == pytest.approx(70.6 - 0.13 * 1.8) and dlc.current_act(1) == dlc.params[SET]
    c.set(SET, 70.6)
    assert dlc.current_act(1) == 70.6
    c.set(ON, False)
    c.set("laser1:scan:offset", 75.0)
    assert dlc.params[SET] == 70.6


def test_switched_off_the_current_stays_and_a_step_it_makes_is_put_back(monkeypatch):
    """One that moves the set current: switched off, nothing moves. One that adds to the measured current: that steps by
    what it added, and the set current puts it back, 0.2 mA a write at most; switched on again, the other way round."""
    monkeypatch.setattr(feedforward.time, "sleep", lambda s: None)
    dlc, c = bench()
    st = feedforward.read(c, 1, "dl:cc:current-set")
    assert st.works and st.factor == RATE and st.i == st.act == 70.6
    assert feedforward.switch(c, 1, "dl:cc:current-set", False) == (70.6, 70.6, "") and dlc.params[ON] is False
    assert dlc.written(SET) == []

    dlc, c = bench(sets=False, ff_from=70.45)  # (it adds +0.27 mA here)
    a = dlc.current_act(1)
    i, act, said = feedforward.switch(c, 1, "dl:cc:current-set", False)
    assert act == pytest.approx(a, abs=1e-5) and i == pytest.approx(70.87)
    assert said == "that moved its current -0.270 mA, put back"
    assert len(dlc.written(SET)) == 2 and max(abs(x - y) for x, y in zip([70.6, 70.735], dlc.written(SET))) <= 0.2
    i, act, said = feedforward.switch(c, 1, "dl:cc:current-set", True)
    assert act == pytest.approx(a, abs=1e-5) and i == pytest.approx(70.6) and "+0.270 mA, put back" in said


def test_what_moves_the_measured_current_by_itself_is_not_put_back(monkeypatch):
    """The fast output of an SLS PLL, or its DLC pro's own lock, acts on the current it runs at: that is not the
    switch's doing. (A trimmed slave let go had its set current moved by 0.025 mA for it.)"""
    t = [0.0]
    monkeypatch.setattr(feedforward.time, "sleep", lambda s: t.__setitem__(0, t[0] + s))
    for sets, moved in ((True, 0.0), (False, 0.0), (False, 0.25)):
        dlc, client = bench(sets=sets, offset=70.0, ff_from=70.0 + moved / RATE)
        dlc.external[1] = lambda: (0.0, 0.15 * t[0])  # (0.03 mA in the time a switch is looked at)
        a0, t0 = dlc.current_act(1), t[0]
        i, act, said = feedforward.switch(client, 1, "dl:cc:current-set", False)
        assert dlc.params[ON] is False and i == dlc.params[SET]
        if not moved:
            assert i == 70.6 and said == ""
        else:  # (a step it makes itself is seen all the same)
            assert "put back" in said and i - 70.6 == pytest.approx(-moved, abs=0.07)
            assert act - a0 == pytest.approx(0.15 * (t[0] - t0), abs=0.07)
    dlc, client = bench(sets=True)  # (and not looked for: nothing said, nothing written, no time spent)
    at = t[0]
    assert feedforward.switch(client, 1, "dl:cc:current-set", False, 0.0)[::2] == (70.6, "")
    assert t[0] == at and dlc.written(SET) == [] and dlc.params[ON] is False


def test_a_nudge_of_its_piezo_tells_what_it_does(monkeypatch):
    monkeypatch.setattr(feedforward.time, "sleep", lambda s: None)
    for sets, offset in ((True, 70.0), (True, 71.0), (False, 70.0)):
        dlc, c = bench(ff=-0.13, sets=sets, offset=offset)
        assert feedforward.moves_set(c, 1, "scan:offset", "dl:cc:current-set", -0.13) is sets
        assert dlc.offset(1) == offset and dlc.params[SET] == pytest.approx(70.6)
        (there, back) = dlc.written("laser1:scan:offset")
        assert abs(there - offset) == pytest.approx(0.05) and back == offset


def test_a_controller_without_one_has_none_to_switch():
    dlc, c = bench()
    dlc.params[ON] = None  # ("unknown parameter")
    st = feedforward.read(c, 1, "dl:cc:current-set")
    assert not st.on and not st.works and st.i == 70.6


# ------------------------------------------------- held by the wavemeter lock
def test_held_on_its_setpoint_its_current_stays_however_its_cavity_drifts(quiet_demo):  # noqa: F811
    """22 December: overnight the lock moved Sirius's piezo 1.8 V for its cavity's drift, its DLC pro's feedforward took
    its set current down with it, and in the morning it was off the low end of its mode. Now the lock switches the
    feedforward off as it takes the laser, its current stays put; tuned to another setpoint, its current goes with its
    piezo by the same factor; unlocked, the feedforward is on again as it was, its factor never written."""
    demo, dlc = quiet_demo, quiet_demo.dlcs[0]
    moves_the_set_current(dlc)
    e, ch = hop_engine(demo, 1, dlc.key, 1, dict(enabled=True, step=0.2))
    laser = demo.laser(1)
    try:
        e.engage(1)
        assert wait_for(lambda: ch.state == "on" and ch.guard.armed, 5)
        assert dlc.params[ON] is False and e.ff_off(ch) == RATE and dlc.current(1) == 150.0
        assert ch.follow.taken and ch.follow.k == RATE
        assert e.to_config()["ff_taken"] == [{"device": dlc.key, "laser": 1, "factor": RATE}]
        notes = view.notes(e, 1)
        assert "its DLC pro's feedforward (-0.600 mA/V) switched off by this program, on again once it lets the " \
               "laser go" in notes and "is switched off by this program" not in notes
        assert "(its DLC pro's feedforward, -0.600 mA/V, switched off by this program for as long as it holds " \
               "it)" in notes
        v0 = dlc.offset(1)
        drift(laser, 350)
        assert wait_for(lambda: abs(ch.error_mhz) < 3, 5) and dlc.offset(1) < v0 - 0.8
        assert dlc.current(1) == 150.0 and dlc.written(SET) == [] and ch.state == "on" and ch.guard.armed
        v0 = dlc.offset(1)
        e.set_setpoint(1, detune(ch, 300))
        assert wait_for(lambda: not ch.follow.tuning, 20) and abs(ch.error_mhz) < 10
        dv, di = dlc.offset(1) - v0, dlc.current(1) - 150.0
        assert dv > 0.5 and di == pytest.approx(RATE * dv, abs=0.02), (dv, di)
        e.check_setup(1)
        assert wait_for(lambda: ch.setup is not None, 5)
        text = "\n".join(t for _, t in ch.setup)
        assert "feedforward from the piezo off for now, switched off by this program (-0.6000 mA/V)" in text
        assert ("while the wavemeter lock holds the laser, or a recovery moves its piezo, this program switches the "
                "feedforward off, the current left where it runs, and on again when it lets go") in text
        i = dlc.current(1)
        e.disengage(1)
        assert wait_for(lambda: dlc.params[ON] is True and not e.ff_taken, 3)
        assert dlc.current(1) == i and dlc.written(ON) == [False, True] and dlc.written(FACTOR) == []
        assert "ff_taken" not in e.to_config() and "feedforward" not in view.notes(e, 1)
    finally:
        e.stop()


def test_without_mode_hop_recovery_it_is_left_to_the_dlc_pro(quiet_demo):  # noqa: F811
    """Its current not this program's to look after: the feedforward stays on, and its current goes with its piezo as
    its cavity drifts (which is what lost Sirius its mode). Recovery enabled while it is locked: taken over from there;
    disabled: on again."""
    demo, dlc = quiet_demo, quiet_demo.dlcs[0]
    moves_the_set_current(dlc)
    e, ch = hop_engine(demo, 1, dlc.key, 1, dict(enabled=False))
    laser = demo.laser(1)
    try:
        e.engage(1)
        assert wait_for(lambda: ch.state == "on" and abs(ch.error_mhz) < 3, 5)
        drift(laser, 200)
        assert wait_for(lambda: abs(ch.error_mhz) < 3, 5)
        assert dlc.params[ON] is True and dlc.offset(1) < 69.7 and dlc.current(1) > 150.2  # (tuning positive: up)
        assert dlc.current(1) == pytest.approx(150.0 + RATE * (dlc.offset(1) - 70.0), abs=1e-3)
        e.set_hop_params(1, HopParams(enabled=True, step=0.2))
        assert wait_for(lambda: dlc.params[ON] is False and ch.follow is not None and ch.follow.taken, 3)
        i = dlc.current(1)
        drift(laser, 100)
        assert wait_for(lambda: abs(ch.error_mhz) < 3, 5) and dlc.current(1) == i and ch.state == "on"
        e.set_hop_params(1, HopParams(enabled=False))
        assert wait_for(lambda: dlc.params[ON] is True and not e.ff_taken, 3) and ch.state == "on"
        assert dlc.current(1) == pytest.approx(i, abs=0.02)  # (as its lock moves its piezo, from here)
    finally:
        e.stop()


def test_the_program_stopped_or_killed_it_is_on_again(quiet_demo):  # noqa: F811
    """Closed with the laser locked, the program switches it on again before it is gone. Killed, it could not: the
    settings, saved while it was off, say so, and the next start does it."""
    demo, dlc = quiet_demo, quiet_demo.dlcs[0]
    moves_the_set_current(dlc)
    e, ch = hop_engine(demo, 1, dlc.key, 1, dict(enabled=True, step=0.2))
    try:
        e.dirty = False
        e.engage(1)
        assert wait_for(lambda: ch.state == "on", 5) and dlc.params[ON] is False and e.dirty  # (to be saved)
        cfg = json.loads(json.dumps(e.to_config()))
    finally:
        e.stop()
    assert dlc.params[ON] is True and "ff_taken" not in e.to_config()

    dlc.params[ON] = False  # (as if it had been killed)
    e = Engine(cfg, demo.make_source, discovery_targets=["127.0.0.1"])
    e.start()
    try:
        assert e.ff_off(e.channels[1]) == RATE
        assert wait_for(lambda: dlc.params[ON] is True and not e.ff_taken, 5) and e.channels[1].state == "off"
        assert "ff_taken" not in e.to_config()
    finally:
        e.stop()
    for bad in ("x", [{}], [{"device": "d", "laser": "one", "factor": 1}], [3]):
        assert Engine({"ff_taken": bad}, lambda e: None).ff_taken == {}


def test_what_cannot_be_put_back_is_tried_again(quiet_demo, caplog, monkeypatch):  # noqa: F811
    demo, dlc = quiet_demo, quiet_demo.dlcs[0]
    moves_the_set_current(dlc)
    monkeypatch.setattr(Engine, "FF_RETRY_S", 0.5)
    e, ch = hop_engine(demo, 1, dlc.key, 1, dict(enabled=True, step=0.2))
    try:
        e.engage(1)
        assert wait_for(lambda: ch.state == "on", 5) and dlc.params[ON] is False
        tries = []

        def refuse(on):
            tries.append(on)
            if len(tries) < 3:
                raise CommandError("-4 permission denied")

        dlc.on_set[ON] = refuse
        with caplog.at_level(logging.WARNING, "wmlock.engine"):
            e.disengage(1)
            assert wait_for(lambda: dlc.params[ON] is True and not e.ff_taken, 5) and tries == [True] * 3
        said = [r.getMessage() for r in caplog.records if "could not be switched on again" in r.getMessage()]
        assert len(said) == 1 and "permission denied" in said[0] and "tried again every" in said[0]  # (said once)
    finally:
        e.stop()


def test_switched_on_by_hand_while_it_is_held_it_is_taken_again(quiet_demo, caplog):  # noqa: F811
    """Its power off and on (its start-up settings back), or a hand at the DLC pro: seen within a poll, switched off
    again, its current from there on where it is."""
    demo, dlc = quiet_demo, quiet_demo.dlcs[0]
    moves_the_set_current(dlc)
    e, ch = hop_engine(demo, 1, dlc.key, 1, dict(enabled=True, step=0.2))
    laser = demo.laser(1)
    try:
        e.engage(1)
        assert wait_for(lambda: ch.state == "on" and ch.guard.armed, 5) and dlc.params[ON] is False
        with caplog.at_level(logging.INFO, "wmlock.engine"):
            dlc.params[ON] = True
            assert wait_for(lambda: dlc.params[ON] is False, 3)
            said = "on again meanwhile, switched off while this program moves its piezo"
            assert wait_for(lambda: any(said in r.getMessage() for r in caplog.records), 2)
        assert wait_for(lambda: ch.follow is not None and ch.follow.taken and not ch.ff_asked, 2)
        i = dlc.current(1)
        drift(laser, 100)
        assert wait_for(lambda: abs(ch.error_mhz) < 3, 5) and dlc.current(1) == i and ch.state == "on"
        e.disengage(1)
        assert wait_for(lambda: dlc.params[ON] is True and not e.ff_taken, 3)
    finally:
        e.stop()


def test_one_that_is_off_or_adds_nothing_is_left_as_it_is(quiet_demo):  # noqa: F811
    """Off: nothing to switch. Adding nothing as the piezo moves, as its recoveries saw (the lab's 493 and 650 nm DL
    pros: it follows the scan alone): left on, for its scans; the lock moves the current along as it tunes the laser."""
    demo, dlc = quiet_demo, quiet_demo.dlcs[0]
    dlc.params[FACTOR] = RATE
    e, ch = hop_engine(demo, 1, dlc.key, 1, dict(enabled=True, step=0.2, ff_set=RATE, ff_act=0.0))
    try:
        e.engage(1)
        assert wait_for(lambda: ch.state == "on", 5) and ch.follow is None and not e.ff_taken
        e.disengage(1)
        ff_adds_nothing(dlc, 1)
        e.engage(1)
        assert wait_for(lambda: ch.state == "on", 5) and ch.follow.k == RATE and not ch.follow.taken
        time.sleep(1.2)  # (two polls)
        assert dlc.params[ON] is True and dlc.written(ON) == [] and not e.ff_taken
        assert "left on: it adds nothing as its piezo moves" in view.notes(e, 1)
        e.disengage(1)
        time.sleep(0.3)
        assert dlc.written(ON) == [] and "left on" not in view.notes(e, 1)
    finally:
        e.stop()


@pytest.mark.parametrize("apart, sets, taken", [(-0.24, False, True), (-0.42, False, False), (-0.42, True, True)],
                         ids=["adds-a-little", "adds-more", "only-reads-so"])
def test_one_that_may_add_to_the_current_does_not_make_it_step(quiet_demo, apart, sets, taken):  # noqa: F811
    """Its measured current `apart` mA from its set one. The feedforward may be what adds that (switched off, the
    current would step by it): a little is put back at once; more, it is left on, unless a nudge of its piezo shows it
    to move the set current itself (its current then only reads that far off)."""
    demo, dlc = quiet_demo, quiet_demo.dlcs[0]
    if sets:
        moves_the_set_current(dlc)
        dlc.bias[1] = apart
    else:
        dlc.params[ON], dlc.params[FACTOR], dlc.ff_from[1] = True, RATE, 70.0 - apart / RATE
    a = dlc.current_act(1)
    assert a == pytest.approx(150.0 + apart)
    e, ch = hop_engine(demo, 1, dlc.key, 1, dict(enabled=True, step=0.2))
    try:
        e.engage(1)
        assert wait_for(lambda: ch.state == "on", 5)
        assert dlc.params[ON] is (not taken) and bool(e.ff_taken) is taken
        assert ch.hop.ff_sets == (RATE if sets else 0.0)  # (kept: not nudged again)
        assert dlc.current_act(1) == pytest.approx(a, abs=0.02)
        assert dlc.written(SET) == ([] if sets or not taken else [pytest.approx(149.88), pytest.approx(149.76)])
        if not taken:
            assert "left on: it may be what its measured current is -0.42 mA from its set one by" in view.notes(e, 1)
        e.disengage(1)
        assert wait_for(lambda: dlc.params[ON] is True and not e.ff_taken, 3)
        assert wait_for(lambda: abs(dlc.current_act(1) - a) <= 0.02, 2)
    finally:
        e.stop()


# --------------------------------------------------------------- its recoveries
def test_a_recovery_has_it_off_and_hands_it_over_or_back(quiet_demo, tmp_path):  # noqa: F811
    """A hop: recovered with the feedforward off, its current put where the recovery wants it whatever the piezo does,
    then held by the lock, the feedforward off still. A recovery that fails: on again."""
    demo, dlc = quiet_demo, quiet_demo.dlcs[0]
    moves_the_set_current(dlc)
    log = tmp_path / "log.jsonl"
    e, ch = hop_engine(demo, 1, dlc.key, 1, dict(enabled=True, step=0.2), log_path=log)
    laser = demo.laser(1)
    try:
        e.engage(1)
        assert wait_for(lambda: ch.state == "on" and ch.guard.armed and ch.hop.i_nom == 150.0, 5)
        laser.hop_mode(+1)
        assert wait_for(lambda: ch.state == "recovering" and ch.runner is not None, 5)
        assert ch.runner.rec.ff_off == RATE or wait_for(lambda: ch.runner.rec.ff_off == RATE, 1)
        assert wait_for(lambda: ch.state == "on", 40), ch.message
        assert laser.ecdl.m == 0 and dlc.params[ON] is False and dlc.written(ON) == [False]
        assert any(n.startswith("feedforward -0.6000 mA/V: switched off by this program") for _, n in ch.last["notes"])
        assert json.loads(log.read_text().splitlines()[-1])["ff_off"] == RATE and ch.hop.ff_set == 0.0
        e.disengage(1)
        assert wait_for(lambda: dlc.params[ON] is True, 3)

        ch.f_set += 0.5  # THz (nothing there to find)
        ch.setpoint_nm = 299792.458 / ch.f_set
        e.recenter(1)
        assert wait_for(lambda: ch.state == "recovering" and ch.runner is not None, 5) and dlc.params[ON] is False
        assert wait_for(lambda: ch.state == "off", 90) and ch.message
        assert wait_for(lambda: dlc.params[ON] is True and not e.ff_taken, 3)
    finally:
        e.stop()


def test_a_laser_its_dlc_pro_locks_has_it_off_only_while_it_is_recovered(quiet_demo):  # noqa: F811
    """Watched, locked by its DLC pro: nothing written. What its feedforward does not known yet, its first recovery
    leaves it on, to see it; known, the next has it off, and it is on again once its lock has the laser back."""
    demo, dlc = quiet_demo, quiet_demo.dlcs[2]
    shg = demo.laser(demo.SHG)
    dlc.params[FACTOR] = -0.05
    dlc.ff_sets[1] = True  # (as Sirius's; and nothing between its set and its measured current)
    e, ch = hop_engine(demo, demo.SHG, dlc.key, 1, dict(enabled=True, cavity=True, shg=True, step=0.2, ff_set=-0.05,
                                                        ff_act=-0.05))
    try:
        e.engage(demo.SHG)
        assert wait_for(lambda: ch.cavity_on is True and ch.guard.armed, 5)
        time.sleep(1.2)
        assert dlc.written(ON) == [] and not e.ff_taken
        shg.lock.jump(1)
        assert wait_for(lambda: ch.state == "recovering" and ch.runner is not None, 5) and dlc.params[ON] is False
        assert wait_for(lambda: ch.state == "on" and shg.lock.locked(), 30), ch.message
        assert wait_for(lambda: dlc.params[ON] is True and not e.ff_taken, 3) and dlc.written(ON) == [False, True]
        e.disengage(demo.SHG)
        e.set_hop_params(demo.SHG, HopParams.from_dict({**ch.hop.to_dict(), "ff_set": 0.0, "ff_act": 0.0}))
        e.engage(demo.SHG)
        assert wait_for(lambda: ch.cavity_on is True and ch.guard.armed, 5)
        shg.lock.jump(1)
        assert wait_for(lambda: ch.state == "recovering" and ch.runner is not None, 5) and dlc.params[ON] is True
        assert ch.ff_left == "what it does as its piezo moves is to be seen first"
        assert wait_for(lambda: ch.state == "on" and shg.lock.locked(), 30), ch.message
        assert dlc.written(ON) == [False, True]
    finally:
        e.stop()


def test_a_map_sees_it_as_the_dlc_pro_has_it(quiet_demo):  # noqa: F811
    """Unlocked to be mapped at once: it is on again before the map looks at it (the jobs of one controller run in
    their order), and nobody switches it while the map has the laser."""
    demo, dlc = quiet_demo, quiet_demo.dlcs[0]
    moves_the_set_current(dlc)
    e, ch = hop_engine(demo, 1, dlc.key, 1, dict(enabled=True, step=0.2))
    try:
        e.engage(1)
        assert wait_for(lambda: ch.state == "on", 5) and dlc.params[ON] is False
        seen = []
        e.disengage(1)
        e._controller(dlc.key).submit(lambda c: seen.extend(perform(c, 1, ("get", ("dl:cc:feedforward-enabled",)))))
        assert wait_for(lambda: seen == [True], 3)
    finally:
        e.stop()
