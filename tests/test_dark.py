"""A wavemeter channel gone dark (Engine._dark): the wavemeter goes to its longest exposure for it, to see nothing, and
every other channel is read that much more seldom (Sirius, 20 December: not lasing, its channel left on, the 935's
lock crawling). Switched off by this program, looked at now and then, left on once it has light again."""
import time

import pytest

from conftest import wait_for
from wmlock import view
from wmlock.engine import Engine
from wmlock.sim import Demo, SimWavemeter


@pytest.fixture
def quiet_demo():
    d = Demo(discovery_port=0, wavemeter=SimWavemeter(noise=0.3, amplitude=0.0, walk=0.0), exposure=0.004)
    for laser in d.lasers:
        laser.drift = 0.0
    yield d
    d.close()


def dark_engine(demo, cfg=None, dark_s=1.0, looks=(1.5, 3.0), look_s=0.5, locked=(1, 2)):
    """An engine quick to switch a dark channel off and to look at it again; channels 1 and 2 (the first DLC pro's
    lasers) locked to the wavemeter."""
    e = Engine(cfg or {}, demo.make_source, discovery_targets=["127.0.0.1"])
    e.DARK_S, e.DARK_LOOKS, e.DARK_LOOK_S = dark_s, looks, look_s
    e.start()
    assert wait_for(lambda: all(n in e.channels and e.channels[n].freq > 0 for n in (1, 2)), 5)
    for n in locked:
        e.link(n, demo.dlcs[0].key, n)
        e.setpoint_to_current(n)
        e.engage(n)
    assert wait_for(lambda: all(e.channels[n].state == "on" for n in locked), 5)
    return e


def rate(ch, seconds=1.0) -> float:
    """Readings a second of a channel, counted over that long."""
    n, last, end = 0, ch.t, time.monotonic() + seconds
    while time.monotonic() < end:
        if ch.t != last:
            n, last = n + 1, ch.t
        time.sleep(0.001)
    return n / seconds


def light(laser, on: bool):
    laser._dark_until = 0.0 if on else time.monotonic() + 3600.0


def test_a_channel_gone_dark_is_switched_off_and_the_others_read_at_their_rate_again(quiet_demo):
    """A locked laser's light goes (it stops lasing, its TA switches itself off, a shutter): the wavemeter exposes its
    channel as long as it can, and the other locked laser is read a fraction as often. After DARK_S its channel is
    switched off, its row says so, and the other is read at its rate again; looked at now and then, it is left on
    once it has light, and its lock goes on. A channel that never had light (someone has it ticked: a fibre being
    aligned into it, say) is left alone."""
    demo = quiet_demo
    e = dark_engine(demo)
    c1, c2, src = e.channels[1], e.channels[2], e.source
    try:
        time.sleep(1.6)  # (channel 5, without light all along: left alone)
        assert e.channels[5].unlit is not None and e.channels[5].dark == "" and src.use[5] and src.switched == []
        src.untick(5)
        src.dark_exposure = 0.2  # (its longest exposure: what it gives a channel without light)
        assert wait_for(lambda: e.channels[5].off, 2)
        fast = rate(c2, 0.6)
        light(demo.laser(1), False)
        assert wait_for(lambda: c1.status == "no signal", 2)
        slow = rate(c2, 0.6)
        assert slow < 8 < 3 * 8 < fast, (slow, fast)
        assert wait_for(lambda: c1.dark == "off" and c1.off, 3), (c1.dark, c1.off)
        assert src.switched == [(1, False)] and not src.use[1]
        assert c1.state == "on" and 1 in e.rows() and 0.9 <= c1.dark_for < 2.0 and 0.15 < c1.dark_cycle < 0.4
        row = view.row(e, 1, time.monotonic())
        assert row["bad"] == "no light" and row["info_c"] == "warn"
        assert "wavemeter channel off: lock held at" in row["info"]
        assert "NO LIGHT on the wavemeter: its channel switched off at " in row["info"]
        assert rate(c2, 0.6) > 0.7 * fast and c2.state == "on" and abs(c2.error_mhz) < 5
        assert wait_for(lambda: len(src.switched) == 3, 4), src.switched  # (a look: still dark, off again)
        assert src.switched == [(1, False), (1, True), (1, False)] and c1.dark_looks == 1
        assert wait_for(lambda: c1.off and c1.dark == "off", 2)
        light(demo.laser(1), True)
        assert wait_for(lambda: c1.dark == "" and not c1.off and c1.freq > 0, 6), (c1.dark, c1.off, src.switched)
        assert src.switched == [(1, False), (1, True), (1, False), (1, True)] and src.use[1]
        assert wait_for(lambda: abs(c1.error_mhz) < 5, 5) and c1.state == "on" and c1.lock.active  # (locked again)
        time.sleep(1.5)
        assert src.use[1] and len(src.switched) == 4 and "NO LIGHT" not in view.row(e, 1, time.monotonic())["info"]
    finally:
        e.stop()


def test_a_dark_channel_ticked_by_someone_is_theirs_and_the_option_leaves_them_all_on(quiet_demo):
    """Switched off for want of light, its 'Use' ticked by someone in the WLM software: left on, dark as it is, until
    it has had light again (then as before). With the option off none is switched off, and one that was is switched
    on again; the option is kept with the settings."""
    demo = quiet_demo
    e = dark_engine(demo, looks=(30.0,))
    c1, src = e.channels[1], e.source
    try:
        light(demo.laser(1), False)
        assert wait_for(lambda: c1.dark == "off" and c1.off, 4)
        src.tick(1)
        assert wait_for(lambda: not c1.off, 2) and c1.dark == "" and not c1.lit
        time.sleep(2.0)
        assert src.use[1] and src.switched == [(1, False)]  # (theirs: left on)
        light(demo.laser(1), True)
        assert wait_for(lambda: c1.lit and c1.freq > 0, 2)
        light(demo.laser(1), False)
        assert wait_for(lambda: c1.dark == "off" and c1.off, 4) and src.switched == [(1, False), (1, False)]
        e.engage(2)  # (locked already: nothing)
        e.disengage(1)
        e.engage(1)  # (Lock clicked on it: looked at now)
        assert wait_for(lambda: src.switched[-1] == (1, True), 2)
        assert wait_for(lambda: c1.dark == "off" and c1.off and src.switched[-1] == (1, False), 4)
        e.set_dark_off(False)
        assert wait_for(lambda: not c1.off, 2) and c1.dark == "" and src.switched[-1] == (1, True)
        time.sleep(2.0)
        assert src.use[1] and src.switched[-1] == (1, True) and e.to_config()["dark_off"] is False
    finally:
        e.stop()
    light(demo.laser(1), True)
    e = dark_engine(demo, cfg={"dark_off": False}, locked=())
    try:
        assert e.dark_off is False
        light(demo.laser(2), False)
        time.sleep(2.0)
        assert e.channels[2].unlit is not None and e.channels[2].dark == "" and e.source.switched == []
    finally:
        e.stop()


def test_dark_channels_are_left_on_with_no_other_to_read_faster_or_when_the_wavemeter_will_not(quiet_demo):
    """Every channel dark (the wavemeter's fibre out, say): none is switched off (no other channel is read faster for
    it). The others lit again, the dark one is switched off; the wavemeter refusing, that is said and not tried again
    for a while."""
    demo = quiet_demo
    e = dark_engine(demo, locked=())
    c1, src = e.channels[1], e.source
    try:
        for laser in demo.lasers:
            light(laser, False)
        assert wait_for(lambda: all(e.channels[n].unlit is not None for n in (1, 2, 3, 4, 6, 7)), 3)
        time.sleep(2.0)
        assert src.switched == [] and all(ch.dark == "" for ch in e.channels.values())
        src._use = lambda n, on, record=True: "SetSwitcherSignalStates: WLM busy"
        for laser in demo.lasers[1:]:
            light(laser, True)
        assert wait_for(lambda: "cannot switch channel 1 off on the wavemeter" in c1.looked, 4), c1.looked
        assert c1.dark == "" and not c1.off and c1.dark_hold > time.monotonic() + 200
        assert all(e.channels[n].dark == "" for n in (2, 3, 4, 6, 7))
    finally:
        e.stop()
