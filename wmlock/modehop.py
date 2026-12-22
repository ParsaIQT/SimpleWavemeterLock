"""Mode-hop recovery: put a laser that has hopped back on its target frequency, on a mode that
will hold, by moving its diode current as well as its piezo, within safe limits; and, for a laser
its DLC pro locks to a cavity (optionally an SHG laser), relock it the way you would by hand.

Why the current. An external-cavity diode laser lases on the external-cavity mode that is best
aligned with its selection filter: the grating together with the diode chip's own modes. The
piezo moves the mode and, more slowly, the filter; the current moves the filter quickly (the
chip modes shift by GHz per mA) and the mode only slowly. Temperature drifts slide the filter
until a neighbouring mode wins: a mode hop. Pulling the frequency back with the piezo alone,
as a lock would, can leave the laser at the edge of its mode, where it runs on two modes at
once and hops again (or cannot get back at all). Moving the current re-centers the filter on
the mode, and a re-centered mode holds for a long time.

Lasing. A laser can stop lasing altogether when its current drops too far, and setting the
current back does not make it lase again: it needs a good deal more current first. With a TA,
its seed power tells (HopParams.seed): below seed_min of its usual (and below the TA's own
power-min) it is not lasing, and then, at once (without seed for long, the TA switches itself
off): the current up to nominal + jump, then up to nominal + jump_max until it lases, and slowly
back down (panic). It is asked at the start, and after every move of current or piezo (on the
way down, every STEP_MAX); if it stopped, wherever that was, the recovery panics, never lets
the current that low again, and starts afresh; unless the piezo was more than FAR_V from where it
began (the catch's tries elsewhere: its feedback fades that far): then the piezo is to blame, goes
home first, the current still up, no floor is kept, and that piezo voltage is not tried again
(record 84). The current stays within nominal - i_below ...
nominal + i_window otherwise; a recovery that begins outside that brings it in first (from above
slowly, as after a panic, and on down until the SHG sweep is single-mode).

Three ways to a mode on target (HopParams.method):
  catch as by hand (the default with an SHG stage), for a master whose next mode is close by and drops
        onto it: back onto the right mode, the one it was on target on before it hopped (where it was
        last on target as it should be, ref, moved by the piezo tuning and, within the mode, the
        current; within RIGHT of a mode spacing of that), by the current: up to the top of the window,
        then down a step at a time, a reading each, and where it is on the right mode, the SHG peak
        (the tallest resonance in the SHG cavity's sweep, its true height: cavity.peak_top) as a
        fraction of the optimum's (its intra-cavity signal locked at the optimum, as set by hand:
        HopParams.opt_*); within 1 - catch_min, caught; on into the mode's best and back up to the top
        end of it. Not caught in catch_tries goes: the same from v_opt +- pc_try (where it was last on
        target as it should be, if that was of late: its cavity drifts, the piezo making up for it; else
        the optimum's piezo voltage). Before the goes, with an SHG stage, a reset (resets), as by hand:
        the piezo to v_opt and the current to the optimum's, the current reset_up mA up, down a mA at a
        time to reset_slow above, then a step at a time to the optimum's: coming from that far above, it
        lands on its right mode, as a rule, where hysteresis keeps it off whatever the current does
        within the window; then on as ever.
        Already on the right mode, its peak as good as that (a relock): the current parked at the top
        end of where the mode is at its best all the same (up while the peak stays at its best, then
        back), since the feedforward takes it down as the piezo drifts up, relock after relock.
        Then the piezo walked onto the target, the SHG peak after each step (fallen: the current
        trimmed back), the current parked high in the mode every REPARK_EVERY steps. A sweep reads the
        peak to a few per cent only: one that falls short is looked at again before it counts. The
        right mode not to be had at all: the walk, from where it began, on the mode it is on there.
        With nothing but the wavemeter (no SHG sweep: a plain DL pro), caught where it is on the
        right mode, coming down: that is its edge, where it hopped onto it. So where the mode holds
        is found as the map would, on this mode only (center): on down until it hops off, back up
        until it hops onto it again (the mode is alone above there); parked in the middle of where
        it holds, from below. Too little of it in the window, or not caught: the map instead.
  walk  as by hand (the catch's fallback). Single mode first: the SHG cavity scanned,
        its sweep looked at, the current trimmed a step at a time (up first) while the sweep gets
        no worse, until it is single-mode. Within `reach` of the target (else hop to a mode that
        is, with the current, the way that brings it nearer), walk the piezo onto the target in
        walk_step steps, looking at the frequency (a hop: afresh), whether it lases and the SHG
        sweep after each, and trimming the current as soon as the mode gets worse than it was
        (after a hop, a few steps on the way it was going, out of the new mode's edge). Before
        walking the way the feedforward takes the current down, the current is parked high (up
        while the SHG sweep stays as good, then back a little), and again whenever it has come
        down REPARK, so that the laser does not stop lasing on the way.
        On target and single-mode there: done. A laser that is fine is left as it is: nothing
        moves but the piezo onto the target (not at all if it is on target), never the current,
        and the piezo tuning, once known, is not measured again.
  map   sweep the current over the window (below), and choose.

The two ends of a mode, and the last of its current. Over its top end a second mode begins, and the
SHG peak in the sweep, or the SHG signal locked, falls below what the mode gives, more with every
microampere, and comes back coming down: that end is forgiving. Off its low end it is gone at once,
with hardly a sign before. So as by hand, with the arrow keys, its SHG scan watched (tap_top): on
target again, its current goes up until a second mode shows, then down a tap (ease_step, 0.001 mA)
at a time until its SHG peak is at its best again, and is left upkeep_back below that. Locked, and
its SHG signal low, its current goes up a little first, whatever is suspected: falling, it is over
the top end, and comes down until it is back up; rising, it was at the low end, and goes on up to
the top end; neither, it is not its mode's doing (trim_locked). So its SHG cavity relocked, unless
its taps have just parked it (ease_by_hand), and while it is kept (HopParams.keep: keep_by_hand).
With probe, the older ways: eased down while the signal rises (ease_down), a keeping that tries
either way (keep). Upkeep (HopParams.upkeep, minutes; off by default): now and then, a laser its
DLC pro locks, locked and steady, both locks left on, has its current taken up UP_STEP at a time
until the signal dips (the top of its mode), then eased down until it is back up (upkeep), and
nothing else.

Which way the current comes matters (the map). A mode, once lasing, holds on past the point
where it would not have started (hysteresis): sweeping up, the laser hops onto a mode later than
it hops off it sweeping down. Where a mode lases sweeping up can be quite different from where it
lases sweeping down, and the same current gives one mode or another depending on where the
current came from. So the map keeps the two directions apart, and the laser is brought to its
operating point the way the map found its mode there.

The procedure (Recenter.run, a generator: see "Driving it" below)
  lasing?    read the seed power; not lasing: panic before anything else
  take over  (a laser locked by its DLC pro, or with an SHG stage) read how it is set up, turn
             its cavity lock off (and the SHG cavity's lock), and stop the scan if that starts
  catch, walk  (above), or:
  near       if the laser is within reach of its target, tune the piezo onto it and check the
             margins (below). Fine: done; the cavity lock had just jumped to another peak, say.
  map        at fixed piezo, ramp the current to the top of its window and down to the bottom
             (so the laser starts on the mode a down-sweep leaves it on), then sweep it up to
             the top and back down, one reading per step. The readings fall into straight
             segments, one per mode, separated by hops; for each mode, where it lases sweeping
             up and where sweeping down. With an SHG stage its cavity is scanned meanwhile, and
             wherever the intra-cavity sweep shows the mode with a second one (cavity.py) is
             cut out of its ranges.
  choose     for each mode and direction, a range where it lases sweeping that way (found in
             either direction: that is enough). Where to operate in it: the middle of where the
             mode holds once lasing, between where it hops off sweeping up and where sweeping
             down (seen one way only: between where it hops on and off), but at least a little
             past where it hops on and short of where it hops off (an edge that is only the
             window's is taken to go on a little). The best is wide that way and needs little
             piezo to reach the target.
  park       go round by the far end of the window to the end the map's sweep that way started
             from, then sweep the current that way, a reading a step, and stop at the operating
             point: on the mode the map found there, else map again. The piezo tuning is
             measured there (the first time).
  tune       piezo onto the target, at fixed current, watching for hops.
  check      step the current by +-margin around the operating point: the frequency must
             stay on one straight line and come back, i.e. no hop within the margin (and with
             an SHG stage, single mode at both ends and in the middle). Otherwise, or after a
             big piezo move (the piezo moves the modes too), map again here, up to three maps.
  hand back  lock the SHG cavity (its intra-cavity signal must come up, as high as usual (the
             catch: within 1 - catch_min of the optimum's): if not, the master is not single-mode,
             however its sweep looked, and the walk trims the current to where the sweep's main
             peaks are biggest, the catch catches it again); then the cavity lock
             (relock.py): with lockpoints, start the scan, pick the TEM00 peak where the
             wavemeter puts the target among the DLC pro's lockpoint candidates, null the
             error signal's DC level with the FALC pro's input offset, select the peak, lock,
             and make sure the wavemeter and the transmission agree; else just re-enable it.
             A wrong peak: try again.
The current never leaves its window (up to i_top only to make a laser lase again; nor exceeds
the controller's own current limit), never changes by more than STEP_MAX per write, and the
piezo stays within its limits; Runner also refuses any other write but the few named in
WRITABLE. On failure, current, offset and everything else it changed go back where they were
(the current down slowly, for a laser that may stop lasing), except that a cavity lock it
turned off stays off, and a laser that stopped lasing is put back where it lased again.

Currents. The procedure writes, and works in, the set current (dl:cc:current-set); the nominal
current, its window and everything shown are the measured one (current-act), which differs
from it by act_offset (measured when the recovery starts), and with the DLC pro's feedforward
on, by ff mA per volt the piezo has moved since (window()).

Driving it. run() yields requests: Move(current, offset) (then the next fresh reading is
sent in), Read(), Get(names) (their values come back), Set(name, value, restore),
Exec(name, args) (its output, or the controller's refusal, comes back), Wait(seconds) and
Confirm(text) (step by step: the user says go on). Readings are (t, e): monotonic seconds and
the deviation from the target in MHz (NaN when the wavemeter had no valid reading). It returns
a Result, or raises Failed. Runner does the driving for the engine; the tests drive it
synchronously against a simulated laser and controller.
"""
from __future__ import annotations

import logging
import math
import re
import time
from collections import deque
from dataclasses import asdict, dataclass, field, fields

from . import cavity
from .dlcpro import DecopError
from .relock import CavitySteps, says_locked

log = logging.getLogger(__name__)

STEP_MAX = 0.2  # mA: the most the current changes in one write; larger moves are ramped
CURRENT = "dl:cc:current-set"
OFFSET = "scan:offset"
INTRA = "nlo:pd:shg-int:photodiode"  # its SHG cavity's intra-cavity signal


@dataclass
class HopParams:
    enabled: bool = False     # watch the laser and recover it after a mode hop
    cavity: bool = False      # its DLC pro locks it to a cavity: take that lock over to recover
    shg: bool = False         # it has an SHG stage: check the mode in its cavity, relock it
    method: str = "auto"      # how it finds a mode on target: catch (back onto the right mode by the current, then
    #                           the piezo onto the target), walk (a single-mode mode, then the piezo onto the target),
    #                           map (sweep the current), model (the laser's own model, from its map: where its right
    #                           mode is on target and holds, and the way to it), auto (the model if it has one and no
    #                           SHG stage, else catch with an SHG stage, else map), learned (a policy learned for
    #                           its model flies it back, learned.py: by_learning; without one, with an SHG stage or
    #                           locked by its DLC pro, or where that does not get it back: as auto)
    relock: str = "auto"      # the DLC pro's lock: auto | lockpoint (pick the peak) | plain (re-enable)
    falc: bool = True         # null the error signal's DC with the FALC pro's input offset first
    falc_max: float = 0.05    # V: the most the input offset may move from where it was
    dropouts: bool = True     # watch its cavity lock for dropouts of a few ms (dropouts.py), and log them...
    drop_ms: float = 1.0      # ...its transmission sampled this often (ms; two samples in a row below its limit count)
    window: float = 150.0     # MHz: the right cavity peak is within this of where the wavemeter puts it
    peak_tol: float = 50.0    # MHz: locked to its cavity, but further than this from the target: the wrong peak
    lock_min: float = 0.5     # its cavity transmission averaging below this fraction of the way from its zero to its
    #                           level locked (both learned): the lock keeps losing it
    confirm: bool = False     # step by step: ask before each step
    i_nom: float = 0.0        # mA, the laser's normal current (0: read it when enabled)
    i_window: float = 2.0     # mA: the current stays below i_nom + this, always...
    i_below: float = 1.0      # ...and above i_nom - this (lower, a laser may stop lasing)
    v_window: float = 25.0    # V: how far a recovery may move the scan offset
    reach: float = 8.0        # GHz: a single-mode mode this near the target is walked onto it with the piezo (walk)
    catch_min: float = 0.9    # catch: the right mode's SHG peak at least this fraction of the optimum's...
    catch_tries: int = 3      # ...caught going up and sweeping down this many times at a piezo voltage, then...
    pc_try: float = 30.0      # ...from where it was last on target (else the optimum's piezo voltage) + and - this
    #                           (V; 0: not)
    walk_step: float = 0.5    # V: the piezo's steps while walking, the mode looked at after each
    reset_up: float = 3.0     # catch: after a hop, first a reset, as by hand: the piezo to where it was last on
    #                           target (else the optimum's), the current this many mA (0: no reset) above nominal (the
    #                           optimum's, or where it ran last if that was higher), down a mA at a time to...
    reset_slow: float = 1.0   # ...this many mA above nominal, then on down step mA at a time until it is on its right
    #                           mode with a clean SHG sweep, and left there (Recenter.by_hand; without one, or with
    #                           probe: down to nominal);
    reset_tries: int = 2      # ...this many times, before the goes up and down
    ease_step: float = 0.001  # mA: a tap of the current, parked as by hand at the top end of its mode (a twentieth of
    #                           step at least: tap), or eased off it (its SHG signal locked dipping)
    upkeep: float = 0.0       # min: locked (a laser its DLC pro locks), now and then the top of its mode found and
    #                           backed off from (0: never)
    upkeep_back: float = 0.005  # mA: ...it is left this much below the top end of its mode, whenever that was looked
    #                           for: parked as by hand, eased off it, kept off it, its upkeep (more, where a second
    #                           mode comes on so slowly that its beginning hardly shows: Recenter.further)
    keep: bool = False        # locked, its mode watched (its SHG signal, its fringes on the wavemeter: keep.py), and
    #                           when a second mode begins (a hop would come next) its current trimmed, slowly, its
    #                           locks on, to where the signal is back up (off as it comes: it moves the current of
    #                           a laser that is locked and on target, by itself). With its SHG signal to go by, as by
    #                           hand: up a little first, and left upkeep_back below the top end of its mode...
    keep_dip: float = 0.02    # ...begun once the signal has dipped this much below what it is as it should be...
    keep_back: float = 0.05   # ...and taken this many mA further than where it is back up (by its fringes, or with
    #                           probe; as by hand: upkeep_back, twice that each time within the hour, this at most)
    probe: bool = False       # its mode's edges looked for on the way, as before December: the current up from nominal
    #                           to the top end of where its SHG peak is at its best, the margins checked by stepping
    #                           the current either way, an SHG peak one sweep reads below catch_min trimmed for. Off
    #                           (as it comes): with an SHG sweep its current is set as by hand, coming down onto its
    #                           mode (Recenter.by_hand); on its right mode, single-mode and on target it is left as it
    #                           is: a narrow mode hops if it is pushed about, and one sweep reads a peak's height to a
    #                           third only
    step: float = 0.1         # mA between readings while mapping, and of a trim
    smooth: bool = False      # its sweeps ramped steadily, read on the way (Sweep: each reading with the current it
    #                           was read at, the ramp stopped the moment they are not as expected), every move in
    #                           writes of fine (fine_v) at most; False: a step at a time, a reading after each has
    #                           settled, every move in writes of STEP_MAX at most (the piezo's whole), as before
    #                           (off as it comes: tried on one laser first)
    fine: float = 0.02        # mA, ramped (smooth): the most the current changes in one write (every move: in steps
    #                           this small, a write after another; STEP_MAX at the very most)
    fine_v: float = 0.1       # V: the same of the piezo
    margin: float = 0.5       # mA: wanted distance from a hop, both ways (the map checks it)
    tolerance: float = 100.0  # MHz: further than this from the target is off target (locked to a cavity: peak_tol)...
    grace: float = 2.0        # s: ...for this long (and two readings) means a hop
    max_per_hour: int = 4     # recoveries; more than that and something else is wrong
    seed: str = "auto"        # what tells it lases: auto (its TA's seed photodiode, if any) | a parameter | off
    seed_min: float = 0.5     # lasing: the seed power above this fraction of its usual (and the TA's power-min)
    jump: float = 2.0         # mA: not lasing, the current jumps to i_nom + this, then up to...
    jump_max: float = 5.0     # ...i_nom + this until it lases,
    ramp: float = 0.5         # mA/s: then comes back down to i_nom this slowly
    # learned by recoveries
    kv: float = 0.0           # MHz/V: piezo tuning
    spacing: float = 0.0      # MHz between modes
    peak_y: float = 0.0       # V: height of the right cavity peak on the lock input, in the scan
    lp_kind: str = ""         # type of the lockpoint chosen by hand, as the DLC pro marks candidates
    lp_code: int = -1         # the type number select-lockpoint takes for it (-1: not known yet)
    shg_area: float = 0.0     # the SHG sweep of the laser single-mode (cavity.ModeRef)
    shg_side: float = 0.0
    shg_n: int = 0
    falc_sign: int = 0        # +-1: how the input offset shows in the error signal (0: not known)...
    falc_gain: float = 0.0    # ...and how much: V of error signal per V of input offset, sign and all (0: not known)
    seed_ok: float = 0.0      # mW: its seed power, lasing as usual
    trans_locked: float = 0.0  # V: the cavity transmission (its lock detection's input), locked as usual...
    trans_zero: float = 0.0   # V: ...and off resonance (its DC offset), measured while the master scans
    shg_lock: float = 0.0     # V: the SHG cavity's intra-cavity signal, locked, the master single-mode
    shg_ratio: float = 0.0    # its SHG peak scanned (its true height) over its intra-cavity signal locked, both above
    #                           the sweep's floor (0: not known, taken as 1)
    shg_keeps: int = 0        # its SHG scope keeps its peaks, each sample the most there was since the last (1; -1: it
    #                           samples at points; 0: not known): how its peaks' true height is read (cavity.sweep)
    keep_probe: float = 0.0   # mA: how far a keeping moves its current to see which way its signal comes back up
    #                           (0: KEEP_PROBE): less where its mode was found narrow, or one lost its signal doing
    #                           so; twice as far again where that made no difference (not as by hand: PUSH)
    lean: float = 0.0         # mA: left where it hopped from again within minutes (Stays), its current moved this
    #                           far along its mode, its piezo keeping it on target, found a place that held: what is
    #                           tried first the next time one does not (0: nothing yet, a step: Recenter.shift_off)
    ff_set: float = 0.0       # mA/V: the feedforward factor at which its recoveries, or its lock, saw what the
    #                           feedforward does (0: never; not seen while this program has it switched off)...
    ff_act: float = 0.0       # ...and what it does: mA/V the measured current moves as the scan offset moves the
    #                           piezo (0 on a DL pro whose piezo the scan's offset moves, its scan off: there the
    #                           feedforward follows the scan alone)
    ff_sets: float = 0.0      # mA/V: the factor at which it was seen to move the set current itself, not to add to the
    #                           measured one (feedforward.moves_set; 0: not looked at yet)
    # the optimum, as set by hand: taken when Relock is first clicked on it (or by Take the optimum now)
    opt_i: float = 0.0        # mA measured (0: not taken)
    opt_v: float = 0.0        # V: its piezo voltage
    opt_shg: float = 0.0      # V: its SHG cavity's intra-cavity signal, locked (0: not known)
    opt_t: str = ""           # when it was taken

    LEARNED = ("kv", "spacing", "peak_y", "lp_kind", "lp_code", "shg_area", "shg_side", "shg_n", "falc_sign",
               "falc_gain", "seed_ok", "trans_locked", "trans_zero", "shg_lock", "shg_ratio", "shg_keeps", "ff_set",
               "ff_act", "ff_sets", "keep_probe", "lean")
    OPTIMUM = ("opt_i", "opt_v", "opt_shg", "opt_t")

    @classmethod
    def from_dict(cls, d) -> "HopParams":
        out = cls()
        for f in fields(cls):
            if d and f.name in d:
                kind = {"bool": bool, "int": int, "str": str}.get(str(f.type), float)
                try:
                    setattr(out, f.name, kind(d[f.name]))
                except (TypeError, ValueError):
                    pass
        if not 0.0 <= out.spacing <= SPACING_MOST:  # (a jump between its chip's modes, once learned as its spacing: a
            out.spacing = 0.0                       # laser anywhere at all was then on its right mode)
        if d and "shg_keeps" not in d and out.shg and not out.probe and out.upkeep_back == 0.02:
            out.upkeep_back = cls.upkeep_back  # (settings from before its current was parked a tap at a time, by hand:
            #                                    0.02 mA as it came then)
        return out

    def to_dict(self) -> dict:
        return asdict(self)

    def forget(self) -> "HopParams":
        """The same settings, with nothing learned."""
        d = self.to_dict()
        d.update({k: getattr(HopParams, k) for k in self.LEARNED})
        return type(self).from_dict(d)

    TAP, TAPS = 0.001, 20  # mA, and...

    @property
    def tap(self) -> float:
        """mA: a tap of its current, as by hand with the arrow keys: ease_step (TAP, if that is 0), and no smaller
        than a step in TAPS (0.005 mA for a laser trimmed in steps of 0.1: one whose modes are that wide in
        current)."""
        return max(self.ease_step if self.ease_step > 0 else self.TAP, self.step / self.TAPS)

    @property
    def shg_ref(self) -> cavity.ModeRef:
        return cavity.ModeRef(self.shg_area, self.shg_side, self.shg_n)

    def off_target(self) -> float:
        """MHz: further than this from the target is off target (locked to a cavity: on the wrong peak; the
        wavemeter is never that far off)."""
        return self.peak_tol if self.cavity else self.tolerance

    def how(self, shg: bool | None = None, model: bool = False, policy: bool = False) -> str:
        """The method it uses: 'catch', 'walk', 'map', 'model' or 'learned' (model: it has one; else 'model' is
        'map'; policy: it has one, learned for its model: else 'learned' is what 'auto' is, as it is for a laser
        with an SHG stage or one its DLC pro locks to a cavity: a policy has been tried on neither)."""
        shg = self.shg if shg is None else shg
        if self.method == "learned" and model and policy and not shg and not self.cavity:
            return "learned"
        if self.method == "model":
            return "model" if model else "map"
        if self.method in ("catch", "walk", "map"):
            return self.method
        return "catch" if shg else "model" if model else "map"

    @property
    def optimum(self) -> bool:
        """The optimum has been taken."""
        return self.opt_i > 0

    @property
    def seed_names(self) -> tuple:
        """The parameters that may show the seed power, in order; () if it is not to be watched."""
        name = self.seed.strip()
        if name.lower() in ("", "off", "none"):
            return ()
        return SEED_NAMES if name.lower() == "auto" else (name,)

    def seed_least(self, usual: float, floor: float = 0.0) -> float:
        """mW: less seed power than this, it does not lase (0: no telling)."""
        return max(self.seed_min * usual if usual > 0 else 0.0, floor if floor > 0 else 0.0)


SEED_NAMES = ("amp:pd:seed:power", "amp:seed-limits:power")  # a TA's seed photodiode (firmware 1.7+, any)
SEED_FLOOR = "amp:seed-limits:power-min"  # the TA switches itself off below this, after a delay
TA_ON = "amp:cc:enabled"
TA_EMISSION = "amp:cc:emission"

# ------------------------------------------------------------------- requests
@dataclass
class Move:
    """Set the current (mA) and/or the scan offset (V); then send in the next fresh reading."""
    current: float | None = None
    offset: float | None = None
    read: bool = True


@dataclass
class Sample:
    """What a sweep saw at a point of its way: when (s), where (the set current mA and the scan offset V as last
    written then), and either a reading (e: MHz from the target, NaN: no valid one; q: what is left of its fringes
    on the wavemeter then, if that is watched: keep.Fringes) or what its parameters read (values); rest: read with
    the sweep over, the laser at rest where it ended."""
    t: float
    i: float
    v: float
    e: float | None = None
    values: list | None = None
    rest: bool = False
    q: float | None = None


@dataclass
class Sweep:
    """Ramp the current (mA) and/or the scan offset (V) steadily to there, in writes of HopParams.fine (fine_v) at
    most, at `rate` mA/s (V/s where only the offset moves; 0: `per` mA (V) a reading, at the rate the wavemeter reads
    the laser), every reading that comes on the way kept with where the ramp was then (a Sample), no reading waited
    for, none skipped: the laser never stands still, and a reading's exposure sees it move a few MHz at most.
    watch(sample), if given, is asked at each: True stops the ramp there, at once (things are not as expected).
    names: parameters read on the way, every `every` s, each after the step before it has had its time (samples
    too: a seed power, an SHG signal), and once more where the ramp ends. rest: once there, one more reading, at
    rest. silence: s; no valid reading for that long, the ramp stops where it is (0: it goes on unseen; a ramp
    that relies on the wavemeter's word, a laser kept locked meanwhile, must not). What comes back: a Swept."""
    current: float | None = None
    offset: float | None = None
    rate: float = 0.0
    per: float = 0.1
    watch: object = None
    names: tuple = ()
    every: float = 0.0
    rest: bool = True
    silence: float = 0.0


@dataclass
class Swept:
    """A sweep's samples, in order; where it ended (set mA, V); stopped: its watch stopped it short (or, silent: no
    valid reading came for as long as its silence allows); gap: s between the wavemeter's readings of the laser,
    of late (their median)."""
    samples: list
    current: float
    offset: float
    stopped: bool = False
    gap: float = 0.0
    silent: bool = False
    step: float = 0.0  # mA (V, where only the offset moved) a write of it: between two, the laser stood still


@dataclass
class Read:
    """Send in the next reading."""


@dataclass
class Get:
    """Read parameters (names below laserN:, or absolute: falc1:..., io:...); their values come
    back, None for any the controller does not have."""
    names: tuple


@dataclass
class Set:
    """Write a parameter. restore: what to put back if the recovery fails (None: leave it)."""
    name: str
    value: object
    restore: object = None


@dataclass
class Exec:
    """Run a command; its output comes back, or the controller's refusal (a DecopError)."""
    name: str
    args: tuple = ()


@dataclass
class Wait:
    """Let time pass: `seconds` from now, or from the last write (after_write: so that a scope
    trace read next was acquired after it)."""
    seconds: float
    after_write: bool = False


@dataclass
class Confirm:
    """Step by step: wait until the user says go on (sent on only with HopParams.confirm)."""
    text: str


@dataclass
class Think:
    """Work something out: fn(), its result sent back. It may take seconds (the laser's model fitted, a plan made):
    done off the thread that drives the procedure, if its io can (io.think), so that the rest goes on meanwhile."""
    fn: object


# what a recovery may write besides current and offset, and how
WRITABLE = {
    "dl:lock:lock-enabled": bool, "dl:lock:lock-without-lockpoint": bool, "scan:enabled": bool,
    "nlo:shg:lock:lock-enabled": bool, "nlo:shg:scan:enabled": bool,
    "scope:channel1:signal": int, "scope:channel2:signal": int,
    "nlo:shg:scope:channel1:signal": int, "nlo:shg:scope:channel2:signal": int,
}
FALC_OFFSET = re.compile(r"falc[1-4]:input:offset$")  # within falc_max of where it was
COMMANDS = {"dl:lock:select-lockpoint": 3, "dl:lock:find-candidates": 0}  # name: number of arguments
ABSOLUTE = ("falc", "io:", "pdh", "system", "fw-ver", "serial-number")  # names not below laserN:


def full_name(laser: int, name: str) -> str:
    return name if name.startswith(ABSOLUTE) else f"laser{laser}:{name}"


BUSY_TRIES = 12   # an operation the controller refuses as busy is tried again, up to this many times in all...
BUSY_WAIT = 0.25  # ...this long apart (s): its data acquisition (the recorder's, a display's) is busy for a moment


def busy(exc) -> bool:
    """The controller refused because it was busy for a moment (decop -1032 "data acquisition busy": its data
    acquisition was taken, by the recorder or by a display, say): worth another try."""
    text = str(exc).lower()
    return "-1032" in text or "busy" in text


def _again(call):
    """call(), again while the controller says it is busy (busy()), BUSY_WAIT apart, up to BUSY_TRIES times."""
    for k in range(BUSY_TRIES):
        try:
            return call()
        except DecopError as e:
            if k == BUSY_TRIES - 1 or not busy(e):
                raise
        time.sleep(BUSY_WAIT)


def perform(client, laser: int, op):
    """Carry out one of Runner's operations with a DLCPro client; returns its result. Refused as busy, it is
    tried again (BUSY_TRIES)."""
    kind = op[0]
    if kind == "set":
        _again(lambda: client.set(full_name(laser, op[1]), op[2]))
        return None
    if kind == "get":
        out = []
        for name in op[1]:
            try:
                out.append(_again(lambda name=name: client.get_value(full_name(laser, name))))
            except DecopError:
                out.append(None)
        return out
    if kind == "exec":
        try:
            return _again(lambda: client.exec(full_name(laser, op[1]), *op[2]))
        except DecopError as e:
            return e
    raise ValueError(f"unknown operation {op!r}")


class Failed(Exception):
    def __init__(self, message: str, keep: bool = False):
        super().__init__(message)
        self.keep = keep  # leave current and offset where they are (else put them back)


class NoHold(Failed):
    """Nowhere it came to holds the margins wanted (find's end): where it was on target all the same, the best of
    those is settled for (Recenter.settle_best), else this is the recovery's failure."""


class NotLasing(Exception):
    """The laser stopped lasing (its seed power, or its SHG sweep, says so), at this set current (None: it
    has not been seen lasing in this recovery, so where it stopped is not known)."""

    def __init__(self, current: float | None):
        super().__init__("not lasing" + (f" at {current:.3f} mA" if current is not None else ""))
        self.current = current


class Dark(Exception):
    """Its SHG signal, locked, is gone (its SHG lock lost, or its light), its current being trimmed
    (Recenter.ease_by_hand)."""


def _num(x) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def ff_does(said: float, seen: float):
    """mA/V: what a feedforward whose factor is `said` does, by what it was seen to do as the piezo moved (`seen` mA/V
    of the measured current, its set current's moves taken off): nothing (0: on a DL pro whose piezo the scan's offset
    moves, its scan off, the feedforward follows the scan alone), what its factor says, or what was seen; None: more
    than twice its factor, nothing to go by."""
    if abs(seen) < 0.3 * abs(said):
        return 0.0
    if abs(seen - said) < 0.3 * abs(said):
        return said
    return seen if abs(seen) <= 2 * abs(said) else None


@dataclass
class Result:
    current: float   # mA, the new operating point
    offset: float    # V
    kv: float        # MHz/V measured, 0 if not
    spacing: float   # MHz between modes measured, 0 if not
    maps: int
    readings: int
    summary: str
    learned: dict = field(default_factory=dict)  # more HopParams fields learned
    record: dict = field(default_factory=dict)   # what it saw and did, for a look afterwards
    lock_e: float = math.nan  # MHz from the target where the wavemeter puts its cavity lock, relocked (NaN: none)


# ------------------------------------------------------------------- the map
@dataclass
class Point:
    i: float   # mA
    e: float   # MHz from the target, NaN: no valid reading
    leg: int   # sweep leg: 1 up, 2 down (3: parking)
    up: bool   # the current was rising
    bad: bool = False    # the SHG sweep there showed a second mode
    rough: bool = False  # the reading is off its mode's line by far more than the noise
    t: float = math.nan  # s: when it was read


def _merge(ranges, gap):
    out = []
    for a, b in sorted(ranges):
        if out and a <= out[-1][1] + gap:
            out[-1] = (out[-1][0], max(out[-1][1], b))
        else:
            out.append((a, b))
    return out


def _intersect(xs, ys):
    out = []
    for a, b in xs:
        for c, d in ys:
            lo, hi = max(a, c), min(b, d)
            if hi >= lo:
                out.append((lo, hi))
    return out


def _subtract(xs, cuts):
    """Ranges xs without the ranges cuts (a range no cut touches is kept as it is, even a point)."""
    out = list(xs)
    for c, d in cuts:
        nxt = []
        for a, b in out:
            if d < a or c > b:
                nxt.append((a, b))
                continue
            if a < c:
                nxt.append((a, c))
            if d < b:
                nxt.append((d, b))
        out = nxt
    return out


def _median(xs):
    xs = sorted(xs)
    n = len(xs)
    if not n:
        return math.nan
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])


@dataclass
class Mode:
    """One external-cavity mode in a map. Its current ranges (but `seen`) leave out wherever it
    showed with a second mode: by the SHG sweep, or by readings scattered off its line."""
    e_ref: float   # MHz at i_ref
    slope: float   # MHz/mA, common to all modes
    i_ref: float
    up: list = field(default_factory=list)      # current ranges where it lased, sweeping up
    down: list = field(default_factory=list)    # ... and sweeping down
    seen: list = field(default_factory=list)    # (up, lo, hi): where it lased, all of it
    hold: list = field(default_factory=list)    # either way: once lasing, it holds there
    stable: list = field(default_factory=list)  # both ways: no other mode possible there
    bad: list = field(default_factory=list)     # where it showed with a second mode (SHG sweep, rough readings)
    n: int = 0

    def at(self, i: float) -> float:
        return self.e_ref + self.slope * (i - self.i_ref)


HOP_MIN = 150.0  # MHz: steps smaller than this are never taken for a hop...
HOP_MOST = 2000.0  # MHz: ...and steps bigger than this always, however far apart its modes are learned to be
SPACING_MOST = 30e3  # MHz: no laser's external modes are further apart than this (a cavity of 5 mm): a jump beyond it
#                      went to another of its chip's modes (thousands of GHz, some), and tells nothing of the spacing
ROUGH_MIN = 20.0  # MHz: a reading off its mode's line by less than this is never taken for two modes


@dataclass
class MapResult:
    modes: list
    threshold: float = HOP_MIN  # MHz: a bigger step between readings is a hop
    slope: float = 0.0          # MHz/mA within a mode
    spacing: float = 0.0        # MHz between neighbouring modes, 0 if fewer than two seen
    noise: float = 0.0          # MHz rms of single readings about the modes' lines


def analyse(points, step: float) -> MapResult:
    """The modes in a current sweep.

    Within a leg, consecutive readings that differ by more than the threshold are on
    different modes; the threshold is well above the typical step-to-step change. Segments
    are grouped into modes by their frequency extrapolated to a common current with the
    common slope. Wherever a point of a mode is bad (two modes at once, by the SHG sweep) is
    cut out of that mode's ranges, whichever leg it was seen on; and so is a point rough, its
    reading off the line through its neighbours by far more than the readings' noise: running on
    two modes, the laser shows the wavemeter now one, now the other (or a mixture)."""
    legs = {}
    for p in points:
        legs.setdefault(p.leg, []).append(p)
    pairs = []
    for pts in legs.values():
        for a, b in zip(pts, pts[1:]):
            if math.isfinite(a.e) and math.isfinite(b.e) and b.i != a.i:
                pairs.append((a, b))
    if not pairs:
        return MapResult([])
    threshold = max(HOP_MIN, 6.0 * _median([abs(b.e - a.e) for a, b in pairs]))
    slope = _median([(b.e - a.e) / (b.i - a.i) for a, b in pairs if abs(b.e - a.e) <= threshold])
    slope = 0.0 if not math.isfinite(slope) else slope

    segments = []  # (up, [points])
    for pts in legs.values():
        seg = []
        for p in pts:
            if not math.isfinite(p.e) or (seg and abs(p.e - seg[-1].e) > threshold):
                if len(seg) >= 2:
                    segments.append(seg)
                seg = []
            if math.isfinite(p.e):
                seg.append(p)
        if len(seg) >= 2:
            segments.append(seg)
    if not segments:
        return MapResult([], threshold, slope)
    # noise from second differences within segments (the straight line drops out): rms * sqrt(6)
    d2 = [abs(s[k + 1].e - 2 * s[k].e + s[k - 1].e) for s in segments for k in range(1, len(s) - 1)]
    noise = _median(d2) / 0.6745 / math.sqrt(6) if d2 else 0.0
    rough = max(ROUGH_MIN, 5.0 * math.sqrt(6) * noise)
    for s in segments:
        for k in range(1, len(s) - 1):
            if abs(s[k + 1].e - 2 * s[k].e + s[k - 1].e) > rough:
                s[k].rough = True
    i_ref = _median([p.i for p in points])
    tagged = sorted(((sum(p.e - slope * (p.i - i_ref) for p in s) / len(s), s) for s in segments),
                    key=lambda x: x[0])
    groups = []
    for e_ref, s in tagged:
        if groups and e_ref - groups[-1][0][-1] <= threshold / 2:
            groups[-1][0].append(e_ref)
            groups[-1][1].append(s)
        else:
            groups.append(([e_ref], [s]))
    modes = []
    gap = 1.5 * step + 1e-9
    for refs, segs in groups:
        n = sum(len(s) for s in segs)
        m = Mode(sum(r * len(s) for r, s in zip(refs, segs)) / n, slope, i_ref, n=n)
        up, down = [], []
        for s in segs:
            (up if s[0].up else down).append((min(p.i for p in s), max(p.i for p in s)))
        m.bad = _merge([(p.i - step / 2, p.i + step / 2) for s in segs for p in s if p.bad or p.rough], 1e-9)
        m.seen = [(True, a, z) for a, z in _merge(up, gap)] + [(False, a, z) for a, z in _merge(down, gap)]
        m.up, m.down = _subtract(_merge(up, gap), m.bad), _subtract(_merge(down, gap), m.bad)
        m.hold = _subtract(_merge(up + down, gap), m.bad)
        m.stable = _intersect(m.up, m.down)
        modes.append(m)
    gaps = [b.e_ref - a.e_ref for a, b in zip(modes, modes[1:])]
    return MapResult(modes, threshold, slope, _median(gaps) if gaps else 0.0, noise)


@dataclass
class Band:
    """A current range where a mode lases sweeping one way, and the operating current chosen in
    it, to be approached sweeping that way."""
    mode: Mode
    lo: float         # mA, as mapped
    hi: float
    v: float          # scan offset it was mapped at
    up: bool = True   # sweeping up (else down) it lases on lo..hi: park sweeping that way
    hlo: float = 0.0  # mA, the edges of where it holds either way (an edge that is only the
    hhi: float = 0.0  # window's pushed out a little): where it hops off, down and up
    op: float = 0.0   # mA, where to operate
    score: float = 0.0

    @property
    def width(self) -> float:
        return self.hi - self.lo

    @property
    def center(self) -> float:
        return 0.5 * (self.hlo + self.hhi)

    @property
    def margin(self) -> float:
        """mA from the operating point to where it hops off, the nearer way."""
        return min(self.op - self.hlo, self.hhi - self.op)

    @property
    def entry(self) -> float:
        """Where it hops on (or the window's edge it lased from), sweeping its way."""
        return self.lo if self.up else self.hi

    @property
    def way(self) -> str:
        return "up" if self.up else "down"

    @property
    def e(self) -> float:
        """Deviation from the target at the operating current, MHz."""
        return self.mode.at(self.op)


def _nth(n: int) -> str:
    return f"{n}{'th' if 10 <= n % 100 <= 20 else {1: 'st', 2: 'nd', 3: 'rd'}.get(n % 10, 'th')}"


def _steps(a: float, b: float, step: float):
    """Points from a (excluded) to b (included), evenly spaced, at most `step` apart."""
    n = max(1, math.ceil(abs(b - a) / step - 1e-9))
    return [a + (b - a) * k / n for k in range(1, n + 1)]


# ------------------------------------------------------------------ procedure
class Recenter(CavitySteps):
    MAX_MAPS = 3
    REMAP_V = 2.5          # V: after tuning the piezo further than this, map again before checking
    MAX_TUNE = 12
    RELOCK_TRIES = 3
    MIN_MARGIN = 0.15      # mA: the least distance from a hop worth having
    SETTLE_MIN = 0.0       # mA: nowhere holding that, a spot on target with a hop this far at least is settled for
    #                        (none: better on target, though near a hop, than not; its hop's distance only ranks them)
    SETTLE_TRIES = 2       # ...the best few of them (each come back to as it was found)
    SHIFT = 0.15           # mA/V: how far a mode's current range may move per volt of piezo (rather more)
    KV_GUESS = 300.0       # MHz/V, before anything is known
    KV_PLAUSIBLE = (20.0, 3000.0)
    KV_MOVED = 100.0       # MHz: a tuning step that moved it this much tells its tuning, however far off what it went by
    VERIFY_S = 10.0        # s for the cavity lock to show the right peak
    VERIFY_N = 5           # readings in a row on target that prove it
    ARRIVE_S = 5.0         # s at most for the current to get where a quick ramp sent it
    # not lasing
    PANICS = 3             # times it may stop lasing in one recovery
    PANIC_WAIT = 0.5       # s after a jump of the current, before asking the seed power whether it lases
    STOP_MARGIN = 0.5      # mA: stopped lasing at some current, it is kept this much above it from then on
    SEED_SURE = 0.9        # its seed power this share of its usual at least: it lases, though its SHG sweep is flat and
    #                        the wavemeter reads nothing of it (on more than one mode, on the way from one to the next)
    FAR_V = 5.0            # V: stopped lasing with the piezo this far from where it began, the piezo is to blame
    # the walk
    WALK_ROUNDS = 6        # starts afresh (after a hop on the way, say), at most
    HEAL_STEPS = 25        # current trims each way, at most
    HEAL_EXTRA = 2         # trims on, once single-mode, for good measure
    WORSE = 0.05           # an SHG sweep this much worse (badness) than the best is getting worse
    REPARK = 0.3           # mA: walking, the measured current this much below where it was parked high: again
    PARK_BACK = 2          # trims back from where parking high saw the SHG sweep change (or a hop)
    FALL = 0.15            # parking at the top end of its best: an SHG peak this much below what it was, fallen
    EASE_N = 5             # easing off the top of its mode (its SHG signal locked): steps between looks at it...
    EASE_BIG = 0.02        # mA: ...the steps doubled up to this while it rises steeply, ease_step again where it slows
    EASE_FLAT = 3          # ...until this many looks in a row bring no more (it stopped rising)...
    EASE_MAX = 0.5         # mA: ...and no further down than this
    EASE_UNIT = 0.001      # mA: its steps with ease_step 0 (no easing after a relock; the upkeep still eases)
    EASE_WAIT = 0.05       # s after a step, for the SHG lock to follow
    EASE_BACK = 5          # looks, half a second apart, for its SHG signal to be back once the current is put back
    # upkeep (locked: the top of its mode found, and backed off from)
    UP_STEP = 0.005        # mA: a step up towards the top of its mode, and back (small: its cavity lock follows it)...
    UP_MAX = 0.5           # mA: ...at most this far up (no dip by then: left where it was)
    UP_READS = 3           # readings of its SHG signal after each step (their middle)
    # the catch
    CATCH_ROUNDS = 6       # caught afresh (after a hop on the way, say), at most...
    GOES = 6               # ...and this many times catch_tries goes up and down in all
    REPARK_EVERY = 4       # walking from a catch, the current parked high again every this many piezo steps
    HIGHER = 5             # as by hand (by_hand): on its right mode already, its SHG sweep clean: the current up this
    #                        many steps at a time until it is not, so that it comes down onto the top end of its mode
    LOWER = 0.2            # mA: ...a reset comes down this far below where it ran at most: off the low end of its mode
    #                        is the way not to go
    FAR_PARK = 0.5         # V: ...and its piezo walked further than this from where its current was parked: parked
    REPARKS = 2            # there again, this many times in a recovery at most...
    NEAR_V = 2.0           # V: ...but not over the top end of its mode this close to where coming down did not catch
    NEARLY = 0.1           # mA: it (its goes there); up this much at a time then (a step at least)
    RESETS = 3             # catch rounds that may begin with resets (reset_tries each)
    MEND_STEPS = 8         # current trims each way to bring the SHG peak back up, at most
    FAIR = 0.5             # its SHG sweep single-mode by its look, its peak this share of the optimum's at least: fair,
    #                        left as it is (fair): one sweep reads a narrow peak's height anywhere from half to all
    GO_IN = 2              # caught coming down (the top edge of its mode): this many steps further in, no more
    # the last of it, on target, as by hand with the arrow keys (tap_top)
    TAP_FAR = 5            # taps (HopParams.tap) down at once where its SHG peak is more than...
    TAP_NEAR = 0.1         # ...this far below its best (a second mode still has that much)
    TAP_UP = 15            # steps up at most, until its SHG sweep is not clean any more
    TAP_FALL = 0.05        # not clean: its SHG peak this much lower than at its best (or by its look), looked at twice
    TAP_LOOKS = 3          # looks before it goes up: what its peak is, clean, and how far two looks differ
    TAP_SAME = 0.015       # its peak at its best again: within this of it (or what two looks differ by)...
    TAP_FLAT = 4           # ...and no higher this many looks running: past the top end of its mode
    TAP_IN = 2             # left this many taps below that at least (HopParams.upkeep_back, if that is more)
    TAP_V = 1.0            # V: the piezo moves along with a tap, or a step, no further than this
    WALK_PART = 0.6        # walking the piezo onto the target: this part of what is left a move (slower towards the
    WALK_FAR = 2.0         # end), walk_step times this at most, and the rest of it once that is under WALK_LAST of
    WALK_LAST = 0.25       # walk_step
    RIGHT = 0.4            # the right mode: within this many mode spacings of where it should be
    SPACING_GUESS = 2000.0  # MHz between modes, before anything is known
    TIMEOUT = 600.0        # s a recovery may take (the catch: twice that)

    def __init__(self, p: HopParams, current: float, offset: float, i_lo: float, i_hi: float,
                 v_lo: float, v_hi: float, kv: float = 0.0, cavity: bool = False, quick: bool = True,
                 shg: bool | None = None, act_offset: float = 0.0, i_top: float | None = None,
                 i_clip: float = math.inf, ref=None, upkeep: bool = False, model=None, target: float = math.nan,
                 keep: dict | None = None, policy=None, memory=None, stays=None, ff: float = 0.0):
        """Currents are set currents (what is written); act_offset is the measured current minus
        the set current (with the piezo at `offset`), for showing them as measured, and for the
        nominal current, which is.
        quick: if the laser is close to its target, first try the piezo alone (after a cavity
        lock caught the wrong peak, say); else always map, which finds the best mode (the walk
        is always as quick as it can be).
        cavity: its DLC pro has it locked to a cavity (take that over, relock it after).
        shg: it has an SHG stage (by default p.shg).
        i_top: the most current a panic (not lasing) may jump to; the rest stays within i_lo..i_hi.
        These are set currents with the piezo at `offset`: the window is on the measured current,
        which the DLC pro's feedforward moves with the piezo, so it moves with the piezo too
        (window()). i_clip: the controller's own limit on the set current.
        ref: (piezo voltage, set current) where the laser was on target, on the right mode, before it hopped
        (the catch: by default where it is now). upkeep: not a recovery: locked, the top of its mode found and backed
        off from (upkeep), the locks left as they are. model: the laser's own (lasermodel.LaserModel, from its map:
        the method 'model'), target: THz (what the readings are from). keep: not a recovery either: locked, a second
        mode beginning (its signal dipping: what keep.ModeWatch.alarm said), its current trimmed to where the signal
        is back up (keep), the locks left as they are. policy: learned for its model (learned.Policy: the method
        'learned'), memory: what its recoveries by that found on the laser itself (learned.Memory). stays: where its
        recoveries left it of late and how long it stayed there (Stays): where it did not hold, it is not left again
        (shift_off). ff: mA/V: the feedforward its DLC pro was set to, switched off by this program while it recovers
        the laser and holds it (0: not: it is as the DLC pro has it: current_setup)."""
        self.p = p
        self.quick = quick
        self.I0, self.V0 = current, offset  # where the laser was when this began (where it lases, after a panic)
        self.I_start = current
        self.I, self.V = current, offset    # where it is now
        self.v_lo, self.v_hi = v_lo, v_hi
        self._lo, self._hi = i_lo, i_hi     # the window, as set currents with the piezo at V0 (_lo: raised by
        self._top = max(i_hi if i_top is None else i_top, i_hi)  # where it stopped lasing)
        self.i_clip = i_clip
        self.ff = 0.0                       # mA/V: the feedforward moves the measured current this much per volt
        self.ff_said = 0.0                  # mA/V: its factor, as the DLC pro has it...
        self.ff_known = True                # ...and whether what it does has been seen (at the first piezo move)
        self.ff_off = float(ff)             # mA/V: its factor, switched off meanwhile by this program (0: not)
        self.act_offset = act_offset
        self._nominal = p.i_nom - act_offset if p.i_nom else current  # as a set current, the piezo at V0
        self.parked = None                  # mA measured where the walk last parked the current high
        self.edge = None                    # 'lo' or 'hi': swept there from the other end, not moved since
        self.modes = []                     # of the last map
        self.e0 = math.nan                  # MHz from the target when it began
        self.home = None                    # sweeping up (True) or down to I0 gives the mode it began on
        self.final_act = None               # mA measured at the end
        guess = kv or p.kv
        self.kv = guess or self.KV_GUESS    # MHz/V, sign included
        self.kv_known = bool(guess)
        self.kv_measured = False
        self._kv_try = None                 # a first measurement, waiting for confirmation
        self.kv_tuned = False               # the piezo's tuning learned from what tuning it did in this recovery...
        self.kv_model = False               # ...or its model's (at a current as measured: as set, the feedforward's
        #                                     part added)
        self.cavity = cavity
        self.spacing = p.spacing if 0.0 < p.spacing <= SPACING_MOST else 0.0
        self.threshold = self.hop_size(self.spacing) if self.spacing else 1000.0
        self.noise = 3.0                    # MHz rms of a reading, until a map measures it
        self.slope = 0.0                    # MHz/mA within a mode, once mapped
        self.t = math.nan
        self.e = math.nan
        self.e_at = None                    # (current, piezo) where it was read last
        self.stage = "starting"
        self.maps = 0
        self.readings = 0
        self.notes = []
        self.learned = {}                   # HopParams fields to keep, beyond kv and spacing
        self.record = {"notes": [], "maps": [], "sweeps": []}
        self.model, self.target = model, target
        self.policy, self.memory = policy, memory
        self.stays = stays
        self.shifts = 0                     # times its place was moved in this recovery (shift_off)...
        self.shifted = None                 # ...and the move that left it where it is: {from, to: mA measured,
        #                                     v_from, v_to, held: s it had stayed where it was moved from, lean: mA
        #                                     from the first place that did not hold}
        self.flown = None                   # by its policy: {turn, way, depth, at: mA measured, tries} of the
        #                                     manoeuvre that brought it back (by_learning)
        self.method = p.how(shg, model is not None and math.isfinite(target), policy is not None)
        self.mapped = None                  # (V, [Point]) of the last map
        # whether it lases
        self.seed_name = ""                 # the parameter that shows the seed power ('': not watched)
        self.seed = math.nan                # mW, as last read
        self.seed_usual = p.seed_ok         # mW, lasing as usual
        self.seed_floor = 0.0               # mW: its TA's power-min
        self.lasing = None                  # True, False, or None: no telling
        self.seen_lasing = False            # it has been seen lasing in this recovery (a reading, an SHG sweep)
        self.ta_on = None                   # its TA was on when this began
        self.panics = 0
        self.dark_at = []                   # V: piezo voltages, far from where it began, where it stopped lasing
        # the walk
        self.trim_way = 1                   # the way a current trim last made the mode single-mode
        self.trims = 0
        self.healed_hop = False             # it hopped while being trimmed single-mode
        self._hop = False                   # the last trim was a hop
        self.last_look = (None, "")         # the last SHG sweep's verdict
        self._looked = None                 # (current, offset) it was taken at
        self._slopes = deque(maxlen=9)
        # the catch
        self.v_ref, self.i_ref = ref if ref is not None else (offset, current)  # the right mode on target there
        self.ref_was = self.v_ref, self.i_ref  # (as it was told: on_target_at moves the one above)
        self.ref_given = ref is not None
        # the piezo voltage the reset and the catch go back to: where it was last on target as it should be, if that was
        # of late, else the optimum's. Its cavity drifts, the piezo making up for it (a relock walks it, its DLC pro's
        # lock adds to it), while what picks its mode does not move with the piezo: its right mode is at its best where
        # the piezo has been taken since, not where it was when the optimum was taken. The 739 nm master's on 28
        # October: 102.51 V, taken four days before, when it was on target at 104.9 V (its relocks had walked it
        # there) and 106 V (its lock's own share): the right mode near its edge there, missed by 6 resets in 7
        self.v_opt = self.v_ref if self.ref_given or not p.optimum else p.opt_v
        self.v_from = ("where it was last on target" if self.ref_given else "the optimum's" if p.optimum else
                       "where it began")
        self.ratio_known = p.shg_ratio      # its SHG peak scanned over its intra-cavity signal locked, as learned...
        self.ratio_read = p.shg_keeps > 0   # ...its peaks read by their highest samples (CavitySteps.true_top)...
        self.ratio = p.shg_ratio or 1.0     # ...as it is taken (not known: 1)
        self.caught = None                  # (V, mA measured) where the right mode was caught, if it was
        self.tries = 0                      # goes up and down
        self.q = None                       # the last SHG peak, of the optimum's (None: no telling)
        self.q_best = 0.0                   # ...the best on the mode it is on
        self.top_best = 0.0                 # V: the tallest SHG peak (peak_top) in this recovery
        self.hops = []                      # MHz: hops seen (mode spacings, or a few)
        self.fell_back = ""                 # the right mode not caught (why): walked the mode it was on instead
        self.seen_right = 0                 # goes that saw the right mode
        self.q_right = 0.0                  # ...its best SHG peak on them
        self.parked_room = None             # mA: parked by the wavemeter alone (center), how far from where it ends
        self.narrow = ""                    # ...the right mode alone over too little of the window for that (why)
        self.tapped = None                  # (from, to, the top end), mA measured: its current parked a tap at a time
        #                                     (tap_top; its to None: as it was)
        self.topped = None                  # (from, to), mA measured: on the right mode, not caught, the current
        #                                     parked at the top end of where it is at its best (park_top) all the same
        self.hop_d = None                   # mA: its last margins' check that found a hop, how far from where it
        #                                     began it read the laser on its mode last before (None: no telling)
        self.spots = []                     # where it was on target, but its margins' check found a hop nearer than
        #                                     wanted: {v, up, i, e, d, how} (keep_spot), settled for if nowhere holds
        self.settled = None                 # ...the one settled for (settle_best)
        self.parked_e = math.nan            # MHz: where park left it, before the piezo moved (the middle of three)
        self.upkeeping = upkeep or keep is not None  # not a recovery: the upkeep...
        self.upkept = None                  # ...(mA measured: where it began, the top of its mode, where it is left;
        #                                     back up below the top)
        self.keeping = keep                 # ...or keeping it off the edge of its mode (what its watch said)...
        self.kept = None                    # ...and how that went: {mended, way, from, to, dip, level, base, why}
        self.keep_hand = False              # (as by hand, its SHG signal watched: keep_by_hand)
        self.keep_lost = False              # (moving its current lost its signal, its lock or its mode)
        self.keep_off, self.keep_blind, self.keep_noise, self.keep_scatter = None, "", 0.0, 0.0
        self.back_pace = 0.0                # s a step_max of the way back, put back by the Runner (a keeping: its
        #                                     locks are on, and follow; 0: at once)
        self.fringes = None                 # what is left of its fringes on the wavemeter, at its last reading (the
        #                                     Runner's, if that is watched)
        fine = min(max(p.fine, 1e-4), STEP_MAX) if p.smooth and p.fine > 0 else STEP_MAX
        self.step_max = min(self.UP_STEP, fine) if self.upkeeping else fine  # mA: the most the Runner moves the
        #                                     current a write (by steps: STEP_MAX, as before the ramps)
        self.v_fine = max(p.fine_v, 1e-3) if p.smooth and p.fine_v > 0 else math.inf  # V: ...and the piezo
        self.gap = 0.0                      # s between the wavemeter's readings of it, as its sweeps saw it (0: not yet)
        self.back_at = ""                   # by its model: back where it was on target, come to sweeping this way
        self.short_at = None                # by its model: (mA measured, its turning point or None) of the short way
        #                                     that brought it back (short_way)
        self.resets_done = 0                # resets (the catch, after a hop: piezo and current to nominal, ...)
        self.reset_rounds = 0               # ...catch rounds that began with them
        self.reset_hit = None               # (V, mA measured) where a reset brought it back onto its right mode
        self.parked_v = math.nan            # V: the piezo where its current was parked last, as by hand (settle_top)
        self.reparked = 0                   # ...times it was parked again, its piezo walked on from there
        self.not_above = []                 # V: where its goes, from above, did not catch it (catch)
        CavitySteps.__init__(self, p.shg if shg is None else shg)

    # ---------------------------------------------------------------- helpers
    @property
    def timeout(self) -> float:
        """s it may take (Runner)."""
        return 2 * self.TIMEOUT if self.method == "catch" else self.TIMEOUT

    def mA(self, i: float, v: float | None = None) -> float:
        """A set current as measured, with the piezo at v (where it is, by default): the feedforward moves the
        measured current with the piezo."""
        return i + self.act_offset + self.ff * ((self.V if v is None else v) - self.V0)

    def window(self, v: float | None = None):
        """(lowest, highest, highest for a laser that does not lase) set current with the piezo at v (where it
        is, by default): the window is on the measured current, so with the feedforward on it follows the piezo."""
        s = self.ff * ((self.V if v is None else v) - self.V0)
        return max(self._lo - s, 0.0), min(self._hi - s, self.i_clip), min(self._top - s, self.i_clip)

    @property
    def i_lo(self) -> float:
        return self.window()[0]

    @property
    def i_hi(self) -> float:
        return self.window()[1]

    @property
    def i_top(self) -> float:
        return self.window()[2]

    @property
    def nominal(self) -> float:
        """The nominal current as a set current, with the piezo where it is."""
        return self._nominal - self.ff * (self.V - self.V0)

    def by_hand(self) -> bool:
        """Is its current set as by hand (the catch)? From above, slowly down onto its right mode, and left at the
        highest current at which it is on that with a clean SHG sweep. Off the low end of its mode a laser jumps far
        away, or stops lasing, at once, and has to be brought up and down again; off the top end its SHG peak falls and
        a second and third come up first, and little is lost. With its SHG sweep to go by, and without probe."""
        return self.method == "catch" and bool(self.shg_ok) and not self.p.probe

    def set_for(self, a: float) -> float:
        """The set current that measures a (mA), with the piezo where it is."""
        return a - self.act_offset - self.ff * (self.V - self.V0)

    def ran_at(self, v: float) -> tuple:
        """(highest, lowest) current, mA measured, it has run at on its right mode, on target, with the piezo at v:
        where it was last (ref, if that was of late), and at its optimum (else its nominal current); where it began, if
        neither is known. Both: its current may have sunk since its optimum was taken (its feedforward moving it as its
        lock makes up for a drift), or its mode moved."""
        p = self.p
        at = [self.mA(self.i_ref, v)] if self.ref_given else []
        at += [p.opt_i] if p.optimum else [p.i_nom] if p.i_nom else []
        at = at or [self.mA(self.I0, self.V0)]
        return max(at), min(at)

    def allowed(self, v: float):
        """(lowest, highest) set current any write may have with the piezo at v: the window (up to i_top), or as far
        as where the recovery began, if that was outside it (on the way in, and back on failure)."""
        lo, _, top = self.window(v)
        start = self.I_start - self.ff * (v - self.V0)
        return min(lo, start), max(top, start)

    def note(self, text: str):
        self.notes.append(text)
        self.record["notes"].append([round(self.t, 2) if math.isfinite(self.t) else None, text])
        log.info("recenter: %s", text)

    def _got(self, reading):
        self.t, self.e = reading
        self.e_at = (self.I, self.V)
        self.readings += 1
        self.seen_lasing |= math.isfinite(self.e)
        return self.e

    def read_here(self) -> bool:
        """The wavemeter read it where it is now (a valid reading since it was last moved): it lases."""
        return math.isfinite(self.e) and self.e_at == (self.I, self.V)

    def stopped(self) -> NotLasing:
        """It does not lase: where it stopped, if it has been seen lasing in this recovery."""
        self.lasing = False
        return NotLasing(self.I if self.seen_lasing else None)

    def read(self):
        return self._got((yield Read()))

    def move(self, current=None, offset=None, read=True, check=True, top=False):
        """Set current and/or offset (within their windows; top: the current up to i_top), then (read)
        a fresh reading. The window is on the measured current: with the feedforward on, a piezo move
        takes the set current along where it would leave the window. The way there is in steps that
        change the measured current by STEP_MAX at most (a step: the piezo, then the current, or the other
        way round where the piezo takes the measured current away from where the current takes it: never
        out of the window meanwhile). check: with the seed power watched, ask it whether the laser still
        lases after each step down; and if the wavemeter has no valid reading of it, ask the SHG sweep
        (alive). Raises NotLasing if it does not lase. The first time the piezo moves, whether the feedforward
        does what its factor says is seen first (check_ff)."""
        if offset is not None and not self.ff_known:
            yield from self.check_ff(min(max(offset, self.v_lo), self.v_hi))
        return (yield from self._move(current, offset, read, check, top))

    def hurry(self, moves):
        """Moves that cannot wait (it does not lase, and its TA switches itself off without seed): each write as
        large as a write may be (STEP_MAX; the piezo's whole), not HopParams.fine: a tenth of the round trips to
        its controller."""
        was = self.step_max, self.v_fine
        self.step_max, self.v_fine = STEP_MAX, math.inf
        try:
            return (yield from moves)
        finally:
            self.step_max, self.v_fine = was

    def sweep(self, current=None, offset=None, per: float = 0.0, rate: float = 0.0, watch=None, check=True,
              top=False, rest=True, names=(), every: float = 0.0, silence: float = 0.0):
        """The current (and the piezo, if given: the two together, on a straight line) steadily to there, within
        their windows (top: the current up to i_top), read on the way: a Sweep, `per` mA a reading (HopParams.step
        by default) at the rate the wavemeter reads the laser, or `rate` mA/s; watch(sample): True stops it there.
        Returns the Swept (its samples: every reading on the way with the current it was read at, then one at rest
        unless it was stopped). check: with the seed power watched, that is read on the way too, every SEED_S (or
        every STEP_MAX of the way, if that is sooner), and the ramp stops where it says the laser stopped lasing
        (NotLasing, from where that was); and if the wavemeter
        lost it on the way, the SHG sweep (or the seed) is asked (alive). names: parameters read on the way besides,
        every `every` s (samples with their values, which watch is asked about too). silence: s without a valid
        reading that stop it where it is (Swept.silent). The readings count as any (self.e, self.t: the last)."""
        v = self.V if offset is None else min(max(offset, self.v_lo), self.v_hi)
        if offset is not None and not self.ff_known:
            yield from self.check_ff(v)
        lo, hi, tp = self.window(v)
        i = min(max(self.I if current is None else current, lo), tp if top else hi)
        self.edge = None
        seed = check and bool(self.seed_name)
        dark = []

        def seen(s: Sample):
            if s.values is not None:
                if seed and _num(s.values[-1]):
                    self.seed = float(s.values[-1])
                    self.lasing = self.lases(self.seed)
                    if self.lasing is False:
                        dark.append(s)
                        return True
                if not names:
                    return False
            return watch is not None and watch(s)

        per = per or self.p.step
        pace = rate if rate > 0 else min(max(per / (self.gap or Runner.GAP), Runner.RATE[0]), Runner.RATE[1])
        asked = min(self.SEED_S, STEP_MAX / pace)  # (its seed: every STEP_MAX of the way at least, as by steps)
        got = yield Sweep(i if current is not None or abs(i - self.I) > 1e-12 else None,
                          v if offset is not None else None, rate, per, seen,
                          tuple(names) + ((self.seed_name,) if seed else ()),
                          min(every, asked) if names and seed else every if names else asked, rest, silence)
        self.I, self.V = got.current, got.offset
        if got.gap > 0:
            self.gap = got.gap
        reads = [x for x in got.samples if x.e is not None]
        self.readings += len(reads)
        if reads:
            last = reads[-1]
            self.t, self.e = last.t, last.e
            self.e_at = (self.I, self.V) if last.rest else None
            self.seen_lasing |= any(math.isfinite(x.e) for x in reads)
        if dark:
            raise NotLasing(dark[0].i)  # (where it stopped lasing)
        if check and reads and not any(math.isfinite(x.e) for x in reads[-3:]) and (yield from self.alive()) is False:
            raise self.stopped()  # the wavemeter lost it on the way: it stopped lasing, by the SHG sweep (or seed)
        return got

    SEED_S = 0.2      # s: sweeping, its seed power is read this often (does it still lase?)
    FF_PROBE = 0.1    # mA: the feedforward is seen by a piezo step that would move the measured current this much...
    FF_TELLS = 0.04   # mA: ...a step that would move it less than this tells nothing (not seen then)

    def check_ff(self, toward: float):
        """Whether the feedforward moves the measured current as its factor says when the piezo moves (on a DL pro
        whose piezo the scan's offset moves, its scan off, it adds nothing: it follows the scan alone): a piezo step
        toward `toward` (as far as would move the current FF_PROBE if it did, no further), the current as set kept
        (in its window either way), the measured current read before and after; what it moved by, the set
        current's move taken off, is the feedforward's. From then on the current is reckoned by that, and it is kept
        for the next recovery (HopParams.ff_set, ff_act)."""
        said, v0, i0 = self.ff_said, self.V, self.I
        step = math.copysign(min(abs(toward - v0), self.FF_PROBE / abs(said)), toward - v0)
        if abs(said * step) < self.FF_TELLS:
            return  # (too small a move to tell: the next)
        self.ff_known = True  # (seen now, or not at all: once)
        a = yield from self.current_now()
        yield from self._move(offset=v0 + step, read=False)
        b = yield from self.current_now()
        if not (_num(a) and _num(b)):
            return
        seen = (b - a - (self.I - i0)) / step
        ff = ff_does(said, seen)
        if ff is None:
            self.note(f"feedforward {said:+.4f} mA/V: the current moved {b - a:+.3f} mA as the piezo moved "
                      f"{step:+.2f} V (nothing seen of the feedforward, as its factor says it is)")
            return
        how = ("adds nothing as the piezo moves (the scan's offset moves it, its scan off: the feedforward follows the "
               "scan alone): the current is reckoned so, and moved along as the piezo tunes it" if not ff else
               "moves the current as its factor says" if ff == said else
               f"moves the current {seen:+.3f} mA/V, not as its factor says: reckoned so from now on")
        self.ff = ff  # (the window, the floor, where it began: set currents at V0, the measured ones reckoned anew)
        self.learned["ff_set"], self.learned["ff_act"] = said, round(ff, 4)
        self.note(f"feedforward {said:+.4f} mA/V: it {how} (the piezo {step:+.2f} V, the current {b - a:+.3f} mA)")
        if self.ff_soft:  # (this step's too, as its feedforward would have moved it)
            if not self.kv_model and not self.kv_tuned:  # (the tuning it went by, the current kept: the current's
                self.kv += self.ff_soft * self.slope    # part added now that it moves along)
            yield from self._move(current=self.I + self.ff_soft * step, read=False)

    @property
    def ff_soft(self) -> float:
        """mA/V: what of its feedforward the DLC pro does not do itself as the piezo moves (seen: check_ff), which the
        piezo's tuning steps (tune, measure_kv) do instead, the current moved along: on the lab's DL pros, all of it,
        so that a mode that holds over a narrow range of current (its band moving with the piezo, as the feedforward
        set is meant to follow) is not left behind."""
        return self.ff_said - self.ff if self.ff_known else 0.0

    @property
    def ff_drift(self) -> float:
        """mA/V: what a place on its mode moves by as the piezo moves at one and the same frequency, making up for a
        drift of its cavity (or for its current moved): with its feedforward switched off by this program, nothing:
        which currents its mode holds over goes with the laser's frequency, not with the piezo that keeps it there (the
        739 nm master's holds from 70.36 to 70.69 mA on target, whatever its piezo's voltage was in two months; its
        feedforward took it 0.25 mA down as its lock made up for a night's drift, off the low end). Else as
        ff_soft (its lock moves its current along so)."""
        return 0.0 if self.ff_off else self.ff_soft

    def current_now(self):
        """The measured current (mA), once it has stopped changing (ARRIVE_S at most); None if it cannot be read."""
        last = None
        for _ in range(int(self.ARRIVE_S / 0.1)):
            (act,) = yield Get(("dl:cc:current-act",))
            if not _num(act):
                return None
            if last is not None and abs(act - last) <= 0.005:
                return float(act)
            last = act
            yield Wait(0.1)
        return float(last)

    def _move(self, current=None, offset=None, read=True, check=True, top=False):
        i0, v0 = self.I, self.V
        v = v0 if offset is None else min(max(offset, self.v_lo), self.v_hi)
        lo, hi, tp = self.window(v)
        i = min(max(i0 if current is None else current, lo), tp if top else hi)
        self.edge = None
        watch = check and bool(self.seed_name)
        n = max(1, math.ceil(abs(self.ff * (v - v0)) / STEP_MAX - 1e-9))  # (the piezo moves the current too)
        if watch:
            n = max(n, math.ceil((self.mA(i0, v0) - self.mA(i, v)) / STEP_MAX - 1e-9))  # down: asked every STEP_MAX
        last, v_last = i0, v0
        for k in range(1, n):
            vk = v0 + (v - v0) * k / n
            lk, hk, tk = self.window(vk)
            ik = min(max(i0 + (i - i0) * k / n, lk), tk if top else hk)
            self.I, self.V = ik, vk
            yield from self._step(ik if abs(ik - last) > 1e-12 else None, vk if offset is not None else None, last,
                                  v_last, False)
            last, v_last = ik, vk
            if watch and (yield from self.lasing_now()) is False:
                raise NotLasing(ik)  # (where it stops lasing, if it does)
        self.I, self.V = i, v
        cur = i if current is not None or abs(i - last) > 1e-12 else None
        if watch:
            yield from self._step(cur, v if offset is not None else None, last, v_last, False)
            if (yield from self.lasing_now()) is False:
                raise NotLasing(self.I)
            e = (yield from self.read()) if read else None
        else:
            reading = yield from self._step(cur, v if offset is not None else None, last, v_last, read)
            e = self._got(reading) if read else None
        if read and check and not math.isfinite(e) and (yield from self.alive()) is False:
            raise self.stopped()  # the wavemeter lost it: it stopped lasing, by the SHG sweep (or seed)
        if read and self.method in ("walk", "catch"):
            self.record.setdefault("walk", []).append(
                [round(self.V, 4), round(self.mA(self.I), 4), round(e, 1) if math.isfinite(e) else None, None])
        return e

    def _step(self, current, offset, i_was: float, v_was: float, read: bool):
        """One step of a move: Move(current, offset), the piezo first (as the Runner does it), or the current first
        where the piezo, through the feedforward, takes the measured current the other way (it comes back in, the
        window's edge never passed meanwhile). Returns what the last Move gets back."""
        if current is not None and offset is not None and self.ff * (offset - v_was) * (current - i_was) < 0:
            lo, top = self.allowed(v_was)
            if lo - 1e-9 <= current <= top + 1e-9:  # (unless the current would leave its window meanwhile: at its
                yield Move(current, None, False)     # edge, the piezo first, which brings it in)
                return (yield Move(None, offset, read))
        return (yield Move(current, offset, read))

    def come_to(self, up: bool):
        """To the bottom of the window by way of its top (up: ready to sweep up), or to the top by
        way of the bottom: the laser is then on the mode a full sweep leaves it on there, as at
        the start of the map's sweep that way. No readings: the ramps are quick."""
        want, there, other = ("lo", self.i_lo, self.i_hi) if up else ("hi", self.i_hi, self.i_lo)
        if self.edge == want:
            return
        if self.edge != ("hi" if up else "lo"):
            yield from self.move(current=other, read=False)
        yield from self.move(current=there, read=False)
        yield from self.arrive()
        self.edge = want

    def arrive(self):
        """After a quick ramp, until the measured current stops changing (if the controller limits
        its slew rate, it lags behind what is set), at most ARRIVE_S."""
        last = None
        for _ in range(int(self.ARRIVE_S / 0.1)):
            (act,) = yield Get(("dl:cc:current-act",))
            if not isinstance(act, (int, float)) or isinstance(act, bool) or not math.isfinite(act):
                return
            if last is not None and abs(act - last) <= 0.005:
                return
            last = act
            yield Wait(0.1)

    def ask(self, text: str):
        """Step by step: wait for the user before doing what `text` says."""
        if self.p.confirm:
            yield Confirm(text)

    # -------------------------------------------------------- is it lasing?
    def seed_setup(self):
        """Which parameter shows the seed power (by default the TA's seed photodiode, if it has a TA),
        how much of it means lasing (seed_min of its usual, learned; no less than the TA's own
        power-min), and whether it lases now. Its emission off, there is nothing to do."""
        names = self.p.seed_names
        if not names:
            return
        values = yield Get(tuple(names) + (SEED_FLOOR, TA_ON, TA_EMISSION, "emission"))
        seeds, (floor, ta, ta_emits, emission) = values[:len(names)], values[len(names):]
        if emission is False:
            raise Failed("its emission is off")
        name = next((n for n, v in zip(names, seeds) if _num(v)), "")
        if not name:
            if self.p.seed.strip().lower() != "auto":
                self.note(f"cannot read {names[0]}: not watching whether it lases")
            return
        self.seed_name, self.seed = name, float(seeds[names.index(name)])
        self.seed_floor = float(floor) if _num(floor) and floor > 0 else 0.0
        self.ta_on = (ta and ta_emits is not False) if isinstance(ta, bool) else None
        self.lasing = self.lases(self.seed)
        least = self.p.seed_least(self.seed_usual, self.seed_floor)
        self.note(f"seed power {self.seed:.2f} mW" + (f" (it lases above {least:.2f} mW)" if least else "")
                  + (": NOT LASING" if self.lasing is False else ""))

    def lases(self, seed: float):
        """True, False, or None: no telling (yet)."""
        least = self.p.seed_least(self.seed_usual, self.seed_floor)
        return seed >= least if least > 0 else None

    def lasing_now(self):
        """Read the seed power: True lasing, False not, None no telling."""
        if not self.seed_name:
            return None
        (s,) = yield Get((self.seed_name,))
        if not _num(s):
            return None
        self.seed = float(s)
        self.lasing = self.lases(self.seed)
        return self.lasing

    def seed_full(self) -> bool:
        """Is its seed power, as read last, what it usually is (SEED_SURE of it at least)?"""
        return bool(self.seed_name) and self.seed_usual > 0 and self.seed >= self.SEED_SURE * self.seed_usual

    def tells_lasing(self) -> bool:
        """Can it tell whether the laser lases (by its seed power, or its SHG sweep)?"""
        return bool(self.seed_name) or bool(self.shg_ok)

    def alive(self, seen: bool = False):
        """Does it lase? With its SHG cavity scanned (and its TA on), by the sweep: resonances, or flat
        (not lasing, a laser sends broadband light, which a seed photodiode takes for lasing and no
        cavity resonates with); else, or if a flat sweep may be its scan's doing, by the seed power.
        True, False, or None (no telling). Its sweep flat and the wavemeter reading nothing of it, but its seed power as
        usual (seed_full): None. Between two of its modes a laser runs on both for a while, or on many: its light is all
        there, and nothing narrow in it; a step further it is on one again (the 739 nm master was said not to lase 11
        times in two months so, its seed power 0.97 of its usual at least each time; the last left it 2 mA high, off
        its mode, unlocked). seen: False then: seen it must be (a whole go showed nothing of it: dark_still)."""
        if self.shg_ok and self.shg_scanning:
            on, emits = yield Get((TA_ON, TA_EMISSION))
            if on is not False and emits is not False:
                m = yield from self.shg_sweep(check=False)
                if m is not None and self.sweep_lases(m):
                    self.lasing = True
                    return True
                if m is not None and self.flat_is_dark():
                    self.lasing = bool((yield from self.read_through()))
                    if not self.lasing and not seen and self.seed_full():
                        self.lasing = None
                    return self.lasing
        return (yield from self.lasing_now())

    def read_through(self):
        """Its SHG sweep flat: does the wavemeter read it here all the same (it lases, its light too broad for the
        SHG cavity)? Read afresh if it has not been since it was moved, unless its seed power says it does not lase
        (no time lost then: with too little seed its TA switches itself off). A laser that does not lase gives the
        wavemeter nothing to read."""
        if self.read_here():
            return True
        if (yield from self.lasing_now()) is False:
            return False
        yield from self.read()
        return self.read_here()

    def flat_is_dark(self) -> bool:
        """Does a flat SHG sweep mean no narrow-band light reaches the SHG cavity (rather than a scan that misses
        the resonances)? Yes if the sweep has shown resonances (in this recovery, or locked at the start, or as
        learned), or if the wavemeter has no valid reading of it either."""
        return self.sweep_tells or not math.isfinite(self.e)

    def dark(self):
        """The SHG sweep is flat where it should not be: no narrow-band light reaches the SHG cavity. Its TA off:
        say so (Failed). The wavemeter reading it here, it lases, its light too broad for the SHG cavity (at the top
        of its mode, a second mode beginning, it can collapse into broadband light, as Sirius's did): said, and the
        sweep goes for one that is not single-mode; so too with its seed power as usual (seed_full: alive). Else the
        laser does not lase: NotLasing (a laser that does not lase gives the wavemeter nothing to read)."""
        on, emits = yield Get((TA_ON, TA_EMISSION))
        if on is False or emits is False:
            raise Failed(f"its TA is off (no light reaches the SHG cavity): switch it on again (the laser was left at "
                         f"{self.mA(self.I):.2f} mA)", keep=True)
        if (yield from self.read_through()):
            self.note(f"at {self.mA(self.I):.2f} mA the SHG sweep is flat, but the wavemeter reads it "
                      f"({self.e:+.0f} MHz from the target): it lases, its light too broad for the SHG cavity (a "
                      f"second mode beginning?)")
            return
        if self.seed_full():
            self.note(f"at {self.mA(self.I):.2f} mA the SHG sweep is flat and the wavemeter reads nothing of it, but "
                      f"its seed power is as usual ({self.seed:.2f} mW): it lases, on more than one mode")
            return
        self.note(f"at {self.mA(self.I):.2f} mA the SHG sweep is flat: it does not lase")
        raise self.stopped()

    def dark_still(self, pts):
        """At the end of a way down (pts: [mA measured, MHz or None, ...], in order), the wavemeter reading nothing of
        it, though its seed power is as usual: between two modes, it would have been read again further on. Its SHG
        sweep flat here too, it does not lase after all, its seed photodiode taking broadband light for lasing:
        NotLasing, from where it was read last."""
        if math.isfinite(self.e) or not self.seed_full() or (yield from self.alive(seen=True)) is not False:
            return
        last = next((x[0] for x in reversed(pts) if x[1] is not None), None)
        self.note(f"nothing read of it down to {self.mA(self.I):.2f} mA, and its SHG sweep flat: it does not lase, "
                  f"though its seed power is as usual ({self.seed:.2f} mW)")
        raise NotLasing(None if last is None else self.set_for(last))

    def panic(self, why: str, where: float | None = None):
        """It does not lase. At once (nobody is asked): the cavity lock off (it would fight), the
        current up to nominal + jump, then a mA at a time up to nominal + jump_max until it lases;
        then slowly (ramp mA/s) back down to the nominal current, watching that it keeps lasing. If
        it stops again on the way down, it is never let that low again: up once more, and down to a
        little above that. where: the current it stopped lasing at, if known: never that low again
        either; unless the piezo was more than FAR_V from where it began (the catch's try from the
        optimum's piezo voltage +- pc_try, say): its feedback fading there, not the current, so the
        piezo goes back first, the current still up, and no floor is kept (nor tried there again).
        That floor never takes from it the currents it ran at (by_hand: LOWER below them at most):
        its current sunk to where it stopped, it is to run where it did before, come to from above.
        Its seed power not saying so (its SHG sweep and the wavemeter did), it is to be seen again by
        those; and on the way down only STOP_MARGIN of the way with nothing seen of it means it
        stopped (between two modes there is nothing to see for a step or two).
        Afterwards a failure leaves it where this leaves it, lasing, rather than where it began.
        Raises Failed if it does not lase even at nominal + jump_max (the current is put back),
        keeps stopping, lases only above the window, or its TA switched itself off (those three
        leave it lasing)."""
        p = self.p
        self.panics += 1
        away = abs(self.V - self.V0) > self.FAR_V  # (the catch's try from v_opt +- pc_try, say)
        self.note(f"not lasing ({why})" + (f": seed power {self.seed:.2f} mW" if self.seed_name else "")
                  + ", current up at once" + (f", and the piezo back from {self.V:.2f} to {self.V0:.2f} V, where it "
                                              f"lased (not tried there again)" if away else ""))
        if self.cavity and not self.unlocked:  # its lock would fight the jump
            yield Set("dl:lock:lock-enabled", False, restore=False)
            self.unlocked = True
        self.home = None
        seen = not self.seed_name or self.lases(self.seed) is not False  # (its seed does not say so: to be seen again)
        floor = None if where is None or away else where + self.STOP_MARGIN  # (away: the piezo's doing)
        if floor is not None and self.by_hand():
            floor = max(where, min(floor, self.set_for(self.ran_at(self.V)[0]) - self.LOWER))
        if away:
            self.dark_at.append(self.V)
        top = min(self.nominal + p.jump_max, self.i_top)
        ups, up = [], p.jump
        while up < p.jump_max - 1e-9:
            ups.append(up)
            up += 1.0
        ups.append(p.jump_max)
        for rounds in range(1, self.PANICS + 2):
            self.stage = "not lasing: current up"
            for up in ups:  # (at once: in writes of STEP_MAX, whatever HopParams.fine)
                yield from self.hurry(self.move(current=max(min(self.nominal + up, top), self.I), read=False,
                                                check=False, top=True))
                yield Wait(self.PANIC_WAIT)
                if (yield from self.alive(seen)) is not False:  # (the SHG sweep shows resonances again, or the seed)
                    break
            else:
                raise Failed(f"not lasing even at {self.mA(self.I):.2f} mA ("
                             + (f"seed power {self.seed:.2f} mW" if self.seed_name and self.lasing is False and not
                                self.shg_scanning else "the SHG sweep flat") + "): look at the laser")
            self.note(f"lasing at {self.mA(self.I):.2f} mA, " + (
                "the SHG sweep shows it again" if self.shg_scanning and self.lasing else
                f"seed power {self.seed:.2f} mW"))
            if away:  # home, the current still high (where it lased with the piezo there), then down as ever
                away = False
                for vk in _steps(self.V, self.V0, 5.0):
                    yield from self.hurry(self.move(offset=vk, read=False, check=False, top=True))
            if floor is not None:
                self.raise_floor(floor)
            if rounds > self.PANICS:
                raise Failed(f"it keeps stopping lasing on the way down: left lasing at {self.mA(self.I):.2f} mA: "
                             f"look at the laser", keep=True)
            self.stage = "lasing again: current slowly back down"
            back = min(max(self.nominal, self.i_lo), self.i_hi)
            stopped = dark = None
            for i in _steps(self.I, back, STEP_MAX) if self.I > back + 1e-9 else []:
                if self.step_max < STEP_MAX:  # (steadily, in fine writes, at that rate; asked every STEP_MAX)
                    yield from self.sweep(current=i, rate=max(p.ramp, 0.01), check=False, top=True, rest=False)
                else:
                    yield from self.move(current=i, read=False, check=False, top=True)
                    yield Wait(STEP_MAX / max(p.ramp, 0.01))
                if (yield from self.alive(seen)) is not False:
                    dark = None
                    continue
                dark = i if dark is None else dark
                if not seen or dark - i >= self.STOP_MARGIN - 1e-9 or i <= back + 1e-9:
                    stopped = dark
                    break
            if stopped is None:
                break
            self.note(f"stopped lasing again at {self.mA(stopped):.2f} mA, on the way down")
            floor = stopped + self.STOP_MARGIN
        self.I0 = self.I + self.ff * (self.V - self.V0)  # (put back on failure, with the piezo as it began)
        self.edge = None
        if self.ta_on:
            on, emits = yield Get((TA_ON, TA_EMISSION))
            if on is False or emits is False:
                raise Failed(f"its TA switched itself off while the seed was low: switch it on again (the "
                             f"laser lases again, at {self.mA(self.I):.2f} mA)", keep=True)
        if self.panics > self.PANICS:
            raise Failed(f"it stopped lasing {self.panics} times: left lasing at {self.mA(self.I):.2f} mA: "
                         f"look at the laser", keep=True)
        self.note(f"lasing again at {self.mA(self.I):.2f} mA" + ("" if self.shg_scanning else
                                                                 f", seed power {self.seed:.2f} mW"))
        yield from self.read()

    def raise_floor(self, lo: float):
        """Never below lo (set mA, with the piezo where it is) from now on: it stopped lasing a little
        lower. The floor is on the measured current, so with the feedforward on it follows the piezo.
        Raises Failed if that leaves no current in the window (it is left lasing where it is)."""
        if lo > self.i_hi + 1e-9:
            raise Failed(f"it stops lasing below {self.mA(lo - self.STOP_MARGIN):.2f} mA, too near the top of "
                         f"the window ({self.mA(self.i_hi):.2f} mA): left lasing at {self.mA(self.I):.2f} mA: "
                         f"look at the laser", keep=True)
        if lo > self.i_lo:
            self._lo = lo + self.ff * (self.V - self.V0)
            self.note(f"from now on, no lower than {self.mA(lo):.2f} mA")

    def tol(self) -> float:
        """How close the piezo must bring it: well inside a cavity lock's capture range."""
        return min(5.0, self.p.tolerance / 10)

    def near(self) -> float:
        """Closer than this to the target, try the piezo alone first."""
        return max(0.3 * self.spacing if self.spacing else 1500.0, 2 * self.p.tolerance)

    def quick_margin(self) -> float:
        """mA: the margins checked when the piezo alone brought it back (near its target it has not hopped: it is on
        the mode it ran on, at the current it ran at): the least worth having, not the margin wanted, which on a
        narrow mode (the lab's 493 nm laser's is some 0.6 mA wide) would itself take it off its mode."""
        return min(self.p.margin, self.MIN_MARGIN)

    # ------------------------------------------------------------------ steps
    def run(self):
        yield from self.current_setup()
        yield from self.seed_setup()
        if self.upkeeping:
            if self.lasing is False:
                raise Failed("not lasing: no upkeep")
            yield from (self.keep() if self.keeping is not None else self.upkeep())
            return (yield from self.finish())
        if self.lasing is False:  # first of all: without seed, its TA may switch itself off
            yield from self.panic("when the recovery began")
        if self.cavity or self.shg:
            yield from self.take_over()
        self.e0 = yield from self.read()
        if self.seed_name and not self.seed_usual and self.lasing is not False and math.isfinite(self.e0):
            self.seed_usual = self.seed  # the wavemeter reads it: lasing, as usual for now
        relocks = 0
        while True:
            try:
                yield from self.come_inside()
                while True:
                    try:
                        yield from {"walk": self.walk, "catch": self.catch_mode, "model": self.by_model,
                                    "learned": self.by_learning}.get(self.method, self.find)()
                    except NoHold:  # (where it was on target nearer a hop than wanted: the best of those, else this)
                        if not (yield from self.settle_best()):
                            raise
                    if (yield from self.shift_off()):  # (not left where it did not hold the last time)
                        break
                    self.flown = self.short_at = self.settled = None  # (it hopped on the way: found again, and what
                    self.back_at = ""                                 # that takes is what is said of it)
                if not self.cavity and not self.shg:
                    return (yield from self.finish())
                if (yield from self.hand_back()):
                    return (yield from self.finish())
                relocks += 1
                if relocks >= self.RELOCK_TRIES:
                    raise Failed(f"relocking failed {self.RELOCK_TRIES} times, last: {self.relock_trouble}",
                                 keep=True)
                yield from self.take_back()
            except NotLasing as stop:
                yield from self.panic(f"at {self.mA(stop.current):.2f} mA, {self.stage}" if stop.current is not None
                                      else f"{self.stage}: not seen lasing in this recovery", stop.current)
                if self.cavity or self.shg:
                    yield from self.take_back()  # whatever it had locked again: off again

    def current_setup(self):
        """With the DLC pro's feedforward on, the piezo moves the current too (feedforward-factor mA/V of the
        measured current): the window, and the floor kept above where it stopped lasing, follow the measured
        current, and no piezo move changes it by more than STEP_MAX at once. Unless it does not: on a DL pro whose
        piezo the scan's offset moves (its scan off), the feedforward follows the scan alone and adds nothing; so
        what it does is seen at the first piezo move (check_ff), and kept (HopParams.ff_set, ff_act) for the next.
        Switched off by this program for the time being (ff_off: the engine), the current is this program's alone to
        move: it moves it along with the piezo, by the same factor, where the piezo tunes the laser to another
        frequency (ff_soft: a mode's currents move with its frequency), and not where the piezo only makes up for
        something else (place)."""
        on, factor = yield Get(("dl:cc:feedforward-enabled", "dl:cc:feedforward-factor"))
        if self.ff_off and on is not True:
            self.ff_said, self.ff, self.ff_known = self.ff_off, 0.0, True
            self.note(f"feedforward {self.ff_said:+.4f} mA/V: switched off by this program while it recovers the laser "
                      f"and holds it, so that no piezo move takes the current down: the current goes where it is put "
                      f"(along with the piezo only as that tunes the laser to another frequency)")
            return
        self.ff_off = 0.0
        if on is True and _num(factor) and factor:
            p = self.p
            self.ff_said = float(factor)
            self.ff_known = bool(p.ff_set) and abs(p.ff_set - factor) < 1e-9  # (seen before, at this factor)
            self.ff = p.ff_act if self.ff_known else float(factor)
            lo, hi, _ = self.window()
            where = f"{self.mA(lo):.2f} … {self.mA(hi):.2f} mA as measured"
            if not self.ff:
                self.note(f"feedforward {self.ff_said:+.4f} mA/V, but as its recoveries saw, it adds nothing when the "
                          f"piezo moves (the scan's offset moves it, its scan off): the current is kept within {where}")
                return
            self.note(f"feedforward {self.ff:+.4f} mA/V: the piezo moves the current too; it is kept within {where}, "
                      f"wherever the piezo goes" + ("" if self.ff_known else " (whether it does, its first piezo move "
                                                                             "shows)"))

    def come_inside(self):
        """Begun with the current outside its window (left high where it lased again after it stopped, say, or
        set there by hand): into it first; or up. From above, as by hand: down slowly (ramp mA/s), asking every
        STEP_MAX whether it still lases, as after a panic; then on down a step at a time, looking at the SHG
        sweep, until it is single-mode (pushed up, it may well have hopped onto the next mode, and go multimode
        before it hops back; whether it lases, the sweep tells too), at most to the bottom of the window, and
        into the mode from its edge (settle_in)."""
        lo, hi, top = self.window()
        if lo - 1e-9 <= self.I <= hi + 1e-9:
            return
        a, above = self.mA(self.I), self.I > hi
        where = f"{self.mA(lo):.2f} … {self.mA(hi):.2f} mA"
        yield from self.ask(f"The current, {a:.2f} mA, is {'above' if above else 'below'} its window ({where}): "
                            + ("down into it, slowly, watching that it lases, and on down until the SHG sweep is "
                               "single-mode" if above else "up into it"))
        self.stage = "the current into its window"
        if not above:
            yield from self.move(current=lo, read=False)
            self.note(f"the current was {a:.2f} mA, below its window ({where}): up into it")
            yield from self.read()
            return
        if self.shg_ok:
            yield from self.shg_scan(True)  # (its sweep tells whether it lases)
        if self.I > top:  # (above even where a panic goes: there at once, ramped)
            yield from self.move(current=top, read=False, check=False, top=True)
        for i in _steps(self.I, hi, STEP_MAX):
            yield from self.move(current=i, read=False, check=False, top=True)
            yield Wait(STEP_MAX / max(self.p.ramp, 0.01))
            if (yield from self.alive()) is False:
                raise NotLasing(i)
        yield from self.read()
        text = f"the current was {a:.2f} mA, above its window ({where}): down into it"
        if self.shg_ok and self.method != "catch":  # (the catch sweeps down from the top by itself)
            ok, _ = yield from self.look("coming down")
            first = self.last_look[1]
            for _ in range(3):  # (one look can pass two modes for one: settle_in's looks may say otherwise)
                while ok is False and (yield from self.trim(-1)):
                    ok, _ = yield from self.look("coming down")
                if ok is False:
                    break  # (the bottom of the window)
                yield from self.settle_in(-1)
                ok = self.last_look[0]
                if ok is not False:
                    break
            below = self.mA(self.I) < self.mA(hi) - 1e-6
            if below or ok is False:
                text += ((f", and on down to {self.mA(self.I):.2f} mA" if below else "") + ": "
                         + (self.last_look[1] if ok is not False else f"still not single-mode ({self.last_look[1]})")
                         + f" (it was {first})")
        self.note(text)

    def finish(self):
        names = ("dl:cc:current-act",) + ((self.seed_name,) if self.seed_name else ())
        act, *seed = yield Get(names)
        if _num(act):
            self.final_act = float(act)
        if seed and _num(seed[0]) and self.lasing is not False and seed[0] > 0:
            self.learned["seed_ok"] = round(float(seed[0]), 3)
        return self.result()

    def find(self, mapped=None):
        """Put the laser on target, on a mode with margins: the quick way if it is near, else map (mapped: the bands
        of a map just made here: those first)."""
        if self.shg_ok:
            yield from self.shg_scan(True)  # its sweep shows how single-mode the laser is, all along
        if mapped is None and self.quick and math.isfinite(self.e) and abs(self.e) <= self.near():
            yield from self.ask(f"The laser is {self.e:+.0f} MHz from its target: tune the piezo onto it")
            if ((yield from self.tune()) == "ok" and (yield from self.check(self.quick_margin()))
                    and (yield from self.mode_ok())):
                return
        lo, hi = self.mA(self.i_lo), self.mA(self.i_hi)
        for k in range(self.MAX_MAPS):
            bands = list(mapped) if k == 0 and mapped is not None else (yield from self.map())
            if not bands:
                yield from self.go_home()
                raise NoHold(f"no mode within {lo:.2f} … {hi:.2f} mA, sweeping up or down, "
                             + ("that the piezo can bring onto the target" if self.kv_measured else "at all")
                             + self.nearest())
            while bands:
                band = bands.pop(0)
                if not (yield from self.park(band)):
                    break                 # not where the map said: map again
                if not self.kv_measured:
                    yield from self.measure_kv()
                    if self.kv_measured:  # the piezo's reach is known now: weigh the others again
                        bands = self.weigh(bands)
                outcome = yield from self.tune(band)  # (out of reach, the piezo goes as far as it may: map there)
                if outcome == "limit":
                    self.note(f"the mode at {self.mA(band.op):.2f} mA is out of the piezo's reach")
                    continue              # next candidate
                if outcome != "ok":
                    break                 # it hopped while tuning: map again, here
                if abs(self.V - band.v) > self.REMAP_V and self.maps < self.MAX_MAPS:
                    break                 # the piezo moved the modes too: map again, here
                held = yield from self.check(max(self.MIN_MARGIN, min(self.p.margin, 0.8 * band.margin)))
                if held and (yield from self.mode_ok()):
                    return
                if not held:  # (on target there all the same: kept, in case nowhere holds the margins wanted)
                    self.keep_spot(band.v, band.up, band.op, self.parked_e,
                                   f"parked at {self.mA(band.op):.2f} mA sweeping {band.way}")
                break                     # too close to a hop: map again, here
        yield from self.go_home()
        raise NoHold(f"no mode that holds reaches the target within {lo:.2f} … {hi:.2f} mA" + self.nearest())

    # --------------------------------------------------------- by its policy
    FLY_TRIES = 3        # manoeuvres its policy may fly before the methods of old take over
    FLY_LEAST = 0.15     # ...each with this chance at least of ending on its right mode, as its policy has it
    FLY_FINE = 0.04      # mA: a write of a manoeuvre's ramps, at most (its piezo: FLY_FINE_V)
    FLY_FINE_V = 0.1     # V
    FLY_RIGHT = 0.3      # on its right mode: within this part of its modes' spacing of where that mode is

    def by_learning(self):
        """Method 'learned': a policy learned for its laser's model (learned.Policy: fitted to thousands of simulated
        hops of lasers like it) says which manoeuvre of its current has the best prospects, and that is flown, as
        learned.fly has it simulated: the piezo going along all the way, to where its right mode stays on target (the
        mode on target where it last ran: ref); its current to a turning point (if any) and held there while its chip
        warms to it; then ramped up or down, a fifth of a mA a reading, until a reading has it on its right mode;
        from where it must have come onto it (its chip lags its current, the reading its chip: learned.entered) as
        deep into it as its policy chose, and held. Read there: on its right mode, the piezo onto the target, and
        done, in seconds. Not on it: its policy is asked again, with where that manoeuvre left it (FLY_TRIES in
        all). What each manoeuvre came to goes into its laser's memory (learned.Memory: its policy's word mended by
        the laser's own). Near its target (a drift, no hop), where it last ran not known, a model of several
        temperatures, no manoeuvre with a chance, or none that brought it back: the model's way (by_model), from
        where it is. Every write is a sweep's or a move's of this recovery's: within its window, in small steps."""
        try:
            import numpy as np

            from . import fastsim, learned
            from .modelhop import Planner
        except ImportError as exc:  # (numpy)
            self.note(f"its policy needs numpy ({exc}): its model's way instead")
            return (yield from self.by_model())
        pol, m = self.policy, self.model
        e = yield from self.steady()
        t_a = self.t
        if (pol is None or not self.ref_given or getattr(m, "T0", None) is not None or not math.isfinite(e)
                or (self.quick and abs(e) <= self.near())):
            return (yield from self.by_model())  # (nothing for it to go by; or a drift, which the piezo alone mends)
        e2 = yield from self.read()
        gap = self.t - t_a if math.isfinite(e2) and 0.02 <= self.t - t_a <= 2.0 else (self.gap or Runner.GAP)
        e = e2 if math.isfinite(e2) else e
        de, vsa = m.ext.spacing, m.v_set_to_act
        b = fastsim.Batch.of(m, 1)
        i_ref, v_ref = self.mA(self.i_ref, self.v_ref), self.v_ref

        def v_for(a: float) -> float:  # the piezo (as set) that has its right mode on target at `a` mA measured
            return float(b.piezo_for(a, i_ref, v_ref + vsa)[0]) - vsa

        def right_at(a: float, v: float) -> float:  # GHz its right mode is from the target at (a mA measured, v V)
            return float(b.mode_ghz(0, a, v + vsa)[0] - b.mode_ghz(0, i_ref, v_ref + vsa)[0])

        def jump_at(x: float, a: float, v: float) -> int:  # external orders from its right mode, by a reading x MHz
            return int(round((x / 1e3 - right_at(a, v)) / de))

        def go(a: float, rate: float, watch=None):  # its current to `a` mA measured, its piezo along: a sweep
            v = min(max(v_for(a), self.v_lo), self.v_hi)
            return (yield from self.sweep(current=a - self.act_offset - self.ff * (v - self.V0), offset=v, rate=rate,
                                          watch=watch, rest=False))

        lo, hi, _ = self.window(self.V)
        lo = min(max(self.mA(lo) - i_ref, -2.5), 0.0)
        hi = max(min(self.mA(hi) - i_ref, 2.5), 0.0)
        jump0 = jump = jump_at(e, self.mA(self.I), self.V)
        if not jump:
            return (yield from self.by_model())  # (on its right mode: off its target for another reason)
        pl = Planner(m, self.target, ref=(i_ref, v_ref))
        self.model_tuning(pl)
        rec = self.record.setdefault("learned", {"key": pol.meta.get("key"), "gap": round(gap, 3), "tries": []})
        x = learned.features(m, i_ref, v_ref + vsa, jump, lo, hi)[0]
        was, tried, memory = (self.step_max, self.v_fine), [], self.memory
        self.step_max, self.v_fine = min(self.step_max, self.FLY_FINE), min(self.v_fine, self.FLY_FINE_V)
        try:
            for k in range(self.FLY_TRIES):
                c = pol.choose(x, lo, hi, bonus=memory.bonus(x) if memory is not None else None,
                               least=self.FLY_LEAST, skip=tried)
                if c is None:
                    self.note("its policy has no manoeuvre with a chance from here"
                              + (" (those tried apart)" if tried else ""))
                    break
                way, rate = c.way, learned.catch_rate(gap)
                turn = "" if c.turn is None else f"to {i_ref + c.turn:.2f} mA and held {pol.hold:.2f} s, then "
                yield from self.ask(f"Its policy: the current {turn}{'up' if way > 0 else 'down'} at {rate:.2f} mA/s, "
                                    f"the piezo along, until a reading has it on its right mode, and {c.depth:.2f} mA "
                                    f"into it ({c.on:.0%} to end on it, {c.margin:.2f} mA from a hop there)")
                self.stage = f"by its policy: {turn}{'up' if way > 0 else 'down'} until it is on its right mode"
                if c.turn is not None:
                    yield from go(i_ref + c.turn, learned.RATE)
                    yield Wait(pol.hold)
                seen = []

                def caught(s: Sample) -> bool:
                    if s.e is None or not math.isfinite(s.e):
                        return False
                    a = self.mA(s.i, s.v)
                    if abs(s.e / 1e3 - right_at(a, s.v)) < self.FLY_RIGHT * de:
                        seen.append(a)
                    return bool(seen)

                yield from go(i_ref + (hi if way > 0 else lo), rate, caught)
                if seen:
                    at = learned.entered(seen[0], way, rate, pol.lag, gap) + way * c.depth
                    yield from go(min(max(at, i_ref + lo), i_ref + hi), learned.RATE)
                yield Wait(pol.hold)
                self.e = math.nan
                e = yield from self.steady()
                a, tried = self.mA(self.I), tried + [c.k]
                jump = jump_at(e, a, self.V) if math.isfinite(e) else None
                rec["tries"].append({"k": c.k, "turn": c.turn, "way": way, "depth": c.depth, "on": round(c.on, 3),
                                     "seen": round(seen[0], 3) if seen else None, "at": round(a, 3),
                                     "v": round(self.V, 3), "e": None if not math.isfinite(e) else round(e, 1),
                                     "jump": jump})
                if memory is not None:
                    memory.add(x, c.k, jump == 0)
                if jump is None:
                    self.note(f"its policy's manoeuvre: no valid reading at {a:.2f} mA, {self.V:.2f} V")
                    break
                if jump == 0:
                    self.model_tuning(pl)
                    self.note(f"its policy: on its right mode at {a:.2f} mA, {self.V:.2f} V ("
                              + ("" if c.turn is None else f"by way of {i_ref + c.turn:.2f} mA, ")
                              + (f"seen on it at {seen[0]:.2f} mA going {'up' if way > 0 else 'down'}" if seen else
                                 "at its window's end") + f"), {e:+.0f} MHz from the target")
                    if (yield from self.tune()) == "ok" and (yield from self.mode_ok()):
                        self.flown = {"turn": None if c.turn is None else round(i_ref + c.turn, 3), "way": way,
                                      "depth": c.depth, "at": round(self.mA(self.I), 3), "tries": k + 1}
                        if memory is not None:
                            self.learned["policy_memory"] = memory.to_list()
                        return
                    self.note("its policy: on its right mode, but the piezo does not bring it onto the target")
                    break
                self.note(f"its policy's manoeuvre ({turn}{'up' if way > 0 else 'down'}"
                          + (f", seen on its right mode at {seen[0]:.2f} mA" if seen else ", not seen on its right mode")
                          + f") leaves it at {a:.2f} mA, {self.V:.2f} V, {e:+.0f} MHz from the target, {jump:+d} modes "
                          f"from its right one")
                x = learned.features(m, i_ref, v_ref + vsa, jump, lo, hi, here=a - i_ref, came=way,
                                     turned=np.nan if c.turn is None else c.turn, jump0=jump0)[0]
        finally:
            self.step_max, self.v_fine = was
        if memory is not None:
            self.learned["policy_memory"] = memory.to_list()
        self.note("its policy did not bring it back onto its right mode: its model's way from here")
        return (yield from self.by_model())

    # ------------------------------------------------------------ by its model
    MODEL_TRIES = 6      # plans tried, each after the model is fitted again to all it has seen (one that did not
    #                      hold is not made again)
    MODEL_AGREE = 0.6    # the model fitted to a map here putting fewer of its readings on their modes, and not
    MODEL_BETTER = 0.1   # this many more than a model that never hops, or fewer than MODEL_COMB of them on its
    MODEL_COMB = 0.7     # external comb: not this laser's now (it was realigned, its temperature changed a lot)
    MODEL_V = 5.0        # V beyond the piezo voltages its map covered that the model is trusted
    MODEL_LATE = 0.5     # ...on the later part of its way (this part of it from the window's end: before, not)
    MODEL_ASTRAY = 3     # ramped to a plan's point: this many readings in a row on a mode none of the ways its model
    #                      has it arrive passes on the way, and no further: none of them is the laser as it is (astray)
    PLAN_V = 3.0         # V: its plans this near where it has been seen in this recovery first (its model is only as
    #                      good as how its piezo tunes it, further away: its map could not tell that from a drift)

    def by_model(self):
        """Method 'model': the laser's own model (lasermodel.LaserModel, fitted to its map) puts it on a mode on target
        (modelhop.Planner). Anchored where it was on target before it hopped (its right mode is on target there, and
        inside where it lases), and fitted to a map of the modes here (its external modes, its chip's modes and where
        it lases have moved since its own map; how far, this map's readings tell), it says where across the piezo's
        range a mode is on target and holds best (the one it was on, or another at another piezo voltage), and which
        way the current must come to it there (hysteresis): to the far end of the window by way of the other, then
        sweeping to it. There, the piezo onto the target by the model's tuning (not measured), and the margins checked
        as the map method's. Not on that mode there, or not holding: the model is fitted again to all it has seen on
        the way (the margins' check too), and the plan made again, not there (MODEL_TRIES in all). The model not this
        laser's now (it fits the map's readings badly), or no plan for it: the map's way, from this map. A model of
        several temperatures is taken at the diode's as set (dl:tc:temp-set)."""
        try:
            from .modelhop import Planner
        except ImportError as exc:  # (numpy)
            self.note(f"its model needs numpy ({exc}): the map's way instead")
            return (yield from self.find())
        if self.shg_ok:
            yield from self.shg_scan(True)
        ref = (self.mA(self.i_ref, self.v_ref), self.v_ref) if self.ref_given else None
        model = self.model
        if getattr(model, "T0", None) is not None:  # (a model of several temperatures: at the diode's now)
            (temp,) = yield Get(("dl:tc:temp-set",))
            if _num(temp):
                model = model.at(float(temp))
                self.note(f"its model at {temp:.3f} °C, the diode's temperature as set (its map's: "
                          f"{', '.join(f'{t:g}' for t in self.model.temps or [])} °C)")
        pl = Planner(model, self.target, ref=ref)
        self.model_tuning(pl)
        if self.quick and math.isfinite(self.e) and abs(self.e) <= self.near():
            yield from self.ask(f"The laser is {self.e:+.0f} MHz from its target: tune the piezo onto it (its model's "
                                f"tuning, {self.kv:+.0f} MHz/V)")
            if ((yield from self.tune()) == "ok" and (yield from self.check(self.quick_margin()))
                    and (yield from self.mode_ok())):
                return
        if self.ref_given and self.p.smooth and (yield from self.short_way(pl)):
            return
        if self.ref_given and (yield from self.back_to_ref(pl)):
            return
        bands = yield from self.map()
        v, points = self.mapped
        for leg in (1, 2):
            seg = pl.segment()
            for pt in points:
                if pt.leg == leg and not (pt.bad or pt.rough):
                    pl.observe(seg, pt.t, self.mA(pt.i, v), v, pt.up, pt.e / 1e3)
        agree = yield Think(pl.fit)
        rec = self.record.setdefault("model", {})  # (and where it was on target, tried: back_to_ref)
        rec.update({"phi": round(pl.phi, 3), "slide": round(pl.slide, 2), "drift": round(pl.drift, 3),
                    "agree": None if agree is None else round(agree, 3), "right": pl.right, "plans": []})
        if (agree is None or pl.on_comb < self.MODEL_COMB
                or (agree < self.MODEL_AGREE and agree < pl.null + self.MODEL_BETTER)):
            self.note("its model fits this map's readings badly" +
                      (f" ({pl.on_comb:.0%} of them on its external modes, {agree:.0%} on the modes it says, where "
                       f"one that never hops would have {pl.null:.0%})" if agree is not None else "") +
                      ": not this laser's as it is now (realigned, its temperature changed a lot?); the map's way")
            return (yield from self.find(bands))
        self.note(f"its model, fitted to this map: {agree:.0%} of its readings on the modes it says, its chip's modes "
                  f"{pl.phi:+.2f} GHz from where its own map had them"
                  + (f", where it lases {pl.slide:+.1f} GHz" if abs(pl.slide) >= 0.05 else "")
                  + (f", its external modes {pl.drift:+.2f} GHz from where they were on target" if ref is not None
                     and abs(pl.drift) >= 0.05 else ""))
        self.model_pv(pl)
        lo_m, hi_m = self.mA(self.i_lo), self.mA(self.i_hi)
        v_lo, v_hi = self.v_lo, self.v_hi
        if self.model.v_span:  # (as far as its map went, and a little)
            a, b = (x - self.model.v_set_to_act for x in self.model.v_span)
            v_lo, v_hi = max(v_lo, a - self.MODEL_V), min(v_hi, b + self.MODEL_V)
        ts = [pt.t for pt in points if math.isfinite(pt.t)]
        step_s = _median([b - a for a, b in zip(ts, ts[1:]) if b > a]) if len(ts) > 2 else 0.2
        if (yield from self.right_band(pl, bands)):
            rec["band"] = True
            self.learned["model_adapt"] = self.adapted(pl)
            return
        avoid = []
        for k in range(self.MODEL_TRIES):
            seen = [x.v for x in pl.seen] + ([self.v_ref] if self.ref_given else [])
            near = (max(v_lo, min(seen) - self.PLAN_V), min(v_hi, max(seen) + self.PLAN_V)) if seen else (v_lo, v_hi)
            plan = None
            for a, b in ((near, (v_lo, v_hi)) if near != (v_lo, v_hi) else ((v_lo, v_hi),)):  # (as near as it can)
                args = (lo_m, hi_m, a, b, self.p.step, self.mA(self.nominal), self.V, step_s or 0.2, self.p.margin)
                plan = (yield Think(lambda args=args, avoid=list(avoid): pl.plan(*args, avoid=avoid))) if a <= b \
                    else None
                if plan is not None:
                    break
            if plan is None:
                self.note("its model: no way onto a mode on target within the window"
                          + (" but those that did not hold" if avoid else self.model_why(pl)))
                break
            i_set = plan.i - self.act_offset - self.ff * (plan.v - self.V0)
            which = ("a mode" if pl.right is None else "its right mode" if plan.order == pl.right else
                     f"the external mode {plan.order - pl.right:+d} from its right one")
            rec["plans"].append([round(plan.v, 3), round(plan.i, 3), plan.way, round(plan.ahead, 3),
                                 round(plan.behind, 3), round(plan.share, 2), plan.order - (pl.right or 0)])
            yield from self.ask(f"Its model: the piezo to {plan.v:.2f} V, then the current sweeping {plan.way} to "
                                f"{plan.i:.2f} mA: {which} on target there, {plan.ahead:.2f} mA from a hop on the way "
                                f"it comes, {plan.behind:.2f} mA back"
                                + (f" (so in {plan.share:.0%} of the ways the readings allow it to be now)"
                                   if plan.share < 1 else ""))
            self.stage = f"by its model: {plan.v:.2f} V, sweeping {plan.way} to {plan.i:.2f} mA"
            if abs(self.V - plan.v) > 1e-6:
                yield from self.move(offset=plan.v, read=False)
            yield from self.come_to(plan.up)
            seg = pl.segment()
            start, misses, astray = (self.i_lo if plan.up else self.i_hi), 0, False
            want = {round(i, 6): g for i, g in plan.path}
            if self.p.smooth:  # ramped steadily, each reading against what its model expects there
                run = [0, 0]  # (readings in a row not as it said, in all)
                astray_ = self.astray(plan.ways, self.slope / 1e3, 0.35 * pl.m.ext.spacing, run)
                half = start + self.MODEL_LATE * (i_set - start)

                def unexpected(x: Sample, up=plan.up) -> bool:
                    # (on the first part of its way, from the window's end, where it sets out from is its past's
                    # doing, which its model knows least: only further on is a mode none of them passes held
                    # against it)
                    if (x.i < half) if up else (x.i > half):
                        return False
                    return astray_(x)

                got = yield from self.sweep(current=i_set, watch=unexpected)
                for x in got.samples:
                    if x.e is not None:
                        pl.observe(seg, x.t, self.mA(x.i), self.V, plan.up, x.e / 1e3)
                misses, astray = run[1], got.stopped
            else:
                for i in _steps(start, i_set, self.p.step):
                    e = yield from self.move(current=i)
                    pl.observe(seg, self.t, self.mA(i), self.V, plan.up, e / 1e3)
                    g = want.get(round(self.mA(i), 6))
                    misses += g is not None and math.isfinite(e) and abs(e / 1e3 - g) > 0.35 * pl.m.ext.spacing
            e = self.e if astray else (yield from self.steady())
            if astray:
                self.note(f"its model: at {self.mA(self.I):.2f} mA, on the way to {plan.i:.2f} mA, it is {e:+.0f} MHz "
                          f"from the target, {self.MODEL_ASTRAY} readings in a row on a mode none of the ways it has it "
                          f"arrive passes: no further")
            elif math.isfinite(e) and abs(e) < 0.3 * pl.m.ext.spacing * 1e3:
                self.model_tuning(pl)
                self.note(f"its model: on {which} at {self.mA(self.I):.2f} mA, {self.V:.2f} V, come to sweeping "
                          f"{plan.way}: {e:+.0f} MHz from the target" + (f" ({misses} readings on the way not as it "
                                                                          f"said)" if misses else ""))
                loop = abs(self.model.ext.p_leg) * 1e3
                if (yield from self.tune()) == "ok":
                    seg = pl.segment()
                    pl.observe(seg, self.t, self.mA(self.I), self.V, plan.up, self.e / 1e3)

                    def seen(i, x, up, seg=seg):
                        pl.observe(seg, self.t, self.mA(i), self.V, up, x / 1e3)

                    if ((yield from self.check(max(self.MIN_MARGIN, min(self.p.margin, 0.8 * plan.margin)), loop,
                                               seen))
                            and (yield from self.mode_ok())):
                        rec["done"] = k + 1
                        self.learned["model_adapt"] = self.adapted(pl)
                        return
                self.note("its model: it does not hold there")
            elif not astray:
                self.note(f"its model: at {self.mA(self.I):.2f} mA it is {e:+.0f} MHz from the target, not on {which}")
            avoid.append((plan.v, plan.i, plan.up))
            agree = yield Think(pl.fit)
            rec["refits"] = rec.get("refits", []) + [[round(pl.phi, 3), round(pl.slide, 2),
                                                      None if agree is None else round(agree, 3)]]
            self.model_pv(pl)
        self.note("its model did not bring it onto a mode on target: the map's way")
        return (yield from self.find())

    SHORT_TRIES = 2      # short ways tried (the second with its model fitted to what the first one read)
    SHORT_AT = (0.05, 0.5)  # mA, V: the hop is read as its chip's modes' doing if the laser is still this near where
    #                         it was on target (nothing else moved)

    def short_way(self, pl):
        """Before anything is swept out: the hop itself says where its chip's modes are (Planner.since_hop: the laser
        still where it was on target, they have just drifted to where its right mode gives way to the one it is on
        now), and the mode it is on is known, so its model plans from there (Planner.short): the piezo to where a
        current nearby has its right mode on target, then the current there, straight or by way of a turning point
        past where the mode it hopped to gives way again, ramped steadily, each reading against what the ways its
        model has it arrive expect there (MODEL_ASTRAY in a row on none of them: no further; its model is fitted to
        what was read, and a second way planned from where it is then). On its right mode: the piezo onto the target,
        the margins checked. True: done; False: the ways of old (back_to_ref, a map)."""
        e = yield from self.steady()
        if not math.isfinite(e) or pl.right is None:
            return False
        rec = self.record.setdefault("model", {})
        i_ref = self.mA(self.i_ref, self.v_ref)
        here = abs(self.mA(self.I) - i_ref) <= self.SHORT_AT[0] and abs(self.V - self.v_ref) <= self.SHORT_AT[1]
        if here and abs(e) >= 0.5 * pl.m.ext.spacing * 1e3:
            said = yield Think(lambda: pl.since_hop(i_ref, self.v_ref, e / 1e3))
            if said:
                rec["hop"] = dict(pl.hop)
                seg = pl.segment()  # (the hop, as a reading of its: on its right mode there, then on that one)
                pl.observe(seg, self.t - 1.0, i_ref, self.v_ref, pl.hop["up"], 0.0)
                pl.observe(seg, self.t, i_ref, self.v_ref, pl.hop["up"], e / 1e3)
                self.note(f"it hopped {e / 1e3:+.2f} GHz where it was on target ({i_ref:.2f} mA, {self.v_ref:.2f} V), "
                          f"nothing moved: by its model its chip's modes have drifted {pl.phi:+.2f} GHz from where it "
                          f"had them, to where its right mode gives way to that one")
        self.model_tuning(pl)
        avoid = []
        for k in range(self.SHORT_TRIES):
            lo, hi, _ = self.window(self.V)
            args = (self.mA(self.I), self.V, e / 1e3, self.mA(lo), self.mA(hi), self.v_lo, self.v_hi, self.p.step,
                    self.mA(self.nominal), self.gap or Runner.GAP, self.p.margin)
            plan = yield Think(lambda args=args, avoid=list(avoid): pl.short(*args, avoid=avoid))
            if plan is None:
                if not k:
                    self.note("its model has no short way back onto its right mode from where it is that enough of "
                              "the ways it can be now agree on")
                return False
            turn = "" if plan.turn is None else f" by way of {plan.turn:.2f} mA"
            rec.setdefault("short", []).append([round(plan.v, 3), round(plan.i, 3),
                                                None if plan.turn is None else round(plan.turn, 3),
                                                round(plan.ahead, 3), round(plan.behind, 3), round(plan.share, 2)])
            yield from self.ask(f"Its model's short way back: the piezo to {plan.v:.2f} V, then the current{turn} to "
                                f"{plan.i:.2f} mA, ramped steadily: its right mode on target there, {plan.ahead:.2f} mA "
                                f"from a hop on the way it comes, {plan.behind:.2f} mA back"
                                + (f" (so in {plan.share:.0%} of the ways it can be now)" if plan.share < 1 else ""))
            self.stage = f"by its model, the short way: {plan.v:.2f} V,{turn} to {plan.i:.2f} mA"
            if abs(self.V - plan.v) > 1e-6:  # (its measured current kept, whatever its feedforward does)
                yield from self.move(offset=plan.v, current=self.I - self.ff * (plan.v - self.V), read=False)
            astray = False
            passed = [w for _, ways in plan.legs for w in ways]  # (every mode they pass, on either leg)
            for to, _ in plan.legs:
                seg, up = pl.segment(), to > self.mA(self.I)
                unexpected = self.astray(passed, self.slope / 1e3, 0.35 * pl.m.ext.spacing)
                got = yield from self.sweep(current=to - self.act_offset - self.ff * (self.V - self.V0),
                                            watch=unexpected)
                for x in got.samples:
                    if x.e is not None:
                        pl.observe(seg, x.t, self.mA(x.i), self.V, up, x.e / 1e3)
                if got.stopped:
                    astray = True
                    break
            e = self.e if astray else (yield from self.steady())
            where = f"{self.mA(self.I):.2f} mA, {self.V:.2f} V"
            if not astray and math.isfinite(e) and abs(e) < 0.3 * pl.m.ext.spacing * 1e3:
                self.model_tuning(pl)
                self.note(f"its model's short way: on its right mode at {where}{turn}, {e:+.0f} MHz from the target")
                held = False
                if (yield from self.tune()) == "ok":
                    seg = pl.segment()
                    pl.observe(seg, self.t, self.mA(self.I), self.V, up, self.e / 1e3)

                    def seen(i, x, up, seg=seg):
                        pl.observe(seg, self.t, self.mA(i), self.V, up, x / 1e3)

                    held = yield from self.check(max(self.MIN_MARGIN, min(self.p.margin, 0.8 * plan.margin)),
                                                 abs(self.model.ext.p_leg) * 1e3, seen)
                if held and (yield from self.mode_ok()):
                    rec["short_done"] = k + 1
                    self.short_at = (round(plan.i, 3), plan.turn)
                    self.learned["model_adapt"] = self.adapted(pl)
                    return True
                self.note("its model's short way: it does not hold there")
            elif astray:
                self.note(f"its model's short way: at {where} it is {e:+.0f} MHz from the target, "
                          f"{self.MODEL_ASTRAY} readings in a row on a mode none of the ways it has it arrive passes: "
                          f"no further")
            else:
                self.note(f"its model's short way: at {where} it is {e:+.0f} MHz from the target, not on its right "
                          f"mode")
            avoid.append((plan.i, plan.turn))
            if not math.isfinite(e):
                return False
            yield Think(pl.fit)  # (what it read on the way: its model as the laser is, for the next)
            self.model_tuning(pl)
        return False

    def astray(self, ways, slope: float, tol: float, run=None):
        """A sweep's watch (Sample -> stop?) for a way its model planned: ways [(mA measured, [GHz from the target,
        ...])], the modes any of its members that arrive expects at each point of it (slope: GHz/mA a mode tunes
        along it). Where on the way the laser hops from one to the next its model knows only so well (its hysteresis:
        to a few tenths of a mA), so a reading is as expected if it is on any mode they pass on this way, wherever;
        MODEL_ASTRAY in a row on a mode none of them passes at all (tol GHz from each): none of them is the laser as
        it is, and the ramp stops there. run: [in a row, in all], counted for the caller."""
        run = [0, 0] if run is None else run
        a0 = ways[0][0] if ways else 0.0
        lines = sorted({round(gk - slope * (ak - a0), 3) for ak, gs in ways for gk in gs})  # (each mode, at a0)

        def watch(x: Sample) -> bool:
            if x.e is None or not math.isfinite(x.e) or not lines:
                return False
            g = x.e / 1e3 - slope * (self.mA(x.i) - a0)
            miss = all(abs(g - line) > tol for line in lines)
            run[0], run[1] = (run[0] + 1 if miss else 0), run[1] + miss
            return run[0] >= self.MODEL_ASTRAY

        return watch

    def right_band(self, pl, bands):
        """Where the map just made has its right mode lasing (the band whose mode its model, fitted to it, says is the
        right one: where it is, the map's; which it is, the model's), the best two first: parked there, the piezo onto
        the target and the margins checked, as the map's way does. True: done."""
        if pl.right is None:
            return False
        right = [b for b in bands if pl.order_of(self.mA(b.op, b.v), b.v, b.e / 1e3) == pl.right][:2]
        for band in right:
            if not (yield from self.park(band)):
                return False  # (not where the map had it: its model's plans)
            outcome = yield from self.tune(band)
            if outcome == "ok" and ((yield from self.check(max(self.MIN_MARGIN, min(self.p.margin, 0.8 * band.margin))))
                                    and (yield from self.mode_ok())):
                self.note(f"on its right mode where the map has it ({self.mA(band.lo):.2f}–{self.mA(band.hi):.2f} mA "
                          f"sweeping {band.way}), the piezo onto the target")
                return True
            self.note(f"its right mode where the map has it ({self.mA(band.lo):.2f}–{self.mA(band.hi):.2f} mA sweeping "
                      f"{band.way}): " + ("it does not hold, the piezo onto the target" if outcome == "ok" else
                                          f"the piezo did not bring it onto the target ({outcome})"))
            if outcome != "ok":
                return False
        return False

    @staticmethod
    def adapted(pl) -> dict:
        """What its model, fitted here, found its laser to be (a recovery by it that brought it back keeps it with its
        model: Channel.adapt_model): its chip's modes phi GHz from where it had them, and how its piezo tunes its
        external modes, if what it did here told that."""
        return {"phi": round(pl.phi, 3), **({"p_v": round(pl.pv0 + pl.pv, 4)} if pl.pv else {})}

    def model_pv(self, pl):
        """Say how its piezo tunes its external modes, if what it did in this recovery tells that better than its
        map did (Planner._recomb), once and when it changes."""
        said = self.record.setdefault("model", {}).get("p_v")
        now = round(pl.pv0 + pl.pv, 3)
        if abs(pl.pv) < 0.02 or (said is not None and abs(now - said) < 0.02):
            return
        self.record["model"]["p_v"] = now
        vs = sorted({round(x.v, 2) for x in pl.seen})
        self.note(f"its piezo tunes its external modes {now:+.2f} GHz/V (its map had {pl.pv0:+.2f}, not telling it "
                  f"from its cavity's drift), as what it did at {vs[0]:.2f} … {vs[-1]:.2f} V has it")

    def back_to_ref(self, pl):
        """As by hand, the first thing to try after a hop, before any map: back where it was on target (ref: its
        right mode on target there, a few minutes ago at most), the piezo there and the current come to it sweeping up
        from the window's bottom, then down from its top (the way its model says lands it on its right mode there
        first: hysteresis), a reading a step. On its right mode there, the piezo onto the target and the least margins
        worth having checked (it held there): True, done. Its readings go to its model, for its map's fit after."""
        v, i_set = self.v_ref, self.i_ref
        lo, hi, _ = self.window(v)
        if not (lo + 1e-9 < i_set < hi - 1e-9 and self.v_lo <= v <= self.v_hi) or pl.right is None:
            return False
        i, lo_m, hi_m = self.mA(i_set, v), self.mA(lo, v), self.mA(hi, v)
        step_s = (self.gap or Runner.GAP) if self.p.smooth else (self.model.step_s or 0.25)
        nominal, shares = self.mA(self.nominal), {}
        for up in (True, False):
            shares[up] = yield Think(lambda up=up: pl.arrives(i, v, up, lo_m, hi_m, self.p.step, nominal, step_s,
                                                              self.MIN_MARGIN))
        tried = self.record.setdefault("model", {}).setdefault("ref", [])
        for up in sorted(shares, key=lambda u: -shares[u]):
            way = "up" if up else "down"
            likely = f" (its model: on its right mode so in {shares[up]:.0%} of the ways it can be now)"
            yield from self.ask(f"Back where it was on target: the piezo to {v:.2f} V, then the current sweeping {way} "
                                f"to {i:.2f} mA" + (likely if shares[up] else ""))
            self.stage = f"back where it was on target: {v:.2f} V, sweeping {way} to {i:.2f} mA"
            if abs(self.V - v) > 1e-6:
                yield from self.move(offset=v, read=False)
            yield from self.come_to(up)
            seg = pl.segment()
            if self.p.smooth:  # ramped steadily, read on the way
                got = yield from self.sweep(current=i_set)
                for x in got.samples:
                    if x.e is not None:
                        pl.observe(seg, x.t, self.mA(x.i), self.V, up, x.e / 1e3)
            else:
                for x in _steps(self.i_lo if up else self.i_hi, i_set, self.p.step):
                    e = yield from self.move(current=x)
                    pl.observe(seg, self.t, self.mA(x), self.V, up, e / 1e3)
            e = yield from self.steady()
            tried.append([way, round(e, 1) if math.isfinite(e) else None])
            where = f"back where it was on target ({self.mA(self.I):.2f} mA, {self.V:.2f} V), come to sweeping {way}"
            if not (math.isfinite(e) and abs(e) < 0.3 * pl.m.ext.spacing * 1e3):
                self.note(f"{where}: {e:+.0f} MHz from the target, not on its right mode")
                continue
            self.note(f"{where}: on its right mode, {e:+.0f} MHz from the target")
            tuned = (yield from self.tune()) == "ok"
            held = tuned and (yield from self.check(self.quick_margin()))
            if held and (yield from self.mode_ok()):
                self.back_at = way
                return True
            if tuned and not held:  # (on target there all the same: kept, in case nowhere holds the margins wanted)
                self.keep_spot(v, up, i_set, e, f"back where it was on target, come to sweeping {way}")
            self.note("it does not hold there")
        return False

    def model_why(self, pl) -> str:
        """Why its model has no way onto the target, if it is where it lases (its window, as the model has it now)."""
        lo, hi = (float(x) for x in pl._window(self.mA(self.I), self.V))
        if not (math.isfinite(lo) and math.isfinite(hi)) or lo + 2.0 < 0.0 < hi - 2.0:
            return " (none it can come to on target holds there)"
        return (f" (where it lases is {lo:+.0f} … {hi:+.0f} GHz from the target here: the target at its edge or "
                f"beyond, it moves {pl.m.w_v:+.2f} GHz/V with the piezo, {pl.m.w_i:+.2f} GHz/mA with the current, and "
                f"with the diode's temperature)")

    def model_tuning(self, pl):
        """The model's tuning where the laser is (no measuring): the current's on a mode, the modes' spacing; and
        the piezo's, unless its recoveries measured that (HopParams.kv: as the piezo moves at a current as set) or this
        one has (tune). The model's is at a current as measured: as tune moves the piezo, the current moves as its
        feedforward is set to (by the DLC pro, or by tune itself where the DLC pro does not: ff_soft), which adds its
        part."""
        i, v = self.mA(self.I), self.V
        self.slope = pl.slope(i, v)
        if not (self.kv_tuned or (self.kv_known and not self.kv_model)):
            self.kv, self.kv_model = pl.kv(i, v) + self.ff_said * self.slope, True
        self.kv_known = self.kv_measured = True
        self.spacing = pl.m.ext.spacing * 1e3
        self.threshold = max(HOP_MIN, 0.4 * self.spacing)

    # ------------------------------------------- not where it did not hold
    SHIFT_TRIES = 2      # times in one recovery its place is moved (hopped on the way: found again, another way)

    def place(self, i: float | None = None, v: float | None = None) -> float:
        """Where on its mode it sits (mA; where it is now, by default): its set current, less what this program moves
        it by as its piezo moves (ff_drift: the part of its feedforward the DLC pro does not do itself). The piezo
        onto the target (tune), or its lock following a drift, leaves it where it was; the current alone moves it."""
        return (self.I if i is None else i) - self.ff_drift * (self.V if v is None else v)

    def hop_side(self) -> int:
        """Which end of its mode it hopped off, by where it went: -1 off the top end (a laser's frequency goes down as
        its current goes up, within a mode and from one to the next: too much current for the mode it was on, it goes to
        one further down), +1 off the low end (up). The 739 nm master went 6350 GHz up each time its current had sunk
        to 70.36 mA, 4 GHz down off the top (70.69 mA), or nowhere, its SHG signal gone. 0: no telling (on target, or
        a laser whose cavity lock was taken over: where it is then is its lock's own share's doing too)."""
        e = self.e0
        if self.cavity or not self.shg or not math.isfinite(e) or abs(e) <= self.p.off_target():
            return 0
        return 1 if e > 0 else -1

    def shift_way(self) -> int:
        """Which way to move it first off a place that did not hold, nothing else to go by (-1: its current down).
        Its model's word on the hop, if it had one (the hop its current going up makes: down, and the other way
        round); else back the way its current came to it (come to going up, its chip goes on warming to it for a
        while, as if it were still going up); else away from the end of its mode it hopped off, by where it went
        (hop_side); else down (caught coming down from the top of its mode: further in)."""
        hop = (self.record.get("model") or {}).get("hop")
        if hop:
            return -1 if hop.get("up") else 1
        if self.flown is not None:
            return -1 if self.flown["way"] > 0 else 1
        if self.back_at:
            return -1 if self.back_at == "up" else 1
        if self.settled is not None:
            return -1 if self.settled["up"] else 1
        return self.hop_side() or -1

    def shift_off(self):
        """Back on its right mode and on target, it is left as it is; so whether a place holds, only its staying there
        tells, and that is kept from one recovery to the next (Stays). Here within half a step of where it hopped
        from again within minutes of being left: not left there once more, to hop the same way. Its current is moved
        along its mode, a step (HopParams.step) at a time, its piezo back onto the target after each (its wavelength
        as it was, its current and piezo another pair), to the place its stays so far point to (Stays.next: on the
        way they get longer; the first time, as last time one was found that held, HopParams.lean, else a step the
        way shift_way says). Single-mode there if that can be told, it is left there; how long it stays is the next
        recovery's to go by. True: done (moved, or nothing to move it for). False: it hopped on the way (kept as no
        place to be either), and is to be found again (run: the method once more, then another way, SHIFT_TRIES in
        all)."""
        st = self.stays
        if st is None or not st.gone or self.shifts >= self.SHIFT_TRIES:
            return True
        step, soft = max(self.p.step, 1e-3), self.ff_drift
        here, way = self.place(), self.shift_way()
        lo, hi, _ = self.window()
        # (what held the last time, unless it hopped off the other end now)
        lean = 0.0 if self.hop_side() and self.p.lean * way < 0 else self.p.lean
        to = st.next(here, soft, step, way, lo - soft * self.V, hi - soft * self.V, lean)
        if to is None:
            return True
        d, a0, v0 = to - here, self.mA(self.I), self.V
        was = st.stayed(here, soft, step)
        why = ("it hopped on the way here before" if not was else
               f"left here, it hopped again after {was:.0f} s" if was < 120 else
               f"left here, it hopped again after {was / 60:.0f} min")
        tuning = (self.kv, self.kv_known, self.kv_measured, self._kv_try, self.kv_tuned, self.kv_model)
        e = yield from self.steady()
        if not math.isfinite(e) or abs(e) > self.p.off_target():
            return True  # (not on target here, whatever its method said: nothing to keep it on as it moves)
        yield from self.ask(f"On target at {a0:.2f} mA, {v0:.2f} V, but {why}: the current {d:+.3f} mA along its "
                            f"mode, the piezo keeping it on target")
        self.stage = f"moving off where it did not hold: the current {d:+.3f} mA, the piezo with it"
        self.shifts += 1
        n = max(1, math.ceil(abs(d) / step - 1e-9))
        for k in range(1, n + 1):
            lo, hi, _ = self.window()
            i = min(max(here + d * k / n + soft * self.V, lo), hi)
            di = i - self.I
            e1 = yield from self.move(current=i)
            out = ("hop" if self.jumped(e, e1, di) and (yield from self.hopped(e, di)) else
                   (yield from self.tune(along=not self.ff_off)))  # (back to the same frequency: ff_drift)
            if out != "ok":
                st.edge(self.I, self.V)
                # (what its piezo's steps seemed to tune it by as it hopped, or ran on two modes: not gone by)
                self.kv, self.kv_known, self.kv_measured, self._kv_try, self.kv_tuned, self.kv_model = tuning
                self.note(f"{why}: moved along its mode, at {self.mA(self.I):.2f} mA, {self.V:.2f} V "
                          f"({self.place() - here:+.3f} mA on the way) "
                          + ("it hopped" if out == "hop" else f"the piezo did not bring it onto the target ({out})")
                          + ": no place to be either; found again")
                return False
            e = self.e
        if not (yield from self.mode_ok()):
            st.edge(self.I, self.V)
            self.note(f"{why}: moved {d:+.3f} mA along its mode, it is not single-mode there: found again")
            return False
        self.shifted = {"from": round(a0, 4), "to": round(self.mA(self.I), 4), "v_from": round(v0, 4),
                        "v_to": round(self.V, 4), "held": None if was is None else round(was, 3),
                        "lean": round(to - st.first(soft), 4)}
        self.record["shift"] = dict(self.shifted)
        self.note(f"{why}: not left there again. The current {a0:.2f} → {self.mA(self.I):.2f} mA, the piezo "
                  f"{v0:.2f} → {self.V:.2f} V, on target (its wavelength as it was, {d:+.3f} mA along its mode)")
        return True

    def keep_spot(self, v: float, up: bool, i: float, e: float, how: str):
        """It was on its right mode there (come to as `how` says: the piezo at v, the current come round by the far end
        of the window and swept up, or down, to i, set mA; e MHz from the target then, before the piezo moved) and on
        target, but its margins' check found a hop nearer than wanted (hop_d mA away, at least): kept, to be settled
        for if nowhere holds the margins wanted (settle_best). Nearer than SETTLE_MIN, or no telling how near: not."""
        d = self.hop_d
        if d is None or d < self.SETTLE_MIN or not math.isfinite(e):
            return
        self.spots.append({"v": v, "up": up, "i": i, "e": e, "d": d, "how": how})

    def return_to(self, spot):
        """Back to a spot kept (keep_spot) the way it was come to: the piezo there, the current round by the far end of
        the window and swept up (or down) to it, a reading a step (its margins' check took it off its mode: with
        hysteresis, the current set back is not enough). On the mode it was on there (read as then, within half the
        hop threshold), the piezo onto the target: True."""
        v, up, i = spot["v"], spot["up"], spot["i"]
        lo, hi, _ = self.window(v)
        if not (lo - 1e-9 <= i <= hi + 1e-9 and self.v_lo <= v <= self.v_hi):
            return False
        if abs(self.V - v) > 1e-6:
            yield from self.move(offset=v, read=False)
        yield from self.come_to(up)
        if self.p.smooth:  # ramped steadily
            yield from self.sweep(current=i)
        else:
            for x in _steps(self.i_lo if up else self.i_hi, i, self.p.step):
                yield from self.move(current=x)
        e = yield from self.steady()
        if not (math.isfinite(e) and abs(e - spot["e"]) <= max(0.5 * self.threshold, 50.0)):
            self.note(f"back at {self.mA(i):.2f} mA sweeping {'up' if up else 'down'}, but {e:+.0f} MHz from the "
                      f"target, not {spot['e']:+.0f} MHz as it was there: not on that mode")
            return False
        return (yield from self.tune()) == "ok"

    def settle_best(self):
        """Nowhere it came to held the margins wanted (NoHold). Where it was on target all the same (spots: its
        margins' check found a hop there, SETTLE_MIN away at least: no floor), the one furthest from its hop is settled
        for: come back to as it was found (return_to), on target there, single-mode if that can be told, and left so,
        as by hand, rather than not on target at all. It may well hop again sooner than where the margins held;
        recovered again then. True: settled (SETTLE_TRIES spots at most tried, the furthest from a hop first)."""
        for spot in sorted(self.spots, key=lambda x: -x["d"])[:self.SETTLE_TRIES]:
            way = "up" if spot["up"] else "down"
            where = f"{self.mA(spot['i'], spot['v']):.2f} mA, {spot['v']:.2f} V"
            yield from self.ask(f"Nowhere held the margins wanted: back to {where} sweeping {way}, as it was found "
                                f"({spot['how']}; its hop at least {spot['d']:.2f} mA from there), and left on target "
                                f"there")
            self.stage = f"settling for {where}, sweeping {way}: its hop at least {spot['d']:.2f} mA from there"
            if (yield from self.return_to(spot)) and (yield from self.mode_ok()):
                self.settled = dict(spot, at=round(self.mA(self.I), 3), v_at=round(self.V, 3))
                self.record["settled"] = {k: round(x, 3) if isinstance(x, float) else x
                                          for k, x in self.settled.items()}
                self.note(f"nowhere held the margins wanted: settled for {where}, come to sweeping {way} as before "
                          f"({spot['how']}), on target there; its hop at least {spot['d']:.2f} mA from it, so it "
                          f"may hop again before long")
                return True
        return False

    def go_home(self):
        """Before giving up: back to the current it began at, the way that gives the mode it was on
        there, if the first map shows one (with hysteresis, setting the current back is not enough)."""
        if self.home is None:
            return
        way = "up" if self.home else "down"
        yield from self.ask(f"Give up: back to {self.mA(self.I0, self.V0):.2f} mA sweeping {way}, onto the mode it "
                            f"was on")
        self.stage = "putting it back on its mode"
        if abs(self.V - self.V0) > 1e-6:
            yield from self.move(offset=self.V0, read=False)
        yield from self.come_to(self.home)
        yield from self.move(current=self.I0, read=False)
        e = yield from self.read()
        self.note(f"back at {self.mA(self.I0):.2f} mA sweeping {way}: {e:+.0f} MHz from the target "
                  f"(it began {self.e0:+.0f} MHz from it)")

    def nearest(self) -> str:
        """' (the nearest mode was ... from it)' for a failure message, after the last map ('' if none)."""
        e = min((abs(m.at(i)) for m in self.modes for i in (self.i_lo, self.i_hi)), default=math.nan)
        return f" (the nearest mode was {e / 1e3:.1f} GHz from it)" if math.isfinite(e) and e >= 1e3 else ""

    def map(self):
        """Sweep the current up over the window, then down, at fixed piezo: the modes, and where
        each lases sweeping up and sweeping down. Returns the candidate bands, best first."""
        self.maps += 1
        v, lo, hi, step = self.V, self.i_lo, self.i_hi, self.p.step
        n = 1 + 2 * len(_steps(lo, hi, step))
        yield from self.ask(f"Map the modes: by way of {self.mA(hi):.2f} mA go to {self.mA(lo):.2f} mA, then sweep "
                            f"the current up to {self.mA(hi):.2f} mA and back down in {step:g} mA steps "
                            f"({n} readings) at {v:.2f} V" + (", scanning the SHG cavity" if self.shg_ok else ""))
        self.stage = f"mapping modes ({self.maps})"
        yield from self.come_to(True)  # the up-sweep starts as the down-sweep will leave it
        points, sweeps, traces = [], [], []

        def at(i, e, leg, up):
            points.append(Point(i, e, leg, up, t=self.t))
            s = (yield from self.shg_sweep()) if self.shg_ok else None
            sweeps.append(s)
            traces.append(cavity.decimate(self._last_trace, 300) if s is not None else None)

        smooth = self.p.smooth and not self.shg_ok  # (with an SHG stage, its sweep is looked at at every point)
        yield from at(lo, (yield from self.read()), 1, True)
        for leg, (a, b, up) in enumerate(((lo, hi, True), (hi, lo, False)), start=1):
            if leg == 2:  # the top reading starts the sweep down as well: the same laser, the same place
                points.append(Point(hi, points[-1].e, 2, False, t=points[-1].t))
                sweeps.append(sweeps[-1])
                traces.append(traces[-1])
            if smooth:  # ramped steadily, every reading on the way kept with the current it was read at
                got = yield from self.sweep(current=b)
                for x in got.samples:
                    if x.e is not None:
                        points.append(Point(x.i, x.e, leg, up, t=x.t))
                        sweeps.append(None)
                        traces.append(None)
                continue
            for i in _steps(a, b, step):
                yield from at(i, (yield from self.move(current=i)), leg, up)
        self.edge = "lo"
        if smooth:  # (how far apart its readings were, as they came: what tells one stretch of a mode from two)
            gaps = [abs(q.i - p_.i) for p_, q in zip(points, points[1:]) if q.leg == p_.leg and q.i != p_.i]
            step = max(step, _median(gaps)) if gaps else step
        if any(s is not None for s in sweeps):
            ref = cavity.reference_from([s for s in sweeps if s is not None])
            if ref is not None:
                self.shg_ref = ref
            judged = [(self.judge(s), pt, s, y) for pt, s, y in zip(points, sweeps, traces) if s is not None]
            for (ok, _), pt, _, _ in judged:
                pt.bad = ok is False
            good = [j for j in judged if j[0][0]]
            bad = [j for j in judged if j[0][0] is False]
            examples = ([max(good, key=lambda j: j[2].area)] if good else []) + (
                [min(bad, key=lambda j: j[2].area)] if bad else [])  # for a look afterwards
            for (ok, text), pt, _, y in examples:
                self.record["sweeps"].append({"why": f"map {self.maps}", "i": round(self.mA(pt.i), 3), "ok": ok,
                                              "text": text, "y": y})
        self.mapped = (v, points)
        res = analyse(points, step)
        modes, self.threshold, self.slope = res.modes, res.threshold, res.slope
        self.modes = modes
        if self.maps == 1 and abs(v - self.V0) < 1e-6 and math.isfinite(self.e0):
            self.home = self.homeward(modes)
        if res.spacing and self.method != "model":  # (its model's external modes, not its hops: whole chip modes on
            self.spacing = res.spacing                # a laser whose chip's modes decide, as the 493 nm's do)
        elif self.method == "model" and self.spacing:  # (a hop: to another of its external modes at least)
            self.threshold = max(self.threshold, 0.4 * self.spacing)
        if res.noise:
            self.noise = res.noise
        bands = self.weigh([Band(mode, a, b, v, up) for mode in modes
                            for up, ranges in ((True, mode.up), (False, mode.down)) for a, b in ranges])
        bad, rough = sum(pt.bad for pt in points), sum(pt.rough and not pt.bad for pt in points)
        self.note(f"map {self.maps} at {v:.2f} V: {len(modes)} modes"
                  + (f", {bad} points multimode in the SHG cavity" if bad else "")
                  + (f", {rough} readings scattered (two modes?)" if rough else "")
                  + (": " if bands else "")
                  + ", ".join(f"{self.mA(b.lo):.2f}–{self.mA(b.hi):.2f} mA sweeping {b.way} ({b.e:+.0f} MHz)"
                              for b in bands[:3]))
        self.record["maps"].append({
            "v": round(v, 4), "points": [[round(self.mA(pt.i), 4), round(pt.e, 1) if math.isfinite(pt.e) else None,
                                          pt.leg, pt.bad or pt.rough] for pt in points],
            "bands": [[round(self.mA(b.lo), 3), round(self.mA(b.hi), 3), round(self.mA(b.op), 3), round(b.e, 1),
                       b.way] for b in bands[:5]]})
        return bands

    def homeward(self, modes):
        """Which way the current must come to I0 for the mode the laser began on: True (up), False
        (down), or None if the map did not see that mode there."""
        tol = max(0.5 * self.threshold, 50.0)
        for m in modes:
            if abs(m.at(self.I0) - self.e0) <= tol:
                ways = [up for up, a, z in m.seen if a - 1e-9 <= self.I0 <= z + 1e-9]
                return ways[0] if ways else None
        return None

    def weigh(self, bands):
        """The bands with their operating points (those the piezo can reach the target from, once
        its tuning is measured), best first."""
        out = [self.operating_point(b.mode, b.lo, b.hi, b.v, b.up) for b in bands]
        return sorted((b for b in out if b is not None), key=lambda b: -b.score)

    def operating_point(self, mode: Mode, lo: float, hi: float, v: float, up: bool = True):
        """Where to operate in lo..hi, where the mode lases sweeping up (or down): the middle of
        where it holds either way, but two steps (MIN_MARGIN at least) past where it hops on and
        MIN_MARGIN short of where it hops off sweeping that way, inside where it lases sweeping
        both ways if it does anywhere there, and as near as lets the piezo reach the target (once
        the tuning is measured); None if the piezo cannot reach it from anywhere there, or it is
        too close to a hop wherever in it. Seen one way only, where it holds is lo..hi itself: the
        middle of that.

        An edge at the window's edge is not a hop: the mode goes on beyond, by how much the map
        cannot tell; it is counted on for another margin's worth (unless it is where the SHG sweep
        showed a second mode)."""
        step, edge = self.p.step, 1e-6  # the map reads at both ends of the window, sweeping either way

        def cut(x):
            return any(a - step <= x <= b + step for a, b in mode.bad)

        a, z = next(((a, z) for a, z in mode.hold if a - 1e-9 <= lo and hi <= z + 1e-9), (lo, hi))
        b = Band(mode, lo, hi, v, up,
                 hlo=a - self.p.margin if a <= self.i_lo + edge and not cut(a) else a,
                 hhi=z + self.p.margin if z >= self.i_hi - edge and not cut(z) else z)
        join = max(2 * step, self.MIN_MARGIN)  # past where it hops on; short of where it hops off: MIN_MARGIN
        on = any(w == up and abs((a if up else z) - (lo if up else hi)) < 1e-9 for w, a, z in mode.seen)
        low = 0.0 if lo <= self.i_lo + edge else (join if up and on else self.MIN_MARGIN)  # (at the window's
        high = 0.0 if hi >= self.i_hi - edge else (join if on and not up else self.MIN_MARGIN)  # edge: no hop)
        lo2 = max(lo + low, b.hlo + self.MIN_MARGIN, self.i_lo)
        hi2 = min(hi - high, b.hhi - self.MIN_MARGIN, self.i_hi)
        if lo2 > hi2 + 1e-9:  # narrow: its middle
            lo2 = hi2 = min(max(0.5 * (lo + hi), self.i_lo), self.i_hi)
        if self.kv_measured:  # mode.at(i) + kv * dv = 0 with v + dv within the piezo's limits
            e1, e2 = sorted((self.kv * (v - self.v_hi), self.kv * (v - self.v_lo)))
            if abs(mode.slope) > 1e-9:
                a, z = sorted((mode.i_ref + (e1 - mode.e_ref) / mode.slope,
                               mode.i_ref + (e2 - mode.e_ref) / mode.slope))
                lo2, hi2 = max(lo2, a), min(hi2, z)
            elif not e1 <= mode.e_ref <= e2:
                return None
            if lo2 > hi2 + 1e-9:
                return None
        both = [(a, z) for a, z in mode.stable if a <= hi2 and z >= lo2 and z - a >= 2 * self.MIN_MARGIN]
        if both:  # where it lases sweeping either way: no other mode possible there, the safest; if it may
            a, z = max(both, key=lambda r: r[1] - r[0])
            a = max(lo2, a + (0.0 if a <= self.i_lo + edge else self.MIN_MARGIN))
            z = min(hi2, self.i_hi if z >= self.i_hi - edge else z - self.MIN_MARGIN)
            if a <= z + 1e-9:
                lo2, hi2 = a, z
        b.op = min(max(b.center, lo2), hi2)
        if b.margin < self.MIN_MARGIN - 1e-6:
            return None  # too close to a hop wherever in it
        b.score = (min(b.margin, 2 * self.p.margin) - self.SHIFT * abs(b.e / self.kv)
                   - 0.1 * abs(b.op - self.nominal) / max(self.p.i_window, 0.1)
                   + 0.05 * min(abs(b.op - b.entry), 2 * self.p.margin))  # well past where it hops on
        return b

    def measure_kv(self):
        """Piezo +0.5 V and back, here, in the middle of a mode where it cannot hop: how many MHz
        per volt, to choose between modes with. Each the middle of three readings: near where it
        goes multimode, the wavemeter now and then reads nonsense."""
        self.stage = "measuring the piezo tuning"
        if not self.ff_known:  # (what its feedforward does, seen first: the current moved along by what it does not)
            yield from self.check_ff(self.V + (0.5 if self.V + 0.5 <= self.v_hi else -0.5))
        v = self.V
        dv = 0.5 if v + 0.5 <= self.v_hi else -0.5
        e0 = yield from self.steady()
        i = self.I
        yield from self.move(offset=v + dv, current=i + self.ff_soft * dv if self.ff_soft else None)
        e1 = yield from self.steady()
        yield from self.move(offset=v, current=i if self.ff_soft else None)
        e2 = yield from self.steady()
        a, b = (e1 - e0) / dv, (e1 - e2) / dv
        lo, hi = self.KV_PLAUSIBLE
        if all(math.isfinite(x) for x in (a, b)) and lo <= abs(a) <= hi and 0.7 < b / a < 1.4:
            self.kv, self.kv_known, self.kv_measured = 0.5 * (a + b), True, True
            self.note(f"piezo tuning {self.kv:+.0f} MHz/V")

    def steady(self):
        """The middle of the last reading and two more (MHz, NaN if none was valid): one odd reading
        does not count."""
        es = sorted(x for x in (self.e, (yield from self.read()), (yield from self.read())) if math.isfinite(x))
        self.e = es[len(es) // 2] if es else math.nan
        return self.e

    def park(self, band: Band):
        """To the band's operating point the way the map found its mode there: from the end of the
        window the map's sweep that way started from (come round to it by way of the other end),
        sweeping that way, a reading a step. True if it is on that mode there."""
        start = self.i_lo if band.up else self.i_hi
        yield from self.ask(f"Park at {self.mA(band.op):.2f} mA, sweeping {band.way} from {self.mA(start):.2f} mA "
                            f"as the map found the mode there ({self.mA(band.lo):.2f}–{self.mA(band.hi):.2f} mA "
                            f"sweeping {band.way}, {band.e:+.0f} MHz from the target), then tune the piezo onto it")
        self.stage = f"parking: sweeping {band.way} to {self.mA(band.op):.2f} mA"
        if abs(self.V - band.v) > 1e-6:
            yield from self.move(offset=band.v, read=False)
        yield from self.come_to(band.up)
        e, pts = math.nan, []
        if self.p.smooth:  # ramped steadily; not on the map's mode where the map had it on it: no further
            tol, past, off = max(0.5 * self.threshold, 50.0), max(2 * self.p.step, self.MIN_MARGIN), [0]

            def astray(x: Sample) -> bool:
                on = x.i >= band.lo + past if band.up else x.i <= band.hi - past
                if x.e is None or not math.isfinite(x.e) or not on:
                    return False
                off[0] = off[0] + 1 if abs(x.e - band.mode.at(x.i)) > tol else 0
                return off[0] >= 2

            got = yield from self.sweep(current=band.op, watch=astray)
            pts = [[round(self.mA(x.i), 4), round(x.e, 1) if math.isfinite(x.e) else None, 3, False]
                   for x in got.samples if x.e is not None]
            if self.record["maps"]:
                self.record["maps"][-1]["points"] += pts
            if got.stopped:
                self.note(f"parking at {self.mA(band.op):.2f} mA sweeping {band.way}: at {self.mA(self.I):.2f} mA it "
                          f"is {self.e:+.0f} MHz from the target, not on the mode the map found there "
                          f"({band.mode.at(self.I):+.0f} MHz): it did not come back the same way")
                return False
            e = self.e
        else:
            for i in _steps(start, band.op, self.p.step):
                e = yield from self.move(current=i)
                pts.append([round(self.mA(i), 4), round(e, 1) if math.isfinite(e) else None, 3, False])
            if self.record["maps"]:
                self.record["maps"][-1]["points"] += pts
        es = [e]
        for _ in range(2):  # the middle of three: not fooled by one odd reading
            es.append((yield from self.read()))
        es = sorted(x for x in es if math.isfinite(x))
        e, want = es[len(es) // 2] if es else math.nan, band.e
        if math.isfinite(e) and abs(e - want) <= max(0.5 * self.threshold, 50.0):
            self.note(f"parked at {self.mA(band.op):.2f} mA sweeping {band.way}: {e:+.0f} MHz from the target, "
                      f"on the mode the map found there")
            self.parked_e = e
            return True
        self.note(f"parked at {self.mA(band.op):.2f} mA sweeping {band.way}, but {e:+.0f} MHz from the target, not "
                  f"the map's {want:+.0f} MHz: it did not come back the same way")
        return False

    def tune(self, band: Band | None = None, along: bool = True):
        """Piezo onto the target at fixed current -> 'ok', 'limit', 'hop', 'lost' or 'slow'.
        With the piezo at its limit, the current finishes the job if that stays inside band. along: the current moved
        along with the piezo by what its DLC pro does not do of its feedforward itself (ff_soft)."""
        self.stage = "tuning the piezo"
        for _ in range(self.MAX_TUNE):
            e = self.e
            if not math.isfinite(e):
                return "lost"
            if abs(e) <= self.tol():
                return "ok"
            reach = 3.0 if self.kv_measured else 1.0
            v = min(max(self.V + max(-reach, min(reach, -e / self.kv)), self.v_lo), self.v_hi)
            dv = v - self.V
            if abs(dv) < 1e-3:
                i = self.I - e / self.slope if band is not None and abs(self.slope) > 20 else math.nan
                lo = max(band.lo + self.MIN_MARGIN, self.i_lo) if band is not None else 0.0
                hi = min(band.hi - self.MIN_MARGIN, self.i_hi) if band is not None else 0.0
                if not lo <= i <= hi:
                    return "limit"
                e2 = yield from self.move(current=i)
                if not math.isfinite(e2) or abs(e2 - e - self.slope * (i - self.I)) > self.threshold:
                    return "hop"
                continue
            if not self.ff_known:  # (what its feedforward does, seen first: the current moved along by what it
                yield from self.check_ff(v)  # does not)
            soft = self.ff_soft * (v - self.V) if along else 0.0
            e2 = yield from self.move(offset=v, current=self.I + soft if soft else None)
            if not math.isfinite(e2):
                return "lost"
            kv = (e2 - e) / dv
            lo, hi = self.KV_PLAUSIBLE
            if not lo <= abs(kv) <= hi and abs(e2 - e) > self.threshold:
                return "hop"  # a 'tuning' no piezo has
            predicted = self.kv * dv
            if self.kv_measured and abs(e2 - e - predicted) > max(self.threshold, 0.5 * abs(predicted)):
                return "hop"
            if abs(e2 - e) < max(10 * self.noise, 20.0):
                continue  # too small a step to learn the tuning from
            if self.kv_measured:
                if 0.5 < kv / self.kv < 2:
                    self.kv = 0.7 * self.kv + 0.3 * kv
                elif kv / self.kv > 0 and lo <= abs(kv) <= hi and abs(e2 - e) >= max(self.KV_MOVED, 20 * self.noise):
                    self.kv = kv  # (what it went by is far off, a step that moved it more than any scatter tells: it
                    #               overshoots, or creeps, a step at a time; what it did instead)
                self.kv_tuned = True
            elif self._kv_try is not None and 0.7 < kv / self._kv_try < 1.4:
                self.kv, self.kv_known, self.kv_measured = 0.5 * (kv + self._kv_try), True, True
                self.kv_tuned = True
            elif lo <= abs(kv) <= hi:
                self.kv = self._kv_try = kv  # use it, but believe it once a second step agrees
        return "ok" if abs(self.e) <= self.tol() else "slow"

    def check(self, m: float, loop: float = 0.0, seen=None):
        """Step the current by +-m around here: True if the frequency stays on one straight line
        and comes back (no hop within m), and with an SHG stage, single mode at both ends.
        Finishes back on target. loop: MHz the mode is known to be off its line one way or the other as the
        current comes (its model's: the chip lagging the current), not a hop. seen(set mA, MHz, up): each
        reading, as it is made."""
        self.hop_d = None
        if not self.p.probe:  # (gently: where it is, read at rest; its current is not stepped to see how far its
            e = yield from self.steady()  # hops are: a narrow mode hops for it, and does not come back)
            if not math.isfinite(e):
                return False
            return abs(e) <= self.tol() or (yield from self.tune()) == "ok"
        self.stage = "checking the margins"
        ic, ec = self.I, self.e
        lo, hi = max(ic - m, self.i_lo), min(ic + m, self.i_hi)
        if self.p.smooth:
            return (yield from self.check_smooth(m, loop, seen, ic, ec, lo, hi))
        xs, es, modes = [0.0], [ec], []
        last = ic
        for i in (0.5 * (ic + hi), hi, ic, 0.5 * (ic + lo), lo, ic):
            es.append((yield from self.move(current=i)))
            xs.append(i - ic)
            if seen is not None:
                seen(i, es[-1], i > last)
            last = i
            if self.shg_ok and i in (hi, lo) and i != ic:
                s = yield from self.shg_sweep()
                ok, text = self.judge(s) if s is not None else (None, "")
                if s is not None:
                    self.keep_sweep(s, f"check {i - ic:+.2f} mA")
                if ok is False:
                    modes.append(f"{i - ic:+.2f} mA: {text}")
        if not all(math.isfinite(x) for x in es):
            return False
        n = len(xs)
        mx, me = sum(xs) / n, sum(es) / n
        sxx = sum((x - mx) ** 2 for x in xs)
        b = sum((x - mx) * (y - me) for x, y in zip(xs, es)) / sxx if sxx > 0 else 0.0
        worst = max(abs(y - me - b * (x - mx)) for x, y in zip(xs, es))
        tol = max(25.0, 6.0 * self.noise, 0.15 * abs(b) * m, 1.5 * loop)
        if worst > tol:
            self.hop_d = self._hop_d(xs, es, ec, b, tol)
            self.note(f"hop within {m:.2f} mA of {self.mA(ic):.2f} mA (off the line by {worst:.0f} MHz)")
            return False
        if modes:
            self.note(f"two modes within {m:.2f} mA of {self.mA(ic):.2f} mA ({'; '.join(modes)})")
            return False
        if abs(self.e) > self.tol():
            return (yield from self.tune()) == "ok"
        return True

    CHECK_N = 7       # checking the margins, ramped: this many readings from one end of the margins to the other
    LATENCY = 0.05    # s a reading may be older than the current it is kept with, besides the time between two
    #                   readings (its exposure, the wavemeter's sums, the way here; ramped, it is off its line by its
    #                   slope times how far the ramp went meanwhile, one way going up, the other coming down)

    def check_smooth(self, m: float, loop: float, seen, ic: float, ec: float, lo: float, hi: float):
        """check(), the current ramped steadily (up to the margin, down to it, back: every reading on the way against
        the mode's line through where it began, the ramp stopped at the second in a row off it, once its slope is
        known; then all of them against one line, with what they say of how late they come: _line), with an SHG
        stage its sweep looked at at both ends."""
        per = max(hi - lo, 1e-3) / self.CHECK_N
        gap = self.gap or Runner.GAP
        rate = per / gap
        slope = self.slope
        late = rate * (self.LATENCY + gap)  # mA the ramp may have gone on since a reading was taken
        ahead = abs(slope) * late
        tol = max(25.0, 6.0 * self.noise, 0.15 * abs(slope) * m, 1.5 * loop, 0.5 * self.threshold) + ahead
        modes, off, coarse, first = [], [0], 0.0, [None]
        knots, pts, read = [], [], []  # where the ramp was when: (s, mA from where it began); its readings: (s, MHz)

        def hop(x: Sample) -> bool:
            if x.e is None or not math.isfinite(x.e) or abs(slope) < 20.0:
                return False
            off[0] = off[0] + 1 if abs(x.e - ec - slope * (x.i - ic)) > tol else 0
            first[0] = (first[0] if first[0] is not None else x.i) if off[0] else None  # (the first off it, of a run)
            return off[0] >= 2

        last = ic
        for i in (hi, lo, ic):
            got = yield from self.sweep(current=i, per=per, watch=hop)
            coarse = max(coarse, got.step)
            for x in got.samples:
                if x.e is None:
                    continue
                if not knots:  # (it set out from where it began, at its rate, a little before its first reading)
                    knots.append((x.t - abs(x.i - ic) / rate, 0.0))
                if x.rest and knots[-1][1] != x.i - ic:  # (there before it was read at rest there)
                    knots.append((min(knots[-1][0] + abs(x.i - ic - knots[-1][1]) / rate, x.t), x.i - ic))
                knots.append((x.t, x.i - ic))
                pts.append((x.t, x.e))
                read.append((x.i - ic, x.e))
                if seen is not None:
                    seen(x.i, x.e, x.i > last if x.i != last else i > last)
                last = x.i
            if got.stopped:
                if first[0] is not None:  # (read off its line there first: the hop is nearer, by how late that was)
                    self.hop_d = max(abs(first[0] - ic) - late, 0.0)
                self.note(f"hop within {m:.2f} mA of {self.mA(ic):.2f} mA (at {self.mA(self.I):.2f} mA, "
                          f"{self.e - ec - slope * (self.I - ic):+.0f} MHz off its mode's line)")
                return False
            if self.shg_ok and i != ic:
                sw = yield from self.shg_sweep()
                ok, text = self.judge(sw) if sw is not None else (None, "")
                if sw is not None:
                    self.keep_sweep(sw, f"check {i - ic:+.2f} mA")
                if ok is False:
                    modes.append(f"{i - ic:+.2f} mA: {text}")
        if not pts or not all(math.isfinite(e) for _, e in pts):
            return False
        # one line through them all, each reading kept with the current as it was when it was taken: a little
        # before it came (its exposure, the wavemeter's sums, the way here: up to the time between two readings and
        # LATENCY). How long before is not known, and is the same for all of them: the delay that fits them best
        # (going up, a late reading is off the line one way; coming down, the other; at rest, not at all: a hop
        # is off it whatever the delay)
        worst, b, delay = self._line(knots, pts, 0.0)
        fit = max(25.0, 6.0 * self.noise, 0.15 * abs(b) * m, 1.5 * loop)
        if worst > 0.5 * fit:
            for k in range(1, int((gap + self.LATENCY) / 0.01) + 2):
                got = self._line(knots, pts, 0.01 * k)
                if got[0] < worst:
                    worst, b, delay = got
        # (between two writes the laser stands still: a reading is off a steady ramp's line by a write's worth)
        fit = max(25.0, 6.0 * self.noise, 0.15 * abs(b) * m, 1.5 * loop) + abs(b) * coarse
        if delay:  # (how old its readings are, as the ramps there and back say)
            if "late_s" not in self.record and delay >= 0.03:
                self.note(f"its readings are some {1e3 * delay:.0f} ms old when they come, by its ramps there and "
                          f"back (kept with the current as it was then)")
            self.record["late_s"] = round(delay, 3)
        if worst > fit:
            d = self._hop_d([x for x, _ in read], [e for _, e in read], ec, slope, tol)
            self.hop_d = None if d is None else max(d - late, 0.0)
            self.note(f"hop within {m:.2f} mA of {self.mA(ic):.2f} mA (off the line by {worst:.0f} MHz)")
            return False
        if modes:
            self.note(f"two modes within {m:.2f} mA of {self.mA(ic):.2f} mA ({'; '.join(modes)})")
            return False
        if abs(self.e) > self.tol():
            return (yield from self.tune()) == "ok"
        return True

    def _hop_d(self, xs, es, ec: float, slope: float, tol: float):
        """A margins' check that found a hop: how far from where it began (mA) it read the laser on its mode's line
        last, the way it then read it off it first (xs: mA from there, es: MHz, as read, in order; its line: ec there,
        and the mode's slope, else `slope`): the hop is that far at least. 0 where the first reading that way was off
        it already; None: none was (no telling)."""
        s = self.slope if abs(self.slope) >= 20.0 else slope
        last = 0.0
        for x, e in zip(xs, es):
            if not math.isfinite(e):
                continue
            if abs(e - ec - s * x) > tol:
                return abs(last) if last * x > 0 else 0.0
            last = x
        return None

    @staticmethod
    def _line(knots, pts, delay: float) -> tuple:
        """Readings (s, MHz) taken `delay` s before they came, along a ramp that was at knots (s, mA) then: the
        straight line through them against where the ramp was when each was taken: (the furthest any is off it, MHz;
        its slope, MHz/mA; the delay)."""
        xs, k = [], 0
        for t, _ in pts:
            t -= delay
            while k and knots[k][0] > t:  # (the knots are in order of time; so are the readings)
                k -= 1
            while k + 1 < len(knots) and knots[k + 1][0] <= t:
                k += 1
            (t0, x0), (t1, x1) = knots[k], knots[min(k + 1, len(knots) - 1)]
            xs.append(x0 if t <= t0 or t1 <= t0 else x0 + (x1 - x0) * min((t - t0) / (t1 - t0), 1.0))
        n = len(pts)
        mx, me = sum(xs) / n, sum(e for _, e in pts) / n
        sxx = sum((x - mx) ** 2 for x in xs)
        b = sum((x - mx) * (e - me) for x, (_, e) in zip(xs, pts)) / sxx if sxx > 0 else 0.0
        return max(abs(e - me - b * (x - mx)) for x, (_, e) in zip(xs, pts)), b, delay

    # --------------------------------------------------------------- the walk
    def walk(self):
        """As by hand (method 'walk'): make the mode single-mode first, by the SHG sweep, trimming the
        current if it is not; if it is then within reach of the target (else hop to a mode that is,
        with the current), walk the piezo slowly onto the target, looking at the mode after every
        step and trimming the current whenever it gets worse. On target and single-mode (looked at
        there): done. A laser that is fine is left as it is but for the piezo onto the target: the
        current is not moved, nor the piezo to measure its tuning if that is known. A hop on the
        way: start afresh from where it is."""
        self.stage = "looking at the mode"
        if self.shg_ok:
            yield from self.shg_scan(True)
        reach, sought, before, hops = self.p.reach * 1e3, False, None, 0
        for _ in range(self.WALK_ROUNDS):
            explore, self.doubt = self.doubt, False  # its SHG cavity would not lock as it should
            self.explored += explore
            if not (yield from self.heal(explore=explore)):
                if before is not None:  # the mode it hopped to, to be nearer: the one before after all
                    yield from self.back(before, "the mode it hopped to does not go single-mode")
                    before = None
                    continue
                raise Failed(f"no single-mode current within {self.mA(self.i_lo):.2f} … {self.mA(self.i_hi):.2f} mA "
                             f"(SHG sweep: {self.last_look[1]})")
            if not math.isfinite(self.e) and not math.isfinite((yield from self.read())):
                raise Failed("no valid readings")
            if abs(self.e) <= self.tol():  # on target
                if (yield from self.single_here()):
                    return
                continue  # not single-mode here after all: trim
            if abs(self.e) > reach and not sought:
                sought, here = True, (self.V, self.I)
                if (yield from self.seek(reach)):
                    before = here
                continue  # on another mode, or back where it began: single-mode? (else walked from there)
            if not self.kv_known:  # (known from an earlier recovery: not measured again)
                for _ in range(2):
                    if not self.kv_measured:
                        yield from self.measure_kv()
                if not self.kv_measured:
                    raise Failed("cannot measure the piezo tuning (it hops, or the readings are too noisy)")
            need = -self.e / self.kv
            if not self.v_lo - 1e-6 <= self.V + need <= self.v_hi + 1e-6:
                raise Failed(f"the target is {self.e / 1e3:+.2f} GHz away"
                             + (f" (and no mode within {self.p.reach:g} GHz of it in {self.mA(self.i_lo):.2f} … "
                                f"{self.mA(self.i_hi):.2f} mA)" if abs(self.e) > reach else "")
                             + f": {need:+.1f} V of piezo, beyond the {self.v_lo:.1f} … {self.v_hi:.1f} V it may use "
                             f"(Piezo moves at most, in Mode-hop recovery…)")
            if abs(self.e) > reach:
                self.note(f"no mode nearer: walking the piezo {self.e / 1e3:+.2f} GHz")
            self.parked = None
            if self.p.probe and self.ff * -self.e / self.kv < -self.p.step:  # the feedforward will take the current
                if (yield from self.park_high()):                             # down on the way
                    hops += 1
                    continue  # it hopped going up, and stayed on that mode: afresh
            outcome = yield from self.walk_piezo()
            if outcome in ("ok", "retune"):
                continue  # on target: the mode looked at there (above); or the tuning to be measured
            if outcome == "hop":
                hops += 1
                continue
            if outcome == "sick" and before is not None:
                yield from self.back(before, f"no current keeps the mode it hopped to single-mode at {self.V:.2f} V")
                before = None
                continue
            if outcome == "sick":
                raise Failed(f"multimode at {self.V:.2f} V, and no current within {self.mA(self.i_lo):.2f} … "
                             f"{self.mA(self.i_hi):.2f} mA makes it single-mode (SHG sweep: {self.last_look[1]})")
            raise Failed(f"the piezo did not bring it onto the target ({outcome}, {self.e:+.0f} MHz from it)")
        raise Failed(f"it did not settle on the target, single-mode, in {self.WALK_ROUNDS} goes"
                     + (f" (it hopped {hops} times on the way)" if hops else ""))

    def park_high(self):
        """Before walking the piezo the way its feedforward takes the current down, as by hand: the current up a
        step at a time while the SHG sweep stays as good as it is, until it changes (its main peaks smaller by
        WORSE, or a second mode, or it hops), then back PARK_BACK steps, to where it showed no change: as high as
        the mode lets it, so that the current has the most room to come down before it stops lasing; and again on
        the way, whenever it has come down REPARK (walk_piezo). Nothing without an SHG sweep, or if it is not
        single-mode. True if it hopped and backing off did not bring it back (look again where it is)."""
        if not self.shg_ok:
            return False
        if not (self.last_look[0] is not None and self._looked == (self.I, self.V)):
            yield from self.look("before walking")
        if self.last_look[0] is not True or self.last_sweep is None:
            return False
        yield from self.ask("Park the current high before walking the piezo (its feedforward will take the current "
                            "down): up a step at a time while the SHG sweep stays as good, then back two steps")
        self.stage = "parking the current high"
        start, top, why = self.I, self.last_sweep.area, "up to the top of its window"
        e = yield from self.steady()  # where it is (one odd reading does not count)
        while (yield from self.trim(+1)):
            if self._hop:
                for _ in range(self.PARK_BACK):  # over the top: back (hysteresis may keep it on the mode it hopped to)
                    yield from self.trim(-1)
                if (yield from self.hopped(e, self.I - start)):
                    self.note(f"parking the current high, it hopped at {self.mA(self.I):.2f} mA and stayed there: "
                              f"{self.e / 1e3:+.2f} GHz from the target")
                    self.parked = None
                    return True
                why = "short of where the wavemeter saw it hop"
                break
            ok, _ = yield from self.look("parking high")
            area = self.last_sweep.area if self.last_sweep is not None else 0.0
            if ok is not True or area < (1 - self.WORSE) * top:
                for _ in range(self.PARK_BACK):
                    yield from self.trim(-1)
                why = "short of where the SHG sweep changed"
                break
            top = max(top, area)
        self.parked = self.mA(self.I)
        if abs(self.I - start) > 1e-9:
            self.note(f"parked the current high: {self.mA(start):.2f} → {self.mA(self.I):.2f} mA, {why}")
        return False

    def single_here(self):
        """On target: single-mode here by the SHG sweep (the last one, if it was taken right here)? Its
        look is kept, and learned. True if there is no telling."""
        if not self.shg_ok:
            return True
        if self.last_look[0] and self._looked == (self.I, self.V) and self.last_sweep is not None:
            self.adopt(self.last_sweep, self.last_look[1])
            return True
        return (yield from self.mode_ok())

    def back(self, where, why: str):
        """Piezo, then current, back to where = (V, I): to the mode it was on there, if it comes back."""
        self.note(f"{why}: back to {where[0]:.2f} V, {self.mA(where[1]):.2f} mA, and walked from there")
        yield from self.move(offset=where[0])
        yield from self.move(current=where[1])

    def jumped(self, e0: float, e1: float, di: float = 0.0, dv: float = 0.0) -> bool:
        """Did the laser hop between readings e0 and e1 (MHz), the current changed by di (mA) and the
        piezo by dv (V)? (A missing reading counts as a hop: no telling where it is.)"""
        if not math.isfinite(e1):
            return True
        if not math.isfinite(e0):
            return False
        expected = self.slope * di + (self.kv * dv if self.kv_known else 0.0)
        return abs(e1 - e0 - expected) > max(self.threshold, 0.5 * abs(expected))

    def hopped(self, e0: float, di: float = 0.0, dv: float = 0.0):
        """The last reading says it hopped (jumped): two more, and the middle one decides (on two
        modes at once, the wavemeter reads now one, now the other, sometimes nonsense)."""
        return self.jumped(e0, (yield from self.steady()), di, dv)

    def learn_slope(self, di: float, de: float, sure: bool = False):
        """MHz/mA within the mode, from a current step that was not a hop (sure: there and back). The middle one of the
        last few, three at least: where it runs on two modes, a step says anything (-6300 for a laser that tunes by
        -250, the first step of a recovery: a neighbour was then taken for its right mode)."""
        if abs(di) >= 0.05 and math.isfinite(de):
            self._slopes.append(de / di)
            if sure or len(self._slopes) >= 3:
                self.slope = _median(self._slopes)

    def badness(self, m: cavity.ModeCheck) -> float:
        """How far from single-mode an SHG sweep looks, for telling better from worse: the main
        peaks' shortfall from a single-mode laser's (or from the biggest seen). It changes smoothly
        with the power in a second mode, where the side peaks would jump: once as big as the main
        ones, they count as main ones."""
        ref = self.shg_ref
        area = ref.area if ref is not None and ref.known else self.best_area
        return max(1.0 - m.area / area, 0.0) if area > 0 else 0.0

    def badness_now(self) -> float:
        """The badness of the last SHG sweep, as things stand (the biggest main peak seen may have grown)."""
        return self.badness(self.last_sweep) if self.last_sweep is not None else 0.0

    def look(self, why: str):
        """The SHG sweep now: (single-mode, badness); single-mode None if there is no telling."""
        m = yield from self.shg_sweep()
        if m is None:
            self.last_look = (None, "no SHG sweep")
            return None, 0.0
        ok, text = self.judge(m)
        self.last_look, self._looked = (ok, text), (self.I, self.V)
        self.keep_sweep(m, why)
        walk = self.record.get("walk")
        if walk and ok is not None:
            walk[-1][3] = ok
        return ok, self.badness(m)

    def trim(self, way: int):
        """One current trim (step mA) up (+1) or down; False if the window ends there. Readings and
        a hop are taken care of by the caller (self.e, and jumped)."""
        i = self.I + way * self.p.step
        if not self.i_lo - 1e-9 <= i <= self.i_hi + 1e-9:
            return False
        e0, i0 = self.e, self.I
        yield from self.move(current=i)
        self.trims += 1
        self._hop = self.jumped(e0, self.e, self.I - i0)
        if not self._hop:
            self.learn_slope(self.I - i0, self.e - e0)
        return True

    def heal(self, want: float | None = None, again: bool = True, explore: bool = False):
        """Single-mode by the SHG sweep, and with want, its badness no more than that (on the walk: as
        good as it was): at once if it is so, or if there is no telling. Else trim the current a step
        at a time, the way that worked last (up, to begin with: down, it may stop lasing), while the
        sweep gets no worse, then the other way; once there, on while its main peaks grow, and
        HEAL_EXTRA trims more for good measure while it stays so. Short of want, the single-mode
        current found on the way with the biggest main peaks will do. explore: it looks single-mode,
        but is not (its SHG cavity would not lock as it should): what is wanted is main peaks
        clearly bigger than where it began (by 1/AREA_MIN), or else where they are biggest. False
        if there is no single-mode current. self.healed_hop: it hopped meanwhile (look again where
        it is)."""
        self.healed_hop = False
        if not self.shg_ok:
            return True

        def area():
            return self.last_sweep.area if self.last_sweep is not None else 0.0

        def good(ok, bad):
            if explore:  # single-mode, its main peaks clearly bigger than where it began
                return ok is True and area() * cavity.AREA_MIN >= a_start
            return ok is not False and (want is None or bad <= want + 1e-9)

        a_start = math.inf
        ok, bad = yield from self.look("the mode")
        if good(ok, bad):
            return True
        way = "up" if self.trim_way > 0 else "down"
        if explore:
            yield from self.ask(f"The SHG cavity would not lock as it should ({self.relock_trouble}), though its sweep "
                                f"looks single-mode: trim the current either way, {way} first, to where the sweep's "
                                f"main peaks are biggest")
        else:
            yield from self.ask(f"The mode is {'not single' if ok is False else 'getting worse'} (SHG sweep: "
                                f"{self.last_look[1]}): trim the current, {way} first, a step at a time, until it is "
                                f"{'single-mode' if ok is False else 'as it was'}")
        self.stage = "trimming the current: single mode?"
        start, e_start, first, a_start = self.I, self.e, self.last_look[1], area() or math.inf
        fine = (area(), self.I, self.e) if ok is not False else None  # the best single-mode point on this mode
        for way in (self.trim_way, -self.trim_way):
            if abs(self.I - start) > 1e-9:  # back to where it began, and the other way from there
                yield from self.move(current=start)
                if self.jumped(e_start, self.e):
                    self.healed_hop, fine = True, None
                ok, bad = yield from self.look("the mode")
                if good(ok, bad):
                    return True
            best, worse, healthy, top = bad, 0, 0, 0.0
            for _ in range(self.HEAL_STEPS + self.HEAL_EXTRA):
                if not (yield from self.trim(way)):
                    break
                if self._hop:
                    self.healed_hop, fine = True, None
                ok, bad = yield from self.look("trimming")
                if ok is not False and (fine is None or area() > fine[0]):
                    fine = (area(), self.I, self.e)
                if good(ok, bad):
                    self.trim_way = way
                    if area() > (1 + self.WORSE / 2) * top:  # its main peaks still growing: on, and HEAL_EXTRA
                        top, healthy = area(), 1               # trims past where they stop
                    else:
                        healthy += 1
                    if healthy > self.HEAL_EXTRA:
                        break
                    continue
                if healthy:  # as wanted a trim ago: back there
                    yield from self.trim(-way)
                    self.healed_hop |= self._hop
                    break
                if self._hop:
                    best, worse = bad, 0  # another mode: judged afresh
                elif bad < best - self.WORSE / 2:
                    best, worse = bad, 0
                elif bad > best + self.WORSE:
                    worse += 1
                    if worse >= 2:
                        break
            if healthy:
                self.note((f"the SHG sweep's main peaks {area() / a_start:.2f} times as big" if explore else
                           'single mode' if want is None else 'the mode as it was')
                          + f" at {self.mA(self.I):.2f} mA, trimming {'up' if way > 0 else 'down'} from "
                          f"{self.mA(start):.2f} mA (it was {first})")
                return True
        if fine is not None:  # not as good as wanted, but single-mode there
            yield from self.move(current=fine[1])
            if not self.jumped(fine[2], self.e):
                if explore:
                    self.note(f"the SHG sweep's main peaks are biggest at {self.mA(self.I):.2f} mA, trimming "
                              f"either way from {self.mA(start):.2f} mA (where they were "
                              f"{a_start / max(fine[0], 1e-12):.2f} of that)")
                else:
                    self.note(f"single mode at {self.mA(self.I):.2f} mA, the best trimming either way from "
                              f"{self.mA(start):.2f} mA (it was {first})")
                return True
            self.healed_hop = True
            if again:
                return (yield from self.heal(again=False))
        self.note(f"no single-mode current trimming either way from {self.mA(start):.2f} mA (it was {first})")
        return False

    def seek(self, reach: float):
        """The mode is further than `reach` (MHz) from the target: hop to another with the current,
        the way that brings the laser nearer (within a mode and from one to the next, a current
        change moves it the same way: as the slope says), up to i_hi or down to i_lo, a reading a
        step. True once a mode within reach lases; else back to where it began, False."""
        if not self.slope:
            yield from self.measure_slope()
        way = 1 if -self.e * self.slope > 0 else -1
        end = self.i_hi if way > 0 else self.i_lo
        yield from self.ask(f"The laser is {self.e / 1e3:+.1f} GHz from the target, too far for the piezo: sweep the "
                            f"current {'up' if way > 0 else 'down'} towards {self.mA(end):.2f} mA, until a mode "
                            f"within {reach / 1e3:g} GHz lases")
        self.stage = f"looking for a mode within {reach / 1e3:g} GHz"
        start, e_start = self.I, self.e
        while (yield from self.trim(way)):
            if self._hop and (yield from self.hopped(e_start, self.I - start)):
                self.note(f"hopped at {self.mA(self.I):.2f} mA: {self.e / 1e3:+.2f} GHz from the target")
                if math.isfinite(self.e) and abs(self.e) <= reach:
                    yield from self.settle_in(way)
                    return True
        self.note(f"sweeping the current {'up' if way > 0 else 'down'} from {self.mA(start):.2f} to "
                  f"{self.mA(self.I):.2f} mA brought no mode within {reach / 1e3:g} GHz (it began "
                  f"{e_start / 1e3:+.1f} GHz from the target): back to {self.mA(start):.2f} mA")
        yield from self.move(current=start)
        return False

    def measure_slope(self):
        """MHz/mA within the mode: the current 0.2 mA up (or down) and back."""
        i0, e0 = self.I, self.e
        di = 0.2 if i0 + 0.2 <= self.i_hi + 1e-9 else -0.2
        e1 = yield from self.move(current=i0 + di)
        e2 = yield from self.move(current=i0)
        if all(math.isfinite(x) for x in (e0, e1, e2)) and abs(e2 - e0) < self.threshold:
            self.learn_slope(di, e1 - 0.5 * (e0 + e2), sure=True)

    def settle_in(self, way: int):
        """It has just hopped onto a mode: it is at that mode's edge, where the one it came from still
        lases a little. The current on, `way` (sweeping the current, the way it was going; after a hop to
        a higher frequency, down: the current moves the selection filter faster than the mode), out of
        the edge into the mode: HEAL_EXTRA steps, and on while the SHG sweep's main peaks grow, as long
        as they do not shrink and it does not hop (then a step back)."""
        if not self.shg_ok:
            return
        self.stage = "into the mode it hopped to"
        ok, _ = yield from self.look("hopped onto")
        top = self.last_sweep.area if ok is not None and self.last_sweep is not None else 0.0
        start = self.I
        e = yield from self.steady()  # (near where it goes multimode, the wavemeter now and then reads nonsense)
        for k in range(self.HEAL_STEPS):
            i0 = self.I
            if not top or not (yield from self.trim(way)):
                break
            if self._hop and (yield from self.hopped(e, self.I - i0)):
                yield from self.trim(-way)
                break
            e = self.e
            ok, _ = yield from self.look("into the mode")
            area = self.last_sweep.area if self.last_sweep is not None else 0.0
            if ok is False or area < (1 - self.WORSE) * top:
                yield from self.trim(-way)
                break
            if area > (1 + self.WORSE / 2) * top:
                top = area  # still growing: on
            elif k + 1 >= self.HEAL_EXTRA:
                break
        if abs(self.I - start) > 1e-9:
            self.note(f"into the mode it hopped to: {self.mA(start):.2f} → {self.mA(self.I):.2f} mA")

    def walk_piezo(self):
        """The piezo onto the target in steps of walk_step V. After each: the frequency (a hop?),
        whether it lases (move does that), and the mode by the SHG sweep: worse than single-mode,
        trim the current (heal). 'ok' on target, 'hop', 'retune' (the piezo did not tune it as its
        tuning says, or the wrong way: to be measured), 'limit' (the piezo may go no further), 'sick'
        (no single-mode current here), or 'slow'."""
        step = self.p.walk_step
        e = self.e
        if abs(e) > self.tol():
            away = f"{e / 1e3:+.2f} GHz" if abs(e) >= 1e3 else f"{e:+.0f} MHz"
            dv = -e / self.kv
            yield from self.ask(f"Walk the piezo onto the target: {away} away, about "
                                f"{dv:+.{1 if abs(dv) >= 1 else 2}f} V in {step:g} V steps, looking at the mode "
                                f"after each")
        self.stage = "walking the piezo onto the target"
        v_start = self.V
        start = self.badness_now() if self.shg_ok else 0.0  # how good the mode is: it should stay so
        for _ in range(int(3 * abs(e / self.kv) / step) + 20):
            e = self.e
            if abs(e) <= self.tol():
                if abs(self.V - v_start) > 1e-6:
                    self.note(f"walked the piezo {v_start:.2f} → {self.V:.2f} V onto the target")
                return "ok"
            v = min(max(self.V + max(-step, min(step, -e / self.kv)), self.v_lo), self.v_hi)
            dv = v - self.V
            if abs(dv) < 1e-4:  # the piezo may go no further: the current finishes, if a little does it
                i = self.I - e / self.slope if abs(self.slope) > 20.0 else math.nan
                if not (self.i_lo <= i <= self.i_hi and abs(i - self.I) <= self.p.margin):
                    return "limit"
                i0 = self.I
                yield from self.move(current=i)
                if self.jumped(e, self.e, self.I - i0):
                    return "hop"
                continue
            e1 = yield from self.move(offset=v)
            if self.jumped(e, e1, dv=dv) and (yield from self.hopped(e, dv=dv)):
                if math.isfinite(self.e) and abs(self.e - e) <= self.threshold:  # it moved, but not as it should
                    return self.retune((self.e - e) / dv)
                self.note(f"hopped at {self.V:.2f} V: {self.e / 1e3:+.2f} GHz from the target"
                          if math.isfinite(self.e) else f"lost it at {self.V:.2f} V")
                if math.isfinite(self.e):
                    yield from self.settle_in(-1 if self.e > e else 1)
                return "hop"
            e1 = self.e
            if abs(e1 - e) > max(10 * self.noise, 20.0):
                kv = (e1 - e) / dv
                if 0.5 < kv / self.kv < 2:
                    self.kv = 0.8 * self.kv + 0.2 * kv
                elif kv / self.kv < 0:  # away from the target: is the tuning what it was?
                    e2 = yield from self.steady()
                    if abs(e2 - e) > max(10 * self.noise, 20.0) and (e2 - e) / dv / self.kv < 0:
                        return self.retune((e2 - e) / dv)
            if self.shg_ok and abs(e1) > self.tol():
                ok, bad = yield from self.look("walking")
                if ok is False or bad > start + 2 * self.WORSE:  # it lost quality: trim the current
                    self.stage = "walking: trimming the current"
                    if not (yield from self.heal(start + self.WORSE)):
                        return "sick"
                    if self.healed_hop:
                        return "hop"
                    self.stage = "walking the piezo onto the target"
                elif self.p.probe and self.parked is not None and self.mA(self.I) < self.parked - self.REPARK:
                    if (yield from self.park_high()):  # the feedforward took the current down: up again
                        return "hop"
                    self.stage = "walking the piezo onto the target"
        return "slow"

    def retune(self, kv: float) -> str:
        """The piezo tuned it kv MHz/V, not as thought: its tuning to be measured again."""
        self.note(f"the piezo tuned it {kv:+.0f} MHz/V, not {self.kv:+.0f}: measured again")
        self.kv_known = self.kv_measured = False
        return "retune"

    # -------------------------------------------------------------- the catch
    def catch_mode(self):
        """As by hand, for a laser with a neighbouring mode close by (method 'catch'): back onto the right mode, the
        one it was on target on before it hopped, by the current (resets; then catch: up, then down a step at a time
        until it is on it, its SHG peak within 1 - catch_min of the optimum's; a few goes, then from v_opt +- pc_try):
        left at the highest current at which it is on it with a clean SHG sweep; then the piezo walked onto the target
        (walk_on), and if that is far from where its current was parked, parked again there; and on target, the last
        of its current, a tap at a time (tap_top). A laser on its right mode and as good as that is left as it is but
        for the piezo onto the target; for Recenter now, and once it had stopped lasing, its current is parked as by
        hand all the same (from_top, tap_top). With probe, as before December: at the top end of where the mode is at
        its best always, and now and then on the walk (park_top). A hop on the way: caught again from where it is."""
        self.stage = "looking at the mode"
        if self.shg_ok:
            yield from self.shg_scan(True)
        hops = 0
        for rnd in range(self.CATCH_ROUNDS):
            if not math.isfinite(self.e) and not math.isfinite((yield from self.read())):
                alive = yield from self.alive(seen=not self.by_hand())
                if alive is False:
                    raise self.stopped()  # (the wavemeter lost it: it stopped lasing, by the SHG sweep or the seed)
                if alive or not self.seed_full():
                    raise Failed("no valid readings")
                self.note(f"the wavemeter reads nothing of it at {self.mA(self.I):.2f} mA, and its SHG sweep is flat, "
                          f"but its seed power is as usual ({self.seed:.2f} mW): on more than one mode")
            if not (yield from self.on_right("the mode")):
                reset = yield from self.resets()
                if not reset and not (yield from self.catch()):
                    yield from self.fall_back(self.not_caught())
                    return
                if reset and self.shg_ok and self.p.probe:  # (this one leaves it at nominal: to the top end of its
                    #                                           best, as a go does)
                    yield from self.ask("Back on its right mode: the current up a step at a time while its SHG peak "
                                        "stays at its best, then back two steps (the top end of where the mode is at "
                                        "its best), then the piezo onto the target")
                    i = self.I
                    if (yield from self.park_top(floor=True)):
                        continue  # (it hopped going up, and stayed there: caught again)
                    self.topped = (round(self.mA(i), 4), round(self.mA(self.I), 4))
            elif rnd == 0 and self.caught is None and not self.quick and not self.shg_ok and self.p.probe:
                self.note("on the right mode: Recenter now, so where it is in the mode is looked at too, by the "
                          "wavemeter")  # (else only the piezo would move)
                if not (yield from self.center(False)):
                    if self.narrow:
                        yield from self.fall_back(self.narrow)
                        return
                    continue  # (it hopped off the mode: caught again)
            elif rnd == 0 and self.caught is None and self.shg_ok and self.p.probe:  # (the current, the
                #                                                       feedforward's, may have sunk)
                yield from self.ask("On the right mode: the current up a step at a time while its SHG peak stays at "
                                    "its best, then back two steps (the top end of where the mode is at its best), "
                                    "then the piezo onto the target")
                i = self.I
                self.note("on the right mode" + (f", its SHG peak {self.q:.2f} of the optimum's" if self.q is not None
                                                 else "") + ": the current to the top end of where it is at its best, "
                          "then the piezo onto the target")
                if (yield from self.park_top(floor=True)):
                    continue  # (it hopped going up, and stayed there: caught again)
                self.topped = (round(self.mA(i), 4), round(self.mA(self.I), 4))
            elif rnd == 0 and self.caught is None and (not self.quick or self.panics) and self.by_hand():
                yield from self.ask("On the right mode: its current as by hand, up until its SHG sweep is not clean "
                                    "any more, then slowly down onto the mode again, to the highest current at which "
                                    "it is clean; then the piezo onto the target")
                i = self.I
                self.note("on the right mode" + (f", its SHG peak {self.q:.2f} of the optimum's" if self.q is not None
                                                 else "") + (": it had stopped lasing" if self.panics else
                                                             ": Recenter now") + ", so its current is parked as by "
                          "hand: up, and slowly down to the highest at which its SHG sweep is clean")
                if not (yield from self.from_top()):
                    continue  # (it did not come back onto the mode: caught again)
                self.topped = (round(self.mA(i), 4), round(self.mA(self.I), 4))
            elif rnd == 0 and self.caught is None:
                self.note("on the right mode" + (f", its SHG peak {self.q:.2f} of the optimum's" if self.q is not None
                                                 else "") + ": only the piezo onto the target")
            if not self.kv_known:  # (known from an earlier recovery: not measured again)
                for _ in range(2):
                    if not self.kv_measured:
                        yield from self.measure_kv()
                if not self.kv_measured:
                    raise Failed("cannot measure the piezo tuning (it hops, or the readings are too noisy)")
            need = -self.e / self.kv
            if not self.v_lo - 1e-6 <= self.V + need <= self.v_hi + 1e-6:
                raise Failed(f"the target is {self.e / 1e3:+.2f} GHz away: {need:+.1f} V of piezo, beyond the "
                             f"{self.v_lo:.1f} … {self.v_hi:.1f} V it may use (Piezo moves at most, in Mode-hop "
                             f"recovery…)")
            aim, i_aim = self.V + need, self.I + self.ff_soft * need  # (where it will be on target, on this mode)
            outcome = yield from self.walk_on(repark=self.p.probe and (self.caught is not None
                                                                       or self.topped is not None))
            far = self.by_hand() and abs(aim - self.parked_v) > self.FAR_PARK and self.reparked < self.REPARKS
            over = not any(abs(aim - v) < self.NEAR_V for v in self.not_above)  # (else it would not come back onto it)
            if outcome == "ok":
                if far:  # (which currents its mode holds over goes with its frequency: parked again, on target)
                    self.reparked += 1
                    self.on_target_at(self.V, self.I)
                    self.note(f"on target {self.V - self.parked_v:+.2f} V from where its current was parked: parked "
                              f"again here, as by hand" + ("" if over else ", but not from above its mode: coming down "
                                                           "did not catch it here"))
                    yield from self.from_top(over)
                    continue  # (and the piezo onto the target again; or caught again, here)
                if not (yield from self.good_here()):
                    continue  # not as good on target after all: caught again
                if self.by_hand() and not self.tapped and (self.caught is not None or self.topped is not None):
                    if not (yield from self.tap_top()):
                        continue  # (over the top end of its mode, and not back onto it: caught again)
                    if abs(self.e) > self.tol() and rnd + 1 < self.CATCH_ROUNDS:
                        continue  # (the piezo onto the target again, the little its current took it off)
                return
            if outcome in ("hop", "sick", "retune"):
                hops += outcome == "hop"
                if far and over and outcome == "hop":  # (not back to where it was caught, to hop on the same way again: caught
                    self.on_target_at(aim, i_aim)  # where it is to be on target)
                continue
            raise Failed(f"the piezo did not bring it onto the target ({outcome}, {self.e:+.0f} MHz from it)")
        yield from self.fall_back(f"it did not settle on the target on the right mode in {self.CATCH_ROUNDS} goes"
                                  + (f" (it hopped {hops} times on the way)" if hops else ""))

    def fall_back(self, why: str):
        """The right mode cannot be had on target: better locked on another mode than not at all (its modes far
        apart, say, the right one beyond the window). Back where it began, and the mode it is on there walked onto
        the target, as the walk does; with nothing but the wavemeter to tell how a mode is (no SHG sweep), the modes
        mapped instead, and the one that holds best put on the target, as the map does."""
        self.fell_back = why
        self.method = "walk" if self.shg_ok else "map"
        self.note(f"{why}: back where it began, and " + (
            "the mode it is on there walked onto the target instead, as the walk does" if self.shg_ok else
            "the modes mapped instead, and the one that holds best put on the target, as the map does"))
        yield from self.go_back()
        yield from (self.walk() if self.shg_ok else self.find())

    def on_target_at(self, v: float, i: float):
        """Its right mode is on target with the piezo at v (its current i, as set, there): where its resets go back to,
        and what tells its right mode, from now on."""
        v = min(max(v, self.v_lo), self.v_hi)
        self.v_ref, self.i_ref, self.v_opt, self.v_from = v, i, v, "where it is on target"

    def off_right(self) -> float:
        """MHz from where the right mode would be, here: on target where the laser was before it hopped (ref), moved
        by the piezo since (kv) and, within the mode, by the current (slope). NaN: no valid reading, or the piezo
        elsewhere and its tuning not known."""
        dv = self.V - self.v_ref
        if not math.isfinite(self.e) or (abs(dv) > 0.5 and not self.kv_known):
            return math.nan
        return self.e - self.kv * dv - self.slope * (self.I - self.i_ref)

    def spacing_now(self) -> float:
        """MHz between neighbouring modes: the smallest hop seen in this recovery, else as learned, else the jump it
        began with (a hop, most likely), else a guess. Not that jump where its cavity lock was taken over: it is then
        wherever the lock's own share, taken off, or a recovery before this one, left it (the 739 nm master's Relock on
        28 October began 10 GHz from its target, where a failed recovery had left it: its right mode taken to be
        anywhere within 4 GHz of where it should be, a neighbour 2 GHz off was caught for it)."""
        if self.hops:
            return min(self.hops)
        if self.spacing:
            return self.spacing
        if math.isfinite(self.e0) and 1000.0 <= abs(self.e0) <= SPACING_MOST and not self.cavity:
            return abs(self.e0)
        return self.SPACING_GUESS

    @staticmethod
    def hop_size(spacing: float) -> float:
        """MHz: a bigger step between two readings is a hop, its modes `spacing` apart."""
        return min(max(HOP_MIN, 0.4 * spacing), HOP_MOST)

    def right_mode(self) -> bool:
        """Is it on the right mode (off_right within RIGHT of a mode spacing)?"""
        d = self.off_right()
        return math.isfinite(d) and abs(d) <= self.RIGHT * self.spacing_now()

    def right_text(self) -> str:
        """Where the right mode is, for the prompts and notes."""
        at = self.kv * (self.V - self.v_ref) if self.kv_known else 0.0
        return (f"{at / 1e3:+.2f} GHz from the target here, ± {self.RIGHT * self.spacing_now() / 1e3:.2f} GHz"
                if abs(at) >= 100.0 else f"within ± {self.RIGHT * self.spacing_now() / 1e3:.2f} GHz of the target")

    def hop_seen(self, e0: float, e1: float, di: float = 0.0, dv: float = 0.0):
        """A hop, confirmed: its size, for the mode spacing (and what is taken for a hop). Not one beyond SPACING_MOST:
        that went to another of its chip's modes (the 739 nm master coming down from the top of its window jumps
        thousands of GHz; learned as its spacing, anywhere within 1.8 THz was its right mode, and no hop from one of its
        modes to the next was seen as one)."""
        if math.isfinite(e0) and math.isfinite(e1):
            size = abs(e1 - e0 - self.slope * di - (self.kv * dv if self.kv_known else 0.0))
            if HOP_MIN <= size <= SPACING_MOST:
                self.hops.append(size)
                self.threshold = self.hop_size(self.spacing_now())

    def usual_shg(self) -> float:
        """V: its SHG cavity's intra-cavity signal, locked, at the optimum (or as usual, or when this began)."""
        return self.p.opt_shg or self.p.shg_lock or self.shg_level or 0.0

    def quality(self, why: str, keep: bool = True):
        """The SHG peak now: the tallest resonance in its sweep, its true height (CavitySteps.true_top), as a fraction
        of the optimum's (its intra-cavity signal locked there, as a sweep shows it: shg_ratio); of the usual level
        locked if the optimum's is not known, or of the tallest in this recovery if neither is. None: no telling.
        keep: the sweep is one to keep for a look afterwards."""
        self.q = None
        if not self.shg_ok:
            return None
        m = yield from self.shg_sweep()
        if m is None:
            return None
        ok, text = self.judge(m)
        self.last_look, self._looked = (ok, text), (self.I, self.V)
        if keep:
            self.keep_sweep(m, why)
        self.top_best = max(self.top_best, m.top)
        usual = self.usual_shg()
        ref = self.ratio * (usual - m.floor) if usual > m.floor else self.top_best
        self.q = m.top / ref if ref > 0 else None
        walk = self.record.get("walk")
        if walk:
            walk[-1][3] = self.good(self.q)
        return self.q

    def good(self, q) -> bool:
        """An SHG peak within 1 - catch_min of the optimum's (no telling: True); with nothing to compare it to, it must
        look single-mode as well."""
        if q is None:
            return True
        if not self.usual_shg() and self.last_look[0] is False:
            return False
        return q >= self.p.catch_min - 1e-9

    def fair(self, q) -> bool:
        """Good enough to be left as it is (not trimmed for, not caught again): its SHG peak as good() wants it; or
        its sweep single-mode by its look (its main peaks' area and its side peaks as usual: cavity.judge, the laser's
        single-mode look known) with its peak FAIR of the optimum's at least. One sweep reads a narrow peak's height
        to a third only (sampled about a sample wide, anything from half of it to all: the lab's 739 nm laser's read
        0.61 to 1.04 of the optimum's in one place, its signal locked 0.93 to 0.96 each time); its area tells.
        With probe (as before December): good() alone."""
        if self.good(q):
            return True
        if self.p.probe or q is None or not (self.shg_ref is not None and self.shg_ref.known):
            return False
        return self.last_look[0] is True and q >= self.FAIR

    def on_right(self, why: str):
        """On the right mode, its SHG peak as high as it should be (short of it, looked at once more)?"""
        if not self.right_mode():
            return False
        return self.fair((yield from self.quality(why))) or self.fair((yield from self.quality(why + ", again")))

    def resets(self):
        """After a hop, with an SHG stage, as by hand: the reset (reset), reset_tries times at most until it is back on
        its right mode (in RESETS catch rounds at most). True if it is; not at all with reset_up 0."""
        p = self.p
        if p.reset_up <= 0 or not self.shg or self.reset_rounds >= self.RESETS:
            return False
        self.reset_rounds += 1
        for _ in range(max(p.reset_tries, 1)):
            if (yield from self.reset()):
                return True
        return False

    def reset(self):
        """As by hand: the piezo to where it was last on target as it should be, if that was of late, else to the
        optimum's (v_opt), and the current to nominal (the optimum's, as set by hand; else the nominal current; the
        higher of that and where it ran last), then the current reset_up mA up, down a mA at a time to reset_slow mA
        above nominal, and on down step mA at a time, a reading each, its SHG sweep looked at where it is on its right
        mode, until that is clean: it is left there (settle_top), at the highest current at which it is on its mode with
        a clean SHG sweep; at most LOWER below where it ran (down_onto). On its mode with a clean sweep up there
        already, first further up (climb). The next reset, that one not having done it, takes the slow part from
        further up.
        Without an SHG sweep, or with probe: down to nominal (where it was last on target, if that was of late), and
        there: on its right mode, as a rule, coming from that far above. True if it is on it (the wavemeter says so; its
        SHG sweep single-mode, or its peak within 1 - catch_min of the optimum's), caught there."""
        p = self.p
        v_nom = min(max(self.v_opt, self.v_lo), self.v_hi)
        up, slow, hand = p.reset_up, min(max(p.reset_slow, 0.0), p.reset_up), self.by_hand()
        if hand:
            a_nom, a_low = self.ran_at(v_nom)
            slow = min((2 * self.resets_done + 1) * slow, up)  # (not the same over again)
        elif self.ref_given:  # (where it was last on target: the current it ran at there, as the piezo: its mode's
            a_nom = self.mA(self.i_ref, v_nom)  # place in the current goes with the piezo)
        else:
            a_nom = p.opt_i if p.optimum else (p.i_nom or self.mA(self.I0, self.V0))
        if abs(v_nom - self.V) > 0.5 and not self.kv_known:  # (where the right mode is there: the piezo tuning says)
            for _ in range(2):
                if not self.kv_measured:
                    yield from self.measure_kv()
            if not self.kv_measured:
                self.note("cannot measure the piezo tuning: where the right mode is at its nominal piezo voltage "
                          "is not known, so there is no reset")
                return False
        self.resets_done += 1
        n = self.resets_done
        yield from self.ask(f"Reset, as by hand: the piezo to {v_nom:.2f} V and the current to {a_nom:.2f} mA, then "
                            f"up {up:g} mA, down a mA at a time to {slow:g} mA above it, and on down {p.step:g} mA at "
                            f"a time " + ("until it is on its right mode with a clean SHG sweep" if hand else
                                          f"to {a_nom:.2f} mA, where it should be on its right mode again"))
        self.stage = f"reset ({n}): piezo to {v_nom:.2f} V"
        for vk in _steps(self.V, v_nom, 5.0):
            yield from self.move(offset=vk, read=False)
        at = self.set_for  # (the set current for a mA measured, with the piezo where it is)
        self.stage = f"reset ({n}): current up {up:g} mA"
        yield from self.move(current=at(a_nom + up), read=False, top=True)
        yield from self.arrive()
        pts, best = [], None
        self.stage = f"reset ({n}): current back down"
        if hand:  # (the slow part: down_onto)
            slow = min(slow, self.mA(self.i_hi) - a_nom)
        if p.smooth:  # ramped steadily: a mA a reading down to reset_slow above, then a step a reading
            for to, per in ((slow, 1.0),) if hand else ((slow, 1.0), (0.0, p.step)):
                if abs(self.I - at(a_nom + to)) > 1e-9:
                    got = yield from self.sweep(current=at(a_nom + to), per=per, top=True, rest=hand or to == 0.0)
                    pts += [[round(self.mA(x.i), 4), round(x.e, 1) if math.isfinite(x.e) else None]
                            for x in got.samples if x.e is not None]
        else:
            for k in _steps(up, slow, 1.0) + (_steps(slow, 0.0, p.step) if slow > 0 and not hand else []):
                e = yield from self.move(current=at(a_nom + k), top=True)
                pts.append([round(self.mA(self.I), 4), round(e, 1) if math.isfinite(e) else None])
        yield from self.steady()  # (one odd reading does not count)
        if hand:
            if (yield from self.clean("coming down")):
                yield from self.climb()
            ok, on, best, _, way = yield from self.down_onto(max(at(a_low - self.LOWER), self.i_lo))
            pts, q = pts + way, self.q
        else:
            on, q = self.right_mode(), None
            if on and self.shg_ok:
                q = yield from self.quality("after the reset")
            ok = on and (q is None or self.good(q) or self.last_look[0] is True)
        self.record.setdefault("reset", []).append({"v": round(self.V, 3), "go": n, "on": ok, "points": pts})
        del self.record["reset"][:-4]
        where = f"{self.mA(self.I):.2f} mA, {self.V:.2f} V"
        if ok:
            self.caught = (self.V, self.mA(self.I))
            self.q_best = q or 0.0
            self.note(f"reset {n}: on the right mode at {where}, {self.e / 1e3:+.3f} GHz from the target"
                      + (f", its SHG peak {q:.2f} of the optimum's" if q is not None else "")
                      + (f" ({self.last_look[1]})" if q is not None and not self.good(q) else "")
                      + (": the top end of where its SHG sweep is clean" if hand else ""))
            if hand:
                yield from self.settle_top()
            self.reset_hit = (self.V, self.mA(self.I))
            return True
        if hand:
            yield from self.dark_still(pts)
            self.note(f"reset {n}: " + (f"on the right mode on the way down to {where}, but its SHG peak "
                                        f"{best or 0.0:.2f} of the optimum's at most ({self.last_look[1]})" if on else
                                        f"not on the right mode down to {where} ({self.right_text()}; "
                                        + (f"{self.e / 1e3:+.3f} GHz)" if math.isfinite(self.e) else "no reading)")))
            return False
        self.note(f"reset {n}: " + ((f"on the right mode at {where}, but its SHG peak {q:.2f} of the optimum's ("
                                     f"{self.last_look[1]})") if on else
                                    f"not on the right mode at {where} ({self.right_text()}; "
                                    + (f"{self.e / 1e3:+.3f} GHz)" if math.isfinite(self.e) else "no reading)")))
        return False

    def clean(self, why: str):
        """On its right mode here, its SHG peak as it should be?"""
        return self.right_mode() and self.fair((yield from self.quality(why)))

    def climb(self, over: bool = True):
        """On its right mode with a clean SHG sweep, as by hand: the current up, HIGHER steps at a time, until the sweep
        is not clean any more (a second mode beginning), it has hopped (one mode down, as a rule), or its window ends:
        the top end of its mode is below there. Not over the top (over False: it would not come back onto its mode):
        NEARLY mA at a time, and a sweep that is not clean looked at again."""
        a, di = self.mA(self.I), self.HIGHER * self.p.step
        if not over:
            di = max(min(di, self.NEARLY), self.p.step)
        while self.I < self.i_hi - 1e-9:
            i0, e0 = self.I, self.e
            yield from self.move(current=min(self.I + di, self.i_hi))
            if self.jumped(e0, self.e, self.I - i0) and (yield from self.hopped(e0, self.I - i0)):
                self.hop_seen(e0, self.e, self.I - i0)
            if not (yield from self.clean("going up")) and (over or not (yield from self.clean("going up, again"))):
                break
        self.note(f"on the right mode with a clean SHG sweep at {a:.2f} mA: up to {self.mA(self.I):.2f} mA, "
                  + ("where it is not" if self.I < self.i_hi - 1e-9 else "the top of its window")
                  + ", to come down onto the top end of its mode")

    def from_top(self, over: bool = True):
        """On its right mode: its current parked as by hand: up until its SHG sweep is not clean any more (climb; over:
        however far), and slowly down onto the mode again (down_onto, settle_top): it is left at the highest current at
        which it is on it with a clean sweep. Not clean to begin with, it is at one end of its mode: trimmed up, then
        down, until it is (mend). True if so; False: it did not come back onto it (to be caught again)."""
        a = self.mA(self.I)
        self.stage = "its current as by hand: up, and slowly down onto its mode"
        clean = yield from self.clean("before going up")
        if not clean and self.right_mode():
            clean = (yield from self.mend()) and self.right_mode()
        if clean:
            yield from self.climb(over)
        ok, *_, pts = yield from self.down_onto(max(self.set_for(a - self.LOWER), self.i_lo))
        if ok:
            self.caught, self.q_best = (self.V, self.mA(self.I)), self.q or 0.0
            yield from self.settle_top()
            self.note(f"parked as by hand: the current {a:.2f} → {self.mA(self.I):.2f} mA, by way of the top end of "
                      f"its mode")
            return True
        yield from self.dark_still(pts)
        self.note(f"it did not come back onto the right mode down to {self.mA(self.I):.2f} mA, from the top end of it: "
                  f"caught again")
        return False

    def from_home(self, v: float, full: bool = False) -> str:
        """v, said from v_opt (where the reset and the catch go back to)."""
        if self.v_from == "the optimum's":
            return f"the optimum's{' piezo voltage' if full else ''} {self.v_opt:.2f} V {v - self.v_opt:+g} V"
        return f"{self.v_from}, {self.v_opt:.2f} V, {v - self.v_opt:+g} V"

    def catch(self):
        """Onto the right mode by the current, as by hand (sweep_down): catch_tries goes here, then as many from v_opt
        (where it was last on target, if that was of late, else the optimum's piezo voltage) + pc_try, and - pc_try
        (where the right mode is elsewhere, as the piezo tuning says; not where it stopped lasing before: dark_at). True
        once caught; else it is left where the last go left it."""
        p = self.p
        starts = [self.V]
        for v in ((self.v_opt + p.pc_try, self.v_opt - p.pc_try) if p.pc_try > 0 else ()):
            if all(abs(v - u) >= 1.0 for u in starts):
                starts.append(v)
        for n, v in enumerate(starts):
            if n and not self.v_lo - 1e-6 <= v <= self.v_hi + 1e-6:
                self.note(f"{v:.2f} V ({self.from_home(v, True)}) is beyond the {self.v_lo:.1f} … {self.v_hi:.1f} V "
                          f"the piezo may use: not tried from there")
                continue
            if n and any(abs(v - d) < self.FAR_V for d in self.dark_at):
                self.note(f"{v:.2f} V ({self.from_home(v, True)}): it stopped lasing there: not tried again")
                continue
            if n:
                if not self.kv_known:  # (where the right mode is there: the piezo tuning says)
                    for _ in range(2):
                        if not self.kv_measured:
                            yield from self.measure_kv()
                    if not self.kv_measured:
                        self.note("cannot measure the piezo tuning: where the right mode is at another piezo voltage "
                                  "is not known, so it is not tried from there")
                        return False
                yield from self.ask(f"Not caught at {self.V:.2f} V: piezo to {v:.2f} V ({self.from_home(v)}), and "
                                    f"catch it there")
                self.note(f"not caught in {p.catch_tries} goes at {self.V:.2f} V: piezo to {v:.2f} V "
                          f"({self.from_home(v)})")
                self.stage = f"piezo to {v:.2f} V"
                for vk in _steps(self.V, v, 5.0):
                    yield from self.move(offset=vk, read=False)
                yield from self.read()
            for _ in range(max(p.catch_tries, 1)):
                if self.tries >= self.GOES * max(p.catch_tries, 1):
                    self.note(f"{self.tries} goes up and down: no more")
                    return False
                if (yield from self.sweep_down()):
                    return True
                if self.narrow:
                    return False  # (the same again would not do better)
            self.not_above.append(self.V)
        return False

    def sweep_down(self):
        """One go, as by hand: the current up to the top of the window, quickly, then down step mA at a time (each go's
        steps a fraction of a step from the last's: it sees other currents), a reading each, and where the laser is
        on the right mode, the SHG sweep: its peak within 1 - catch_min of the optimum's, it is caught (True). The
        right mode passed (on down, it hopped off it), or the bottom of the window: not caught."""
        p = self.p
        tries = max(p.catch_tries, 1)
        top = self.i_hi - (self.tries % tries) * p.step / tries
        self.tries += 1
        yield from self.ask(f"Catch the right mode ({self.right_text()}): current up to {self.mA(top):.2f} mA, then "
                            f"down in {p.step:g} mA steps until it is on it, its SHG peak within "
                            f"{100 * (1 - p.catch_min):.0f} % of the optimum's")
        self.stage = f"catching the right mode ({self.tries}): current up"
        yield from self.move(current=top, read=False)
        yield from self.arrive()
        self.stage = f"catching the right mode ({self.tries}): sweeping down"
        yield from self.read()
        caught, seen, best, above, pts = yield from self.down_onto(self.i_lo)
        self.record.setdefault("catch", []).append({"v": round(self.V, 3), "go": self.tries, "caught": caught,
                                                    "right": round(self.kv * (self.V - self.v_ref), 1),
                                                    "tol": round(self.RIGHT * self.spacing_now(), 1),
                                                    "min": p.catch_min, "points": pts})
        del self.record["catch"][:-8]
        if best is not None:
            self.q_right = max(self.q_right, best)
        self.seen_right += seen
        if caught:
            self.caught, self.q_best = (self.V, self.mA(self.I)), self.q or 0.0
            self.note(f"caught the right mode at {self.mA(self.I):.2f} mA, {self.V:.2f} V (go {self.tries}): "
                      f"{self.e / 1e3:+.3f} GHz from the target" + (f", its SHG peak {self.q:.2f} of the optimum's"
                                                                   if self.q is not None else ""))
            if self.shg_ok:
                yield from self.settle_top()
            elif not (yield from self.center(above)):
                self.caught = None
                return False
        else:
            yield from self.dark_still(pts)
            self.note(f"go {self.tries} at {self.V:.2f} V: " + (
                "not on the right mode anywhere down to " if not seen else
                (f"on the right mode, but its SHG peak no more than {best:.2f} of the optimum's, down to "
                 if best is not None else "on the right mode, not for long, down to ")) + f"{self.mA(self.I):.2f} mA")
        return caught

    def down_onto(self, end: float):
        """The current on down from where it is, a step at a time, a reading each, and where the laser is on the right
        mode, its SHG sweep looked at, until its peak is as it should be there (fair): caught, at the highest current at
        which it is. The right mode passed (on down, it hopped off it), or `end` (set mA; its window's bottom at the
        latest): not caught. Ramped steadily (smooth) to where it is on the right mode, read on the way; from there a
        step at a time. Returns (caught, seen: it was on the right mode, best: its best SHG peak there or None, above:
        it came onto it on the way from another, points: [mA measured, MHz or None, SHG peak or None])."""
        p = self.p
        pts, seen, caught, best, above = [], False, False, None, False
        if p.smooth and (math.isfinite(self.e) or self.by_hand()) and not self.right_mode() and self.I > end + 1e-9:
            got = yield from self.sweep(current=end, watch=self.on_right_mode())
            pts = [[round(self.mA(x.i), 4), round(x.e, 1) if math.isfinite(x.e) else None, None]
                   for x in got.samples[:-1] if x.e is not None]
            above = got.stopped
            if got.stopped:
                yield from self.steady()  # (where it is now, at rest)
        while True:
            on, q = self.right_mode(), None
            if not on and not above and not seen and not self.shg_ok and math.isfinite(self.e):
                yield from self.steady()  # (on another mode up there? one odd reading does not say so: the
                on = self.right_mode()    # wavemeter reads nonsense now and then where the laser is on two)
                above = not on and math.isfinite(self.e)  # (where it is caught is then where it hopped onto it)
            if on:
                seen = True
                if self._looked == (self.I, self.V) and self.q is not None:
                    q = self.q  # (looked at here just now)
                else:
                    q = yield from self.quality("catching")
                if q is not None:
                    best = q if best is None else max(best, q)
                if self.fair(q):
                    yield from self.steady()  # (one odd reading does not count)
                    caught = self.right_mode()
            pts.append([round(self.mA(self.I), 4), round(self.e, 1) if math.isfinite(self.e) else None,
                        None if q is None else round(q, 3)])
            if caught:
                break
            if seen and not on:
                yield from self.steady()
                if not self.right_mode():
                    break  # it hopped off the right mode: on down, it will not come back
            i0, e0 = self.I, self.e
            if self.I - p.step < end - 1e-9 or not (yield from self.trim(-1)):
                break  # (as far down as it is to go)
            if self._hop and (yield from self.hopped(e0, self.I - i0)):
                self.hop_seen(e0, self.e, self.I - i0)
        return caught, seen, best, above, pts

    def on_right_mode(self):
        """A sweep's watch (Sample -> stop?): True at the second reading in a row on the right mode (off_right, of
        the reading as it was read on the way). What the readings on the way tell is taken along: how the current
        tunes a mode (two readings on one mode, 0.05 mA apart at least), and the hops (their sizes: what its modes are
        apart)."""
        run, was = [0], [None, None]
        dv = self.V - self.v_ref
        blind = abs(dv) > 0.5 and not self.kv_known

        def watch(x: Sample) -> bool:
            if x.e is None or not math.isfinite(x.e):
                return False
            a, was[0] = was[0], x
            if a is not None and abs(x.i - a.i) > 1e-9:
                if abs(x.e - a.e - self.slope * (x.i - a.i)) <= self.threshold:
                    b = was[1] or a  # (where this stretch without a hop began: readings a small step apart tell little)
                    if abs(x.i - b.i) >= 0.05:
                        self.learn_slope(x.i - b.i, x.e - b.e)
                        b = x
                    was[1] = b
                else:
                    self.hop_seen(a.e, x.e, x.i - a.i)
                    was[1] = x
            d = x.e - self.kv * dv - self.slope * (x.i - self.i_ref)
            run[0] = run[0] + 1 if not blind and abs(d) <= self.RIGHT * self.spacing_now() else 0
            return run[0] >= 2

        return watch

    def center(self, edge: bool):
        """On the right mode with nothing but the wavemeter to tell how the mode is (no SHG sweep), where the mode
        holds is found, as the map finds it, on this mode only, at this piezo voltage: the current on down a step at
        a time, a reading each, until it hops off the mode (or the window ends), then back up until it hops onto it
        again (hysteresis: the other mode holds on a while; the mode is alone above there). edge: it was caught coming
        down, where it hopped onto the mode (its top edge); else, unless that is the window's top, the same upwards
        (Recenter now). Parked, the way that keeps it on the mode, in the middle of where it holds: from where it
        hops off going down to as far above where it hopped onto it as the other mode held on going up (caught where
        it lased already, at the window's top, half that: beyond it, how far it goes on is not known); with no hop
        below (the window's bottom), a margin below its top edge. True once parked; False if it did not come back onto
        the right mode (it is caught again), or if the mode is alone over too little of the window for MIN_MARGIN
        either way (self.narrow says so: the modes are mapped instead)."""
        p = self.p
        top = self.I
        self.stage = "finding where the mode it was caught on ends"
        yield from self.ask(f"Find where the mode ends: the current down {p.step:g} mA at a time from "
                            f"{self.mA(top):.2f} mA until it hops off it, then up until it is back on it, and park "
                            f"in the middle")
        lowest, off, e = top, None, self.e
        while True:
            i0 = self.I
            if not (yield from self.trim(-1)):
                break  # (the bottom of the window: it lases on it down there)
            if self._hop and (yield from self.hopped(e, self.I - i0)):
                self.hop_seen(e, self.e, self.I - i0)
                off = self.I
                break
            lowest, e = self.I, self.e
        back = lowest
        if off is not None:  # (back up onto it: hysteresis keeps it on the other mode a while)
            self.stage = "back up onto the mode it was caught on"
            back = None
            while self.I < top - 1e-9 and (yield from self.trim(+1)):
                if self.right_mode():
                    yield from self.steady()  # (one odd reading does not count)
                    if self.right_mode():
                        back = self.I
                        break
            if back is None:
                self.note(f"the mode it was caught on lases coming down to {self.mA(lowest):.2f} mA, and going up "
                          f"from there it did not come back onto it by {self.mA(self.I):.2f} mA: caught again")
                return False
        if not edge and top < self.i_hi - p.step / 2:  # (where it began is not where it hopped onto it, and the window
            self.stage = "finding where the mode ends above"  # goes on: up until it hops off there too, and back)
            highest, up, e = self.I, None, self.e
            while True:
                i0 = self.I
                if not (yield from self.trim(+1)):
                    break  # (the top of the window: it lases on it up there)
                if self._hop and (yield from self.hopped(e, self.I - i0)):
                    self.hop_seen(e, self.e, self.I - i0)
                    up = self.I
                    break
                highest, e = self.I, self.e
            top = highest
            if up is not None:  # (back down onto it: as far below as the other mode holds on)
                self.stage = "back down onto the mode"
                again = None
                while self.I > back + 1e-9 and (yield from self.trim(-1)):
                    if self.right_mode():
                        yield from self.steady()
                        if self.right_mode():
                            again = self.I
                            break
                if again is None:
                    self.note(f"the mode lases going up to {self.mA(highest):.2f} mA, and coming down from there it "
                              f"did not come back onto it by {self.mA(self.I):.2f} mA: caught again")
                    return False
                top, edge = again, True
        if off is not None:  # the middle of where it holds: from where it hops off going down to where it hops off
            lo = 0.5 * (lowest + off)  # going up, as much above where it hopped on as the other mode held on going
            held = back - lo           # up (held); caught where it lased already, at the window's top, half that
            op = 0.5 * (lo + top + (held if edge else 0.5 * held))  # (between what could be and the least it is)
        elif edge:  # (alone just below where it hopped on: how far, the window does not show)
            op = top - min(p.margin, 0.5 * (top - lowest))
        else:
            op = 0.5 * (lowest + top)
        a, z = back + self.MIN_MARGIN, top - (self.MIN_MARGIN if edge else 0.0)
        op = min(max(op, a), z) if a <= z else 0.5 * (back + top)
        room = min(op - back, top - op) if edge else op - back
        where = (f"alone {self.mA(back):.2f}–{self.mA(top):.2f} mA" if off is not None and edge else
                 f"alone from {self.mA(back):.2f} mA up to the window's top, {self.mA(top):.2f} mA, at least"
                 if off is not None else f"lasing on it {self.mA(lowest):.2f}–{self.mA(top):.2f} mA, the window's "
                                         "bottom on")
        self.record["center"] = {"v": round(self.V, 3), "top": round(self.mA(top), 3), "edge": edge,
                                 "lowest": round(self.mA(lowest), 3), "off": off is not None,
                                 "back": round(self.mA(back), 3), "op": round(self.mA(op), 3), "room": round(room, 3)}
        if room < self.MIN_MARGIN - 1e-9:
            self.narrow = (f"the right mode is {where}: too little of it for a margin of {self.MIN_MARGIN:g} mA "
                           f"either way")
            self.note(self.narrow)
            return False
        way = "below" if op > self.I else "above"
        if abs(op - self.I) > 1e-9:
            yield from self.move(current=op)
        if not self.right_mode():
            yield from self.steady()
        if not self.right_mode():
            self.note(f"parking on the mode it was caught on, at {self.mA(op):.2f} mA, it was off it "
                      f"({self.e / 1e3:+.3f} GHz from the target): caught again")
            return False
        self.parked_room = room
        self.note(f"the mode it was caught on: {where}; parked at {self.mA(op):.2f} mA, from {way} "
                  f"({room:.2f} mA from where it ends, the nearer way, or the window's edge)")
        return True

    def settle_top(self):
        """Caught coming down, it is at the top edge of the mode: on down while its SHG peak grows, to where the mode is
        at its best, then back up to the top end of that (within WORSE of the best; a step inside it, as park_top
        leaves it), as by hand. Without probe: GO_IN steps in from there, its SHG sweep clean on the way, and no
        further: the low end of a mode is the one not to go near. Nothing without an SHG sweep; a hop on the way down:
        back up a step, no further."""
        self.parked_v = self.V
        if not self.shg_ok or self.q is None:
            return
        self.stage = "into the mode it was caught on"
        start, e = self.I, self.e
        if not self.p.probe:  # (gently: a little way in from its top edge, its other edge not looked for)
            for _ in range(self.GO_IN):
                if not (yield from self.trim(-1)):
                    break
                if (self._hop and (yield from self.hopped(e, self.I - start))) \
                        or not self.fair((yield from self.quality("into the mode"))):
                    yield from self.trim(+1)  # (no better there: back a step, no further)
                    yield from self.quality("into the mode, back")
                    break
            self.q_best = max(self.q_best, self.q or 0.0)
            if abs(self.I - start) > 1e-9:
                self.note(f"into the mode: {self.mA(start):.2f} → {self.mA(self.I):.2f} mA, a little way in from "
                          f"where it was caught (its other edge is not looked for)")
            return
        seen, flat = [(self.I, self.q)], 0
        while flat < 2:
            if not (yield from self.trim(-1)):
                break
            if self._hop and (yield from self.hopped(e, self.I - start)):
                yield from self.trim(+1)
                break
            q = yield from self.quality("into the mode")
            if q is None:
                break
            best = max(x for _, x in seen)
            seen.append((self.I, q))
            flat = 0 if q > (1 + self.WORSE / 4) * best else flat + 1
            if q < (1 - self.WORSE) * best:
                break  # (past its best: the other edge)
        best = max(x for _, x in seen)
        goods = sorted((i for i, x in seen if x >= (1 - self.WORSE) * best), reverse=True)
        top = goods[1] if len(goods) > 1 else goods[0]  # (a step inside its top end, as parking high leaves it)
        if abs(self.I - top) > 1e-9:
            yield from self.move(current=top)
            yield from self.quality("top end of its best")
        self.q_best = max(self.q_best, best)
        if abs(self.I - start) > 1e-9:
            self.note(f"into the mode: {self.mA(start):.2f} → {self.mA(self.I):.2f} mA, the top end of where its SHG "
                      f"peak is at its best ({best:.2f} of the optimum's)")

    def further(self, same: float, by: float, far: float) -> float:
        """mA: left this far below where its signal (or its SHG peak) is at its best again, coming down from over the
        top end of its mode: upkeep_back, two taps at least. Further (whole taps) where its second mode comes on
        slowly: what counts as at its best again (same: this much lower at most, V) may be a trace of one still; three
        times as far as its signal takes to fall by that, going by its fall (by, V) as far up as it was looked at
        (far, mA)."""
        unit = self.p.tap
        more = min(3 * same / by, 1.0) * far if by > 0 else 0.0
        return max(self.p.upkeep_back, self.TAP_IN * unit, math.ceil(more / unit - 0.01) * unit)

    def tap_top(self):
        """On target, on its right mode with a clean SHG sweep: the last of its current as by hand, with the arrow
        keys, its SHG scan watched. A step at a time up until its sweep is not clean (its peak TAP_FALL lower: a second
        mode has begun), then down a tap at a time (0.001 mA, for a laser trimmed in steps of 0.02 mA), a look at each:
        its peak is at its tallest at the top end of its mode, a per cent or more lower each tap above that, and hardly
        changes below. At its best again, and no taller TAP_FLAT looks running, it is past it: left upkeep_back below
        the highest current at which it was at its best (further, where its second mode comes on so slowly that its peak
        would not show it there). No more than two steps below where it was parked before (settle_top: clean there),
        which is also where it is left if its sweep stays clean TAP_UP steps up, or its looks differ too much to tell.
        Its piezo moves along to keep it on its target, for which currents its mode holds over goes with that, and it is
        there that it will run (how its current tunes it: a step down and back first tells; not where its feedforward
        moves the current itself with the piezo). Hopped going up, it comes down onto its mode afresh, as it did before
        (down_onto, settle_top). False: it did not come back onto it (to be caught again)."""
        p, unit = self.p, self.p.tap
        start, v0, e = self.I, self.V, self.e
        yield from self.ask(f"The last of its current as by hand: up {p.step:g} mA at a time until its SHG sweep is "
                            f"not clean any more, then down {unit:g} mA at a time until its peak is at its best again")
        self.stage = "its current as by hand: to the top end of its mode, a tap at a time"
        looks, first, ups = [], [], []  # [(set mA, its SHG peak)]: down; before; on the way up, its sweep clean
        follow = not self.ff and (self.kv_known or self.kv_measured)
        tune = self.slope if follow else 0.0  # (MHz/mA: how its current tunes it)

        def look(why, keep=False):  # (its peak, V: its highest sample, its top between samples: tall says which)
            q = yield from self.quality(why, keep)
            m = self.last_sweep
            return (m.kept, m.between) if q is not None else (0.0, 0.0)

        def to(i, **how):  # (its current there, set mA, and its piezo with it: on its target still)
            v = min(max(v0 - tune * (i - start) / self.kv, self.v_lo), self.v_hi) if tune else self.V
            yield from self.move(current=i, offset=v if 1e-6 < abs(v - self.V) and abs(v - v0) <= self.TAP_V else None,
                                 **how)

        def moved() -> tuple:  # (what of its way from where it began is to be seen in its frequency: jumped)
            return (self.I - start, 0.0) if not tune else (0.0, 0.0)

        def tall(x) -> float:  # (as its scope shows it, which its looks may tell on the way)
            return x[0] if self.scope_votes > 0 else x[1]

        def best() -> float:
            return max([_median([tall(x) for x in first])] + [tall(x) for x in ups])

        def over(x) -> bool:
            return tall(x) < (1 - self.TAP_FALL) * best() or self.last_look[0] is False

        def done(to, top, text):
            self.tapped = (round(self.mA(start), 4), to, top)
            self.record["taps"] = {"from": round(self.mA(start), 4), "to": to, "top": top, "best": round(best(), 4),
                                   "looks": [[round(self.mA(i), 4), round(tall(x), 4)] for i, x in looks]}
            self.note(text)

        for _ in range(self.TAP_LOOKS):
            first.append((yield from look("before the last of its current")))
        xs = [tall(x) for x in first]
        differ = 1.5 * (max(xs) - min(xs)) / best() if best() > 0 else 1.0
        if differ > 2 * self.TAP_FALL:
            done(None, None, f"its SHG peak reads {min(xs):.3g} to {max(xs):.3g} V from one look to the next, too far "
                             f"apart for the last of its current: left at {self.mA(start):.3f} mA")
            return True
        same = min(max(self.TAP_SAME, differ), self.TAP_FALL)
        if follow and not tune and self.I - p.step >= self.i_lo:
            e = yield from self.steady()
            yield from self.move(current=start - p.step, read=False)
            e1 = yield from self.steady()
            yield from self.move(current=start)
            if not self.jumped(e, e1):
                tune = (e - e1) / p.step
        now = None
        for _ in range(self.TAP_UP):  # up, until a second mode shows
            if self.I + p.step > self.i_hi + 1e-9:
                break
            i0, e0 = self.I, self.e
            yield from to(self.I + p.step)
            jumped = self.jumped(e, self.e, *moved()) and (yield from self.hopped(e, *moved()))
            now = yield from look("up to the top end of its mode")
            if over(now):
                now = yield from look("over the top end of its mode", True)
                if over(now):  # (on two modes the wavemeter reads anything: it need not have hopped)
                    break
            if jumped:  # (its sweep clean: on another, or a second one just beginning, which the wavemeter reads
                at, e1 = self.I, self.e  # nonsense for: then it is as it was a step down)
                yield from to(i0)
                if not (self.jumped(e, self.e, *moved()) and (yield from self.hopped(e, *moved()))):
                    yield from to(at, read=False, check=False)
                    now = yield from look("over the top end of its mode", True)
                    break
                self.hop_seen(e0, e1, at - i0 if not tune else 0.0)
                ok, *_ = yield from self.down_onto(max(start - self.LOWER, self.i_lo))
                if ok:
                    yield from self.settle_top()
                done(None, None, f"up to {self.mA(at):.3f} mA it left its mode at once, no second one before: "
                     + (f"parked as before, coming down onto it, at {self.mA(self.I):.3f} mA" if ok else
                        f"it did not come back onto it down to {self.mA(self.I):.3f} mA: caught again"))
                return ok
            ups.append(now)
            now = None
            if tune and math.isfinite(self.e):  # (clean there: what it was off by on the way tells its tuning better)
                tune = ((self.e - e) - self.kv * (self.V - v0)) / (self.I - start)
        at = self.mA(self.I)
        if now is None:
            yield from to(start)
            done(None, None, f"its SHG sweep stays clean up to {at:.3f} mA: its current left at "
                             f"{self.mA(start):.3f} mA")
            return True
        flat, end, over_at = 0, max(start - 2 * p.step, self.i_lo), (self.I, now)
        while self.I > end + 1e-9 and flat < self.TAP_FLAT:  # down, a tap at a time, until it is at its best again
            tap = unit * (self.TAP_FAR if tall(now) < (1 - self.TAP_NEAR) * best() else 1)
            yield from to(max(self.I - tap, end), read=False, check=False)
            now = yield from look("down, a tap at a time")
            high = max([tall(x) for _, x in looks], default=0.0)
            looks.append((self.I, now))
            if tall(now) > high * (1 + same / 4):
                flat = 0
            elif high >= (1 - max(same, self.TAP_FALL)) * best():
                flat += 1
        level = _median([tall(x) for _, x in looks[-self.TAP_FLAT - 1:]])  # (its best: past the top end)
        top = self.I
        for i, x in reversed(looks):
            if tall(x) < (1 - same) * level:
                break
            top = i
        falls = [(level - tall(x), i - top) for i, x in reversed([over_at] + looks) if i > top + 1e-9]
        by, far = next((f for f in falls if f[0] >= max(self.TAP_FALL, 2 * same) * level), (falls or [(0, 0)])[-1])
        back = self.further(same * level, by, far)
        if abs(max(top - back, end) - self.I) > 1e-9:
            yield from to(max(top - back, end))
            yield from look("just below the top end of its mode", True)
        else:
            yield from self.read()
        done(round(self.mA(self.I), 4), round(self.mA(top), 4),
             f"its current as by hand: up to {at:.3f} mA, where a second mode shows, and down {unit:g} mA at a time: "
             f"its SHG peak at its best from {self.mA(top):.3f} mA down ({level:.3g} V), the top end of its mode: left "
             f"{self.mA(top) - self.mA(self.I):.3f} mA below it, at {self.mA(self.I):.3f} mA (it was at "
             f"{self.mA(start):.3f} mA)")
        return not (self.jumped(e, self.e, *moved()) and (yield from self.hopped(e, *moved())))

    def go_back(self):
        """Piezo and current back to where the recovery began (where it lased again, after a panic), the current
        from above: as the catch's goes left it, coming down."""
        self.stage = "back where it began"
        if abs(self.V - self.V0) > 1e-6:
            for vk in _steps(self.V, self.V0, 5.0):
                yield from self.move(offset=vk, read=False)
        i0 = self.I0 - self.ff * (self.V - self.V0)
        lo, hi, _ = self.window()
        yield from self.move(current=min(max(i0, lo), hi))

    def not_caught(self) -> str:
        """Why the catch failed, for its message."""
        p = self.p
        where = f"in {self.mA(self.i_lo):.2f} … {self.mA(self.i_hi):.2f} mA"
        if self.narrow:
            return self.narrow
        resets = (f" after {self.resets_done} reset{'s' if self.resets_done != 1 else ''} (the current up "
                  f"{p.reset_up:g} mA from its nominal),") if self.resets_done else ""
        if not self.seen_right:
            return (f"the right mode ({self.right_text()}) did not come,{resets} going up and sweeping down "
                    f"{self.tries} times, {where}")
        if self.q_right > 0:
            return (f"its SHG peak on the right mode was no more than {self.q_right:.2f} of the optimum's "
                    f"(catch_min {p.catch_min:g}), going up and sweeping down {self.tries} times {where}: if the "
                    f"optimum has changed, take it again (right-click › Take the optimum now)")
        return f"the right mode would not hold, going up and sweeping down {self.tries} times {where}"

    def walk_on(self, repark: bool):
        """From the right mode, the piezo onto the target in walk_step V steps, a reading after each (a hop: 'hop')
        and, off target, the SHG peak (below catch_min of the optimum's: the current trimmed until it is not, mend;
        else 'sick'). The current moved along with the piezo by what its DLC pro does not do of its feedforward itself
        (ff_soft: which currents its mode holds over goes with its frequency). With repark (it was caught: at the top
        end of where the mode is at its best, settle_top), the current parked there again every REPARK_EVERY steps
        (park_top). 'ok' on target, 'limit' (the piezo may go no further), 'retune' (the piezo tuned it otherwise: to
        be measured), or 'slow'."""
        step = self.p.walk_step
        e = self.e
        if abs(e) > self.tol():
            away = f"{e / 1e3:+.2f} GHz" if abs(e) >= 1e3 else f"{e:+.0f} MHz"
            dv = -e / self.kv
            yield from self.ask(f"Walk the piezo onto the target: {away} away, about "
                                f"{dv:+.{1 if abs(dv) >= 1 else 2}f} V in " + (
                                    f"{step:g} V steps" if self.p.probe else
                                    f"steps of {self.WALK_FAR * step:g} V at most, smaller towards the end")
                                + ", looking at the SHG peak after each"
                                + (f", the current parked high in the mode every {self.REPARK_EVERY}" if repark
                                   else ""))
        self.stage = "walking the piezo onto the target"
        v_start, n = self.V, 0
        for _ in range(int(3 * abs(self.e / self.kv) / step) + 20):
            e = self.e
            if abs(e) <= self.tol():
                if abs(self.V - v_start) > 1e-6:
                    self.note(f"walked the piezo {v_start:.2f} → {self.V:.2f} V onto the target")
                return "ok"
            need = -e / self.kv
            if self.p.probe:
                dv = max(-step, min(step, need))
            else:  # (as by hand: far away in big moves, then less and less of what is left, and the last of it whole)
                part = max(self.WALK_PART * abs(need), self.WALK_LAST * step)
                if abs(need) <= self.WALK_LAST * step:
                    part = abs(need)
                dv = math.copysign(min(part, self.WALK_FAR * step), need)
            v = min(max(self.V + dv, self.v_lo), self.v_hi)
            dv = v - self.V
            if abs(dv) < 1e-4:  # the piezo may go no further: the current finishes, if a little does it
                i = self.I - e / self.slope if abs(self.slope) > 20.0 else math.nan
                if not (self.i_lo <= i <= self.i_hi and abs(i - self.I) <= self.p.margin):
                    return "limit"
                i0 = self.I
                yield from self.move(current=i)
                if self.jumped(e, self.e, self.I - i0):
                    return "hop"
                continue
            if not self.ff_known:  # (what its feedforward does, seen first: the current moved along by what it
                yield from self.check_ff(v)  # does not)
            soft = self.ff_soft * (v - self.V)
            e1 = yield from self.move(offset=v, current=self.I + soft if soft else None)
            if self.jumped(e, e1, dv=dv) and (yield from self.hopped(e, dv=dv)):
                if math.isfinite(self.e) and abs(self.e - e) <= self.threshold:  # it moved, but not as it should
                    return self.retune((self.e - e) / dv)
                self.note(f"hopped at {self.V:.2f} V: {self.e / 1e3:+.2f} GHz from the target"
                          if math.isfinite(self.e) else f"lost it at {self.V:.2f} V")
                self.hop_seen(e, self.e, dv=dv)
                return "hop"
            e1 = self.e
            if abs(e1 - e) > max(10 * self.noise, 20.0):
                kv = (e1 - e) / dv
                if 0.5 < kv / self.kv < 2:
                    self.kv = 0.8 * self.kv + 0.2 * kv
                elif kv / self.kv < 0:  # away from the target: is the tuning what it was?
                    e2 = yield from self.steady()
                    if abs(e2 - e) > max(10 * self.noise, 20.0) and (e2 - e) / dv / self.kv < 0:
                        return self.retune((e2 - e) / dv)
            n += 1
            if not self.shg_ok or abs(e1) <= self.tol():
                continue  # (on target it is looked at by good_here)
            if not self.fair((yield from self.quality("walking"))) and (
                    self.p.probe or not self.fair((yield from self.quality("walking, again")))):
                self.stage = "walking: the SHG peak back up"
                if not (yield from self.mend()):
                    return "hop" if self.healed_hop else "sick"
                self.stage = "walking the piezo onto the target"
            elif repark and n % self.REPARK_EVERY == 0:
                if (yield from self.park_top()):
                    return "hop"
                self.stage = "walking the piezo onto the target"
        return "slow"

    def park_top(self, floor: bool = False):
        """As by hand: the current up a step at a time while the mode stays at its best (its SHG peak no more than FALL
        below what it has been on the way, the middle of those, and no less than catch_min of the optimum's;
        single-mode, once it has been on the way: from below, it may be climbing out of a second mode) and it does not
        hop, then back PARK_BACK steps: at the top end of where the mode is at its best. With floor, no lower than
        where it began (a relock parks it so whenever it finds it on its mode: noise must not walk it down relock after
        relock; walking the piezo, the mode moves, and the current with it). A sweep reads the peak to a few per cent
        only (the middle of those it has read is the measure, not the best of them, which noise puts too high), and a
        step that looks worse is looked at again before it counts. True if it hopped and backing off did not bring it
        back. Nothing without an SHG sweep."""
        if not self.shg_ok:
            return False
        if not (self._looked == (self.I, self.V) and self.q is not None):
            yield from self.quality("parking high")
        if self.q is None or not self.good(self.q):
            return False
        self.stage = "parking the current high"
        start, seen, why = self.I, [self.q], "up to the top of its window"
        single = self.last_look[0] is not False  # (seen single-mode on the way)

        def worse(q):
            usual = _median(seen) if len(seen) >= 3 else min(seen)  # (what it has been, robustly)
            return (q is None or (single and self.last_look[0] is False)
                    or q < max(self.p.catch_min, (1 - self.FALL) * usual))

        e = yield from self.steady()
        while (yield from self.trim(+1)):
            if self._hop:
                for _ in range(self.PARK_BACK):  # over the top: back (hysteresis may keep it on the mode it hopped to)
                    yield from self.trim(-1)
                if (yield from self.hopped(e, self.I - start)):
                    self.note(f"parking the current high, it hopped at {self.mA(self.I):.2f} mA and stayed there: "
                              f"{self.e / 1e3:+.2f} GHz from the target")
                    self.hop_seen(e, self.e, self.I - start)
                    return True
                why = "short of where the wavemeter saw it hop"
                break
            q = yield from self.quality("parking high")
            reads = [q]
            if worse(q):
                q = yield from self.quality("parking high, again")
                reads.append(q)
            if worse(q):
                why = ("short of where it went multimode" if q is not None and single and self.last_look[0] is False
                       else "short of where its SHG peak fell")
                for _ in range(min(self.PARK_BACK, round((self.I - start) / self.p.step)) if floor else self.PARK_BACK):
                    yield from self.trim(-1)
                break
            seen += [x for x in reads if x is not None]  # (both, if looked at twice: the one that passed alone is high)
            single = single or self.last_look[0] is not False
        self.q_best = max(self.q_best, *seen)
        if abs(self.I - start) > 1e-9:
            self.note(f"parked the current high: {self.mA(start):.2f} → {self.mA(self.I):.2f} mA, {why}")
        return False

    def intra(self, n: int):
        """Its SHG cavity's intra-cavity signal, locked: n readings (V), what could be read of them."""
        xs = []
        for k in range(n):
            if k:
                yield Wait(self.EASE_WAIT)
            (x,) = yield Get((INTRA,))
            if _num(x):
                xs.append(float(x))
        return xs

    def fine_to(self, i: float, step: float = 0.0):
        """The current to i (set mA) in steps of step mA (ease_step by default), without looking."""
        step = max(step or self.p.ease_step, 1e-4)
        for ik in _steps(self.I, i, step) if abs(i - self.I) > 1e-9 else []:
            yield from self.move(current=ik, read=False, check=False)

    def upkeep(self):
        """Kept below the top of its mode, as by hand (HopParams.upkeep, now and then while it is locked): its cavity
        lock and SHG cavity left locked, the current up UP_STEP mA at a time while its SHG signal holds; where it dips
        (more than its noise, looked at twice: a second mode beginning, a hop would come next) is the top of its mode.
        Then down while the signal rises, until it is back up (as high as where it began, at least: it may have begun
        over the top) and rises no more (rising, in steps no bigger than UP_STEP), and upkeep_back mA more (further).
        No dip within UP_MAX (or the window), or not back up on the way down: back where it was. A lock lost, or the
        signal gone: back where it was, and Failed."""
        self.stage = "upkeep: the top of its mode"
        shg_txt, shg_on, lock_txt, lock_on = yield Get(("nlo:shg:lock:state-txt", "nlo:shg:lock:lock-enabled",
                                                        "dl:lock:state-txt", "dl:lock:lock-enabled"))
        if not (shg_on and says_locked(shg_txt)) or self.cavity and not (lock_on and says_locked(lock_txt)):
            raise Failed(f"not locked now (its cavity lock “{lock_txt or '?'}”, its SHG cavity "
                         f"“{shg_txt or '?'}”): no upkeep")
        lo, hi, _ = self.window()
        if not lo - 1e-9 <= self.I <= hi + 1e-9:  # (its nominal current changed since, say: not the upkeep's to mend)
            raise Failed(f"the current, {self.mA(self.I):.3f} mA, is outside its window ({self.mA(lo):.2f} … "
                         f"{self.mA(hi):.2f} mA): no upkeep")
        xs = yield from self.intra(2 * self.EASE_N)
        if len(xs) < 3:
            raise Failed("cannot read its SHG signal: no upkeep")
        base = _median(xs)
        noise = max(1.4826 * _median([abs(x - base) for x in xs]), 0.002 * abs(base))
        dip = max(4.0 * noise / math.sqrt(self.UP_READS), 0.01 * abs(base))  # (lower than base by this: it dips)
        start, top, low, k, climb = self.I, None, 0.0, 0, deque(maxlen=8)

        def gone(xs) -> bool:  # (its SHG lock lost, or it hopped)
            return not xs or _median(xs) < 0.5 * base

        while self.mA(self.I) - self.mA(start) < self.UP_MAX - 1e-9:
            i0 = self.I
            yield from self.move(current=self.I + self.UP_STEP, read=False, check=False)
            if abs(self.I - i0) < 1e-12:
                break  # (the top of its window)
            xs = yield from self.intra(self.UP_READS)
            if gone(xs):
                yield from self.fine_to(start, self.UP_STEP)
                raise Failed(f"its SHG signal fell to {_median(xs) if xs else 0.0:.3f} V (it was {base:.3f} V) at "
                             f"{self.mA(i0 + self.UP_STEP):.3f} mA: the current put back")
            k += 1
            climb.append([round(self.mA(self.I), 4), round(_median(xs), 4)])
            if _median(xs) < base - dip and _median((yield from self.intra(self.UP_READS)) or [base]) < base - dip:
                top, low = self.I, _median(xs)
                break
            if k % 10 == 0:  # (its cavity lock still locked?)
                lock_txt, lock_on = yield Get(("dl:lock:state-txt", "dl:lock:lock-enabled"))
                if self.cavity and not (lock_on and says_locked(lock_txt)):
                    yield from self.fine_to(start, self.UP_STEP)
                    raise Failed(f"its cavity lock “{lock_txt or '?'}” at {self.mA(self.I):.3f} mA: the current put "
                                 f"back")
        if top is None:
            yield from self.fine_to(start, self.UP_STEP)
            self.upkept = (self.mA(start), None, self.mA(self.I), False)
            self.note(f"upkeep: its SHG signal ({base:.3f} V) did not dip up to {self.mA(start) + self.UP_MAX:.3f} mA "
                      f"(or the top of its window): left at {self.mA(self.I):.3f} mA")
            return
        # down while it rises, in steps its cavity lock follows, until it is back up (as high as where it began, at
        # least) and rises no more
        got = yield from self.rising(self.UP_STEP, level=base - 1.1 * noise)
        back, looks = (got[2], got[3]) if got is not None else (None, [])
        if back is None and looks and looks[-1][1] < 0.5 * base:  # (its SHG lock lost, or it hopped)
            yield from self.fine_to(start, self.UP_STEP)
            raise Failed(f"its SHG signal fell to {looks[-1][1]:.3f} V (it was {base:.3f} V) at {looks[-1][0]:.3f} mA, "
                         f"on the way down from the top of its mode: the current put back")
        yield from self.fine_to(start if back is None else back - self.further(got[4], got[1] - low, top - back),
                                self.UP_STEP)
        xs = yield from self.intra(self.EASE_N)
        self.upkept = (self.mA(start), self.mA(top), self.mA(self.I), back is not None)
        self.record["upkeep"] = {"from": round(self.mA(start), 4), "top": round(self.mA(top), 4),
                                 "to": round(self.mA(self.I), 4), "signal": round(base, 4), "dip": round(dip, 4),
                                 "there": round(_median(xs), 4) if xs else None, "climb": list(climb), "looks": looks}
        if back is None:
            self.note(f"upkeep: the top of its mode at {self.mA(top):.3f} mA (its SHG signal dipped there, from "
                      f"{base:.3f} V), but going down its signal did not come back up: the current back where it was, "
                      f"{self.mA(self.I):.3f} mA")
            return
        self.note(f"upkeep: the top of its mode at {self.mA(top):.3f} mA (its SHG signal dipped there, from "
                  f"{base:.3f} V); back up at {self.mA(back):.3f} mA going down, and kept {back - self.I:.3f} mA "
                  f"below: {self.mA(start):.3f} → {self.mA(self.I):.3f} mA")

    # keeping it off the edge of its mode (locked: a second mode beginning, its signal dipping)
    KEEP_PROBE = 0.05      # mA: the current this far either way, to see which way its signal comes back up (less
    KEEP_PROBE_MIN = 0.005  # where its laser has taught it so, HopParams.keep_probe: this at least)...
    KEEP_PROBES = (1, 2, 4)  # ...then, if neither way tells, twice and four times as far (a mode wide in current:
    #                          with probe; as it comes, no further)
    KEEP_N = 12            # a probe read this many times on the way (so slowly: its locks follow)
    KEEP_S = 0.1           # s between two readings of its SHG signal
    KEEP_LAST = 4          # its signal as it is: the middle of its last this many readings
    KEEP_UP = 3            # back up: this many readings running each as high as it should be
    KEEP_SD = 4.0          # ...changed, if by this many times their noise
    KEEP_PART = 0.05       # ...and by this part of its dip at least (less: the current makes no difference to it)
    KEEP_MEND = 0.5        # mended: this part of its dip made good, at least (less: the current back where it was)
    KEEP_MAX = 0.5         # mA: no further than this from where it began
    KEEP_OFF = (4, 5)      # off its target on the way: this many of its last so many readings (not one odd one, or two)
    KEEP_END = 3           # where the wavemeter has it, before and after: this many readings (most of them)
    KEEP_LAG = 0.3         # of how far off its target it may be: so far off on the way (the middle of its last five
    #                        readings), the lock that holds it is behind: waited for, and on half as fast
    KEEP_WAIT = 20         # ...readings at most
    KEEP_SLOW = 8          # ...down to this part of its pace, and no more often than KEEP_LAGS times running without
    KEEP_LAGS = 12         # getting a quarter of a probe further: a lock that does not keep up is not one to move
    #                        its current under
    KEEP_BLIND = 6         # readings in a row that came without its fringes: no further
    KEEP_SILENT = (4.0, 1.0)  # no valid reading for this many of the wavemeter's intervals (s, at least): no further
    # ...as by hand, its SHG signal watched (trim_locked: without probe)
    LOOK_N = 40            # readings of its SHG signal to a look: their middle (one reading scatters by some 4 %)
    LOOK_SD = 3.5          # two looks differ, if by this many times what they are known to...
    LOOK_PART = (0.005, 0.02)  # ...and by this part of what its signal should be (and slowly, over many looks up: this)
    PUSH = 5               # taps up, first of all: over the top end of its mode its signal falls...
    PUSHES = (5, 10, 20)   # (that far, and on up while its signal does not tell: a noisy one, a slow second mode)
    DEEP = 0.1             # its signal down by more than this part already (far over it, it falls more slowly):
    PUSH_DEEP = 10         # this many taps...
    TURNS = 4              # ...and up and back in turn until its signal tells, this often at most...
    TURN_SD = 5.0          # ...by this many times what the looks together are known to: it goes down for that
    CLIMB = 10             # taps up at a time, on up to its top end...
    CLIMB_MAX = 300        # ...this many up at most (0.3 mA, for a laser trimmed in steps of 0.02 mA)
    LOOKS = 3              # looks more at most, where one does not tell whether its signal is back up...
    TELL = 0.33            # ...it still rises, if by this part of what the slope it fell by says (a second mode may
    #                        come on gradually: the nearer its top end, the less it brings)
    DOWN_STEPS = 8         # steps down at most, from over its top end until its signal is back up...
    DOWN_STEP = 50         # ...each of them no more than this many taps...
    DOWN_MAX = 100         # ...and no further than this many below where it began

    def keep_there(self, n: int):
        """Where the wavemeter has it: n readings. Most of them off its target (not the odd one two modes read):
        self.keep_off says so (MHz: their middle). What their times say of how often it is read: self.gap. Returns
        what is left of its fringes at each that came with it."""
        es, ts, qs, tol = [], [], [], self.p.off_target()
        for _ in range(n):
            e = yield from self.read()
            ts.append(self.t)
            if math.isfinite(e):
                es.append(e)
            if self.fringes is not None:
                qs.append(self.fringes)
        if len(ts) > 2 and ts[-1] > ts[0]:
            self.gap = (ts[-1] - ts[0]) / (len(ts) - 1)
        if len(es) >= 5:  # (how its readings scatter now: on two modes, more than they did)
            mid = _median(es)
            self.keep_scatter = 1.4826 * _median([abs(e - mid) for e in es])
        if es and sum(abs(e) > tol for e in es) > 0.6 * len(es):
            self.keep_off = _median(es)
        return qs

    def keep_level(self, shg: bool, n: int):
        """Its signal now (V of its SHG signal locked, or what is left of its fringes on the wavemeter): n readings,
        the median of their later half (a signal on its way down is where it has got to, not where it was); None:
        it cannot be read. self.keep_noise: their scatter (a reading's, as the signal is now: with a second mode
        there it is noisier than it was). Its fringes read, most of the wavemeter's readings off its target:
        self.keep_off says so (MHz)."""
        if shg:
            xs = yield from self.intra(n)
        else:
            xs = yield from self.keep_there(n)
        if len(xs) < max(2, n // 3):
            return None
        mid = _median(xs)
        self.keep_noise = 1.4826 * _median([abs(x - mid) for x in xs])
        return _median(xs[-max(n // 2, 2 * self.KEEP_LAST):])  # (as it is now: on its way down, its later half)

    def keep_locks(self, shg: bool):
        """Its locks, as its DLC pro says them (its cavity lock, if its DLC pro locks it; its SHG cavity's, if that
        is what is watched): '' if each says locked, else what they say."""
        names = ((("dl:lock:state-txt", "dl:lock:lock-enabled") if self.cavity else ())
                 + (("nlo:shg:lock:state-txt", "nlo:shg:lock:lock-enabled") if shg else ()))
        if not names:
            return ""
        got = list((yield Get(names)))
        said = []
        for what in (("its cavity lock",) if self.cavity else ()) + (("its SHG cavity",) if shg else ()):
            txt, on = got.pop(0), got.pop(0)
            if not (on and says_locked(txt)):
                said.append(f"{what} “{txt or '?'}”")
        return ", ".join(said)

    def keep_ramp(self, shg: bool, to: float, stop=None):
        """The current to `to` (set mA), slowly, its locks on, its signal read on the way: [(set mA, signal)]. As
        slowly as a probe's worth (KEEP_PROBE) in KEEP_N readings of its signal: its SHG signal's, KEEP_S apart; a
        laser this program's lock holds (not its DLC pro's): the wavemeter's, however seldom they come (its lock
        steps its piezo once a reading: it must follow). stop(points): True ends it there. It ends, too, where
        things are not as they should be:
        - off its target (the wavemeter's readings, KEEP_OFF of them: it hopped, a lock lost it): self.keep_off;
        - its lock behind (the middle of its last five readings KEEP_LAG of its tolerance off, and twice what its
          readings scatter): the ramp waits for it to catch up (KEEP_WAIT readings at most: else self.keep_off),
          and goes on half as fast;
        - no valid reading for a while (KEEP_SILENT), or its readings without their fringes (KEEP_BLIND running):
          self.keep_blind says which. Nothing is moved unseen."""
        seen, off, lag = [], deque(maxlen=self.KEEP_OFF[1]), deque(maxlen=5)
        tol, held = self.p.off_target(), not self.cavity  # (held: by this program's lock, a step a reading)
        behind = min(max(self.KEEP_LAG * tol, 2.0 * self.keep_scatter), 0.6 * tol)
        why, dark = [""], [0]

        def watch(x: Sample) -> bool:
            if x.e is not None:  # (a reading: still on target? and, without an SHG stage, its fringes)
                if math.isfinite(x.e):  # (on two modes the wavemeter reads nonsense now and then: most of the last few)
                    off.append(abs(x.e) > tol)
                    lag.append(x.e)
                if sum(off) >= self.KEEP_OFF[0]:
                    self.keep_off, why[0] = x.e, "off"
                    return True
                if held and len(lag) == lag.maxlen and abs(_median(lag)) > behind:
                    why[0] = "lag"
                    return True
                if shg:
                    return False
                if x.q is None:
                    dark[0] += 1
                    if dark[0] >= self.KEEP_BLIND:
                        self.keep_blind, why[0] = f"its last {dark[0]} readings came without their fringes", "blind"
                        return True
                    return False
                dark[0] = 0
                seen.append((x.i, x.q))
            elif shg and x.values and _num(x.values[0]):
                seen.append((x.i, float(x.values[0])))
            else:
                return False
            if stop is not None and stop(seen):
                why[0] = "stop"
                return True
            return False

        gap = self.gap or Runner.GAP
        pace = self.KEEP_PROBE / (self.KEEP_N * (max(gap, self.KEEP_S) if held or not shg else self.KEEP_S))
        rate, lags, at = pace, 0, self.I
        quiet = max(self.KEEP_SILENT[0] * gap, self.KEEP_SILENT[1])
        while abs(self.I - to) > 1e-9:
            why[0] = ""
            lag.clear()
            got = yield from self.sweep(current=to, rate=rate, watch=watch, check=False, rest=False,
                                        names=(INTRA,) if shg else (), every=self.KEEP_S, silence=quiet)
            if got.silent:
                self.keep_blind = f"no valid reading of it for {quiet:.1f} s"
                break
            if why[0] != "lag":
                break
            # (behind again: counted while it gets nowhere; a quarter of a probe further since, it is following)
            lags, at = (lags + 1 if abs(self.I - at) < 0.25 * self.KEEP_PROBE else 1), self.I
            if lags > self.KEEP_LAGS:
                self.keep_blind = (f"its lock does not keep up with its current ({abs(_median(lag)):.0f} MHz behind, "
                                   f"{lags} times, at a {self.KEEP_SLOW}th of the pace)")
                break
            near = deque(maxlen=3)
            for _ in range(self.KEEP_WAIT):  # (its lock is behind: waited for, where it is)
                e = yield from self.read()
                if math.isfinite(e):
                    near.append(e)
                if len(near) == 3 and abs(_median(near)) <= 0.5 * behind:
                    break
            else:
                self.keep_off = _median(near) if near else math.nan
                break
            rate = max(0.5 * rate, pace / self.KEEP_SLOW)
        return seen

    @staticmethod
    def keep_rise(seen, noise: float) -> tuple:
        """What a ramp of keep's did to its signal: (its rise from the ramp's beginning to its end, how well that is
        known: its standard deviation), by the straight line through all that was read on the way (noise: a
        reading's scatter; what the line leaves over, if that is more). (0, inf): too little read to tell."""
        n = len(seen)
        if n < 3:
            return 0.0, math.inf
        mx, my = sum(x for x, _ in seen) / n, sum(y for _, y in seen) / n
        sxx = sum((x - mx) ** 2 for x, _ in seen)
        span = seen[-1][0] - seen[0][0]
        if sxx <= 0 or abs(span) < 1e-9:
            return 0.0, math.inf
        b = sum((x - mx) * (y - my) for x, y in seen) / sxx
        left = math.sqrt(sum((y - my - b * (x - mx)) ** 2 for x, y in seen) / (n - 2))
        return b * span, max(noise, left) * abs(span) / math.sqrt(sxx)

    def keep(self):
        """Kept off the edge of its mode, before it hops: locked, its signal (its SHG cavity's intra-cavity signal,
        or what is left of its fringes on the wavemeter) has dipped below what it is as it should be (self.keeping:
        what its watch said, keep.ModeWatch): a second mode is beginning to lase, and the mode it is on will give way
        next. As by hand, but steadily and with its locks on (its cavity lock, its SHG cavity's, or this program's
        wavemeter lock, which goes on holding it): the current KEEP_PROBE mA one way, slowly (keep_ramp), its signal
        read all the way (no further, and back, the moment it falls); back up already, or rising (its last readings
        above where it began, or the line through what was read on the way rising, keep_rise: by KEEP_SD of how well
        that is known, and KEEP_PART of its dip, at least): on that way while it rises, until it is back up (within
        its noise of what it should be, or rising no more), and keep_back mA further (a narrow mode: no further
        than where it dips again, a second mode beginning on its other side, and back to the middle of where it
        was as it should be); else the other way the same;
        neither telling, both again twice as far, and four times (a mode wide in current: KEEP_PROBES). Read again
        there: KEEP_MEND of its dip made good, it is mended, and its current stays. Else (or neither way brings it
        up): not its mode's doing (its TA weaker, its SHG cavity's alignment, the wavemeter's own fringes): the
        current back where it was, as slowly, and self.kept says so (its watch takes the signal for what it is from
        then on). Before, after every ramp and at the end, where the wavemeter has it and what its locks say are
        looked at (keep_ok): a lock lost or the signal gone, the current back where it was, as slowly; off its
        target or no longer read, left where it is; and Failed. With its SHG signal to go by, and without probe, it is
        done as by hand instead (keep_by_hand): up first, and never down on suspicion."""
        k, p = self.keeping, self.p
        shg = k["signal"] == "shg"
        self.keep_hand, self.keep_lost = shg and not p.probe, False
        # (how far it probes: as its laser taught it, HopParams.keep_probe; twice and four times as far only with probe)
        self.KEEP_PROBE = Recenter.KEEP_PROBE if self.keep_hand else min(
            max(p.keep_probe or Recenter.KEEP_PROBE, self.KEEP_PROBE_MIN), Recenter.KEEP_PROBE)
        self.KEEP_PROBES = Recenter.KEEP_PROBES if p.probe else (1,)
        what = "SHG signal" if shg else "fringes on the wavemeter"
        be, have, dips, comes = ("is", "has", "dips", "comes") if shg else ("are", "have", "dip", "come")
        base = k["base"]
        quiet = max(k.get("noise") or 0.0, 1e-4 * base)  # (a reading's scatter as it should be: its watch's)
        self.keep_off, self.keep_blind, self.keep_noise, self.keep_scatter = None, "", 0.0, 0.0
        self.stage = f"keeping its mode: its {what} dipping"
        said = yield from self.keep_locks(shg)
        if said:
            raise Failed(f"not locked now ({said}): its mode not kept")
        lo, hi, _ = self.window()
        if not lo - 1e-9 <= self.I <= hi + 1e-9:
            raise Failed(f"the current, {self.mA(self.I):.3f} mA, is outside its window ({self.mA(lo):.2f} … "
                         f"{self.mA(hi):.2f} mA): its mode not kept")
        if shg:  # (its fringes read, the wavemeter is: else asked now, where it has the laser and how often)
            yield from self.keep_there(self.KEEP_END)
        level = (yield from self.keep_level(shg, 2 * self.KEEP_N)) if not self.keep_hand else base
        if self.keep_off is not None:
            raise Failed(f"it is {self.keep_off:+.0f} MHz from its target (it hopped, or its lock lost it): its mode "
                         f"not kept")
        if level is None:
            raise Failed(f"cannot read its {what}: its mode not kept")
        start = self.I
        self.back_pace = self.step_max * self.KEEP_N * max(self.gap or Runner.GAP, self.KEEP_S) / self.KEEP_PROBE
        if self.keep_hand:
            yield from self.keep_by_hand(base)
            return
        noise = max(quiet, self.keep_noise)  # (...and as it is now: with a second mode coming and going, more)
        self.kept = {"mended": False, "way": 0, "from": round(self.mA(start), 4), "to": round(self.mA(start), 4),
                     "signal": k["signal"], "base": round(base, 5), "dip": round(1 - level / base, 4), "why": ""}
        if level >= base * (1 - 0.5 * p.keep_dip):
            self.kept.update(mended=True, why="back up by itself")
            w = k.get("way") or 0
            to = min(max(start + w * p.keep_back, lo), hi)
            if not (k.get("again") and w and abs(to - start) > 1e-9):
                self.note(f"its {what} {be} back up by itself ({level:.4g}, {100 * (1 - level / base):.1f} % below "
                          f"what it should be): nothing moved")
                return
            # (dipped, and back up when looked at, twice running: a second mode coming and going, at its mode's
            # edge: a little further in, the way that mended it last; back, if that brings it down)
            yield from self.ask(f"Its {what} {dips} and {comes} back up by itself, time and again (a second mode coming "
                                f"and going: the edge of its mode): the current {'up' if w > 0 else 'down'} "
                                f"{abs(to - start):g} mA, slowly, its locks on, the way that mended it last time")
            self.stage = f"keeping its mode: the current {'up' if w > 0 else 'down'} a little, its {what} watched"
            floor = base * (1 - p.keep_dip)
            got = yield from self.keep_ramp(shg, to, lambda more: len(more) >= 3 and
                                            max(x for _, x in more[-3:]) < floor)
            yield from self.keep_ok(shg, start, level, got)
            short = abs(self.I - to) > 1e-9  # (stopped on the way: it dipped)
            level1 = yield from self.keep_level(shg, self.KEEP_N)
            if shg:
                yield from self.keep_there(self.KEEP_END)
            yield from self.keep_ok(shg, start, level, None)
            if short or level1 is None or level1 < floor:
                yield from self.keep_home(shg, start, level)
                self.note(f"its {what} {dips} and {comes} back up by itself; the current {self.mA(to) - self.mA(start):+.3f} "
                          f"mA (the way that mended it last time) brings it down: back at {self.mA(self.I):.3f} mA")
                return
            self.kept.update(way=w, to=round(self.mA(self.I), 4), level=round(level1, 5), why="coming and going")
            self.note(f"its {what} {dips} and {comes} back up by itself, time and again (a second mode coming and going: "
                      f"the edge of its mode): the current {self.mA(start):.3f} → {self.mA(self.I):.3f} mA, the way "
                      f"that mended it last time, its signal {level1:.4g} there (it should be {base:.4g})")
            return
        way0 = k.get("way") or -1
        yield from self.ask(f"Its {what} {have} dipped {100 * (1 - level / base):.1f} % below what it should be (a "
                            f"second mode beginning: a hop would come next): the current "
                            f"{'down' if way0 < 0 else 'up'} {self.KEEP_PROBE:g} mA, slowly, its locks on, and on that "
                            f"way while the signal comes back up (the other way if it falls), then "
                            f"{p.keep_back:g} mA further")
        dip = base - level
        sd = noise / math.sqrt(self.KEEP_LAST)  # (of the middle of its last few readings)
        tells = max(self.KEEP_SD * sd, self.KEEP_PART * dip)  # (a change of its signal worth the name)
        fell = level - tells
        # (as high as it should be: within its noise of that, and three quarters of its dip made good at least)
        near = base - min(max(3 * quiet, self.KEEP_PART * dip), 0.25 * dip)

        def last(seen) -> float:
            return _median([x for _, x in seen[-self.KEEP_LAST:]])

        def falls(seen) -> bool:  # (the wrong way: no further; two readings running say so, or its last few's middle:
            if len(seen) < 3:     # below where it began, and below where this ramp began, if that was lower already)
                return False
            floor = min(fell, max(x for _, x in seen[:2]) - tells)
            return (max(x for _, x in seen[-2:]) < floor
                    or len(seen) >= self.KEEP_LAST + 2 and last(seen) < floor)

        def up(seen) -> bool:  # (its last readings, each as high as it should be)
            return len(seen) >= self.KEEP_UP and min(x for _, x in seen[-self.KEEP_UP:]) >= near

        def back_up(seen) -> bool:  # (as high as it should be, or rising no more: over its last half a probe's way)
            if up(seen):
                return True
            if len(seen) < 2 * self.KEEP_LAST:
                return False
            now, at = last(seen), seen[-1][0]
            if now >= near:
                return True
            before = [x for i, x in seen if abs(i - at) >= 0.5 * self.KEEP_PROBE]
            return (len(seen) >= self.KEEP_N and len(before) >= self.KEEP_LAST
                    and now - _median(before[-self.KEEP_LAST:]) < 2 * sd)

        low = near - (base - near)  # (dipping again: below what it should be by twice what counts as back up)

        def high(path):
            """The last stretch of a way where its signal was as high as it should be, KEEP_UP readings running at
            least: (set mA where it began, where it ended, still so at the way's end); None: nowhere."""
            best, run, dipped = None, [], False
            for i, x in path:
                if x >= near:
                    if dipped:  # (come back up: not a way that began up, its signal flickering)
                        run.append(i)
                    continue
                dipped = True
                if len(run) >= self.KEEP_UP:
                    best = (run[0], run[-1], False)
                run = []
            return (run[0], run[-1], True) if len(run) >= self.KEEP_UP else best

        def narrow(path):
            """Its mode is narrow here: its signal was back up, and further on dips again (a second mode beginning
            on its other side): the middle of where it was up (set mA); None: not so."""
            h = high(path)
            if h is None or h[2] or len(path) < 2 or max(x for _, x in path[-2:]) >= low:
                return None
            return 0.5 * (h[0] + h[1])

        way, seen, edge = 0, [], ""
        for far in self.KEEP_PROBES:
            edge = ""
            for w in (way0, -way0):
                self.stage = f"keeping its mode: the current {'up' if w > 0 else 'down'} a little, its {what} watched"
                to = start + w * far * self.KEEP_PROBE
                if abs(min(max(to, lo), hi) - start) < 0.5 * self.KEEP_PROBE:
                    edge = "top" if w > 0 else "bottom"  # (its window ends here: not this way)
                    continue
                seen = yield from self.keep_ramp(shg, to, falls)
                yield from self.keep_ok(shg, start, level, seen)
                rise, known = self.keep_rise(seen, quiet)
                if (up(seen) or high(seen) is not None or rise >= max(self.KEEP_SD * known, self.KEEP_PART * dip)
                        or len(seen) >= self.KEEP_LAST and last(seen) > level + tells):
                    way = w  # (this way: back up already (or on the way), rising steadily, or higher than it was)
                    break
                yield from self.keep_home(shg, start, level)  # (not this way: back, the other way from there)
            if way:
                break
        if not way and edge:
            self.kept.update(why=f"its current is at the {edge} of its window", edge=edge)
            self.note(f"its {what} {be} {100 * (1 - level / base):.1f} % below what it should be (a second mode "
                      f"beginning), and its current, {self.mA(self.I):.3f} mA, is at the {edge} of its window "
                      f"({self.mA(lo):.2f} … {self.mA(hi):.2f} mA): it cannot be kept off the edge of its mode from "
                      f"there (the other way does not bring the signal up). Its mode has walked out of its window: "
                      f"its temperature, or its nominal current (Mode-hop recovery…), wants adjusting")
            return
        if not way:
            self.kept.update(why="the current makes no difference")
            if self.KEEP_PROBE < Recenter.KEEP_PROBE:  # (a small step, as learned, may only not have told: the next one
                self.learned["keep_probe"] = round(min(2 * self.KEEP_PROBE, Recenter.KEEP_PROBE), 4)  # twice as far)
            self.note(f"its {what} {be} {100 * (1 - level / base):.1f} % below what it should be, and the current "
                      f"{self.KEEP_PROBES[-1] * self.KEEP_PROBE:g} mA up or down does not bring it up: not its mode's "
                      f"doing (it is taken for what it is from now on); the current back at {self.mA(self.I):.3f} mA")
            return
        self.stage = f"keeping its mode: the current {'up' if way > 0 else 'down'} while its {what} comes back up"
        path = list(seen)
        mid = narrow(path)
        if mid is None and not back_up(path):
            end = min(max(start + way * self.KEEP_MAX, lo), hi)
            got = yield from self.keep_ramp(shg, end, lambda more: back_up(path + more))
            yield from self.keep_ok(shg, start, level, got)
            path += got
            mid = narrow(path)
        top = self.I
        if mid is None and p.keep_back > 0:  # (a little further in; no further than where it dips again)
            got = yield from self.keep_ramp(shg, min(max(top + way * p.keep_back, lo), hi),
                                            lambda more: narrow(path + more) is not None)
            yield from self.keep_ok(shg, start, level, got)
            path += got
            mid = narrow(path)
        if mid is not None:  # (a narrow mode: a second mode begins again on its other side: in between)
            got = yield from self.keep_ramp(shg, min(max(mid, lo), hi))
            yield from self.keep_ok(shg, start, level, got)
            a, b, _ = high(path)
            self.note(f"its mode is narrow here: its {what} {be} as it should be only from {self.mA(a):.3f} to "
                      f"{self.mA(b):.3f} mA, a second mode beginning either side: left in the middle of that, "
                      f"{self.mA(self.I):.3f} mA (a wider mode would hold better: Recenter now, or its temperature)")
            self.kept["narrow"] = [round(self.mA(a), 4), round(self.mA(b), 4)]
            # (its next keepings probe no further than its mode is wide)
            self.learned["keep_probe"] = round(min(max(abs(b - a), self.KEEP_PROBE_MIN), self.KEEP_PROBE), 4)
        level1 = yield from self.keep_level(shg, self.KEEP_N)
        if shg:
            yield from self.keep_there(self.KEEP_END)  # (and where the wavemeter has it, there)
        yield from self.keep_ok(shg, start, level, None)
        if level1 is not None and level1 - level < self.KEEP_MEND * dip and level1 > level + tells \
                and abs(self.I - (hi if way > 0 else lo)) < 1e-6:
            edge = "top" if way > 0 else "bottom"  # (the right way, and its window ends here: as far as it may go)
            self.kept.update(why=f"its current is at the {edge} of its window", edge=edge, way=way,
                             to=round(self.mA(self.I), 4), level=round(level1, 5))
            self.note(f"its {what} had dipped {100 * (1 - level / base):.1f} % (a second mode beginning); the current "
                      f"{'up' if way > 0 else 'down'}, slowly, its locks on, brings it back up ({level:.4g} → "
                      f"{level1:.4g}, it should be {base:.4g}) but only as far as its window goes: left at its "
                      f"{edge}, {self.mA(self.I):.3f} mA ({self.mA(lo):.2f} … {self.mA(hi):.2f} mA). Its mode has "
                      f"walked out of its window: its temperature, or its nominal current (Mode-hop recovery…), "
                      f"wants adjusting")
            return
        if level1 is None or level1 - level < self.KEEP_MEND * dip:
            yield from self.keep_home(shg, start, level)
            self.kept.update(why="it did not come back up")
            self.note(f"its {what} did not come back up with the current {self.mA(top) - self.mA(start):+.3f} mA "
                      f"({'?' if level1 is None else f'{level1:.4g}'}, it should be {base:.4g}; it was {level:.4g}): "
                      f"not its mode's doing; the current back at {self.mA(self.I):.3f} mA")
            return
        self.kept.update(mended=True, way=way, to=round(self.mA(self.I), 4), level=round(level1, 5))
        self.record["keep"] = dict(self.kept, up_at=round(self.mA(top), 4))
        self.note(f"kept off the edge of its mode: its {what} had dipped {100 * (1 - level / base):.1f} % (a second "
                  f"mode beginning); the current {'up' if way > 0 else 'down'}, slowly, its locks on, until it was "
                  f"back up at {self.mA(top):.3f} mA, and "
                  + (f"{p.keep_back:g} mA further" if mid is None else "to the middle of where it is")
                  + f": {self.mA(start):.3f} → {self.mA(self.I):.3f} mA, its signal {level:.4g} → {level1:.4g} "
                  f"(it should be {base:.4g})")

    def keep_home(self, shg: bool, start: float, level: float):
        """Back where it began, as slowly as it came (the lock that holds it follows), and still as it should be
        there (keep_ok)."""
        got = yield from self.keep_ramp(shg, start)
        yield from self.keep_ok(shg, start, level, got)

    def keep_ok(self, shg: bool, start: float, level: float, got):
        """After a ramp of keep's (got: what it read; None: after its last look): still as it should be?
        - Off its target, by the wavemeter: looked at again (KEEP_OFF readings: a glitch of the wavemeter's, the lock
          a moment behind, and it goes on). Still off (it hopped, or its lock lost it), or no longer read (keep_blind):
          Failed, the current left where it is: where it was last seen on target, the lock that holds it having
          followed it there (put back, the laser would be taken off its target by that much, and a laser that had
          not hopped be recovered as if it had). It is watched as ever: recovered, if it hopped.
        - Its signal gone (under half of what it was when the keeping began: level), or a lock not saying locked:
          the current back where it began, as slowly as it came (the lock that holds it follows), and Failed."""
        if self.keep_off is not None:
            was, self.keep_off = self.keep_off, None
            yield from self.keep_there(self.KEEP_OFF[1])
            if self.keep_off is None and math.isfinite(was):
                self.note(f"keeping its mode: {was:+.0f} MHz from its target for a moment at {self.mA(self.I):.3f} "
                          f"mA, and back on it (looked at again)")
        why, left = "", True
        if self.keep_off is not None:
            off = f"{self.keep_off:+.0f} MHz" if math.isfinite(self.keep_off) else "no telling how far"
            why = f"it is {off} from its target (it hopped, or its lock lost it)"
        elif self.keep_blind:
            why = self.keep_blind
        elif got and _median([x for _, x in got[-3:]]) < 0.5 * level:
            why, left = f"its signal fell to {_median([x for _, x in got[-3:]]):.4g} (it was {level:.4g})", False
        else:
            said = yield from self.keep_locks(shg)
            if said:
                why, left = f"{said} (not locked)", False
        if not why:
            return
        if abs(self.I - start) > 1e-9:  # (lost moving its current: its next ones go half as far, and not for a while)
            self.keep_lost = True
            if not self.keep_hand:
                self.learned["keep_probe"] = round(max(0.5 * self.KEEP_PROBE, self.KEEP_PROBE_MIN), 4)
        at = self.mA(self.I)
        if not left and abs(self.I - start) > 1e-9:  # (still on target: back as slowly as it came)
            yield from self.keep_ramp(shg, start)
            left = self.keep_off is not None or bool(self.keep_blind)
        if left and abs(self.I - start) > 1e-9:
            raise Failed(f"keeping its mode, at {at:.3f} mA {why}: the current left where it is, "
                         f"{self.mA(self.I):.3f} mA", keep=True)
        raise Failed(f"keeping its mode, at {at:.3f} mA {why}: the current put back")

    # as by hand, its SHG cavity locked and its signal watched
    def shg_look(self):
        """Its SHG signal, locked, looked at: (the middle of LOOK_N readings, V, how well that is known: its standard
        deviation). (0, inf): it cannot be read."""
        xs = yield from self.intra(self.LOOK_N)
        if len(xs) < max(self.LOOK_N // 4, 3):
            return 0.0, math.inf
        mid = _median(xs)
        return mid, max(1.25 * 1.4826 * _median([abs(x - mid) for x in xs]) / math.sqrt(len(xs)), 1e-3 * abs(mid))

    def differ(self, a: tuple, b: tuple, least: float, sure: float = 0.0) -> float:
        """How much higher look a is than look b (shg_look), V: 0 if they do not differ, by as many times what they are
        known to (sure; LOOK_SD), and what counts (least, V)."""
        d = a[0] - b[0]
        return d if abs(d) > max((sure or self.LOOK_SD) * math.hypot(a[1], b[1]), least) else 0.0

    @staticmethod
    def mean(looks) -> tuple:
        """Looks (shg_look) taken together: one, known better."""
        return sum(x for x, _ in looks) / len(looks), math.sqrt(sum(sd ** 2 for _, sd in looks)) / len(looks)

    def trim_locked(self, base: float, now: tuple, go, climb: bool = True, soon: int = 0):
        """Its SHG cavity locked, its signal (now: a look at it, shg_look) short of what it should be (base, V), or time
        and again: its current as by hand, a tap or a few at a time, its signal watched. Which end of its mode it is at,
        a step up tells, and a step up alone: off the low end a laser is gone at once, with hardly a sign before; over
        the top end its signal falls, more with every tap, and comes back. So up first, PUSH taps, on up to twice and
        four times that while its signal does not tell (PUSHES: a noisy one, a second mode coming on slowly):
        - it falls, and is back as it was where it began (in turn, until that is sure): over its top end; on down until
          it is back up, and a little further (down_in);
        - it rises: at its low end; on up, CLIMB taps at a time, until it falls, and down as above, but never again
          below where it was seen risen: no top end up there, or none that is sure, and it stays up;
        - neither: on up all the same to see where its top end is, as above, but not below where it began, unless it
          fell all the way up from there (not climb, just relocked: no further up); none within CLIMB_MAX: not its
          mode's doing, back where it was.
        Its signal far down (DEEP), it may be far over its top end, where one step more says little and a few more may
        be too many: up and back in turn instead, until that tells; and as far down of where it was too, once its signal
        leans to being lower up there, for at its low end it would not.
        No room for that at the top of its window: the same down has to tell, then. It rises: over its top end, and on
        down; it falls: its low end is there, its mode walked out of its window: back where it was.
        It is left upkeep_back below its top end; twice as far each time that has come down to it again within the hour
        (soon: it is on the move), keep_back at most. go(to): the current to `to` (set mA), its laser still there, and a
        look. Returns {"how": "top" (parked just below its top end), "same" (the current makes no difference: back where
        it was), "up" (it rose going up, no top end seen for sure within CLIMB_MAX: left up there) or "edge" (its window
        ends there), "top": its top end (set mA) or None, "met": that had come down to where it was, "unsure": "same",
        its signal that far down (DEEP): far over its top end a second mode may have all it will take, and a little more
        current says nothing, "now": its signal where it is left (a look), "looks": [(set mA, look)]}."""
        unit, start, (floor, roof, _) = self.p.tap, self.I, self.window()
        small, big = (part * base for part in self.LOOK_PART)
        deep, pushes = now[0] < (1 - self.DEEP) * base, self.PUSHES
        if deep:
            pushes = (self.PUSH_DEEP,)
        looks = [(start, now)]

        def at(to):
            x = yield from go(to)
            looks.append((self.I, x))
            return x

        def out(how, x, top=None, met=False):
            return {"how": how, "top": top, "met": met, "unsure": deep and how == "same", "now": x, "looks": looks}

        def pushed(way: int, taps):  # (that way, further while its signal does not tell: how much higher it is, or 0)
            for k in taps:
                to = min(max(start + way * k * unit, floor), roof)
                if abs(to - self.I) < 0.5 * unit:
                    break  # (its window ends there)
                d = self.differ((yield from at(to)), now, small)
                if d:
                    return d
            return 0.0

        def leans(lows) -> bool:  # (it seems to be lower up here than down there)
            return bool(lows) and self.differ(self.mean(ups), self.mean(lows), 0.0, 1.0) < 0

        def in_turn(low, lows, sure=True):
            # (down to low and up again, until that tells: how much higher it is up here, or 0; not sure: or until it
            # leans to being lower up here)
            up = self.I
            for _ in range(self.TURNS):
                if not sure and leans(lows):
                    break
                for to, xs in ((low, lows), (up, ups)):
                    xs.append((yield from at(to)))
                    d = self.differ(self.mean(ups), self.mean(lows), small, self.TURN_SD)
                    if d:
                        return d
            return 0.0

        if start > roof + 0.5 * unit:  # (above its window: its nominal current changed since; not to mend here)
            return out("edge", now)
        d = yield from pushed(1, pushes)
        up, ups, low = self.I, [looks[-1][1]], start
        if not d and roof - start < (pushes[-1] - 0.5 * self.PUSH) * unit:
            d = -(yield from pushed(-1, self.PUSHES))
            if d >= 0:
                return out("edge" if d else "same", (yield from at(start)))
            low = self.I
        elif d < 0 or deep and not d:
            lows = [now]
            d = yield from in_turn(low, lows, sure=d < 0)
            if deep and not d and leans(lows):
                low = max(start - self.PUSH_DEEP * unit, floor)
                d = yield from in_turn(low, [])
            if deep and not d:
                return out("same", (yield from at(start)))
        if d < 0:  # (back up: as high as it should be, and as it was: at its top end it is higher than further in)
            lowest = max(start - self.DOWN_MAX * unit, floor)
            return (yield from self.down_in(max(base, now[0]), lowest, looks, at, out, small, soon, top=low))
        risen = up if d > 0 else None  # (set mA: from there on its signal is better than where it began)
        if risen is None and not climb:
            return out("same", (yield from at(start)))
        end = min(start + self.CLIMB_MAX * unit, roof - self.PUSH * unit)  # (room up the next time)
        x = looks[-1][1] if abs(self.I - up) < 0.5 * unit else (yield from at(up))

        def fell(x) -> float:  # (what its signal was before it fell there: its last looks, or slowly, its best; 0: not)
            late, best = (max((y for _, y in xs), key=lambda y: y[0]) for xs in (before[-3:], before))
            return late[0] if self.differ(x, late, small) < 0 else best[0] if self.differ(x, best, big) < 0 else 0.0

        while self.I < end - 1e-9:  # on up, until it falls
            before = list(looks)
            x = yield from at(min(self.I + self.CLIMB * unit, end))
            if fell(x):
                x = yield from at(self.I)  # (looked at twice)
                good, lowest = fell(x), start if risen is None else risen
                if good and risen is None and self.falling(before):  # (it began over its top end: a slow second mode)
                    good, lowest = max(good, base), max(min(start, self.I - self.DOWN_MAX * unit), floor)
                if good:
                    return (yield from self.down_in(good, lowest, looks, at, out, small, soon, risen))
            if risen is None:  # (all it was seen at up there, together: that is known better than any one look)
                higher = [(i, y) for i, y in looks if i > start + 0.5 * unit]
                if self.differ(self.mean([y for _, y in higher]), now, small) > 0:
                    risen = min(i for i, _ in higher)
        return out("up", x) if risen is not None else out("same", (yield from at(start)))

    @staticmethod
    def falling(looks: list, sure: float = 2.5) -> bool:
        """Its signal falls with its current over these looks [(set mA, look)], all of the way (a straight line through
        them, by as many times what its slope is known to)."""
        ws = [1 / y[1] ** 2 for _, y in looks]
        mid = sum(w * i for w, (i, _) in zip(ws, looks)) / sum(ws)
        far = sum(w * (i - mid) ** 2 for w, (i, _) in zip(ws, looks))
        return sum(w * (i - mid) * y[0] for w, (i, y) in zip(ws, looks)) < -sure * math.sqrt(far)

    def down_in(self, good: float, lowest: float, looks: list, at, out, small: float, soon: int = 0,
                risen: float | None = None, top: float | None = None):
        """Over the top end of its mode (trim_locked: looks, its signal lower the higher its current; top, set mA: where
        it was seen to be higher again, if it was): down, by what its signal lacks of what it was (good, V) at the slope
        it fell by, a few taps at a time (half of the way at once, far off; but as far as it takes for its signal to
        tell), until it is back up, or a step does not bring what that slope says it should (looked at until that is
        sure). That is its top end, or below it: having come far at once, back up half way, and so on, until it is known
        to 2 PUSH taps, and there where a line through the two currents next above it gets back up. Then upkeep_back
        further (where that end had come down to where it was, more: soon, trim_locked). It does not come back up, down
        to lowest (set mA): not its mode's doing, the current back where it was. But where it had risen on the way up
        (risen, set mA: from there on), where it began is its low end: if this was not its top end after all, it is left
        up there, below where it seemed to fall. Down at the bottom of its window, and not back up: "edge"."""
        p, unit, start, seen, told = self.p, self.p.tap, looks[0][0], len(looks), top is not None
        back, most = max(p.upkeep_back, self.TAP_IN * unit), max(i for i, _ in looks)

        def there(i) -> tuple:  # (its signal at that current: all looks at it together)
            return self.mean([y for j, y in looks if abs(j - i) < 0.5 * unit])

        def fall(i, to) -> float:  # (the slope it falls by from there up to that, V/mA)
            return (there(i)[0] - there(to)[0]) / (to - i)

        def tells(i, by):  # (its signal here is higher than there at i, by V, or not at all: looked at until it tells)
            for _ in range(self.LOOKS):
                d, sure = there(self.I)[0] - there(i)[0], math.hypot(there(self.I)[1], there(i)[1])
                if abs(d - self.TELL * by) > 2 * sure:
                    break
                yield from at(self.I)
            return there(self.I)[0] - there(i)[0] > max(self.TELL * by, small)

        def short() -> bool:
            return x[0] < good - max(2 * x[1], self.TAP_SAME * good)

        # (top: the highest current it is back up at; bad: the lowest above that where it is not)
        x, over, bad = there(top if told else self.I), there(most), most
        near = top if told else max([i for i, _ in looks if most - i > 0.5 * unit][-3:], key=lambda i: there(i)[0])
        slope = max(fall(near, most), 0.0) or good / (self.DOWN_STEP * unit)  # (that it fell by, from there)
        for _ in range(self.DOWN_STEPS):
            if top is not None and not short():
                break
            way = (good - x[0]) / slope
            tell = self.LOOK_SD * math.sqrt(2) * x[1] / slope
            step = max(min(way, max(self.PUSH * unit, 0.5 * way, tell), self.DOWN_STEP * unit), unit)
            was = self.I if top is None else top
            to = max(was - step, lowest)
            if was - to < 0.5 * unit:
                break
            yield from at(to)
            if top is not None and not (yield from tells(top, fall(top, most) * (top - self.I))):
                break
            x = there(self.I)
            slope = max(slope, fall(self.I, was))  # (steeper the nearer its top end)
            top, bad = self.I, bad if top is None else top
        if risen is None and self.I - self.window()[0] < 0.5 * unit and short():
            return out("edge", x)
        # (all it was seen at from there on down, together: not what it was on its way up, from its low end maybe)
        if top is None or not told and self.differ(self.mean([y for i, y in looks[seen:] if i < top + 0.5 * unit]),
                                                   over, small) <= 0:
            if risen is None:
                return out("same", (yield from at(start)))
            stay = max([i for i, _ in looks[:seen] if most - i > 0.5 * unit] + [risen])
            return out("up", (yield from at(max(stay - back, risen))))
        high = there(top)  # (its signal at its best)
        while bad - top > 2 * self.PUSH * unit:  # (far at once: back up half way, and so on)
            y = yield from at(0.5 * (top + bad))
            if y[0] < high[0] - max(2 * math.hypot(y[1], high[1]), self.TAP_SAME * good):
                bad = self.I
            else:
                top = self.I
        # its top end: where a line through the two currents next above, where it was lower, gets back up (not much
        # below the highest it was back up at)
        good_at, above = top, sorted({i for i, _ in looks if i > top + 0.5 * unit})[:2]
        if len(above) == 2 and fall(*above) > 0:
            top = min(max(above[0] - (high[0] - there(above[0])[0]) / fall(*above), top - self.PUSH * unit), above[0])
            if self.differ(there(above[0]), there(above[1]), 0.0):  # (the steepest it is known to fall by)
                slope = max(slope, fall(*above))
        met = risen is None and start > top - 0.5 * back  # (or nearly: it was not left that near)
        if met:
            back = max(min(back * 2 ** min(soon, 10), p.keep_back), back)
        # (further, where a second mode comes on so slowly that its signal does not show the beginning of it: tap_top)
        back = max(back, min(3 * max(2 * high[1], self.TAP_SAME * good) / slope, p.keep_back))
        # (risen, on a mode hardly wider than that: in the middle of it)
        x = yield from at(max(top - back, lowest if risen is None else 0.5 * (start + top)))
        if self.differ(x, high, small) < 0:
            x = self.mean([x, (yield from at(self.I))])  # (looked at twice)
            if self.differ(x, high, small) < 0:  # (lower again: its mode no wider than that, say: where it was good)
                x = yield from at(good_at)
        return out("top", x, top, met)

    def keep_by_hand(self, base: float):
        """keep, with its SHG signal to go by, as by hand (without probe): its current up a little first, its locks on
        (trim_locked), and left just below the top end of its mode, wherever it was on it. Back up by itself when looked
        at, nothing is moved, unless it was the last time too (a second mode coming and going: the edge of its mode).
        The current makes no difference: not its mode's doing (its TA weaker, its SHG cavity's alignment): back where it
        was, and its signal taken for what it is from then on (its watch)."""
        k, p, start = self.keeping, self.p, self.I
        now = yield from self.shg_look()
        if math.isinf(now[1]) or now[0] <= 0:
            raise Failed("cannot read its SHG signal: its mode not kept")
        dip, unit = 100 * (1 - now[0] / base), p.tap
        self.kept = {"mended": False, "way": 0, "from": round(self.mA(start), 4), "to": round(self.mA(start), 4),
                     "signal": "shg", "base": round(base, 5), "dip": round(dip / 100, 4), "why": ""}
        back = now[0] >= base * (1 - 0.5 * p.keep_dip)
        if back and not k.get("again"):
            self.kept.update(mended=True, why="back up by itself")
            self.note(f"its SHG signal is back up by itself ({now[0]:.4g}, {dip:.1f} % below what it should be): "
                      f"nothing moved")
            return
        yield from self.ask(("Its SHG signal dips and comes back up by itself, time and again" if back else
                             f"Its SHG signal has dipped {dip:.1f} % below what it should be")
                            + f" (a second mode beginning: a hop would come next): as by hand, its locks on, the "
                            f"current up {self.PUSH * unit:g} mA first: if its signal falls, it is over the top end of "
                            f"its mode, and comes down until it is back up, and {p.upkeep_back:g} mA further; if it "
                            f"rises, on up to its top end first")
        self.stage = "keeping its mode: its current as by hand, up a little first, its SHG signal watched"

        def go(to):
            got = yield from self.keep_ramp(True, to)
            yield from self.keep_ok(True, start, now[0], got)
            x = yield from self.shg_look()
            yield from self.keep_there(self.KEEP_END)
            yield from self.keep_ok(True, start, now[0], [(self.I, x[0])])
            return x

        did = yield from self.trim_locked(base, now, go, soon=k.get("soon") or 0)
        x, at, how = did["now"], self.mA(self.I), did["how"]
        short = 100 * (1 - x[0] / base)
        moved = at - self.mA(start)
        was = ("dips and comes back up by itself, time and again" if back else f"had dipped {dip:.1f} %")

        def over(text, **more):
            self.kept.update(to=round(at, 4), level=round(x[0], 5), **more)
            self.record["keep"] = dict(self.kept, how=how, looks=[[round(self.mA(i), 4), round(y, 5), round(sd, 5)]
                                                                  for i, (y, sd) in did["looks"]])
            self.note(text)

        if how == "edge":
            lo, hi, _ = self.window()
            edge = "top" if hi - self.I < self.I - lo else "bottom"
            over(f"its SHG signal {was}, and its current, {at:.3f} mA, is at the {edge} of its window "
                 f"({self.mA(lo):.2f} … {self.mA(hi):.2f} mA), where its signal is {now[0]:.4g} → {x[0]:.4g} (it "
                 f"should be {base:.4g}): its mode has walked out of its window: its temperature, or its nominal "
                 f"current (Mode-hop recovery…), wants adjusting",
                 why=f"its current is at the {edge} of its window", edge=edge)
            return
        if how == "same":
            most = self.mA(max(i for i, _ in did["looks"]))
            over(f"its SHG signal {was}, and the current up to {most:.3f} mA makes no difference to it: "
                 + ("so far down, that need not mean that it is not its mode's doing: looked at again before long"
                    if did["unsure"] else "not its mode's doing (it is taken for what it is from now on)")
                 + f"; the current back at {at:.3f} mA", why="the current makes no difference", unsure=did["unsure"])
            return
        # (mended: as high as it should be, for what a look tells, or half of what it lacked made good)
        lack, made = base - now[0], x[0] - now[0]
        mended = short <= 100 * max(p.keep_dip, 2 * x[1] / base) or made >= self.KEEP_MEND * lack > 0
        end = did["top"] if how == "top" else None
        where = (f"left {self.mA(end) - at:.3f} mA below the top end of its mode ({self.mA(end):.3f} mA: its signal "
                 f"falls above that)" if end is not None else
                 f"no top end of its mode up to {self.mA(max(i for i, _ in did['looks'])):.3f} mA")
        over((f"kept off the edge of its mode: its SHG signal {was}" if mended else
              f"its SHG signal {was}, and it is {short:.1f} % below what it should be there too, "
              f"{'the rest of it ' if made > 0 else ''}not its mode's doing (taken for what it is from now on)")
             + f"; the current as by hand, up first, its locks on: {self.mA(start):.3f} → {at:.3f} mA, {where}, its "
             f"signal {now[0]:.4g} → {x[0]:.4g} (it should be {base:.4g})",
             mended=mended, way=1 if moved > 0 else -1, met=did["met"],
             **({} if end is None else {"top": round(self.mA(end), 4)}),
             **({} if mended else {"why": f"it is {short:.1f} % there too"}))

    def ease_by_hand(self, level: float, usual: float):
        """Its SHG cavity just locked (level: the highest of a few readings of its signal, V), and its current not
        parked by its sweep a moment ago (a laser still on its mode, say): its signal looked at properly. Short of what
        it locked at of late (HopParams.shg_lock) by more than DIP, or of usual by a tenth: its current as by hand, up
        first (trim_locked); that makes no difference: left where it was (ease_step 0: always). Returns the signal where
        it is left (V): its light gone on the way, and not back with the current where it was: what is left of it."""
        p, start = self.p, self.I
        if p.ease_step <= 0:
            return level
        late = p.shg_lock or usual
        self.stage = "its SHG cavity locked: its signal looked at"
        now = yield from self.shg_look()
        if math.isinf(now[1]) or now[0] < 0.5 * level:
            return level  # (it cannot be read, or its SHG lock has just lost it: not its current's to mend)
        if usual <= 0 or now[0] >= (1 - self.DIP) * late and now[0] >= 0.9 * usual:
            return now[0]
        self.stage = "its SHG cavity locked, its signal low: its current as by hand, up a little first"
        looks = []

        def go(to):
            yield from self.fine_to(to)
            x = yield from self.shg_look()
            looks.append([round(self.mA(self.I), 4), round(x[0], 4)])
            if x[0] < 0.5 * now[0]:
                raise Dark()
            return x

        base = late if now[0] < (1 - self.DIP) * late else usual
        try:
            did = yield from self.trim_locked(base, now, go, climb=False)
        except Dark:  # (its SHG lock lost, or its light: back where it was)
            yield from self.fine_to(start)
            self.record["ease"] = {"from": round(self.mA(start), 4), "to": None, "signal": round(now[0], 4),
                                   "looks": looks}
            return (yield from self.back_again(level))
        x, how = did["now"], did["how"]
        self.record["ease"] = {"from": round(self.mA(start), 4), "to": round(self.mA(self.I), 4),
                               "signal": [round(now[0], 4), round(x[0], 4)], "looks": looks}
        if how in ("top", "up"):
            top = None if did["top"] is None else round(self.mA(did["top"]), 4)
            self.tapped = (round(self.mA(start), 4), None if top is None else round(self.mA(self.I), 4), top)
            self.note(f"its SHG signal {now[0]:.3f} V, {100 * (1 - now[0] / base):.0f} % below usual: its current as "
                      f"by hand, up first: {self.mA(start):.3f} → {self.mA(self.I):.3f} mA"
                      + (f", {top - self.mA(self.I):.3f} mA below the top end of its mode" if top is not None else "")
                      + f", {x[0]:.3f} V")
        yield from self.steady()  # (where the laser is now, for the cavity lock)
        return x[0]

    def back_again(self, level: float):
        """The current is back where its SHG cavity locked (level: its signal there, V), its signal lost on the way: its
        SHG lock may take a moment to catch it again. Returns level if it did, else what there is of it, with a fresh
        reading of where the laser is."""
        there = 0.0
        for k in range(self.EASE_BACK):
            if k:
                yield Wait(0.5)
            xs = yield from self.intra(self.EASE_N)
            there = _median(xs) if xs else 0.0
            if there >= 0.5 * level:
                return level
        yield from self.steady()
        return there

    def ease_down(self, level: float):
        """Its SHG cavity just locked (level: its signal, V). At the top of its mode, a second mode beginning (a hop
        comes next), its signal dips below what the mode gives; as by hand, the current down while the signal rises
        (rising), until it rises no more; it is left upkeep_back mA below where it was back up (further). Not rising
        at first: it was not dipping, and the current goes back where it was. Returns the signal where it is left (V),
        with a fresh reading of where the laser is: read again, where the current was put back (its light may have
        gone on the way: 0 if it cannot be read)."""
        p = self.p
        if p.ease_step <= 0:
            return level
        start = self.I
        self.stage = "off the top of its mode? the current down a little at a time, its SHG signal locked"
        got = yield from self.rising(self.EASE_BIG)
        if got is None:
            return level
        base, best, back, looks, same = got
        if back is None:  # not dipping (or its SHG lock lost, or its light gone): back where it was
            yield from self.fine_to(start)
            self.record["ease"] = {"from": round(self.mA(start), 4), "to": None, "signal": round(base, 4),
                                   "looks": looks}
            return (yield from self.back_again(level))
        yield from self.fine_to(back - self.further(same, best - base, start - back))
        xs = yield from self.intra(self.EASE_N)
        there = _median(xs) if xs else best
        self.record["ease"] = {"from": round(self.mA(start), 4), "to": round(self.mA(self.I), 4),
                               "signal": [round(base, 4), round(there, 4)], "looks": looks}
        self.note(f"off the top of its mode: its SHG signal dipping ({base:.3f} V), the current down a little at a "
                  f"time ({p.ease_step:g} mA steps as it levels off) while it rose, back up at {self.mA(back):.3f} mA "
                  f"(from {self.mA(start):.3f} mA), and {back - self.I:.3f} mA more: {self.mA(self.I):.3f} mA, "
                  f"{there:.3f} V")
        yield from self.steady()  # (where the laser is now, for the cavity lock)
        return there

    def rising(self, big: float, level: float | None = None):
        """Its SHG cavity locked: the current down ease_step mA at a time (EASE_UNIT with ease_step 0) while its
        signal rises, looked at every EASE_N steps (the middle of the readings since the last look; rising steeply,
        the steps doubled up to big), until EASE_FLAT looks in a row bring no more, or EASE_MAX. level (V): not
        before it has been back up to that (a shallow dip rises slowly: two or three looks may bring next to
        nothing), unless three times as many bring no more: the best is up to it, or the middle of the looks since (the
        best may be one that read a little low, and none after it higher by more than the noise). Returns (its signal
        at first, the best, the set current where it was back up (the first look within its noise of where it levelled
        off (the middle of the looks from the best on), and up to level; not where the best was, which noise may put
        well down the top of its mode) or None if it never rose (with level: was never back up to it, however little
        each look brought), or its signal collapsed, the looks, how much lower than where it levelled off was back up),
        or None if it cannot be read."""
        p = self.p
        xs = yield from self.intra(self.EASE_N)
        if len(xs) < 2:
            return None
        base = _median(xs)
        noise = max(1.4826 * _median([abs(x - base) for x in xs]), 0.002 * abs(base))
        rise = 2.0 * noise / math.sqrt(self.EASE_N)  # (a look, the middle of EASE_N readings, higher than this: up)
        unit = p.ease_step if p.ease_step > 0 else self.EASE_UNIT
        start, step = self.I, unit
        floor = start - self.EASE_MAX
        best, best_i, best_k, flat, looks, at = base, None, 0, 0, [], []

        def up() -> bool:
            return level is None or best >= level or _median([m for _, m in at[best_k:]] or [best]) >= level

        while self.I > floor + 1e-9:
            if flat >= self.EASE_FLAT and up() or flat >= 3 * self.EASE_FLAT:
                break  # (it stopped rising)
            seen = []
            for _ in range(self.EASE_N):
                i0 = self.I
                yield from self.move(current=max(self.I - step, floor), read=False, check=False)
                if abs(self.I - i0) < 1e-12:
                    break  # (the bottom of the window, or as far as it may go)
                seen += yield from self.intra(1)
            if not seen:
                break
            m = _median(seen)
            looks.append([round(self.mA(self.I), 4), round(m, 4)])
            at.append((self.I, m))
            if m < 0.5 * base:  # (its SHG lock lost, or it hopped)
                return base, best, None, looks, 2 * rise
            if m > best + rise:
                if m - best > 4 * rise:
                    step = min(2 * step, max(big, unit))
                best, best_i, best_k, flat = m, self.I, len(at) - 1, 0
            else:
                flat, step = flat + 1, unit
        if not up() or best_i is None and level is None:
            return base, best, None, looks, 2 * rise
        flat_at = min(_median([m for _, m in at[best_k:]]), best)  # (where it levelled off)
        back = max(flat_at - 2 * rise, level if level is not None else -math.inf)
        return base, best, next((i for i, m in at if m >= back), None), looks, 2 * rise

    def mend(self):
        """The SHG peak fell below catch_min of the optimum's (the piezo moved the mode away from the current): the
        current a step at a time up (where the mode is at its best moves with the piezo), then down from where it was,
        until the peak is back; True if it is. Else it is left where the peak was highest, False; self.healed_hop: it
        hopped meanwhile (caught again)."""
        self.healed_hop = False
        start, e0, q0 = self.I, self.e, self.q if self.q is not None else 0.0
        best = (q0, start)
        for way in (1, -1):
            if abs(self.I - start) > 1e-9:  # back to where it began, and the other way from there
                yield from self.move(current=start)
                if self.jumped(e0, self.e):
                    self.healed_hop = True
                    return False
            last, worse = q0, 0
            for _ in range(self.MEND_STEPS):
                if not (yield from self.trim(way)):
                    break
                if self._hop and (yield from self.hopped(e0, self.I - start)):
                    self.healed_hop = True
                    self.hop_seen(e0, self.e, self.I - start)
                    return False
                q = yield from self.quality("mending")
                if q is None or self.fair(q):
                    self.note(f"its SHG peak back up at {self.mA(self.I):.2f} mA, trimming "
                              f"{'up' if way > 0 else 'down'} from {self.mA(start):.2f} mA"
                              + (f": {q:.2f} of the optimum's" if q is not None else ""))
                    return True
                if q > best[0]:
                    best = (q, self.I)
                worse = worse + 1 if q < last - self.WORSE / 2 else 0
                last = q
                if worse >= 2:
                    break  # the wrong way
        if abs(self.I - best[1]) > 1e-9:
            yield from self.move(current=best[1])
        self.note(f"its SHG peak would not come back above {self.p.catch_min:g} of the optimum's trimming either way "
                  f"from {self.mA(start):.2f} mA (at best {best[0]:.2f})")
        return False

    def good_here(self):
        """On target: its SHG peak (looked at here, unless the last look was) within 1 - catch_min of the optimum's?
        Short of it, looked at once more first. How it looks is kept."""
        if not self.shg_ok:
            return True
        if not (self._looked == (self.I, self.V) and self.q is not None):
            yield from self.quality("on target")
        if not self.fair(self.q):
            yield from self.quality("on target, again")  # (a sweep reads the peak to a few per cent only)
        if not self.fair(self.q):
            self.note(f"on target, but its SHG peak is {self.q:.2f} of the optimum's: caught again")
            return False
        if not self.good(self.q):
            self.note(f"on target, its SHG sweep single-mode, its peak read {self.q:.2f} of the optimum's (one "
                      f"sweep's word on its height): left as it is")
        if self.last_sweep is not None and self.q is not None:
            self.adopt(self.last_sweep, f"SHG peak {self.q:.2f} of the optimum's")
        return True

    def verify(self):
        """After relocking the cavity: VERIFY_N readings in a row within peak_tol (further, it is on the
        wrong peak). Their middle one is where the wavemeter puts the lockpoint (self.lock_e: the
        target is re-centered on it)."""
        self.stage = "waiting for the cavity lock"
        t0, run = None, []
        while True:
            e = yield from self.read()
            t0 = self.t if t0 is None else t0
            run = run + [e] if math.isfinite(e) and abs(e) <= self.p.peak_tol else []
            if len(run) >= self.VERIFY_N:
                self.lock_e = _median(run)
                return True
            if self.t - t0 > self.VERIFY_S:
                return False

    def result(self) -> Result:
        now = self.final_act if self.final_act is not None else self.mA(self.I)
        began = self.mA(self.I_start, self.V0)
        if self.upkeeping and self.kept is not None:
            k = self.kept
            what = "SHG signal" if k["signal"] == "shg" else "fringes on the wavemeter"
            be, dips, comes = ("is", "dips", "comes") if k["signal"] == "shg" else ("are", "dip", "come")
            if k["mended"] and k["way"] and k["why"] == "coming and going":
                summary = (f"kept off the edge of its mode: its {what} {dips} and {comes} back up by itself, time and "
                           f"again; the current {k['from']:.3f} → {k['to']:.3f} mA ({k['to'] - k['from']:+.3f}), the "
                           f"way that mended it last time, its locks on")
            elif k["way"] and self.keep_hand:  # (as by hand: keep_by_hand)
                top = k.get("top")
                summary = ((f"kept off the edge of its mode: its {what} had dipped {100 * k['dip']:.1f} %"
                            if k["mended"] else
                            f"its {what} was {100 * k['dip']:.1f} % below what it should be, and {k['why']}, not its "
                            f"mode's doing")
                           + f"; the current {k['from']:.3f} → {k['to']:.3f} mA ({k['to'] - k['from']:+.3f}), its "
                           f"locks on"
                           + (f", {top - k['to']:.3f} mA below the top end of its mode" if top is not None else "")
                           + (", and it is back up" if k["mended"] else ""))
            elif k["mended"] and k["way"]:
                summary = (f"kept off the edge of its mode: its {what} had dipped {100 * k['dip']:.1f} %, the current "
                           f"{k['from']:.3f} → {k['to']:.3f} mA ({k['to'] - k['from']:+.3f}), its locks on, and "
                           f"{'it is' if k['signal'] == 'shg' else 'they are'} back up")
            elif k["mended"]:
                summary = f"its {what} had dipped, and {be} back up by itself: nothing moved"
            elif k.get("edge"):
                summary = (f"its {what} {be} {100 * k['dip']:.1f} % below what it should be (a second mode beginning), "
                           f"and {k['why']} ({k['to']:.3f} mA): not kept off the edge of its mode; its temperature, "
                           f"or its nominal current, wants adjusting")
            else:
                summary = (f"its {what} {be} {100 * k['dip']:.1f} % below what it should be, and {k['why']}: "
                           + ("looked at again before long" if k.get("unsure") else "not its mode's doing")
                           + f"; the current back at {k['from']:.3f} mA")
        elif self.upkeeping and self.upkept is not None:
            a, top, b, back = self.upkept
            summary = (f"the top of its mode not found within {self.UP_MAX:g} mA: left at {b:.3f} mA" if top is None
                       else f"the top of its mode at {top:.3f} mA, the current {a:.3f} → {b:.3f} mA ({b - a:+.3f})"
                       if back else f"the top of its mode at {top:.3f} mA, but its SHG signal did not come back up "
                                    f"below it: left at {b:.3f} mA")
        elif self.method == "catch" and self.reset_hit is not None:
            v, at = self.reset_hit
            n = self.resets_done
            summary = ("back on its right mode by a reset" + (f" (the {_nth(n)})" if n > 1 else "") + f" (the piezo "
                       f"to {v:.2f} V, the current up {self.p.reset_up:g} mA and down to {at:.2f} mA)"
                       + ("" if self.topped is None else ", at the top end of where it is at its best already"
                          if self.topped[1] <= self.topped[0] + 1e-6 else
                          f", then to the top end of where it is at its best, {self.topped[1]:.2f} mA")
                       + f", the piezo {v:.2f} → {self.V:.2f} V, current {began:.2f} → {now:.2f} mA measured "
                       f"({self.readings} readings)")
        elif self.settled is not None:
            sp = self.settled
            summary = (f"on target where it came furthest from a hop of where it was on target (nowhere held the "
                       f"margins wanted): {sp['how']}, its hop at least {sp['d']:.2f} mA from there; {began:.2f} → "
                       f"{now:.2f} mA measured, {self.V0:.2f} → {self.V:.2f} V ({self.readings} readings)")
        elif self.flown is not None:
            f = self.flown
            summary = ("back on its right mode by its policy: the current "
                       + ("" if f["turn"] is None else f"by way of {f['turn']:.2f} mA, ")
                       + f"{'up' if f['way'] > 0 else 'down'} until it was on it and {f['depth']:.2f} mA in"
                       + (f" (its {_nth(f['tries'])} manoeuvre)" if f["tries"] > 1 else "")
                       + f", {began:.2f} → {now:.2f} mA measured, {self.V0:.2f} → {self.V:.2f} V "
                       f"({self.readings} readings)")
        elif self.short_at is not None:
            turn = "" if self.short_at[1] is None else f" by way of {self.short_at[1]:.2f} mA"
            summary = (f"back on its right mode by its model's short way from where it hopped to: the current{turn} "
                       f"to {self.short_at[0]:.2f} mA, {began:.2f} → {now:.2f} mA measured, {self.V0:.2f} → "
                       f"{self.V:.2f} V ({self.readings} readings)")
        elif self.back_at:
            summary = (f"back where it was on target, its current come to sweeping {self.back_at}: {began:.2f} → "
                       f"{now:.2f} mA measured, {self.V0:.2f} → {self.V:.2f} V ({self.readings} readings)")
        elif (self.method in ("walk", "catch") and not self.trims and abs(self.V - self.V0) < 0.5 and not self.panics
              and self.caught is None):  # (caught by its current: not fine, however little its piezo then moved)
            summary = f"the laser itself was fine; piezo {self.V0:.2f} → {self.V:.2f} V"
        elif self.method == "catch" and self.caught is not None:
            v, at = self.caught
            summary = (f"caught the right mode at {at:.2f} mA" + (f", {v:.2f} V" if abs(v - self.V0) >= 1.0 else "")
                       + f" ({self.tries} go{'es' if self.tries != 1 else ''} up and down), walked the piezo "
                       f"{self.V0:.2f} → {self.V:.2f} V, current {began:.2f} → {now:.2f} mA measured "
                       f"({self.readings} readings)")
        elif self.method == "catch" and self.topped is not None:
            a, b = self.topped
            summary = (f"on the right mode: the current to the top end of where it is at its best, {a:.2f} → "
                       f"{b:.2f} mA measured, the piezo {self.V0:.2f} → {self.V:.2f} V (current now {now:.2f} mA, "
                       f"{self.readings} readings)")
        elif self.method in ("walk", "catch"):
            summary = (f"walked the piezo {self.V0:.2f} → {self.V:.2f} V, current {began:.2f} → "
                       f"{now:.2f} mA measured ({self.trims} trim{'s' if self.trims != 1 else ''}, "
                       f"{self.readings} readings)")
        elif self.maps:
            summary = (f"recentered {began:.2f} → {now:.2f} mA measured, {self.V0:.2f} → {self.V:.2f} V"
                       f" ({self.maps} map{'s' if self.maps != 1 else ''}, {self.readings} readings)")
        else:
            summary = f"the laser itself was fine; piezo {self.V0:.2f} → {self.V:.2f} V"
        if self.shifted is not None:
            sh = self.shifted
            summary += ("; " + ("it had hopped again from there" if not sh["held"] else
                                f"it had hopped again from there after {sh['held']:.0f} s")
                        + f", so moved along its mode: {sh['from']:.2f} → {sh['to']:.2f} mA, {sh['v_from']:.2f} → "
                        f"{sh['v_to']:.2f} V, on target")
        if self.fell_back:
            summary = ("the right mode not caught, " + ("mapped instead: " if self.method == "map" else
                                                         "walked the mode it was on instead: ") + summary)
        elif self.parked_room is not None:  # (by the wavemeter alone: where its mode ends, the nearer way)
            summary += f"; parked {self.parked_room:.2f} mA inside its mode"
        if self.panics:
            summary = (f"stopped lasing{f' {self.panics} times' if self.panics > 1 else ''}, lasing again; "
                       + summary)
        if self.cavity and not self.upkeeping:
            summary = "relocked, " + summary
        if self.mode_text:
            summary += f"; {self.mode_text}"
        if self.shg_text:
            summary += f"; {self.shg_text}"
        if self.falc_text:
            summary += f"; {self.falc_text}"
        self.record.update({"i0": round(began, 4), "v0": self.V0, "i": round(self.mA(self.I), 4),
                            "v": self.V, "act": self.final_act, "act_offset": round(self.act_offset, 4),
                            "method": self.method, "panics": self.panics, "summary": summary})
        if self.topped is not None:
            self.record["topped"] = list(self.topped)
        spacing = self.spacing if self.maps else (min(self.hops) if len(self.hops) >= 2 else 0.0)
        spacing = spacing if spacing <= SPACING_MOST else 0.0  # (a map of a laser whose chip's modes decide)
        return Result(self.I, self.V, self.kv if self.kv_measured else 0.0, spacing, self.maps, self.readings, summary,
                      dict(self.learned), self.record, self.lock_e if self.cavity else math.nan)


# --------------------------------------------------------------------- driver
class Runner:
    """Carries out a Recenter's requests through `io` and feeds it the channel's readings.

    io.do(op, done, failed) performs one operation on the laser's controller and calls done(result)
    or failed(exc) afterwards:
      ('set', name, value)   result None
      ('get', names)         result [value, ...], None for a parameter the controller lacks
      ('exec', name, args)   result its output, or the DecopError if the controller refused
    Names are below laserN: unless absolute (ABSOLUTE). Whatever the procedure asks for, the current
    is kept within its window (up to i_top: a panic may go that high; or between it and where the
    recovery began, if that was outside: Recenter.allowed) and ramped in steps of at most STEP_MAX,
    the offset within its window and, with the feedforward on, in steps that move the measured
    current by STEP_MAX at most, and nothing else is written but WRITABLE, a FALC pro's input
    offset within falc_max of where it was, and COMMANDS. After a write, SETTLE readings are
    skipped: the exposure may have straddled it. On failure or cancel, everything written goes
    back where it was (a Set's `restore`; current and offset unless the failure says keep), the
    last written first, but the cavity lock first of all (off: a DLC pro would not have its scan
    switched while its lock was enabled), before current and offset, which go back together in
    small steps; with the seed power watched (a laser that may stop lasing when its current
    drops), slowly where the measured current comes down (HopParams.ramp), and if it was not
    lasing, by way of the top, as a panic would. finished(runner) is called once, when it is over."""

    SETTLE = 1
    REST = (0.03, 0.5)   # s after a sweep's last write before a reading counts as read at rest there: the time
    #                      between two readings (it may be as old as that when it comes), within these
    GAP = 0.2            # s between readings taken for a sweep's pace, before any have been heard
    RATE = (0.02, 5.0)   # mA/s (V/s): the slowest and the fastest a sweep paced by the readings goes
    FIRST = ("dl:lock:lock-enabled",)  # put back before the rest (see above)
    INVALID = 3          # invalid readings in a row passed over before one is handed on
    ACK_TIMEOUT = 5.0    # s
    READ_TIMEOUT = 10.0  # s
    READ_GAP = 2.5       # s (at least) without anything new from the wavemeter: no valid reading, if it can tell why
    CONFIRM_TIMEOUT = 900.0  # s: step by step, nobody answering for this long stops it
    HAND = 0.02          # mA: a keeping's set current read back this far from what it wrote last: set by hand

    def __init__(self, rec: Recenter, io, now: float, timeout: float = 600.0, finished=None, clock=None):
        """clock: () -> s, the time now (the engine's: time.monotonic), asked whenever an answer comes back, so that a
        pause, a wait or a ramp's pace begins when it does; without one its time is that of the last reading or
        tick (a bench's, whose operations take no time)."""
        self.rec, self.io, self.finished, self.clock = rec, io, finished, clock
        self.gen = rec.run()
        self.started = now
        self.deadline = now + timeout
        self.now = now
        self.state = "running"    # running | stopping | restoring | done | failed
        self.result = None
        self.error = ""
        self.restored = False     # on failure: current, offset and all else are back where they were
        self.i_written = rec.I    # what the controller has
        self.v_written = rec.V
        self.prompt = ""          # step by step: what it is waiting to do
        self.journal = {}         # name -> what to put back on failure, in the order first written
        self._unsure = None       # the setting whose first write is on its way: refused, nothing to put back
        self.trouble = []         # what could not be put back
        self._ops = deque()
        self._then = None         # after the ops: 'read', 'advance', 'answer' or 'restored'
        self._waiting = None      # 'ack', 'read', 'wait' or 'confirm'
        self._since = now
        self._until = now
        self._skip = self._invalid = 0
        self._heard = now         # when the last reading (valid or not) came
        self._gaps = deque(maxlen=15)  # s between readings
        self._blind = False       # the wavemeter does not measure the laser for now (blind)
        self._dirty = False       # written since the last reading
        self._written_at = now    # when the last write landed
        self._token = 0
        self._keep = False
        self._sweep = None        # the sweep going on (a dict: _sweep_begin)
        self._lat = 0.0           # s its controller takes over a write, of late (with a clock: else not known, 0)
        self._sent = deque([rec.I], maxlen=60)  # mA: the set current where it began, and as it wrote it of late
        self._send(None)

    @property
    def busy(self) -> bool:
        return self.state in ("running", "stopping", "restoring")

    @property
    def stage(self) -> str:
        return self.rec.stage if self.state == "running" else "putting things back"

    @property
    def asking(self) -> str:
        """Step by step: what it waits for the user to allow, else ''."""
        return self.prompt if self._waiting == "confirm" else ""

    # ------------------------------------------------------------- the procedure
    def _send(self, value):
        try:
            req = self.gen.send(value)
        except StopIteration as stop:
            self.result = stop.value
            self._end("done")
            return
        except Failed as f:
            self._fail(str(f), keep=f.keep)
            return
        except Exception as exc:  # a bug: stop, and put things back
            log.exception("recovery")
            self._fail(f"internal error: {exc}")
            return
        if isinstance(req, Move):
            if req.offset is not None:
                self._offset(float(req.offset))
            if req.current is not None:
                self._ramp(req.current)
            self._then = "read" if req.read else "advance"
            self._next()
        elif isinstance(req, Sweep):
            self._sweep_begin(req)
        elif isinstance(req, Read):
            self._expect_reading()
        elif isinstance(req, Set):
            if req.restore is not None and req.name not in self.journal:
                self.journal[req.name] = req.restore
                self._unsure = req.name
            self._ops.append(("set", req.name, req.value))
            self._then = "advance"
            self._next()
        elif isinstance(req, Get):
            self._ops.append(("get", tuple(req.names)))
            self._then = "answer"
            self._next()
        elif isinstance(req, Exec):
            self._ops.append(("exec", req.name, tuple(req.args)))
            self._then = "answer"
            self._next()
        elif isinstance(req, Wait):
            start = self._written_at if req.after_write else self.now
            self._until = start + max(float(req.seconds), 0.0)
            if self._until <= self.now:
                self._send(None)
                return
            self._waiting = "wait"
        elif isinstance(req, Confirm):
            if not self.rec.p.confirm:
                self._send(True)
                return
            self.prompt = req.text
            self._waiting, self._since = "confirm", self.now
        elif isinstance(req, Think):
            think = getattr(self.io, "think", None)
            if think is None:  # (here and now)
                try:
                    result = req.fn()
                except Exception as exc:  # a bug: stop, and put things back
                    log.exception("recovery")
                    self._fail(f"internal error: {exc}")
                    return
                self._send(result)
                return
            self._token += 1
            tok = self._token
            self._waiting, self._since = "think", self.now
            think(req.fn, lambda result: self._thought(tok, result), lambda exc: self._thought(tok, None, exc))
        else:
            self._fail(f"internal error: unknown request {req!r}")

    def _thought(self, tok: int, result, exc: Exception | None = None):
        """What a Think worked out, or how it failed (a bug: stop, and put things back)."""
        if tok != self._token or self.state != "running" or self._waiting != "think":
            return  # (stopped meanwhile)
        self._told()
        self._waiting = None
        if exc is not None:
            self._fail(f"internal error: {exc}")
        else:
            self._send(result)

    def _ramp(self, target: float, pace: float = 0.0, step: float | None = None):
        """Current from where the last operation leaves it to target, in writes of the Recenter's step_max
        (HopParams.fine; `step`, if given), STEP_MAX at most; with pace, a pause of that many seconds after each
        step down."""
        lo, top = self.rec.allowed(self._ops_offset())
        target = min(max(float(target), lo), top)
        last = self._ops_current()
        step = min(step or self._fine(), STEP_MAX)
        for i in _steps(last, target, step) if abs(target - last) > 1e-9 else [target]:
            self._ops.append(("current", i))
            if pace and i < last:
                self._ops.append(("pause", pace))
            last = i

    def _fine(self) -> float:
        """mA a write of a move: the Recenter's step_max (HopParams.fine); more (STEP_MAX at most) where its
        controller takes so long over a write that a move in such steps would crawl (slower than the fastest a
        sweep goes): as fine as it can be had at that pace. An upkeep's, a keeping's: as they are."""
        r = self.rec
        return r.step_max if r.upkeeping else min(max(r.step_max, self.RATE[1] * self._lat), STEP_MAX)

    def _offset(self, target: float, pace: float = 0.0):
        """Offset from where the last operation leaves it to target: with the feedforward on, in steps that move
        the measured current by STEP_MAX at most; with pace, a pause of that many seconds after each step that
        takes it down."""
        r = self.rec
        ff, last = r.ff, self._ops_offset()
        step = min(r.v_fine * self._fine() / r.step_max, self._fine() / abs(ff) if ff else math.inf)
        far = abs(target - last) > step + 1e-9
        for v in _steps(last, target, step) if far else [target]:
            self._ops.append(("offset", v))
            if pace and ff * (v - last) < 0:
                self._ops.append(("pause", pace))
            last = v

    def _glide(self, current: float, offset: float, pace: float = 0.0, every: bool = False):
        """Current and offset together from where the last operations leave them to (current, offset), in steps
        of at most STEP_MAX each way on the current, measured or set (a step: the offset, then the current, or
        the other way round as Recenter._step has it); with pace, a pause after each step that takes the
        measured current down (every: after each step, whichever way)."""
        r, i0, v0 = self.rec, self._ops_current(), self._ops_offset()
        lo, top = r.allowed(offset)
        current = min(max(float(current), lo), top)
        fine = self._fine()
        n = max(1, math.ceil(max(abs(current - i0) / fine, abs(r.ff * (offset - v0)) / fine,
                                 abs(offset - v0) / (r.v_fine * fine / r.step_max)) - 1e-9))
        for k in range(1, n + 1):
            v, i = v0 + (offset - v0) * k / n, i0 + (current - i0) * k / n
            dv, di = v - self._ops_offset(), i - self._ops_current()
            ops = [("offset", v)] if abs(dv) > 1e-12 else []
            if abs(di) > 1e-12:  # (first, where the piezo takes the measured current the other way: Recenter._step;
                lo, top = r.allowed(self._ops_offset())  # unless that takes it out of its window meanwhile: its edge)
                first = r.ff * dv * di < 0 and lo - 1e-9 <= i <= top + 1e-9
                ops.insert(0 if first else len(ops), ("current", i))
            self._ops.extend(ops)
            if pace and (every or di + r.ff * dv < 0):
                self._ops.append(("pause", pace))

    # ------------------------------------------------------------------ sweeps
    def _gap(self) -> float:
        """s between the wavemeter's readings of the laser, of late (their median; GAP before any were heard)."""
        return _median(self._gaps) if self._gaps else self.GAP

    def _sweep_begin(self, req: Sweep):
        """A Sweep: its way, from where the last write left current and offset, in steps of the Recenter's step_max
        and v_fine at most (and so that the feedforward moves the measured current no more a step), a step every dt
        s; kept within the windows, as any write."""
        r = self.rec
        i0, v0 = self.i_written, self.v_written
        v1 = v0 if req.offset is None else min(max(float(req.offset), r.v_lo), r.v_hi)
        lo, top = r.allowed(v1)
        i1 = i0 if req.current is None else min(max(float(req.current), lo), top)
        di, dv = i1 - i0, v1 - v0
        n = max(1, math.ceil(max(abs(di) / r.step_max, abs(dv) / r.v_fine, abs(r.ff * dv) / r.step_max) - 1e-9))
        span = abs(di) if abs(di) > 1e-12 else abs(dv)
        rate = req.rate if req.rate > 0 else min(max(req.per / self._gap(), self.RATE[0]), self.RATE[1])
        took = 1.25 * self._lat * ((abs(di) > 1e-12) + (abs(dv) > 1e-12))  # s a step's writes take its controller
        if n > 1 and span / rate / n < took:  # (longer than its pace allows: fewer, larger steps, STEP_MAX at most
            least = max(1, math.ceil(max(abs(di), abs(r.ff * dv)) / STEP_MAX - 1e-9))  # a write, so that it keeps it)
            n = min(n, max(least, int(span / rate / took)))
        self._sweep = {"req": req, "samples": [], "i0": i0, "v0": v0, "i1": i1, "v1": v1, "n": n, "k": 0,
                       "t0": self.now, "dt": span / rate / n, "probe": self.now, "stopped": False,
                       "resting": False, "heard": self.now, "silent": False, "tail": False}
        self._sweep_step()

    def _sweep_step(self):
        """The sweep's next step: its parameters read if they are due, then (no sooner than its pace has it) the
        offset and the current written (which first: as _glide has it); over, or stopped: _sweep_end."""
        s, r = self._sweep, self.rec
        req = s["req"]
        if req.silence > 0 and not s["stopped"] and self.now - s["heard"] > req.silence:
            s["stopped"] = s["silent"] = True  # (nothing heard of the laser for too long: no further, unseen)
        if s["stopped"] or s["k"] >= s["n"]:
            if req.names and not s["stopped"] and not s["tail"]:  # (where it ended: read once more, after its time)
                s["tail"] = True
                self._ops.extend([("until", s["t0"] + (s["n"] + 1) * s["dt"]), ("get", tuple(req.names))])
                self._then = "sweep"
                self._next()
                return
            self._sweep_end()
            return
        k = s["k"] = s["k"] + 1
        f = k / s["n"]
        i, v = s["i0"] + (s["i1"] - s["i0"]) * f, s["v0"] + (s["v1"] - s["v0"]) * f
        due = s["t0"] + k * s["dt"]
        late = self.now - due - max(self._gap(), s["dt"])
        if late > 0:  # (held up: on from here at its pace; what a reading's time brings is caught up with, no more)
            s["t0"] += late
            due += late
        self._ops.append(("until", due))
        if req.names and due >= s["probe"]:  # (its parameters: read after the last step has had its time)
            s["probe"] = due + max(req.every, 0.0)
            self._ops.append(("get", tuple(req.names)))
        dv, di = v - self.v_written, i - self.i_written
        ops = [("offset", v)] if abs(dv) > 1e-12 else []
        if abs(di) > 1e-12:
            lo, top = r.allowed(self.v_written)
            first = r.ff * dv * di < 0 and lo - 1e-9 <= i <= top + 1e-9
            ops.insert(0 if first else len(ops), ("current", i))
            if r.keeping is not None:  # (its locks on, the laser in use: its set current as its controller has it,
                ops.insert(0, ("mine",))  # first: someone at it meanwhile is not written over)
        if not ops:  # (nowhere to go: a sweep to where it is)
            s["k"] = s["n"]
            self._ops.clear()
            self._sweep_end()
            return
        self._ops.extend(ops)
        self._then = "sweep"
        self._next()

    def _sweep_seen(self, sample: Sample):
        """A sample on a sweep's way: kept, and its watch asked; True from it stops the ramp where it is (the write
        on its way, if one is, lands first)."""
        s = self._sweep
        s["samples"].append(sample)
        if sample.e is not None and math.isfinite(sample.e):
            s["heard"] = max(s["heard"], sample.t)
        watch = s["req"].watch
        if s["stopped"] or s["resting"] or watch is None:
            return
        try:
            stop = watch(sample)
        except Exception as exc:  # a bug: stop, and put things back
            log.exception("recovery")
            self._fail(f"internal error: {exc}")
            return
        if stop:
            s["stopped"] = True
            self._ops.clear()
            if self._waiting == "pause":  # (between two steps: over now; else once the write on its way has landed)
                self._waiting = None
                self._sweep_end()

    def _sweep_end(self):
        """The ramp is over: one more reading, at rest (unless it was stopped, or none is asked for), then back to
        the procedure."""
        s = self._sweep
        self._then = None
        if s["req"].rest and not s["stopped"]:
            s["resting"] = True
            self._waiting, self._since = "read", self.now
            self._skip = self._invalid = 0
            return
        self._sweep_done()

    def _sweep_done(self):
        s, self._sweep = self._sweep, None
        span = abs(s["i1"] - s["i0"]) or abs(s["v1"] - s["v0"])
        self._send(Swept(s["samples"], self.i_written, self.v_written, s["stopped"], self._gap(), s["silent"],
                         span / s["n"]))

    def wake(self) -> float:
        """When it next wants a tick though no reading comes (a pause's or a wait's end, a sweep's next step): s, as
        its clock has it; inf: not before something else happens."""
        return self._until if self.busy and self._waiting in ("pause", "wait") else math.inf

    def _ops_current(self) -> float:
        for op in reversed(self._ops):
            if op[0] == "current":
                return op[1]
        return self.i_written

    def _ops_offset(self) -> float:
        for op in reversed(self._ops):
            if op[0] == "offset":
                return op[1]
        return self.v_written

    def _refusal(self, op) -> str:
        """Why op must not be done ('' if it may): the last line of defence."""
        r, kind = self.rec, op[0]
        if kind == "current":
            lo, top = r.allowed(self.v_written)
            if lo - 1e-9 <= op[1] <= top + 1e-9 and abs(op[1] - self.i_written) <= STEP_MAX + 1e-9:
                return ""
            return f"refused to set {op[1]:.3f} mA (from {self.i_written:.3f} mA)"
        if kind == "offset":
            if r.v_lo - 1e-9 <= op[1] <= r.v_hi + 1e-9 and abs(r.ff * (op[1] - self.v_written)) <= STEP_MAX + 1e-9:
                return ""
            return f"refused to set the offset to {op[1]:.3f} (from {self.v_written:.3f})"
        if kind == "set":
            name, value = op[1], op[2]
            want = WRITABLE.get(name)
            if want is not None and type(value) is want:  # noqa: E721 (no bools for ints)
                return ""
            if FALC_OFFSET.match(name) and isinstance(value, float):
                was = self.journal.get(name)
                if isinstance(was, (int, float)) and abs(value - was) <= r.p.falc_max + 1e-9:
                    return ""
            return f"refused to set {name} to {value!r}"
        if kind == "exec":
            if COMMANDS.get(op[1]) == len(op[2]):
                return ""
            return f"refused to run {op[1]}"
        return ""

    def _next(self):
        if not self._ops:
            then, self._then = self._then, None
            if then == "sweep":
                self._sweep_step()
            elif then == "read":
                self._expect_reading()
            elif then == "restored":
                self.restored = not self.trouble and not self._keep
                self._end("failed", self.error + ("; could not put back " + ", ".join(self.trouble)
                                                  if self.trouble else ""))
            else:
                self._send(None)
            return
        op = self._ops.popleft()
        if op[0] == "pause":
            self._waiting, self._until = "pause", self.now + op[1]
            return
        if op[0] == "until":  # (a sweep's pace: its next write no sooner than then)
            if self.now < op[1]:
                self._waiting, self._until = "pause", op[1]
                return
            op = self._ops.popleft()
        why = self._refusal(op)
        if why:
            self._ops.clear()
            self._not_written(op)
            if self.state == "running":
                self._fail(why)
            else:
                self._end("failed", f"{self.error}; {why}")
            return
        self._token += 1
        tok = self._token
        self._waiting, self._since = "ack", self.now
        if op[0] == "current":
            wire = ("set", CURRENT, op[1])
        elif op[0] == "offset":
            wire = ("set", OFFSET, op[1])
        elif op[0] == "mine":
            wire = ("get", (CURRENT,))
        else:
            wire = op
        self.io.do(wire, lambda result=None: self._acked(tok, op, result), lambda exc: self._write_failed(tok, op, exc))

    def _not_written(self, op):
        """op was refused (by the controller, or here): if it was the first write of its setting, there is nothing
        to put back (putting it back would write what was refused: a cavity lock turned off that never was)."""
        if op[0] == "set" and op[1] == self._unsure:
            self.journal.pop(op[1], None)
            self._unsure = None

    def _told(self):
        if self.clock is not None:
            self.now = max(self.now, self.clock())

    def wrote(self, current: float) -> bool:
        """A poll of its set current read that: one of this runner's writes of late (or where it began, or the one
        on its way), not a hand's (within half of HAND: a controller may round what it is told)."""
        on_way = [op[1] for op in list(self._ops) if op[0] == "current"]
        return any(abs(current - x) <= 0.5 * self.HAND for x in list(self._sent) + on_way)

    def _acked(self, tok: int, op, result):
        if tok != self._token or not self.busy:
            return
        self._told()
        kind = op[0]
        if kind in ("current", "offset") and self.now > self._since:
            self._lat = self.now - self._since if not self._lat else 0.8 * self._lat + 0.2 * (self.now - self._since)
        if kind == "set" and op[1] == self._unsure:
            self._unsure = None
        if kind == "current":
            self.i_written = op[1]
            self._sent.append(op[1])
        elif kind == "offset":
            self.v_written = op[1]
        if kind in ("current", "offset", "set"):
            self._dirty = True
            self._written_at = self.now
        self._waiting = None
        if kind == "mine" and self.state == "running":  # (a keeping, before its next write: its set current, read)
            v = result[0] if isinstance(result, (list, tuple)) and result else None
            if _num(v) and abs(v - self.i_written) > self.HAND:  # (not as written last: a hand's: left as it is)
                self.i_written = float(v)
                self._fail("its current was set by hand meanwhile", keep=True)
                return
        if self._sweep is not None and kind == "get" and self.state == "running":  # (read on a sweep's way)
            self._sweep_seen(Sample(self.now, self.i_written, self.v_written, values=result))
            if self.state != "running":  # (its watch failed: things are being put back)
                return
        if self.state == "stopping":  # the operation on its way has landed: now put things back
            self._restore()
        elif self._then == "answer" and not self._ops:
            self._then = None
            self._send(result)
        else:
            self._next()

    def _write_failed(self, tok: int, op, exc: Exception):
        if tok != self._token or not self.busy:
            return
        self._told()
        self._waiting = None
        if self.state == "restoring":
            if op[0] == "set":  # one setting could not be put back: say so (and why), put back the rest
                why = re.sub(r"^set \S+: ", "", str(exc).strip())  # (the name is said already)
                self.trouble.append(f"{op[1]} ({why or type(exc).__name__})")
                self._next()
                return
            self._ops.clear()
            self._end("failed", f"{self.error}; could not put it back: {exc}")
        elif isinstance(exc, OSError):  # the connection is gone: nothing more to be done
            self._ops.clear()
            self.gen.close()
            self._end("failed", f"controller: {exc}" if self.state == "running" else self.error)
        elif self.state == "stopping":
            self._ops.clear()
            self._not_written(op)
            self._restore()
        else:  # the controller refused something: put things back (not that, which it did not take)
            self._ops.clear()
            self._not_written(op)
            self._fail(f"controller: {exc}")

    def _expect_reading(self):
        self._waiting, self._since = "read", self.now
        self._skip = self.SETTLE if self._dirty else 0
        self._invalid = 0

    # ------------------------------------------------------------------ inputs
    def on_reading(self, t: float, e: float, q: float | None = None):
        """A reading of the laser: e MHz from its target (NaN: no valid one); q: what is left of its fringes on the
        wavemeter (keep.Fringes), if that is watched."""
        self.now = max(self.now, t)
        if t > self._heard:
            self._gaps.append(t - self._heard)
        self._heard = max(self._heard, t)
        self.rec.fringes = q
        sweep = self._sweep
        if sweep is not None and not sweep["resting"] and self.state == "running":  # (on a sweep's way: as it comes)
            self._sweep_seen(Sample(t, self.i_written, self.v_written, e, q=q))
        elif self._waiting == "read":
            if self._skip > 0:
                self._skip -= 1
                return
            if sweep is not None and t < self._written_at + min(max(self._gap(), self.REST[0]), self.REST[1]):
                return  # (a sweep just over: this one may have been read before it was there)
            if not math.isfinite(e) and self._invalid < self.INVALID:
                self._invalid += 1
                return
            self._read(t, e)
        self.tick(t)

    def _read(self, t: float, e: float):
        """The reading waited for (e NaN: none to be had): to the procedure, or the last of a sweep's, at rest."""
        self._waiting, self._dirty = None, False
        if self._sweep is not None:
            self._sweep["samples"].append(Sample(t, self.i_written, self.v_written, e, rest=True))
            self._sweep_done()
        else:
            self._send((t, e))

    def tick(self, now: float):
        self.now = max(self.now, now)
        if not self.busy:
            return
        now = self.now
        if self._waiting == "ack" and now - self._since > self.ACK_TIMEOUT:
            self._write_failed(self._token, ("ack",), TimeoutError("no answer"))
        elif self._waiting == "pause" and now >= self._until:
            self._waiting = None
            self._next()
        elif self.state == "running" and self._waiting == "confirm":
            if now - self._since > self.CONFIRM_TIMEOUT:
                self._fail("nobody said go on")
        elif self.state == "running" and self._waiting == "read" and self._blind:
            pass  # (no reading to be had for now: waited for until there is, see blind)
        elif self.state == "running" and self._waiting == "read" and self.rec.tells_lasing() and \
                now - max(self._since, self._heard) > self._quiet():
            # nothing new from the wavemeter (a laser that does not lase gives it no signal, the same each time,
            # which is not passed on): handed on as no valid reading, for the procedure to ask whether it lases
            self._read(now, math.nan)
        elif self.state == "running" and self._waiting == "read" and now - self._since > self.READ_TIMEOUT:
            self._fail("no valid readings")
        elif self.state == "running" and now > self.deadline:
            self._fail("it took too long")
        elif self.state == "running" and self._waiting == "wait" and now >= self._until:
            self._waiting = None
            self._send(None)

    def _quiet(self) -> float:
        """s without anything new from the wavemeter that means it has nothing to say: READ_GAP, or four of its
        usual intervals between readings of this laser."""
        return max(self.READ_GAP, 4 * _median(self._gaps) if self._gaps else 0.0)

    def blind(self, on: bool):
        """The wavemeter does not measure the laser for now (on: its channel was switched off, and is being
        switched on again) or does again: a reading waited for meanwhile is waited for until it does, and its
        silence until then means nothing (not that it stopped lasing)."""
        if self._blind and not on:
            self._since = self._heard = self.now
        self._blind = on

    def confirm(self):
        """Step by step: the user says go on."""
        if self.state == "running" and self._waiting == "confirm":
            self._told()
            self.deadline += self.now - self._since  # waiting for the user does not count
            self._waiting, self.prompt = None, ""
            self._send(True)

    def cancel(self, why: str = "cancelled", keep: bool = False):
        """Stop, and put things back (keep: but current and offset, which stay where they are)."""
        if self.state == "running":
            self._fail(why, keep=keep)

    # -------------------------------------------------------------------- ends
    def _fail(self, why: str, keep: bool = False):
        self.gen.close()
        self.error, self._keep = why, keep
        self.prompt = ""
        self._ops.clear()
        self._sweep = None
        if self._waiting == "pause":  # (between a sweep's steps, a ramp's: nothing on its way)
            self._waiting = None
        if self._waiting == "ack":  # let the operation on its way land first, so the ramp back starts from it
            self.state = "stopping"
            return
        self._restore()

    def _restore(self):
        self.state = "restoring"
        self._waiting = None
        for name, value in sorted(reversed(list(self.journal.items())), key=lambda kv: kv[0] not in self.FIRST):
            self._ops.append(("set", name, value))
        if not self._keep:
            r = self.rec
            pace = r.step_max / max(r.p.ramp, 0.01) if r.seed_name else 0.0
            if r.lasing is False:  # not lasing: by way of the top, as a panic would (at once: STEP_MAX a write)
                self._ramp(min(r.nominal + r.p.jump_max, r.i_top), step=STEP_MAX)
                self._ops.append(("pause", 1.0))
            if abs(self._ops_offset() - r.V0) > 1e-9 or abs(self._ops_current() - r.I0) > 1e-9:
                if r.back_pace > 0:  # (a keeping: its locks are on: back as slowly as it came, so that they follow)
                    self._glide(r.I0, r.V0, r.back_pace, every=True)
                else:
                    self._glide(r.I0, r.V0, pace)
        if not self._ops:
            self.restored = not self._keep
            self._end("failed")
            return
        self._then = "restored"
        self._next()

    def _end(self, state: str, error: str | None = None):
        self.state = state
        if error is not None:
            self.error = error
        self._waiting = None
        if self.finished is not None:
            done, self.finished = self.finished, None
            done(self)


# ---------------------------------------------------------------------- guard
class Guard:
    """Decides that a laser has hopped: it was on target (within tolerance) for SETTLED
    readings, then is off by more than the tolerance for `grace` seconds and two readings; or
    at once, without the wait, where the readings leave no doubt: QUICK of them in a row as far
    off as a mode is from the next (`jump`), all in one place (within SAME of each other): no
    glitch of the wavemeter's does that, and no lock comes back from there by itself.

    For a laser locked to a cavity by its DLC pro, `track` follows the wavemeter's slow drift
    while the laser is on target, so the target moves with the wavemeter's frame."""

    SETTLED = 5
    TRACK_S = 600.0
    QUICK = 3      # readings in a row, a mode off and in one place, that are a hop without the grace
    SAME = 50.0    # MHz: ...within this of each other

    def __init__(self):
        self.recent = deque()  # start times of recent recoveries
        self.track = 0.0       # MHz
        self.reset()

    def reset(self):
        self.on_target = 0
        self.armed = False
        self.off_since = None
        self.off_count = 0
        self.off_last = deque(maxlen=self.QUICK)  # MHz: its last readings off target, in a row
        self.quick = False     # the hop it last said was by those (not waited out: was it a hand? the engine asks)
        self._t = None

    def update(self, t: float, e: float, tol: float, grace: float, track: bool = False, jump: float = 0.0) -> bool:
        """One reading, e = deviation from the target in MHz (before tracking). True: a hop. jump: MHz; as far off
        as that, QUICK readings in a row in one place are a hop at once (0: only after the grace)."""
        if not math.isfinite(e):
            return False
        dt = 0.0 if self._t is None else max(t - self._t, 0.0)
        self._t = t
        e -= self.track
        if abs(e) <= tol:
            self.on_target += 1
            self.off_since, self.off_count = None, 0
            self.off_last.clear()
            if self.on_target >= self.SETTLED:
                self.armed = True
                if track:
                    self.track += e * min(dt / self.TRACK_S, 1.0)
            return False
        self.on_target = 0
        if not self.armed:
            return False
        if self.off_since is None:
            self.off_since = t
        self.off_count += 1
        self.off_last.append(e)
        if self.off_count >= 2 and t - self.off_since >= grace:
            self.quick = False
            return True
        self.quick = (jump > 0 and len(self.off_last) >= self.QUICK and min(abs(x) for x in self.off_last) >= jump
                      and max(self.off_last) - min(self.off_last) <= self.SAME)
        return self.quick

    def pause(self):
        """No readings for a while (its channel switched off): the next is not taken for a long step in time.
        Armed, it stays armed: a laser off target when they come back has hopped."""
        self._t = None

    def allow(self, now: float, per_hour: int) -> bool:
        while self.recent and now - self.recent[0] > 3600.0:
            self.recent.popleft()
        if len(self.recent) >= per_hour:
            return False
        self.recent.append(now)
        return True


class Stays:
    """Where a laser's recoveries left it of late, and how long it stayed on its mode there.

    Back on its right mode and on target, a laser is left as it is (gently): its current is not stepped to see how
    far its hops are. So what tells whether a place holds is how long it stays there, and that is kept here: a place
    it hopped from again within HELD_S of being left there did not hold, and the next recovery does not leave it
    there again (Recenter.shift_off: its current moved along its mode, its piezo keeping it on target, to the place
    next() says). The one it does stay at for HELD_S held: what was kept of where it does not hold is forgotten (a
    hop after that is another matter: a drift, not a place that never held).

    A place is where on its mode it sits: its set current, less what its piezo moves it by on the way (soft mA/V: the
    part of its feedforward this program does, the DLC pro not: Recenter.ff_soft), so that its piezo following a
    drift, its current along with it, leaves it where it was. Kept as (set current, piezo voltage): what the piezo's
    part is, the recovery that asks knows."""

    HELD_S = 600.0   # s on target after a recovery: it held there
    NEAR = 0.5       # of a step: nearer than this, two places are one (a place tried is not tried again)
    FAR = 4.0        # steps: no further than this from the first place that did not hold
    MOST = 12        # places kept, the latest

    def __init__(self):
        self.gone = []    # [set mA, V, s it stayed] where it did not hold, the oldest first (0 s: it hopped on the
        #                   way there, moved along its mode)
        self.at = None    # (set mA, V, monotonic s) where its last recovery left it, and when (None: no telling)
        self.lean = None  # mA: that place, from the first that did not hold, if it was moved there (learned, once
        #                   it has held: HopParams.lean)

    def settled(self, now: float, i: float, v: float, lean: float | None = None):
        """A recovery left it at (i set mA, v V), on target."""
        self.at, self.lean = (i, v, now), lean

    def away(self):
        """Where it is now is not where a recovery left it (one that failed, a hand at it): no stay to time."""
        self.at = self.lean = None

    def left(self, now: float, where=None):
        """It hopped (a recovery begins): how long it had stayed where its last recovery left it (s; None: no
        telling). Less than HELD_S: kept as a place that did not hold, as (set mA, V) `where` if that is given
        (where it was when it hopped: its lock may have moved it since), else where it was left."""
        if self.at is None:
            return None
        i, v, t = self.at
        self.at, self.lean = None, None
        held = now - t
        if held >= self.HELD_S:
            self.gone.clear()
            return held
        i, v = where if where is not None else (i, v)
        self.gone = (self.gone + [[i, v, max(held, 1e-3)]])[-self.MOST:]  # (0: where it hopped on the way, edge)
        return held

    def edge(self, i: float, v: float):
        """Moved along its mode, it hopped at (i set mA, v V): no place to be either."""
        self.gone = (self.gone + [[i, v, 0.0]])[-self.MOST:]

    def held(self, now: float):
        """Asked while it runs as it should: once it has stayed HELD_S where it was left, that place held: what was
        kept of where it does not is forgotten, and how far it was moved to get there returned (mA, once; None: not
        yet, not moved, or said already)."""
        if self.at is None or now - self.at[2] < self.HELD_S or not (self.gone or self.lean is not None):
            return None
        lean, self.lean = self.lean, None
        self.gone.clear()
        return lean

    def places(self, soft: float, step: float) -> list:
        """[(place mA, s it stayed)]: where it did not hold, those nearer each other than half of NEAR taken as one
        (the shortest of its stays: a place is as good as its worst), in the order it was last at them."""
        out = []
        for i, v, held in self.gone:
            u = i - soft * v
            for k, (x, h) in enumerate(out):
                if abs(u - x) < 0.5 * self.NEAR * step:
                    u, held = x, min(h, held)
                    del out[k]
                    break
            out.append((u, held))
        return out

    def stayed(self, here: float, soft: float, step: float):
        """s it stayed at the place it did not hold nearest `here` (None: none within NEAR)."""
        near = [(abs(u - here), h) for u, h in self.places(soft, step) if abs(u - here) < self.NEAR * step]
        return min(near)[1] if near else None

    def first(self, soft: float) -> float:
        """The place it first did not hold (the one its moves since are counted from)."""
        return self.gone[0][0] - soft * self.gone[0][1]

    def next(self, here: float, soft: float, step: float, way: int, lo: float, hi: float, first: float = 0.0):
        """The place to move it to from `here` (where a recovery has it on target now), or None: left where it is
        (nowhere it did not hold is within NEAR of here: somewhere new as it is; or nothing left to try).

        Where it stayed longest is the best yet, and the next is looked for from there: a side of it where nothing
        was tried, a step (HopParams.step) beyond; both sides tried, half way to the nearer place on the side where
        that one stayed longer. So it goes on the way its stays get longer, turns round where they get shorter, and
        halves its step between two places that did not hold with a better one between them. With one place only,
        there is nothing to compare: `first` if it has one (the move that found a place that held the last time:
        HopParams.lean), else a step the way `way` (-1 down, +1 up: Recenter.shift_way), and the other way if that
        does not fit. Within lo … hi (its window), FAR steps of the first place at most, and never within NEAR of a
        place it did not hold. Nothing fits: back to the best of them, if it is not there."""
        pl = self.places(soft, step)
        if not pl or all(abs(here - u) >= self.NEAR * step for u, _ in pl):
            return None
        u0 = self.first(soft)
        bu, bh = max(reversed(pl), key=lambda g: g[1])  # (of equals, the latest)
        if len(pl) == 1:
            d = first if abs(first) >= self.NEAR * step else way * step
            d = math.copysign(min(abs(d), self.FAR * step), d)
            cands = [bu + d, bu - math.copysign(step, d)]
        else:
            sides = []
            for side in (-1, 1):
                others = [(u, h) for u, h in pl if (u - bu) * side > 0]
                if not others:
                    sides.append((math.inf, side == way, bu + side * step))
                    continue
                nu, nh = min(others, key=lambda g: abs(g[0] - bu))
                sides.append((nh, side == way, 0.5 * (bu + nu)))
            cands = [u for _, _, u in sorted(sides, key=lambda s: (-s[0], not s[1]))]
        for u in cands:
            u = min(max(u, lo), hi)
            if (abs(u - u0) <= self.FAR * step + 1e-9
                    and all(abs(u - x) >= self.NEAR * step - 1e-9 for x, _ in pl)):
                return u
        return bu if abs(here - bu) >= self.NEAR * step and lo <= bu <= hi else None
