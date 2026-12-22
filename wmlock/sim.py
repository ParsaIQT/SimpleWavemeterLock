"""Simulation: a fake multichannel wavemeter and fake DLC pro controllers.

Used by `python -m wmlock --sim` and by the tests. The fake controllers speak
the DeCoP command line over TCP and answer UDP discovery on 127.0.0.1, so the
whole stack (discovery, protocol, lock, reference, mode-hop recovery) runs for
real. Each laser is an external-cavity diode laser (ECDL) whose mode and
frequency follow the scan offset and diode current of its fake controller,
optionally locked to a reference cavity by a simulated DLC pro lock; the
simulated wavemeter adds a slow common error and noise on top.
"""
from __future__ import annotations

import base64
import math
import random
import re
import socket
import threading
import time
from array import array

from . import dac as daclib
from .dlcpro import CURRENT_SET, DISCOVERY_PORT, OUT_CC, OUT_PC, PIEZO_SET, SCAN_OFFSET, SCAN_OUT
from .wavemeter import C_NM_THZ, Found, Source


def _decop(value) -> str:
    if callable(value):
        value = value()
    if isinstance(value, bool):
        return "#t" if value else "#f"
    if isinstance(value, float):
        return f"{value:.6f}"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, bytes):
        return "&" + base64.b64encode(value).decode()
    if isinstance(value, tuple):
        return "(" + " ".join(_decop(v) for v in value) + ")"
    return value  # strings are stored quoted


class FakeDLCPro:
    """DeCoP command-line server with a handful of parameters (floats, ints, booleans, strings,
    binary data, tuples; a callable is asked for the value on every read) and commands.

    on_set[param](value) is called after a write; commands[name](*args) runs (exec 'name ...)
    and returns its output, or raises CommandError.

    A laser's measured current (current-act) is its set current plus current-offset, plus the
    feedforward from the piezo (feedforward-factor mA/V times the scan offset less its config's
    "ff_from", 0 V unless given, when enabled; "ff_from" None: nothing, as a DL pro moved by its
    scan's offset, its scan off, has it: its feedforward follows the scan alone), plus a fixed bias
    (its config's "act_offset", mA): set and measured current differ, as they do. With "ff_sets" in its
    config the feedforward moves the set current itself instead (current-set is rewritten by factor
    times the volts its piezo's set value moved, up to current-clip) and adds nothing on top: a set
    current written is the current it runs at, until the piezo moves; switched off, nothing steps. So
    the lab's 739 nm TA-SHG pro has it, its scan off.

    Its scan generator drives the piezo (scan:output-channel 50), or with "scan_out" in its config
    something else: 51 the current. The scan's offset is then that output's set value (the current,
    in mA, within current-clip), and the piezo is set by dl:pc:voltage-set, as by hand; whatever
    else is set (current-set, voltage-set while the scan drives the piezo) is kept but drives
    nothing. Switched to another output, the scan's offset takes that output's value: nothing
    jumps.

    Its temperature controller: dl:tc:temp-act follows dl:tc:temp-set (its config's "temp", °C) with
    a time constant of temp_tau s on `clock` (as a TEC would, roughly), within its limits (a write
    outside them is refused); the piezo's limits are dl:pc:voltage-min and -max.

    external[n]: () -> (V, mA) that something outside adds to laser n's piezo voltage and current through
    its controller's inputs (an SLS PLL's outputs, simsls.py): in what it runs at (piezo(), current_act(),
    voltage-act), not in what is set."""

    _REF = re.compile(r"\(param-ref '([\w:-]+)\)$")
    _SET = re.compile(r"\(param-set! '([\w:-]+) (\S+)\)$")
    _EXEC = re.compile(r"\(exec '([\w:-]+)((?: +\S+)*)\)$")

    def __init__(self, serial, label, lasers, host="127.0.0.1", port=0, eol="\r\n", echo=False, serve=True,
                 clock=time.monotonic, temp_tau=4.0):
        """serve=False: no TCP server, only execute() (for synchronous tests)."""
        self.serial, self.label, self.host = serial, label, host
        self.eol, self.echo = eol, echo
        self.clock, self.temp_tau = clock, temp_tau
        self._temp = {}  # laser -> (temp-act, when, temp-set then): its temperature, as last worked out...
        self._temp_lock = threading.Lock()  # ...under this (alone: a laser asks for it holding its own lock)
        self.params = {
            "system-type": '"DLCpro"', "serial-number": f'"{serial}"',
            "system-label": f'"{label}"', "fw-ver": '"3.3.3"',
        }
        for n, d in lasers.items():
            p = f"laser{n}:"
            out = int(d.get("scan_out", OUT_PC))
            self.params.update({
                p + "product-name": f'"{d.get("product", "DL pro")}"', p + "type": '"DL pro"',
                p + "label": f'"{d.get("label", "")}"', p + "scan:unit": '"mA"' if out == OUT_CC else '"V"',
                p + "scan:enabled": bool(d.get("scan", False)), p + SCAN_OUT: out,
                p + SCAN_OFFSET: float(d.get("current", 150.0) if out == OUT_CC else d.get("offset", 70.0)),
                p + "scan:amplitude": float(d.get("amplitude", 2.5)), p + "scan:frequency": 20.0,
                p + "emission": True,
                p + PIEZO_SET: float(d.get("offset", 70.0)),
                p + "dl:pc:voltage-act": lambda n=n: self.piezo(n),
                p + "dl:cc:current-set": float(d.get("current", 150.0)),
                p + "dl:cc:current-act": lambda n=n: self.current_act(n),
                p + "dl:cc:current-offset": 0.0,
                p + "dl:cc:feedforward-enabled": bool(d.get("feedforward", 0.0)),
                p + "dl:cc:feedforward-factor": float(d.get("feedforward", 0.0)),
                p + "dl:cc:current-clip": float(d.get("clip", 200.0)),
                p + "dl:lock:lock-enabled": bool(d.get("locked", False)),
                p + "dl:lock:state-txt": '"off"',
                p + "dl:pc:voltage-min": float(d.get("pc_min", 0.0)),
                p + "dl:pc:voltage-max": float(d.get("pc_max", 140.0)),
                p + "dl:tc:temp-set": float(d.get("temp", 20.0)),
                p + "dl:tc:temp-act": lambda n=n: self.temp_act(n),
                p + "dl:tc:limits:temp-min": float(d.get("temp_min", 15.0)),
                p + "dl:tc:limits:temp-max": float(d.get("temp_max", 35.0)),
            })
        self.bias = {n: float(d.get("act_offset", 0.0)) for n, d in lasers.items()}
        self.external = {}  # laser -> () -> (V, mA) added to its piezo and current from outside
        self.ff_from = {n: d.get("ff_from", 0.0) for n, d in lasers.items()}  # V (None: it adds nothing at rest)
        self.ff_sets = {n: bool(d.get("ff_sets", False)) for n, d in lasers.items()}  # it moves the set current itself
        self.sets = 0
        self.log = []  # every accepted write: (parameter, value); every command: (name, args)
        self._drove = {}  # laser -> (piezo, current) when its scan was last switched to another output
        self._was_temp = {}  # laser -> its temperature set before the first write (where it had settled)
        self.on_set = {f"laser{n}:{SCAN_OUT}": lambda out, n=n: self._scan_moved(n) for n in lasers}
        self.on_set.update({f"laser{n}:dl:tc:temp-set": lambda t, n=n: self._temp_moved(n) for n in lasers})
        self.commands = {}
        self.busy_checks = []  # (kind 'get' | 'set' | 'exec', name) -> True: refused now as busy (decop -1032)
        self.mutex = threading.RLock()  # held while a command line is executed
        self._conns = []
        self._closed = False
        self._srv, self.port = None, 0
        if serve:
            self._srv = socket.create_server((host, port))
            self._srv.settimeout(0.2)
            self.port = self._srv.getsockname()[1]
            threading.Thread(target=self._serve, daemon=True).start()

    @property
    def key(self) -> str:
        return f"{self.host}:{self.port}"

    def drives(self, n: int) -> tuple:
        """(piezo, current): the parameters that set laser n's piezo voltage and current, by what its scan drives."""
        out = self.params[f"laser{n}:{SCAN_OUT}"]
        return (SCAN_OFFSET if out == OUT_PC else PIEZO_SET), (SCAN_OFFSET if out == OUT_CC else CURRENT_SET)

    def offset(self, n: int) -> float:
        """Its piezo voltage as set (V): the scan's offset, as a rule."""
        return self.params[f"laser{n}:{self.drives(n)[0]}"]

    def piezo(self, n: int) -> float:
        """Its piezo voltage (V): as set, plus what comes in from outside (external)."""
        ext = self.external.get(n)
        return self.offset(n) + (ext()[0] if ext is not None else 0.0)

    def current(self, n: int) -> float:
        """Its set current (mA)."""
        return self.params[f"laser{n}:{self.drives(n)[1]}"]

    def current_act(self, n: int) -> float:
        """The diode current, as measured: what the laser runs at."""
        ext = self.external.get(n)
        return self.current_own(n) + (ext()[1] if ext is not None else 0.0)

    def current_own(self, n: int) -> float:
        """The diode current as this controller sets it (without what comes in from outside)."""
        p, d = f"laser{n}:", self.params
        i = self.current(n) + d[p + "dl:cc:current-offset"] + self.bias.get(n, 0.0)
        ref = self.ff_from.get(n, 0.0)
        if d[p + "dl:cc:feedforward-enabled"] and ref is not None and not self.ff_sets.get(n):
            i += d[p + "dl:cc:feedforward-factor"] * (self.offset(n) - ref)
        return i

    def _ff_moves(self, n: int, volts: float):
        """Its piezo's set value moved by `volts`: its feedforward (ff_sets) moves its set current with it."""
        p, d = f"laser{n}:", self.params
        if self.ff_sets.get(n) and d[p + "dl:cc:feedforward-enabled"]:
            name = p + self.drives(n)[1]
            d[name] = min(max(d[name] + d[p + "dl:cc:feedforward-factor"] * volts, 0.0), d[p + "dl:cc:current-clip"])

    def temp_act(self, n: int) -> float:
        """°C: its temperature as measured, settling towards the set one."""
        p = f"laser{n}:dl:tc:temp-set"
        with self._temp_lock:
            now = self.clock()
            act, t, aim = self._temp.get(n, (self.params[p], now, self.params[p]))
            act = aim + (act - aim) * math.exp(-max(now - t, 0.0) / self.temp_tau)
            self._temp[n] = (act, now, aim)
            return act

    def _temp_moved(self, n: int):
        """Its temperature set anew: settling towards that from now on."""
        p = f"laser{n}:dl:tc:temp-set"
        with self._temp_lock:
            now = self.clock()
            if n in self._temp:
                act, t, aim = self._temp[n]
                act = aim + (act - aim) * math.exp(-max(now - t, 0.0) / self.temp_tau)
            else:  # (never read: it had settled where it was, kept in _was_temp)
                act = self._was_temp.get(n, self.params[p])
            self._temp[n] = (act, now, self.params[p])

    def _scan_moved(self, n: int):
        """Its scan was switched to another output: its offset takes that output's value, and the one it left keeps its
        own (nothing jumps)."""
        p, d = f"laser{n}:", self.params
        was_v, was_i = self._drove[n]
        out = d[p + SCAN_OUT]
        d[p + PIEZO_SET], d[p + CURRENT_SET] = was_v, was_i
        d[p + SCAN_OFFSET] = was_i if out == OUT_CC else was_v if out == OUT_PC else d[p + SCAN_OFFSET]
        d[p + "scan:unit"] = '"mA"' if out == OUT_CC else '"V"'

    def written(self, param: str) -> list:
        """Values written to `param`, oldest first."""
        return [v for p, v in self.log if p == param]

    def discovery_reply(self) -> bytes:
        return (f'("{self.serial}" "DLCpro" "3.3.3" "00:00:00:00:00:00" "" "{self.label}" 0 '
                f'"{self.host}" {self.port} 0)').encode()

    def drop_connections(self):
        for c in self._conns:
            try:
                c.shutdown(socket.SHUT_RDWR)
                c.close()
            except OSError:
                pass
        self._conns.clear()

    def close(self):
        self._closed = True
        if self._srv is not None:
            self._srv.close()
        self.drop_connections()

    def _serve(self):
        while not self._closed:
            try:
                conn, _ = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            conn.settimeout(None)
            self._conns.append(conn)
            threading.Thread(target=self._client, args=(conn,), daemon=True).start()

    def _client(self, conn):
        prompt = (self.eol + "> ").encode()
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.sendall(b"DeCoF Command Line" + prompt)
            buf = b""
            while True:
                data = conn.recv(4096)
                if not data:
                    return
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    cmd = line.decode().strip()
                    reply = self.execute(cmd)
                    if self.echo:
                        reply = cmd + self.eol + reply
                    conn.sendall(reply.encode() + prompt)
        except OSError:
            return
        finally:
            conn.close()

    def execute(self, cmd: str) -> str:
        with self.mutex:
            return self._execute(cmd)

    def _busy(self, kind: str, name: str) -> bool:
        return any(check(kind, name) for check in self.busy_checks)

    def _execute(self, cmd: str) -> str:
        m = self._REF.match(cmd)
        if m:
            if self._busy("get", m.group(1)):
                return "Error: -1032 data acquisition busy"
            v = self.params.get(m.group(1))
            if v is None:
                return f"Error: -14 unknown parameter '{m.group(1)}'"
            try:
                return _decop(v)
            except CommandError as e:
                return f"Error: {e}"
        m = self._SET.match(cmd)
        if m:
            name, value = m.groups()
            if self._busy("set", name):
                return "Error: -1032 data acquisition busy"
            old = self.params.get(name)
            if callable(old):
                return f"Error: -14 cannot set '{name}'"
            if isinstance(old, bool):
                if value not in ("#t", "#f"):
                    return "-3"
                new = value == "#t"
            elif isinstance(old, (float, int)):
                try:
                    new = float(value) if isinstance(old, float) else int(value)
                except ValueError:
                    return "-3"
            else:
                return f"Error: -14 cannot set '{name}'"
            head, _, rest = name.partition(":")
            n = int(head[5:]) if head.startswith("laser") and head[5:].isdigit() else None
            if n is not None and f"{head}:{SCAN_OUT}" in self.params:
                if rest == self.drives(n)[1] and new > self.params[f"{head}:dl:cc:current-clip"]:
                    return "Error: -21 above current-clip"
                if rest == SCAN_OUT:  # (where the outputs were, for _scan_moved)
                    self._drove[n] = (self.offset(n), self.current(n))
                if rest == "dl:tc:temp-set":
                    if not self.params[f"{head}:dl:tc:limits:temp-min"] <= new <= \
                            self.params[f"{head}:dl:tc:limits:temp-max"]:
                        return "Error: -21 out of range"
                    if n not in self._temp:
                        self._was_temp[n] = old
                if rest == self.drives(n)[0]:
                    self._ff_moves(n, new - old)
            self.params[name] = new
            hook = self.on_set.get(name)
            if hook is not None:
                try:
                    hook(new)
                except CommandError as e:
                    self.params[name] = old
                    return f"Error: {e}"
            self.sets += 1
            self.log.append((name, new))
            return "0"
        m = self._EXEC.match(cmd)
        if m:
            name, args = m.group(1), [_parse_arg(a) for a in m.group(2).split()]
            if self._busy("exec", name):
                return "Error: -1032 data acquisition busy"
            fn = self.commands.get(name)
            if fn is None:
                return f"Error: -1 unknown command '{name}'"
            self.log.append((name, tuple(args)))
            try:
                return fn(*args)
            except CommandError as e:
                return f"Error: {e}"
            except TypeError:
                return "Error: -3 wrong arguments"
        return "Error: -1 unknown command"


class CommandError(Exception):
    """A fake controller refuses a command, e.g. CommandError('-7 lockpoint not found')."""


def _parse_arg(text: str):
    if text in ("#t", "#f"):
        return text == "#t"
    if len(text) >= 2 and text[0] == text[-1] == '"':
        return text[1:-1]
    try:
        return int(text)
    except ValueError:
        return float(text)


class FakeDiscovery(threading.Thread):
    """Answers 'whoareyou?' like real controllers do."""

    def __init__(self, devices, port=DISCOVERY_PORT, host="127.0.0.1"):
        super().__init__(daemon=True, name="fake discovery")
        self.devices = devices
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, port))
        self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]
        self._closed = False
        self.start()

    def run(self):
        while not self._closed:
            try:
                data, addr = self.sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                return
            if data.strip() == b"whoareyou?":
                for d in self.devices:
                    self.sock.sendto(d.discovery_reply(), addr)

    def close(self):
        self._closed = True
        self.sock.close()


class SimWavemeter:
    """The wavemeter's own error: a slow relative drift common to all channels, plus noise.

    drift: optional function of time giving the relative error (for tests)."""

    def __init__(self, amplitude=1.5e-8, period=1800.0, walk=2e-11, noise=0.3, drift=None):
        self.amplitude, self.period = amplitude, period  # relative error, s
        self.walk_rate, self.noise = walk, noise          # per sqrt(s); MHz rms per reading
        self.drift = drift
        self.walk = 0.0
        self.t = time.monotonic()
        self.phase = random.uniform(0, 2 * math.pi)

    def jump(self, relative: float):
        """A sudden step of the wavemeter's error (e.g. its own recalibration)."""
        self.walk += relative

    def epsilon(self, now: float) -> float:
        if self.drift is not None:
            return self.drift(now) + self.walk
        dt, self.t = max(now - self.t, 0.0), now
        self.walk += random.gauss(0.0, self.walk_rate * math.sqrt(dt))
        return self.amplitude * math.sin(2 * math.pi * now / self.period + self.phase) + self.walk

    def read(self, f: float, now: float) -> float:
        return f * (1.0 + self.epsilon(now)) + random.gauss(0.0, self.noise) * 1e-6


class ECDL:
    """An external-cavity diode laser (a DL pro): which external-cavity mode lases, and where.

    Offsets in GHz from f0, at scan offset (piezo) V, diode current I (mA) and temperature T (K):
        mode m      f_m   = m*fsr + kv*(V - v0) + ki*(I - i0) + kt*T
        selection   f_sel =         ksv*(V - v0) + ksi*(I - i0) + kst*T + shift
    The selection filter is the grating together with the diode chip's own modes; the current
    moves it fast (chip modes) and the mode slowly, the piezo the other way round. The lasing
    mode keeps lasing while its misalignment f_m - f_sel stays within fsr/2 + hysteresis either
    way (more one way than the other with `skew`), then the laser hops to the best aligned mode:
    sweeping up, it hops onto a mode later than it hops off it sweeping down, and in between
    either mode can lase, whichever it was on. Shortly before it hops off (`multimode`, and no
    more than 0.15 fsr more) it runs on two modes at once and the wavemeter reads noise,
    sometimes nonsense. With the defaults a mode is alone over 2.7 mA of current (it holds over
    3.4 mA) and 70 V of piezo, and starts out centered.

    With i_stop set, it stops lasing altogether when the current drops below i_stop, and starts
    again only once the current is above i_start (above where it normally runs): setting the
    current back is not enough (with dark_v, far enough up the piezo both take more current). Not
    lasing, it gives the wavemeter nothing to read and a cavity nothing to resonate with; the TA
    gets hardly any seed (power()), or with `ase` that fraction of its lasing power as broadband
    light (an AR-coated chip without its feedback), which its seed photodiode cannot tell from
    lasing. Warmer, it needs more current to lase: kth mA per K, its thresholds and its power's.
    Its own photodiode (a DL pro's, photodiode()) sees its power, and a little spontaneous light.
    With power_dp (mW per GHz), its power goes with where its mode sits on its selection filter (its
    misalignment: more feedback at the filter's middle, less threshold): along a mode it rises or falls
    besides the current's slope, and jumps back at each hop (the sawtooth of an ECDL's power against
    its current), so that the power at a given current says where in its mode it is.
    """

    def __init__(self, f0, fsr=6.0, kv=0.4, ki=-0.25, ksv=None, ksi=-2.0, kt=-4.0, kst=-1.0,
                 hysteresis=0.6, multimode=0.3, v0=70.0, i0=150.0, seed=None, mm_noise=0.03, skew=0.0,
                 i_stop=None, i_start=None, dark_v=None, kth=0.0, power_dp=0.0):
        self.f0, self.fsr = f0, fsr
        self.mm_noise = mm_noise  # GHz rms the wavemeter reads where it runs on two modes
        self.kv, self.ki = kv, ki
        self.ksv = 0.8 * kv if ksv is None else ksv
        self.ksi, self.kt, self.kst = ksi, kt, kst
        self.hysteresis, self.multimode, self.skew = hysteresis, multimode, skew
        self.v0, self.i0 = v0, i0
        self.T = 0.0       # K
        self.shift = 0.0   # GHz: the selection filter moved by itself (e.g. the diode chip warmed)
        self.m = 0
        self.rng = random.Random(seed)
        self.i_stop, self.i_start = i_stop, i_start  # mA (measured): stops lasing below, starts again above
        self.dark_v = dark_v  # (V, mA/V): beyond V of piezo its feedback fades: it needs that much more current per
        #                       volt to lase, both thresholds (the 739 nm one, +28 V from where it ran)
        self.lasing = True
        self.slope_mw, self.i_th = 0.25, i0 - 80.0   # its power: mW per mA above threshold
        self.ase = 0.0     # not lasing, this fraction of that power still goes on (broadband)
        self.kth = kth     # mA/K: its thresholds move up this much as it warms
        self.power_dp = power_dp  # mW per GHz its mode is misaligned (above its selection filter's middle)
        self._a = 0.0      # GHz: its mode's misalignment, as last settled (lase)

    def misalignment(self, m: int, v: float, i: float) -> float:
        return (m * self.fsr + (self.kv - self.ksv) * (v - self.v0) + (self.ki - self.ksi) * (i - self.i0)
                + (self.kt - self.kst) * self.T - self.shift)

    def limits(self):
        """The misalignments (GHz) at which the lasing mode hops off: below, above."""
        return (-(self.fsr / 2 + self.hysteresis * (1 - self.skew)),
                self.fsr / 2 + self.hysteresis * (1 + self.skew))

    def zone(self, a: float):
        """(|a| where a neighbouring mode starts to lase too, |a| where this one hops off), on a's side."""
        lo, hi = self.limits()
        full = hi if a >= 0 else -lo
        return max(self.fsr / 2 - self.multimode, full - self.multimode - 0.15 * self.fsr), full

    def margins(self, v: float, i: float):
        """mA from (v, i) to where another mode could lase as well, and to where this one hops off,
        the nearer way each (negative: past it). Call lase() first."""
        a = self.misalignment(self.m, v, i)
        lo, hi = self.limits()
        c = abs(self.ki - self.ksi)
        return min(a - (hi - self.fsr), (lo + self.fsr) - a) / c, min(a - lo, hi - a) / c

    def lase(self, v: float, i: float) -> float:
        """Settle whether it lases, and on which mode, at (v, i), with hysteresis; returns that
        mode's misalignment (GHz)."""
        start = self.i_start if self.i_start is not None else self.i_stop
        more = self.dark_v[1] * max(v - self.dark_v[0], 0.0) if self.dark_v else 0.0
        more += self.kth * self.T
        if self.lasing:
            if self.i_stop is not None and i < self.i_stop + more:
                self.lasing = False
        elif start is None or i > start + more:
            self.lasing = True  # on whichever mode is best aligned now
            self.m -= round(self.misalignment(self.m, v, i) / self.fsr)
        a = self.misalignment(self.m, v, i)
        lo, hi = self.limits()
        if not lo < a < hi:
            self.m -= round(a / self.fsr)
            a = self.misalignment(self.m, v, i)
        self._a = a
        return a

    def mode_ghz(self, v: float, i: float) -> float:
        """Frequency of the lasing mode, GHz from f0 (call lase() first)."""
        return self.m * self.fsr + self.kv * (v - self.v0) + self.ki * (i - self.i0) + self.kt * self.T

    def power(self, i: float) -> float:
        """mW it sends on (to a TA's seed photodiode, say): lasing, above threshold; else a trace, or
        broadband light (ase)."""
        p = max(self.slope_mw * (i - self.i_th - self.kth * self.T), 0.0)
        if not self.lasing:
            return max(self.ase * p, 0.3)
        return max(p + self.power_dp * self._a, 0.0) if self.power_dp else p

    def photodiode(self, i: float) -> float:
        """µA from its own photodiode (a DL pro's, dl:pd:photodiode): its power lasing, else (and besides) the
        spontaneous light of its chip."""
        spont = 0.05 * max(i, 0.0)
        if not self.lasing:
            return spont + 40.0 * self.ase * max(self.slope_mw * (i - self.i_th - self.kth * self.T), 0.0)
        return spont + 40.0 * self.power(i)

    def freq(self, v: float, i: float, extra_mhz: float = 0.0) -> float:
        """What the laser emits at (v, i), THz, as a wavemeter would see it (NaN: not lasing)."""
        a = self.lase(v, i)
        if not self.lasing:
            return math.nan
        ghz = self.mode_ghz(v, i) + extra_mhz * 1e-3
        if abs(a) > self.zone(a)[0] and self.mm_noise:  # two modes: noisy, now and then nonsense
            ghz += self.rng.gauss(0.0, self.mm_noise)
            if self.rng.random() < 0.05:
                ghz -= math.copysign(self.rng.uniform(0.2, 0.8) * self.fsr, a)
        return self.f0 + ghz * 1e-3

    def components(self, v: float, i: float):
        """The modes it emits at (v, i): [(power fraction, GHz from f0)] (call lase() first). Shortly
        before it hops off (zone) the neighbouring mode takes up to half the power. None, not lasing."""
        if not self.lasing:
            return []
        a = self.misalignment(self.m, v, i)
        f = self.mode_ghz(v, i)
        edge, full = self.zone(a)
        p2 = 0.5 * min(max((abs(a) - edge) / max(full - edge, 1e-9), 0.0), 1.0)
        if p2 <= 0.0:
            return [(1.0, f)]
        return [(1.0 - p2, f), (p2, f - math.copysign(self.fsr, a))]

    def nudge(self, ghz: float):
        """The selection filter moves by `ghz` (a temperature step of the diode, say): enough
        and the laser hops."""
        self.shift += ghz

    def stop(self):
        """It stops lasing (the current dipped for a moment, say): it starts again only above i_start."""
        self.lasing = False


class ModelLaser:
    """A laser as a model fitted to a map has it (lasermodel.LaserModel): which of its external cavity's modes lases
    at each current and piezo voltage (LaserModel.step: the one lasing kept until another is better by its
    hysteresis, its chip lagging the current's heat and pulled by the mode lasing), not lasing below its threshold,
    its power above (how its mode sits on its chip resonance in it); the interface of ECDL that SimLaser and a map's
    bench use (lase, freq, components, power, photodiode, T, f0, lasing). clock: s, for the model's drift (from the
    model's t0 when made) and its chip's lag (None: no drift, the lag by the monotonic clock). T: K its diode is from
    t_ref °C (its controller's temperature when it was made, as a bench has it; None: the model's own, T0 or temp),
    which a model of several temperatures goes by. With the model's mm, shortly before it hops the mode that would
    take over lases as well (LaserModel.look: components() has the two, and the wavemeter reads noise there, now and
    then nonsense: mm_noise GHz rms, as ECDL's). sided: its hysteresis by which edge of its mode it is at (above its
    chip resonance's best place: the edge a current rising takes it to, h_up; below it: h_down), not by which way
    its current last moved: the same along a sweep (which is what its map tells), but a laser held at one frequency,
    its chip's modes drifting, or its current turned round near an edge, holds by where it is, not by where it came
    from. Needs numpy."""

    def __init__(self, model, clock=None, seed=None, t_ref=None, mm_noise=0.03, sided=False):
        self.model, self.clock, self.sided = model, clock, sided
        self.f0 = model.f_ref
        self.T = 0.0
        self.t_ref = t_ref if t_ref is not None else (model.T0 if model.T0 is not None else model.temp)
        self.lasing = True
        self.ase = 0.0
        self.rng = random.Random(seed)
        self.mm_noise = mm_noise  # GHz rms the wavemeter reads where it runs on two modes
        self._second = None       # (part of the power, GHz from f0): a second mode lasing as well, now
        self.i_th = model.i_th if model.i_th is not None else -math.inf
        self.slope_uw = model.slope if model.slope else 1.0  # µW at the wavemeter per mA (SimCCD: 10 µW a mW)
        self._began = clock() if clock is not None else 0.0
        self._state = None
        self._ghz = 0.0
        self._delta = 0.0

    def lase(self, v: float, i: float):
        """Settle which mode lases at (v, i); returns its frequency (GHz from f0), None not lasing."""
        m = self.model
        if m.i_th is not None and m.i_th_T is not None and m.T0 is not None and self.t_ref is not None:
            self.i_th = m.i_th + m.i_th_T * (self.t_ref + self.T - m.T0)  # (its threshold where its diode is now)
        if i < self.i_th:
            self.lasing, self._state, self._second = False, None, None
            return None
        self.lasing = True
        now = self.clock() if self.clock is not None else time.monotonic()
        t = self.model.t0 + (now - self._began if self.clock is not None else 0.0)
        T = self.t_ref + self.T if self.t_ref is not None else None
        self._ghz, self._delta, self._state = self._step(i, v, t, self._state, self._delta, now, T)
        self._second = None
        if m.mm > 0:  # (shortly before it hops: the mode that would take over lases as well)
            look = m.look(i, v, t, self._state, T)
            if look is not None and look["p2"] > 0:
                self._second = (look["p2"], look["rival"])
        return self._ghz

    def _step(self, i, v, t, state, delta, clock, T):
        """Its model's step; sided: the hysteresis of the edge its mode is at (delta: GHz it sits above its chip
        resonance's best place), whichever way its current moves."""
        m = self.model
        if self.sided and state is not None:
            slide = m._ci() - m.ext.p_i if m.kind == "current" else ((m.chip.p_v if m.chip else 0.0) - m.ext.p_v)
            state = (state[0], state[1], state[2], i if m.kind == "current" else v, delta * slide < 0)
        return m.step(i, v, t, state, clock=clock, T=T)

    def holds(self, v: float, i: float, reach: float = 1.5, fine: float = 0.02) -> tuple:
        """(mA down, mA up) its current can go from (v, i) before the mode it lases on hops, as it is now (slowly: its
        chip as warm as its current), in steps of `fine` as far as `reach` (inf: not within that); NaN: not lasing."""
        if self.lase(v, i) is None:
            return math.nan, math.nan
        now = self.clock() if self.clock is not None else time.monotonic()
        t = self.model.t0 + (now - self._began if self.clock is not None else 0.0)
        T = self.t_ref + self.T if self.t_ref is not None else None
        order, out = self._state[0], []
        for way in (-1.0, 1.0):
            st = (order, i, 0.0, i if self.model.kind == "current" else v, self._state[4])
            delta, got = self._delta, math.inf
            for k in range(1, int(round(reach / fine)) + 1):
                _, delta, st = self._step(i + way * k * fine, v, t, st, delta, 1e6 * k, T)
                if st[0] != order:
                    got = (k - 1) * fine
                    break
            out.append(got)
        return out[0], out[1]

    def freq(self, v: float, i: float, extra_mhz: float = 0.0) -> float:
        """THz, as a wavemeter would see it (NaN: not lasing)."""
        if self.lase(v, i) is None:
            return math.nan
        ghz = self._ghz + extra_mhz * 1e-3
        if self._second is not None and self.mm_noise:  # two modes: noisy, now and then nonsense (as ECDL's)
            ghz += self.rng.gauss(0.0, self.mm_noise)
            if self.rng.random() < 0.05:
                ghz += self.rng.uniform(0.2, 0.8) * (self._second[1] - self._ghz)
        return self.f0 + ghz * 1e-3

    def components(self, v: float, i: float):
        if not self.lasing:
            return []
        if self._second is not None:
            p2, ghz = self._second
            return [(1.0 - p2, self._ghz), (p2, ghz)]
        return [(1.0, self._ghz)]

    def power(self, i: float) -> float:
        """mW it sends on (SimCCD: a hundredth of it reaches the wavemeter): its model's at the wavemeter, with how
        its mode sits on its chip resonance."""
        if not math.isfinite(self.i_th):
            return self.slope_uw / 10.0 if self.lasing else 0.3
        uw = self.slope_uw * (i - self.i_th) + (self.model.power_dp or 0.0) * self._delta
        p = max(uw, 0.0) / 10.0
        return p if self.lasing else max(self.ase * p, 0.3)

    def photodiode(self, i: float) -> float:
        """µA from its own photodiode: its power lasing, and the spontaneous light of its chip."""
        return 0.05 * max(i, 0.0) + (40.0 * self.power(i) if self.lasing else 0.0)


class SimCCD:
    """The wavemeter's view of one laser, measured with all a source's details say (wavemeter.Source.detail): the
    power reaching it (µW: `coupling` of the laser's mW; a laser that does not lase, its spontaneous light), its
    exposure on auto (each reading's set from the last, to have its fringes peak at about TARGET counts of FULL; as
    the light goes it lengthens, up to EXP_MAX, and a reading takes that long), its fringes' amplitudes, and its
    interference patterns: Fizeau interferometers of free spectral range FSR_GHZ, PIXELS each (kind 0), and a wide
    one (kind 1), each mode the laser runs on making fringes of its own (two modes: an interferometer whose FSR is
    near a multiple of their spacing plus a half sees its fringes fade). Under LOW counts the wavemeter says low
    signal, under FLOOR no signal; over FULL, overexposed."""

    FULL, TARGET, LOW, FLOOR = 4095.0, 2600.0, 250.0, 40.0  # counts
    EXP_MIN, EXP_MAX = 1.0, 2000.0       # ms
    FSR_GHZ = (2000.0, 250.0, 40.0, 9.0)  # its interferometers, the finest last
    PERIODS = (61.0, 47.0, 37.0, 29.0)    # px: the period of their fringes on the CCD
    WIDE = (8000.0, 83.0)                 # its wide interferometer: FSR (GHz), period (px)
    PIXELS = 512
    VISIBILITY = 0.92                     # its fringes' contrast for a single mode
    DARK_COUNTS = 30.0                    # its CCD's offset

    def __init__(self, coupling: float = 0.01, counts: float = 13.0, spont: float = 0.004, seed=None,
                 amp_noise: float = 0.0):
        """counts: at the fringes' peak, per µW and ms; spont: µW reaching it from a laser that does not lase, per mA
        of its current; amp_noise: counts rms on each of its fringes' amplitudes as it says them (its CCD's noise:
        0, none)."""
        self.coupling, self.counts, self.spont, self.amp_noise = coupling, counts, spont, amp_noise
        self.exp = 2.0  # ms: the exposure it will have next
        self.rng = random.Random(seed)

    def measure(self, comps, power_mw: float, current: float, freq: float, f0: float = 0.0, patterns: bool = False):
        """One reading: comps the laser's modes [(power fraction, GHz from f0 THz)] ([]: it does not lase), its power
        (mW) and current (mA), the frequency the wavemeter would read (THz, NaN: none); returns (the raw value as
        wlmData's GetFrequencyNum gives it, the reading's extra, ms it took). Without fringes (it does not lase: its
        spontaneous light is broadband) it says low signal; two modes whose fringes cancel, bad signal."""
        exp = self.exp
        uw = self.coupling * power_mw * 1e3 if comps else self.spont * max(current, 0.0)
        peak = self.counts * uw * exp + self.DARK_COUNTS
        fringe = min(self._coherence(comps, fsr) for fsr in self.FSR_GHZ) if comps else 0.0
        v1 = self.VISIBILITY * fringe
        if peak > self.FULL:
            value = -4.0
        elif peak < self.FLOOR + self.DARK_COUNTS:
            value = -1.0
        elif peak < self.LOW or not comps:
            value = -3.0
        elif v1 < 0.15 or not freq > 0:
            value = -2.0
        else:
            value = freq
        took = exp + 1.0
        scale = min(peak, 1.3 * self.FULL) - self.DARK_COUNTS
        self.exp = min(max(exp * min(max(self.TARGET / max(scale, 1.0), 0.25), 4.0), self.EXP_MIN), self.EXP_MAX)
        wide = self.VISIBILITY * self._coherence(comps, self.WIDE[0]) if comps else 0.0
        top, d = min(peak, self.FULL), self.DARK_COUNTS
        amps = [d + (top - d) * (1 - v1) / (1 + v1), top, d + (top - d) / (1 + v1),
                d + (top - d) * (1 - wide) / (1 + wide), top, d + (top - d) / (1 + wide)]
        if self.amp_noise:
            amps = [a + self.rng.gauss(0.0, self.amp_noise) for a in amps]
        extra = {"power": uw * (1 + self.rng.gauss(0.0, 0.01)) if value > 0 or value in (-2.0, -3.0) else None,
                 "exposure": [round(exp, 3), 0.0], "amps": [round(a) for a in amps]}
        if patterns:
            ghz = [(pw, f0 * 1e3 + g) for pw, g in comps]
            base = [self._pattern(ghz, fsr, per, top) for fsr, per in zip(self.FSR_GHZ, self.PERIODS)]
            extra["patterns"] = {0: ("H", array("H", [x for b in base for x in b])),
                                 1: ("H", array("H", self._pattern(ghz, *self.WIDE, top)))}
        return value, extra, took

    @staticmethod
    def _coherence(comps, fsr: float) -> float:
        """How much of the fringes' contrast an interferometer of that FSR keeps with the laser on those modes."""
        if not comps:
            return 0.0
        re = sum(p * math.cos(2 * math.pi * g / fsr) for p, g in comps)
        im = sum(p * math.sin(2 * math.pi * g / fsr) for p, g in comps)
        return math.hypot(re, im) / max(sum(p for p, _ in comps), 1e-12)

    def _pattern(self, ghz, fsr: float, period: float, top: float) -> list:
        """One interferometer's fringes on PIXELS pixels: counts, the modes' each (ghz: [(power fraction, GHz)])."""
        env, cos_x, sin_x = self._tables(period)
        amp = (top - self.DARK_COUNTS) / (1 + self.VISIBILITY)
        a = sum(p for p, _ in ghz)
        b = self.VISIBILITY * sum(p * math.cos(2 * math.pi * g / fsr) for p, g in ghz)
        c = self.VISIBILITY * sum(p * math.sin(2 * math.pi * g / fsr) for p, g in ghz)
        k = self.rng.randrange(len(self._noise))
        noise = self._noise[k:] + self._noise[:k]
        d, full = self.DARK_COUNTS, int(self.FULL)
        return [min(max(int(d + amp * (a * e + b * cx - c * sx) + z), 0), full)
                for e, cx, sx, z in zip(env, cos_x, sin_x, noise)]

    def _tables(self, period: float):
        tables = self.__dict__.setdefault("_cache", {})
        if period not in tables:
            n = self.PIXELS
            env = [math.exp(-((x - n / 2) / (0.42 * n)) ** 2) for x in range(n)]
            tables[period] = (env, [e * math.cos(2 * math.pi * x / period) for x, e in enumerate(env)],
                              [e * math.sin(2 * math.pi * x / period) for x, e in enumerate(env)])
        if not hasattr(self, "_noise"):
            self._noise = [self.rng.gauss(0.0, 2.0) for _ in range(self.PIXELS)]
        return tables[period]


class SimTA:
    """The tapered amplifier of a TA pro or TA-SHG pro, seeded by the laser: its seed photodiode
    (amp:pd:seed:power, and amp:seed-limits:power) and its protection: with the seed below
    power-min for longer than power-min-shutdown-delay (seconds here) it switches itself off
    (amp:cc:enabled), to be switched on again by hand. Time comes from `clock`; the protection is
    looked at whenever anything of the TA is read. It only looks at whether the laser lases (as
    whatever drives the laser last settled it): settling it here, in the controller's thread,
    could race a lock that is following the laser."""

    def __init__(self, dlc: "FakeDLCPro", n: int, ecdl: "ECDL", clock=time.monotonic, power_min: float = 8.0,
                 delay: float = 2.0, noise: float = 0.05, seed=None):
        self.dlc, self.n, self.ecdl, self.clock = dlc, n, ecdl, clock
        self.p = p = f"laser{n}:amp:"
        self.noise = noise
        self.rng = random.Random(seed)
        self._low_since = None
        self.trips = 0
        dlc.params.update({
            p + "pd:seed:power": self.seed_power, p + "seed-limits:power": self.seed_power,
            p + "seed-limits:power-min": float(power_min),
            p + "seed-limits:power-min-shutdown-delay": float(delay),
            p + "seed-limits:status": lambda: 0 if self.ok() else 2,
            p + "seed-limits:status-txt": lambda: '"ok"' if self.ok() else '"seed power too low"',
            p + "cc:enabled": True, p + "cc:emission": self.on,
        })

    def seed_power(self) -> float:
        """mW: what the laser sends into the TA."""
        self.watch()
        return max(self.ecdl.power(self.dlc.current_act(self.n)) + self.rng.gauss(0.0, self.noise), 0.0)

    def ok(self) -> bool:
        return self.ecdl.power(self.dlc.current_act(self.n)) >= self.dlc.params[self.p + "seed-limits:power-min"]

    def watch(self):
        """Its protection: switch off once the seed has been too low for too long."""
        if not self.dlc.params[self.p + "cc:enabled"]:
            self._low_since = None
            return
        if self.ok():
            self._low_since = None
            return
        now = self.clock()
        if self._low_since is None:
            self._low_since = now
        elif now - self._low_since > self.dlc.params[self.p + "seed-limits:power-min-shutdown-delay"]:
            self.dlc.params[self.p + "cc:enabled"] = False
            self._low_since = None
            self.trips += 1

    def on(self) -> bool:
        """Amplifying (else nothing reaches the SHG cavity)."""
        self.watch()
        return bool(self.dlc.params[self.p + "cc:enabled"])


class SimShg:
    """The SHG cavity of a TA-SHG pro, its DLC pro keeping it locked to the laser, for a laser not locked to a cavity
    (an SLS PLL holds it on its master: SimLocked has the rest): locked while the laser runs on one mode mostly and its
    TA amplifies, its intra-cavity signal then up with the power in that mode (down near the top of the mode, a
    second one beginning to lase)."""

    def __init__(self, laser: "SimLaser", ta: "SimTA | None" = None, h: float = 1.2, floor: float = 0.03, seed=None):
        self.laser, self.ta, self.h, self.floor = laser, ta, h, floor
        self.rng = random.Random(seed)
        self.p = p = f"laser{laser.n}:nlo:"
        laser.dlc.params.update({
            p + "shg:lock:lock-enabled": True, p + "shg:lock:state": lambda: self.state()[0],
            p + "shg:lock:state-txt": lambda: f'"{self.state()[1]}"', p + "pd:shg-int:photodiode": self.intra,
        })

    def main(self) -> float:
        """The part of the light in its main mode that reaches the SHG cavity (0: none)."""
        if self.ta is not None and not self.ta.on():
            return 0.0
        s = self.laser
        with s._mutex:
            return max((p for p, _ in s.ecdl.components(*s._vi())), default=0.0)

    def state(self):
        if not self.laser.dlc.params[self.p + "shg:lock:lock-enabled"]:
            return 0, "off"
        return (5, "locked") if self.main() >= 0.6 else (6, "relocking")

    def intra(self) -> float:
        main = self.main()
        return self.floor + (self.h * main if main >= 0.6 else 0.0) + self.rng.gauss(0.0, 0.003)


class SimLocked:
    """A laser its DLC pro locks to a reference cavity, optionally frequency-doubled in an SHG
    cavity its DLC pro locks to it (a TA-SHG pro): everything the DLC pro shows of it and every
    parameter and command mode-hop recovery uses, registered on a FakeDLCPro.

    Reference cavity: TEM00 resonances every `fsr` GHz (one at f_res), weaker transverse modes
    (`tem`: offset in FSR, relative height) between; transmission on Fine In 1 (t00 V at a TEM00
    peak, on a DC offset `t_dc`; its lock detection, the window, watches it too; its present value
    while the master scans, unlocked, is that somewhere in the scan), the PDH error signal on
    Fast In 3 (amplitude `pdh` V, sign `pdh_sign`, sidebands `sideband` MHz out, their features
    `pdh_sb` of the carrier's, with `pdh_phase` of absorption from a demodulation phase off), with a DC
    offset `pdh_dc` plus the FALC pro's input offset (times `falc_gain`). `carriers`: other lines in
    the light, [(MHz from the laser, power relative to it)], each with peaks and features of its own
    (sidebands of a fiber EOM, say). LAB is a cavity like the one in the lab: lines 0.3 MHz wide,
    sidebands 20 MHz out, two weaker lines 52 MHz either side, all three sampled a sample or so wide by
    a scan of 0.31 V. The lock (lock-enabled):
      lockpoints=True   locks to the resonance at the selected lockpoint (select-lockpoint
                        x y type, which must name one of the candidates the DLC pro found
                        when last asked, find-candidates, in the scan running then; type = the
                        candidate's type character as a number); no lockpoint, no lock
      lockpoints=False  (lock without lockpoint) locks to the resonance nearest the laser
    (lockpoints is lock-without-lockpoint, as written to it).
    and follows it with the piezo while the laser stays on its mode; the error signal's DC level
    puts it off the resonance center (less transmission), and if it is more than half the PDH
    amplitude it cannot lock at all. If the laser hops, the lock relocks to the resonance nearest
    it then: locked, but on another peak. A master running on two modes (the second with more
    than SLIP of the power) cannot hold the lock for long: it loses it every HOLD_S or so, and
    ReLock searches for SEARCH_S before it catches it again (meanwhile the transmission is low,
    the wavemeter sees the laser near where it was). Disabling the lock while scan:enabled is on
    lets the scan run, as a DLC pro does. hop_search: s that ReLock searches after the lock lost the
    laser (it hopped, say) before it catches the resonance nearest it (0: at once). A blip (blip()) is
    the lock losing the laser for a few milliseconds and having it again: only the transmission shows it.
    recorder: the DLC pro's recorder (SimRecorder), recording the transmission.

    SHG: the intra-cavity signal while its cavity is scanned has an Airy peak (plus small
    transverse modes) per FSR for each mode the master emits (ECDL.components); its lock locks to
    the master's main mode when that has most of the power, and holds while the scan is off. The
    master seeds a TA (SimTA, `ta`) on the way: with the TA off, nothing reaches the SHG cavity.
    The master's light for the reference cavity and the wavemeter is picked off before the TA.
    A master that stops lasing loses its cavity lock, and the wavemeter has nothing to read."""

    N = 1000  # samples in a scope trace
    SLIP = 0.2        # a second mode with more of the master's power than this: the lock keeps losing it,
    HOLD_S = 1.0      # holding it about this long (s, on average),
    SEARCH_S = 1.5    # then ReLock searching this long,
    SEARCH_MHZ = 60.0  # sweeping the laser this far either way

    LAB = dict(lw=0.3, t00=0.05, pdh=1.7, pdh_sign=-1, sideband=20.2, pdh_sb=0.76, pdh_phase=-0.25,
               carriers=((-51.6, 0.14), (51.6, 0.18)), t_noise=0.0003, e_noise=0.002)
    LAB_SCAN = 0.31  # V: the scan amplitude, about the laser

    def __init__(self, dlc: "FakeDLCPro", n: int, ecdl: "ECDL", f_res: float, shg: bool = True,
                 lockpoints: bool = True, fsr: float = 1.5, lw: float = 6.0, tem=((0.37, 0.18), (0.71, 0.08)),
                 t00: float = 0.8, pdh: float = 0.4, pdh_dc: float = 0.0, falc: int = 1, range_v: float = 30.0,
                 falc_in_trace: bool = True, falc_sign: int = 1, seed=None, ta: bool | None = None,
                 clock=time.monotonic, t_dc: float = 0.0, hop_search: float = 0.0, recorder: bool = True,
                 sideband: float = 20.0, pdh_sb: float = 0.5, pdh_phase: float = 0.0, pdh_sign: int = 1,
                 carriers=(), falc_gain: float | None = None, t_noise: float = 0.002, e_noise: float = 0.002,
                 collapse: bool = False):
        """falc_in_trace: the error signal on the scope includes the FALC's input offset, which adds
        to it (falc_sign 1) or subtracts (-1), times falc_gain if given (V of error signal per V of offset,
        its sign included). ta: a TA between master and SHG cavity (by default with an SHG stage); clock:
        its time, for its protection. collapse: where a second mode begins, the master's light goes
        broadband (coherence collapse at the top of its mode, as Sirius's did): the SHG cavity resonates
        with none of it, its sweep flat, though it lases (the wavemeter reads it, its seed power is up)."""
        self.dlc, self.n, self.ecdl = dlc, n, ecdl
        self.p = p = f"laser{n}:"
        self.f_res, self.fsr, self.lw, self.tem, self.t00, self.t_dc = f_res, fsr, lw, tuple(tem), t00, t_dc
        self.pdh, self.pdh_dc, self.sideband = pdh, pdh_dc, sideband
        self.pdh_sb, self.pdh_phase, self.pdh_sign = pdh_sb, pdh_phase, pdh_sign
        self.carriers = tuple(carriers)
        self.t_noise, self.e_noise = t_noise, e_noise
        self.has_shg, self.falc, self.range_v = shg, falc, range_v
        self.hop_search = hop_search
        self.falc_in_trace = falc_in_trace
        self.falc_gain = float(falc_sign if falc_gain is None else falc_gain)
        self.rng = random.Random(seed)
        self.mutex = threading.RLock()
        self.wobble = 0.0       # MHz: the free-running laser's drift (from SimLaser)
        self.peak = None        # THz: the resonance the lock holds
        self.dv = 0.0           # V: the lock's piezo correction
        self.lockpoint = None   # (x, y, type)
        self.cands = []         # lockpoint candidates found when last asked (find-candidates)
        self.found = []         # ...and in the last scan
        self.relocks = 0
        self.clock = clock
        self._slip_at = None    # when the lock will lose a master on two modes
        self.blips = []         # (start, end) of the lock's blips, in its clock
        self._rec_rng = random.Random(None if seed is None else seed + 1)  # the recorder's noise
        self._search_until = -math.inf
        # GHz (incommensurate with the master's mode spacing, or a second mode would hide under the first),
        # V of SHG piezo per FSR, finesse
        self.shg_fsr, self.shg_vfsr, self.shg_finesse = 1.37, 9.0, 150.0
        self.shg_tem = ((0.31, 0.06), (0.62, 0.035))
        self.shg_h, self.shg_floor = 1.2, 0.03
        self.shg_slope, self.shg_i0 = 0.0, None  # locked, its signal goes with its master's power too: this part of
        #                                          it a mA of its current from shg_i0 (None: where it is first read)
        self.shg_noise = 0.003  # V rms: a reading of its intra-cavity signal's
        self.shg_least = 0.6    # its SHG lock holds while its master's main mode has this part of its power at least
        self.collapse = collapse
        self.shg_phase = self.rng.random()
        self.shg_jitter = 0.0   # rms: each sweep shows its resonances this much taller or shorter (a real one, ±1 %)
        self.shg_keeps = False  # its SHG scope keeps its peaks: each sample the most since the last (a DLC pro's does)
        self.scan_owned = False  # its lock enabled, it refuses its scan being switched (as the 739 nm one's seemed to)
        d = dlc.params
        d.update({
            p + "dl:lock:lock-without-lockpoint": not lockpoints,
            p + "dl:lock:state": lambda: self.state()[0],
            p + "dl:lock:state-txt": lambda: f'"{self.state()[1]}"',
            p + "dl:lock:spectrum-input-channel": 0, p + "dl:lock:error-channel": 2,
            p + "dl:lock:falc-selection": falc, p + "dl:lock:relock:enabled": True,
            p + "dl:lock:window:enabled": True, p + "dl:lock:window:input-channel": 0,
            p + "dl:lock:window:level-low": lambda: self.t_dc + 0.2 * self.t00,
            p + "dl:lock:window:level-high": 10.0, p + "dl:lock:window:level-hysteresis": 0.01,
            p + "dl:lock:candidate-filter:top": True, p + "dl:lock:candidate-filter:bottom": False,
            p + "dl:lock:candidate-filter:positive-edge": False, p + "dl:lock:candidate-filter:negative-edge": False,
            p + "dl:lock:candidates": self._candidates_blob,
            p + "dl:lock:lockpoint:position": lambda: tuple(self.lockpoint[:2]) if self.lockpoint else (0.0, 0.0),
            p + "dl:lock:lockpoint:type": lambda: '"top"' if self.lockpoint else '""',
            p + "scope:variant": 1, p + "scope:channel1:signal": 0, p + "scope:channel2:signal": 2,
            p + "scope:channelx:xy-signal": 34, p + "scope:timescale": 50.0,
            p + "scope:channelx:unit": lambda: '"V"' if d[p + "scope:variant"] == 1 else '"ms"',
            p + "scope:data": self._scope_blob,
            "io:fine-1:value-act": lambda: self.level(0), "io:fast-3:value-act": lambda: self.level(2),
        })
        if falc:
            d.update({f"falc{falc}:input:offset": 0.0, f"falc{falc}:status-txt": '"ok"',
                      f"falc{falc}:serial-number": '"FALC-SIM"',
                      f"falc{falc}:main:lock-state": lambda: self.peak is not None})
        if shg:
            d.update({
                p + "nlo:shg:lock:lock-enabled": True, p + "nlo:shg:scan:enabled": False,
                p + "nlo:shg:lock:state": lambda: self.shg_state()[0],
                p + "nlo:shg:lock:state-txt": lambda: f'"{self.shg_state()[1]}"',
                p + "nlo:shg:scan:amplitude": 14.0, p + "nlo:shg:scan:frequency": 20.0,
                p + "nlo:shg:scan:offset": 50.0,
                p + "nlo:shg:scope:variant": 0, p + "nlo:shg:scope:channel1:signal": 82,
                p + "nlo:shg:scope:channel2:signal": 90, p + "nlo:shg:scope:channelx:xy-signal": 90,
                p + "nlo:shg:scope:timescale": 50.0, p + "nlo:shg:scope:data": self._shg_blob,
                p + "nlo:pd:shg-int:photodiode": self._intra_now, p + "nlo:pd:shg:power": self._shg_power,
            })
        self.recorder = SimRecorder(dlc, n, self.trans_at, clock=clock, seed=seed) if recorder else None
        self.ta = None
        if shg if ta is None else ta:
            self.ta = SimTA(dlc, n, ecdl, clock=clock, seed=seed)
        dlc.on_set[p + "dl:lock:lock-enabled"] = self._lock_enabled
        dlc.on_set[p + "scan:enabled"] = self._scan_enabled
        dlc.commands[p + "dl:lock:select-lockpoint"] = self._select
        dlc.commands[p + "dl:lock:find-candidates"] = self._find_candidates

    # ------------------------------------------------------------- helpers
    def _get(self, name):
        return self.dlc.params[self.p + name]

    @property
    def lockpoints(self) -> bool:
        """It locks to a selected lockpoint (else to the resonance nearest the laser)."""
        return not self._get("dl:lock:lock-without-lockpoint")

    def _vi(self):
        return self.dlc.piezo(self.n), self.dlc.current_act(self.n)

    def dc(self) -> float:
        """The error signal's DC level as the FALC sees it: its own offset plus the input offset."""
        off = self.dlc.params.get(f"falc{self.falc}:input:offset", 0.0) if self.falc else 0.0
        return self.pdh_dc + self.falc_gain * off

    def shown_dc(self) -> float:
        """The error signal's DC level as the scope shows it."""
        return self.dc() if self.falc_in_trace else self.pdh_dc

    def _airy(self, f: float):
        """(transmission V, error signal V without DC) of the reference cavity for light at f THz: its line
        and the other lines in it (carriers)."""
        t, e = self._line(f)
        for mhz, power in self.carriers:
            ti, ei = self._line(f + mhz * 1e-6)
            t, e = t + power * ti, e + power * ei
        return t, e

    def _line(self, f: float):
        """(transmission V, error signal V without DC) of the reference cavity for one line at f THz: the PDH
        error signal of a TEM00 resonance, dispersion at the carrier and at the sidebands (with some absorption
        there, if the demodulation phase is off)."""
        d = (f - self.f_res) * 1e3 / self.fsr  # in FSR
        t = e = 0.0
        for off, h in ((0.0, 1.0),) + self.tem:
            u = (d - off) % 1.0
            u = u - 1.0 if u >= 0.5 else u
            x = 2 * u * self.fsr * 1e3 / self.lw  # detuning in half widths
            t += h / (1 + x * x)
            if off == 0.0:
                s = 2 * self.sideband / self.lw
                lo, hi = x + s, x - s
                e += (-x / (1 + x * x) + self.pdh_sb * (hi / (1 + hi * hi) + lo / (1 + lo * lo))
                      + self.pdh_sb * self.pdh_phase * (1 / (1 + hi * hi) - 1 / (1 + lo * lo)))
        return self.t00 * t, self.pdh_sign * self.pdh * e

    def _nearest(self, f: float):
        """The resonance (any transverse mode) nearest f THz, and its relative height."""
        d = (f - self.f_res) * 1e3 / self.fsr
        best = None
        for off, h in ((0.0, 1.0),) + self.tem:
            k = round(d - off) + off
            if best is None or abs(d - k) < abs(d - best[0]):
                best = (k, h)
        return self.f_res + best[0] * self.fsr * 1e-3, best[1]

    def _free(self, v: float, i: float) -> float:
        self.ecdl.lase(v, i)
        return self.ecdl.f0 + self.ecdl.mode_ghz(v, i) * 1e-3 + self.wobble * 1e-6

    def _offset_mhz(self) -> float:
        """How far from the resonance center the lock holds the laser (from the DC level)."""
        r = max(min(self.dc() / (self.pdh_sign * self.pdh), 0.5), -0.5)  # -x/(1+x^2) = -dc/pdh
        x = (1 - math.sqrt(max(1 - 4 * r * r, 0.0))) / (2 * r) if abs(r) > 1e-12 else 0.0
        return x * self.lw / 2

    def _hold(self) -> bool:
        """Follow the resonance with the piezo; False if the laser hopped or ran out of range."""
        v, i = self._vi()
        m = self.ecdl.m
        target = self.peak + self._offset_mhz() * 1e-6
        self.ecdl.lase(v + self.dv, i)
        if not self.ecdl.lasing:
            return False
        for _ in range(4):
            self.ecdl.lase(v + self.dv, i)
            if self.ecdl.m != m:
                return False
            self.dv += (target - self._free(v + self.dv, i)) * 1e3 / self.ecdl.kv
        self.ecdl.lase(v + self.dv, i)
        return self.ecdl.m == m and abs(self.dv) <= self.range_v

    def _engage(self, near: float | None = None):
        """Lock: to the resonance at `near` THz (a lockpoint) or else nearest the laser."""
        v, i = self._vi()
        self.ecdl.lase(v + self.dv, i)
        if abs(self.dc()) >= 0.5 * self.pdh or not self.ecdl.lasing:  # no error signal crossing zero: no lock
            self.peak, self.dv = None, 0.0
            return
        f = near if near is not None else self._free(v + self.dv, i)
        peak, _ = self._nearest(f)
        self.peak = peak
        if not self._hold():
            self.peak, self.dv = None, 0.0

    def _slips(self) -> bool:
        """The master runs on two modes, the second with more than SLIP of the power: no lock holds it."""
        v, i = self._vi()
        comps = self.ecdl.components(v + self.dv, i)
        return len(comps) > 1 and min(p for p, _ in comps) > self.SLIP

    def _searching(self) -> bool:
        return self.clock() < self._search_until

    def _tick(self):
        """Locked to a master on two modes: lose it now and then, and search before locking again."""
        if self.peak is None or not self._slips():
            self._slip_at = None
            return
        now = self.clock()
        if self._slip_at is None:
            self._slip_at = now + self.rng.expovariate(1.0 / self.HOLD_S)
        elif now >= self._slip_at:
            self.peak, self.dv, self._slip_at = None, 0.0, None
            self.relocks += 1
            self._search_until = now + self.SEARCH_S

    def _lock_enabled(self, on: bool):
        with self.mutex:
            self.peak, self.dv = None, 0.0
            self._slip_at, self._search_until = None, -math.inf
            if not on:
                return
            if self.lockpoints:
                if self.lockpoint is None:
                    return  # nothing selected: it does not lock
                v, i = self._vi()
                self._engage(near=self._free(self.lockpoint[0], i))
            else:
                self._engage()

    def _scan_enabled(self, _on: bool):
        if self.scan_owned and self._get("dl:lock:lock-enabled"):
            raise CommandError("-5 laser1:scan:enabled: not while the lock is enabled (simulated)")
        self._lose_selection()

    def _lose_selection(self):
        pass  # the DLC pro keeps the selected lockpoint across scans

    # ------------------------------------------------------- what it shows
    def locked(self) -> bool:
        return bool(self._get("dl:lock:lock-enabled")) and self.peak is not None

    def state(self):
        with self.mutex:
            if self._get("dl:lock:lock-enabled"):
                self._tick()
                return (5, "locked") if self.peak is not None else (6, "relocking")
            return (3, "lockpoint selected") if self.lockpoint else (1, "scope")

    def frequency(self, wobble: float = 0.0) -> float:
        """What the wavemeter sees, THz."""
        with self.mutex:
            self.wobble = wobble
            v, i = self._vi()
            if self._get("dl:lock:lock-enabled"):
                self._tick()
                if self.peak is not None and not self._hold():
                    self.peak, self.dv = None, 0.0
                    self.relocks += 1
                    if self.hop_search > 0:
                        self._search_until = self.clock() + self.hop_search
                if self.peak is None and not self._searching() and (not self.lockpoints or self.lockpoint is not None):
                    self._engage()  # ReLock: whatever resonance is nearest the laser now
                if self.peak is not None:
                    return self.peak + self._offset_mhz() * 1e-6
            if self._get("scan:enabled") and self.ecdl.lasing:  # sweeping: the wavemeter catches it anywhere
                m = self.ecdl.m
                x = v + self._get("scan:amplitude") * (self.rng.random() - 0.5)
                f = self.ecdl.freq(x, i, wobble)
                self.ecdl.m = m
                self.ecdl.lase(v, i)
                return f
            return self.ecdl.freq(v + self.dv, i, wobble)

    def level(self, sig: int) -> float:
        """The present value of an input: Fine In 1 (transmission) or Fast In 3 (error signal); unlocked and
        scanning, somewhere in the scan."""
        with self.mutex:
            v, i = self._vi()
            on = self._get("dl:lock:lock-enabled")
            if on:
                self._tick()
            x, m0 = v + self.dv, self.ecdl.m
            scanning = self._get("scan:enabled") and not on
            if scanning:
                x = v + self._get("scan:amplitude") * (self.rng.random() - 0.5)
            f = self.peak + self._offset_mhz() * 1e-6 if self.locked() else self._free(x, i)
            if on and not self.locked() and self._searching():
                f += self.rng.uniform(-1.0, 1.0) * self.SEARCH_MHZ * 1e-6  # ReLock sweeping it
            t, e = 0.0, 0.0
            for power, ghz in self.ecdl.components(x, i):
                ti, ei = self._airy(f + (ghz - self.ecdl.mode_ghz(x, i)) * 1e-3)
                t, e = t + power * ti, e + power * ei
            if scanning:
                self.ecdl.m = m0
                self.ecdl.lase(v + self.dv, i)
            if self.locked() and self._blipped(self.clock()):
                t = 0.0  # (for a moment, no transmission)
            noise = self.rng.gauss(0.0, self.t_noise if sig == 0 else self.e_noise)
            return (t + self.t_dc if sig == 0 else e + self.shown_dc()) + noise

    def _blipped(self, t: float) -> bool:
        return any(a <= t < b for a, b in self.blips)

    def trans_at(self, times) -> list:
        """The transmission (Fine In 1) at those times (of its clock), for the recorder: as it is now, locked
        (else its DC offset), but where the lock had a blip. Only looked at: nothing is moved along, and its
        noise has a generator of its own (the recorder reads a lot, which must not change the rest)."""
        with self.mutex:
            base = self.t_dc
            if self.locked():
                v, i = self._vi()
                x = v + self.dv
                f = self.peak + self._offset_mhz() * 1e-6
                main = self.ecdl.mode_ghz(x, i)
                base += sum(power * self._airy(f + (ghz - main) * 1e-3)[0]
                            for power, ghz in self.ecdl.components(x, i))
            rng = self._rec_rng
            return [(self.t_dc if self._blipped(t) else base) + rng.gauss(0.0, self.t_noise) for t in times]

    def _master_scan(self):
        """One scan period: [(x, transmission, error)]; self.found: the lockpoint candidates in it (tops)."""
        v, i = self._vi()
        amp = self._get("scan:amplitude")
        m0 = self.ecdl.m
        rows = []
        for k in range(self.N):
            t = k / self.N
            x = v + amp * ((2 * t if t < 0.5 else 2 - 2 * t) - 0.5)
            self.ecdl.lase(x, i)
            tr = er = 0.0
            for power, ghz in self.ecdl.components(x, i):
                ti, ei = self._airy(self.ecdl.f0 + ghz * 1e-3 + self.wobble * 1e-6)
                tr, er = tr + power * ti, er + power * ei
            rows.append((x, tr + self.t_dc + self.rng.gauss(0.0, self.t_noise),
                         er + self.shown_dc() + self.rng.gauss(0.0, self.e_noise)))
        self.ecdl.m = m0
        self.ecdl.lase(v + self.dv, i)
        up = rows[:self.N // 2]
        cands = []
        for k in range(1, len(up) - 1):
            x, t, _ = up[k]
            if t > self.t_dc + 0.05 * self.t00 and t > up[k - 1][1] and t >= up[k + 1][1]:
                cands.append((x, t, "t"))
        self.found = cands
        return rows

    def _find_candidates(self):
        """find-candidates: the lockpoint candidates in the scan running now (only then does the DLC pro
        show any)."""
        with self.mutex:
            if self._get("scan:enabled") and not self.locked():
                self._master_scan()
                self.cands = self.found
            return ""

    def _scope_rows(self):
        if self._get("scan:enabled") and not self.locked():
            return self._master_scan()
        v, _ = self._vi()
        return [(v + self.dv, self.level(0), self.level(2)) for _ in range(self.N)]

    def _scope_blob(self) -> bytes:
        from .dlcpro import encode_blocks, float_block

        with self.mutex:
            rows = self._scope_rows()
            pick = {0: 1, 100: 1, 2: 2, 34: 0, 50: 0, 101: 0}

            def signal(sig):
                k = pick.get(sig)
                return [r[k] for r in rows] if k is not None else [0.0] * len(rows)

            x = signal(self._get("scope:channelx:xy-signal")) if self._get("scope:variant") == 1 else \
                [50.0 * k / self.N for k in range(self.N)]
            return encode_blocks([float_block("x", x), float_block("y", signal(self._get("scope:channel1:signal"))),
                                  float_block("Y", signal(self._get("scope:channel2:signal")))])

    def _candidates_blob(self) -> bytes:
        from .dlcpro import encode_blocks, points_block

        with self.mutex:
            blocks = [points_block("c", self.cands)]
            if self.lockpoint:
                blocks.append(points_block("l", [self.lockpoint]))
            return encode_blocks(blocks + [("s", bytes([self.state()[0]]))])

    def _select(self, x, y, kind):
        with self.mutex:
            for cx, cy, ct in self.cands:
                if abs(cx - x) <= 0.01 and abs(cy - y) <= 0.05 * max(cy, 0.1) and kind == ord(ct):
                    self.lockpoint = (cx, cy, ct)
                    return ""
            raise CommandError("-7 lockpoint not found")

    # ------------------------------------------------------------------ SHG
    def shg_state(self):
        with self.mutex:
            if not self._get("nlo:shg:lock:lock-enabled"):
                return 0, "off"
            comps = self._comps()
            if not comps or max(p for p, _ in comps) < self.shg_least or self._broad(comps):
                return 6, "relocking"
            return 5, "locked"

    def _broad(self, comps) -> bool:
        """Its light broadband (collapse: running on two modes at once)?"""
        return self.collapse and len(comps) > 1

    def _intra(self, s: float, comps) -> float:
        """Intra-cavity signal at SHG piezo voltage s, for the master's modes [(power, GHz)]."""
        if self._broad(comps):
            return self.shg_floor
        w = 1.0 / self.shg_finesse
        out = 0.0
        for power, ghz in comps:
            ph = ghz / self.shg_fsr + s / self.shg_vfsr + self.shg_phase
            for off, h in ((0.0, 1.0),) + self.shg_tem:
                u = (ph - off) % 1.0
                u = min(u, 1.0 - u)
                out += power * h / (1 + (2 * u / w) ** 2)
        return self.shg_floor + self.shg_h * out

    def _comps(self):
        """The master's modes as they reach the SHG cavity: none with the TA off (or not lasing). Only
        looked at: settling the laser here (a poll of the SHG lock's state, say) would take a hop
        away from the cavity lock, which must see it."""
        v, i = self._vi()
        if self.ta is not None and not self.ta.on():
            return []
        return self.ecdl.components(v + self.dv, i)

    def _intra_now(self) -> float:
        with self.mutex:
            comps = self._comps()
            if self.shg_state()[0] == 5:
                main = max((p for p, _ in comps), default=0.0)
                if self.shg_slope:  # (its master's power with its current: a little more light, whatever its mode)
                    i = self._vi()[1]
                    if self.shg_i0 is None:
                        self.shg_i0 = i
                    main *= 1.0 + self.shg_slope * (i - self.shg_i0)
                return self.shg_floor + self.shg_h * main + self.rng.gauss(0.0, self.shg_noise)
            s = self._get("nlo:shg:scan:offset")
            if self._get("nlo:shg:scan:enabled"):
                s += self._get("nlo:shg:scan:amplitude") * (self.rng.random() - 0.5)
            return self._intra(s, comps) + self.rng.gauss(0.0, self.shg_noise)

    def _shg_power(self) -> float:
        with self.mutex:
            if self.shg_state()[0] == 5:
                return 25.0 * max((p for p, _ in self._comps()), default=0.0) ** 2
            return 0.1 if self._comps() else 0.0

    def _shg_blob(self) -> bytes:
        from .dlcpro import encode_blocks, float_block

        with self.mutex:
            comps = self._comps()
            s0, amp = self._get("nlo:shg:scan:offset"), self._get("nlo:shg:scan:amplitude")
            scanning = self._get("nlo:shg:scan:enabled") and self.shg_state()[0] != 5
            rows = []
            g = 1.0 + self.rng.gauss(0.0, self.shg_jitter) if self.shg_jitter else 1.0

            def at(k):
                t = k / self.N
                return s0 + amp * ((2 * t if t < 0.5 else 2 - 2 * t) - 0.5) if scanning else s0

            for k in range(self.N):
                s = at(k)
                y = self._intra(s, comps)
                if self.shg_keeps and scanning and y > self.shg_floor + 0.01 * self.shg_h:  # (the most in its share)
                    y = max(y, *(self._intra(at(k + d / 10), comps) for d in range(-5, 6)))
                rows.append((s, (y if g == 1.0 else self.shg_floor + g * (y - self.shg_floor))
                             + self.rng.gauss(0.0, 0.003)))
            if self.shg_state()[0] == 5:
                level = self._intra_now()
                rows = [(s0, level + self.rng.gauss(0.0, 0.003)) for _ in range(self.N)]

            def signal(sig):
                if sig == 82:
                    return [r[1] for r in rows]
                if sig in (90, 91):
                    return [r[0] for r in rows]
                return [0.0] * len(rows)

            x = signal(self._get("nlo:shg:scope:channelx:xy-signal")) if self._get("nlo:shg:scope:variant") == 1 \
                else [50.0 * k / self.N for k in range(self.N)]
            ch1, ch2 = self._get("nlo:shg:scope:channel1:signal"), self._get("nlo:shg:scope:channel2:signal")
            return encode_blocks([float_block("x", x), float_block("y", signal(ch1)), float_block("Y", signal(ch2))])

    # ---------------------------------------------------------------- faults
    def jump(self, peaks: float = 1.0):
        """The lock relocks `peaks` FSR away (after a knock, say)."""
        with self.mutex:
            if self.peak is not None:
                self.peak += peaks * self.fsr * 1e-3
                v, i = self._vi()
                if not self._hold():
                    self.peak, self.dv = None, 0.0

    def blip(self, seconds: float):
        """The lock loses the laser for `seconds` (milliseconds, say) and has it again at once: only the
        transmission shows it, meanwhile."""
        with self.mutex:
            now = self.clock()
            self.blips = [b for b in self.blips if b[1] > now - 600.0] + [(now, now + seconds)]

    def knock(self, seconds: float = 1.5):
        """The lock loses the laser for a moment (a knock, say): ReLock searches `seconds`, then catches the
        resonance nearest the laser, the one it had."""
        with self.mutex:
            if self.peak is not None:
                self.peak, self.dv = None, 0.0
                self.relocks += 1
                self._search_until = self.clock() + seconds

    def settle(self, lockpoint: bool = True):
        """Start locked on the resonance at the laser, as if locked by hand (lockpoint selected)."""
        with self.mutex:
            v, i = self._vi()
            f = self._free(v, i)
            peak, h = self._nearest(f)
            if lockpoint and self.lockpoints:
                self.lockpoint = (v + (peak - f) * 1e3 / self.ecdl.kv, self.t_dc + h * self.t00, "t")
            self.dlc.params[self.p + "dl:lock:lock-enabled"] = True
            self.peak = peak
            if not self._hold():
                self.peak, self.dv = None, 0.0


class SimRecorder:
    """A DLC pro's recorder (laserN:recorder) on a FakeDLCPro: channel 1 recorded every recording-time /
    sample-count-set s once it is enabled, until it has sample-count-set samples (then it disables itself;
    the data stays until the next recording). Samples are made when they are read (get-data, binary blocks
    'x' the time in s and 'y' channel 1): level_at(times), what the input showed then, as far as the
    simulation knows it. While it records, the DLC pro refuses the scope's data, its lock going on and finding
    lock points as busy, now and then (conflicts): its data acquisition is shared."""

    LIMIT = 1 << 20
    ACQUIRES = (("get", "scope:data"), ("set", "dl:lock:lock-enabled"), ("exec", "dl:lock:find-candidates"))

    def __init__(self, dlc: "FakeDLCPro", n: int, level_at, clock=time.monotonic, seed=None):
        self.dlc, self.level_at, self.clock = dlc, level_at, clock
        self.p = p = f"laser{n}:recorder:"
        self.t0 = None     # when the recording going on began
        self.t_data = 0.0  # ...the one whose data there is
        self.done = 0      # samples of a recording that has stopped
        self.reads = 0     # get-data calls
        self.busy = False  # get-data refused while it records (as a real one might)
        self.conflicts = 0.0  # while it records, the scope's data, its laser's lock going on and finding lock points
        #                       are refused as busy this often (the DLC pro's data acquisition is shared; the lab's
        #                       refused now and then: decop -1032 "data acquisition busy")
        self.refused = 0   # ...how many times
        self._acquires = {(kind, f"laser{n}:{name}") for kind, name in self.ACQUIRES}
        self._rng = random.Random(seed)
        dlc.busy_checks.append(self._conflict)
        d = dlc.params
        d.update({
            p + "enabled": False, p + "state": lambda: self._state()[0],
            p + "state-txt": lambda: f'"{self._state()[1]}"', p + "trigger-mode": 0, p + "recording-mode": 0,
            p + "recording-time": 10.0, p + "sample-count-set": 10000, p + "sample-count-limit": self.LIMIT,
            p + "sample-count": lambda: d[p + "sample-count-set"], p + "sampling-interval": lambda: self.dt(),
            p + "sampling-rate": lambda: 1.0 / self.dt(), p + "memory-size": self.LIMIT,
            p + "inputs:channel1:signal": 0, p + "inputs:channel2:signal": -3, p + "inputs:channelx:signal": -2,
            p + "inputs:channel1:low-pass-filter:enabled": True,
            p + "inputs:channel1:low-pass-filter:cut-off-frequency": 1000.0,
            p + "data:recorded-sample-count": lambda: self.count(),
            p + "data:last-recorded-sample": lambda: self.count() - 1,
            p + "data:recorded-sampling-interval": lambda: self.dt(),
        })
        dlc.on_set[p + "enabled"] = self._enabled
        dlc.commands[p + "data:get-data"] = self._get_data

    def dt(self) -> float:
        d = self.dlc.params
        return d[self.p + "recording-time"] / max(d[self.p + "sample-count-set"], 1)

    def _enabled(self, on: bool):
        if on:
            self.t0 = self.t_data = self.clock()
            self.done = 0
        elif self.t0 is not None:
            self.done, self.t0 = self.count(), None

    def count(self) -> int:
        size = self.dlc.params[self.p + "sample-count-set"]
        if self.t0 is None:
            return self.done
        n = min(int((self.clock() - self.t0) / self.dt()), size)
        if n >= size:  # full: it stops
            self.done, self.t0 = size, None
            self.dlc.params[self.p + "enabled"] = False
        return n

    def _state(self):
        if self.t0 is not None:
            return 1, "recording"
        return (2, "finished") if self.done else (0, "idle")

    def recording(self) -> bool:
        return self.t0 is not None and self.count() < self.dlc.params[self.p + "sample-count-set"]

    def _conflict(self, kind: str, name: str) -> bool:
        """Refuse that now, as busy? (conflicts)"""
        if not self.conflicts or (kind, name) not in self._acquires or not self.recording():
            return False
        hit = self._rng.random() < self.conflicts
        self.refused += hit
        return hit

    def _get_data(self, start, count):
        from .dlcpro import encode_blocks, float_block

        start, count = int(start), int(count)
        n = self.count()
        if self.busy and self.t0 is not None:
            raise CommandError("-11 busy recording")
        if start < 0 or count <= 0 or start >= max(n, 1):
            raise CommandError("-3 no such samples")
        ks = range(start, min(start + count, n))
        dt = self.dt()
        times = [self.t_data + k * dt for k in ks]
        self.reads += 1
        blob = encode_blocks([float_block("x", [k * dt for k in ks]), float_block("y", self.level_at(times))])
        return "&" + base64.b64encode(blob).decode()


class SimLaser:
    """One laser on the wavemeter.

    With a controller: an ECDL tuned by that controller's scan offset and diode current, drifting
    by itself, and optionally locked to a reference cavity by its (simulated) DLC pro lock, with an
    SHG stage (`lock`, a SimLocked, made with lock_it()). cavity=True: the demo's reference laser,
    locked to its cavity by something the program does not see, so a fixed frequency unless a
    fault is injected. Its temperature is its controller's (dl:tc:temp-act, from where it was set
    when this was made: ECDL.T), and its own photodiode is its controller's dl:pd:photodiode.
    reading() is what the wavemeter reads of it with all its details (SimCCD: `ccd`)."""

    def __init__(self, ch, wavelength_nm, tuning=0.4, dlc=None, n=1, offset0=70.0,
                 drift=3.0, signal=True, cavity=False, lock=None, seed=None, dac=None):
        """dac: (a dac.SimBoard, its output, the output fed forward or None, GHz per V of that): a laser without a
        digital controller, its piezo driver (tuning: GHz per V at the output, about offset0) and its current fed
        by the board's outputs."""
        self.ch, self.f0 = ch, C_NM_THZ / wavelength_nm
        self.dac = dac
        self.tuning = tuning      # GHz per V of scan offset (sign matters)
        self.dlc, self.n, self.offset0 = dlc, n, offset0
        self.drift = drift        # MHz/sqrt(s) random walk of a free-running laser
        self.signal, self.cavity = signal, cavity
        self.walk = 0.0
        self.t = time.monotonic()
        self.phase = random.uniform(0, 2 * math.pi)
        self.hop = 0.0            # MHz: a cavity-locked laser on another mode
        self._hop_until = math.inf
        self._unlocked_until = self._dark_until = 0.0
        self.ecdl = None
        self.lock = lock          # SimLocked: its DLC pro locks it to a cavity
        self.beat = None          # simsls.SimPll: an SLS PLL beat-locks it to another laser
        self.wobble = 0.0         # MHz: its own drift, as last worked out
        self.misread = 0.0        # MHz the wavemeter reads it off by, it alone (its channel's calibration, say)
        self._mutex = threading.RLock()  # (its PLL settles it too, from another thread: simsls.SimPll.update)
        self.ccd = SimCCD(seed=seed)  # the wavemeter's view of it, in detail
        self.t_ref = None         # °C: its controller's temperature when this was made (ECDL.T is from there)
        if dlc is not None:
            self.ecdl = ECDL(self.f0, kv=tuning, v0=offset0, i0=dlc.current_act(n), seed=seed)
            for name in (CURRENT_SET, SCAN_OFFSET, PIEZO_SET):
                dlc.on_set[f"laser{n}:{name}"] = self._settle
            self.t_ref = dlc.params.get(f"laser{n}:dl:tc:temp-set")
            dlc.params[f"laser{n}:dl:pd:photodiode"] = lambda: self.ecdl.photodiode(self.dlc.current_act(self.n))

    def _settle(self, _value):
        """At every change of its current or offset, as it is made: the laser follows it, hopping on
        the way as it would (else it would only see where a quick ramp ends up)."""
        with self._mutex:
            if self.lock is None or not self.lock.locked():  # (locked, its lock follows it)
                self._warm()
                self.ecdl.lase(*self._vi())

    def _warm(self):
        """Its temperature, as its controller has it now (K from where it began)."""
        if self.t_ref is not None:
            self.ecdl.T = self.dlc.temp_act(self.n) - self.t_ref

    def reading(self, now: float, wavemeter: "SimWavemeter", patterns: bool = False):
        """What the wavemeter reads of it now, in detail: (the raw value, as wlmData's GetFrequencyNum gives it, the
        reading's extra, s it took)."""
        f = self.true_freq(now)
        with self._mutex:
            if self.ecdl is None:
                comps, mw, i, f0 = ([(1.0, 0.0)] if f is not None else []), 10.0, 0.0, self.f0
            else:
                v, i = self._vi()
                comps = self.ecdl.components(v, i) if f is not None else []
                mw, f0 = self.ecdl.power(i), self.ecdl.f0
        raw = wavemeter.read(f + self.misread * 1e-6, now) if f is not None else math.nan
        value, extra, ms = self.ccd.measure(comps, mw, i, raw, f0, patterns)
        return value, extra, ms / 1e3

    def lock_it(self, **kwargs) -> "SimLocked":
        """Let its DLC pro lock it to a reference cavity with a resonance where it is now; see SimLocked."""
        self.lock = SimLocked(self.dlc, self.n, self.ecdl, self.ecdl.freq(self.offset0, self.dlc.current_act(self.n)),
                              **kwargs)
        return self.lock

    def true_freq(self, now: float):
        """Where the laser really is (THz), or None when no light reaches the wavemeter."""
        if not self.signal or now < self._dark_until:
            return None
        with self._mutex:
            dt, self.t = max(now - self.t, 0.0), now
            if self.cavity:
                if now >= self._hop_until:
                    self.hop, self._hop_until = 0.0, math.inf
                mhz = self.hop
                if now < self._unlocked_until:  # free running, swept by the relock search
                    self.walk += random.gauss(0.0, 20.0 * math.sqrt(dt))
                    mhz += self.walk + 300.0 * math.sin(2 * math.pi * now / 4.0)
                else:
                    self.walk = 0.0
                return self.f0 + mhz * 1e-6
            self.walk += random.gauss(0.0, self.drift * math.sqrt(dt))
            wobble = self.walk + 20.0 * math.sin(now / 30.0 + self.phase)  # MHz
            if self.dac is not None:  # its piezo driver and current fed by an analog output board
                board, ao, ff, ff_ghz = self.dac
                ghz = self.tuning * (board.volts[ao] - self.offset0) + (ff_ghz * board.volts[ff] if ff is not None
                                                                        else 0.0)
                return self.f0 + ghz * 1e-3 + wobble * 1e-6
            if self.ecdl is None:
                return self.f0 + wobble * 1e-6
            self.wobble = wobble
            v, i = self.dlc.piezo(self.n), self.dlc.current_act(self.n)
            self._warm()
            f = self.ecdl.freq(v, i, wobble) if self.lock is None else self.lock.frequency(wobble)
            if self.beat is not None and math.isfinite(f):
                f = self.beat.held(now, f)  # (its PLL holding it: its master's frequency plus the beat)
            return f if math.isfinite(f) else None  # not lasing

    # faults of a laser with a controller
    def hop_mode(self, direction: int = 1):
        """The diode warms or cools a little: the laser hops one mode up (+1) or down (-1)."""
        with self._mutex:
            e = self.ecdl
            lo, hi = e.limits()
            e.nudge(e.misalignment(e.m, *self._vi()) - ((lo - 0.3) if direction > 0 else (hi + 0.3)))

    def stop_lasing(self, ase: float | None = None):
        """The current dips for a moment and the laser stops lasing; at its current it does not start
        again by itself (if it has a lasing threshold, ECDL.i_stop and i_start). ase: from now on, not
        lasing it still sends that fraction of its power to the TA (ECDL.ase)."""
        with self._mutex:
            if ase is not None:
                self.ecdl.ase = ase
            self.ecdl.stop()
            if self.lock is not None and self.lock.locked():
                self.lock.peak, self.lock.dv = None, 0.0

    def go_multimode(self, direction: int = 1):
        """The diode drifts to where a neighbouring mode takes a third of the power, without a hop (its
        cavity lock, if any, then keeps losing it: SimLocked.SLIP)."""
        with self._mutex:
            e = self.ecdl
            a = e.misalignment(e.m, *self._vi())
            edge, full = e.zone(direction)
            e.nudge(a - direction * (edge + 0.66 * (full - edge)))

    def _vi(self):
        v = self.dlc.piezo(self.n) + (self.lock.dv if self.lock is not None else 0.0)
        return v, self.dlc.current_act(self.n)

    # faults of the reference laser (cavity=True)
    def mode_hop(self, mhz: float, seconds: float | None = None):
        self.hop = mhz
        self._hop_until = time.monotonic() + seconds if seconds else math.inf

    def unlock(self, seconds: float):
        self._unlocked_until = time.monotonic() + seconds

    def dark(self, seconds: float):
        self._dark_until = time.monotonic() + seconds


class SimSource(Source):
    """Cycles through the lasers like a fibre switch, one exposure per channel, skipping those whose 'Use' is
    unticked (use: switch() ticks and unticks it as this program would, untick() and tick() as someone at the
    WLM software would). A channel ticked again shows its old value until it is measured anew, as the WLM's
    does. A channel said in detail (detail) is measured as SimLaser.reading has it: its exposure on auto, and
    as long as that takes. dark_exposure (s; None: as any other): how long it exposes a channel without light, its
    exposure on auto gone to its longest, every other channel read that much more seldom."""

    label = "simulation"
    model = "simulated WS7"
    switchable = True
    details = True
    restartable = True
    RESTART_S = 2.0  # s its simulated WLM software takes to restart

    def __init__(self, sink, lasers, exposure=0.02, wavemeter=None, serial=None, model=None, demo=None):
        """serial, model: the simulated wavemeter's (serial None: it does not say); demo: where select() finds
        another one's lasers (Demo.meter)."""
        super().__init__(sink, exposure)
        self.lasers = lasers
        self.wavemeter = wavemeter or SimWavemeter()
        self.use = {laser.ch: True for laser in lasers}
        self.switched = []   # (ch, on): what switch() did, in order
        self._shown = {}     # ch -> the value it shows (kept while it is not measured)
        self._again = set()  # ticked again: shows its old value once more, then is measured
        self.wanted, self._model, self.demo = serial, model or type(self).model, demo
        self._selects = []   # another simulated wavemeter to read (select), on this thread
        self.stuck = False   # its WLM software stuck (stall): its readings frozen until it is restarted
        self.dark_exposure = None

    def select(self, serial):
        """Read that simulated wavemeter (of the demo's) from now on, in a moment."""
        self._selects.append(serial)

    def _select_now(self):
        serial = self._selects.pop()
        self._selects.clear()
        found = self.demo.meter(serial) if self.demo is not None else None
        if found is None or serial == self.wanted:
            return
        self.wanted, self._model, self.lasers, self.wavemeter = serial, *found
        self.use = {laser.ch: True for laser in self.lasers}
        self._shown, self._again = {}, set()
        self._last, self._stale, self._active, self._off = {}, {}, None, None
        self._set_meter(self._model, serial)

    def stall(self):
        """Its WLM software stops measuring (an exception of its own, its dialog waiting for a click): the readings it
        shows stay as they are, until it is restarted."""
        self.stuck = True

    def _restart_wlm(self, why: str):
        """Its simulated WLM software restarted: RESTART_S, then measuring again."""
        self._restarting(why)
        if self._stop_ev.wait(self.RESTART_S):
            return
        self.stuck = False
        self._set_state(True)
        self._restart_over(True, f"the WLM software restarted (it was {why})")

    def cavity_laser(self):
        return next((laser for laser in self.lasers if laser.cavity), None)

    def laser(self, ch: int):
        return next((laser for laser in self.lasers if laser.ch == ch), None)

    def untick(self, ch: int):
        """Someone unticks the channel's 'Use' in the WLM software (for a faster rate on theirs, say)."""
        self.use[ch] = False

    def tick(self, ch: int):
        self._use(ch, True, record=False)

    def _use(self, ch: int, on: bool, record: bool = True) -> str:
        if ch not in self.use:
            return "channel not available"
        if on and not self.use[ch]:
            self._again.add(ch)
        self.use[ch] = on
        if record:
            self.switched.append((ch, on))
        return ""

    def _channels(self):
        used = [laser for laser in self.lasers if self.use.get(laser.ch, True)]
        self._set_active([laser.ch for laser in used], [laser.ch for laser in self.lasers if laser not in used])
        return used

    def run(self):
        if self.wanted:
            self._set_meter(self._model, self.wanted)
        self._channels()
        self._set_state(True)
        i, next_check = 0, 0.0
        while not self._stop_ev.wait(self.interval):
            if self._selects:
                self._select_now()
            self._do_switches(self._use)
            used = self._channels()
            if time.monotonic() >= next_check:  # (its WLM software stuck: restarted)
                next_check = time.monotonic() + 1.0
                why = self._stuck(time.monotonic())
                if why:
                    self._restart_wlm(why)
                    continue
            if not used or self.stuck:
                continue
            laser = used[i % len(used)]
            i += 1
            now = time.monotonic()
            if laser.ch in self._again:
                self._again.discard(laser.ch)
                if laser.ch in self._shown:  # its old value, once more
                    self._push({laser.ch: self._shown[laser.ch]}, now)
                    continue
            patterns = self._detail.get(laser.ch)
            if patterns is not None:  # in detail: an exposure as long as auto exposure has it
                value, extra, took = laser.reading(now, self.wavemeter, patterns)
                self._exposed(laser.ch, extra)
                if extra.get("patterns") and not self.pattern_info:
                    self.pattern_info = {k: (len(a), a.itemsize) for k, (_, a) in extra["patterns"].items()}
                if self._stop_ev.wait(took):
                    break
                self._shown[laser.ch] = value
                self._push({laser.ch: value}, time.monotonic(), {laser.ch: extra})
                continue
            f = laser.true_freq(now)
            if f is None and self.dark_exposure:  # (nothing to see: its longest exposure, to see nothing)
                if self._stop_ev.wait(self.dark_exposure):
                    break
                now = time.monotonic()
                f = laser.true_freq(now)
            value = self._shown[laser.ch] = (-1.0 if f is None  # -1: no signal
                                             else self.wavemeter.read(f + laser.misread * 1e-6, now))
            self._push({laser.ch: value}, now)


class Demo:
    """Three fake controllers: two with two DL pros each, wavemeter-locked (the 423 nm one's scan generator drives its
    current, as on the lab's second TA-SHG pro: its piezo is set by dl:pc:voltage-set); one with a TA-SHG pro
    whose DLC pro locks its master to a reference cavity (lockpoint selected by hand, PDH through
    a FALC pro) and its SHG cavity to the master, and feeds its piezo forward to its current (the
    measured current is 0.42 mA below the set one); its master stops lasing 1.3 mA below its
    current, its TA switches itself off after 5 s without seed, and its lock searches a moment after
    a hop before it catches a peak again. Plus a channel without light, and a 729 nm laser locked to
    a cavity: the reference."""

    CHANNELS = [  # ch, vacuum wavelength (nm), tuning (GHz/V), controller, laser, name
        (1, 396.959120, +0.35, 0, 1, "397"),
        (2, 866.452050, -0.30, 0, 2, "866"),
        (3, 854.443950, +0.40, 1, 1, "854"),
        (4, 422.791900, +0.30, 1, 2, "423"),
        (5, 780.241210, +0.30, None, 0, "780"),
        (6, 729.347520, 0.0, None, 0, "729 ref"),
        (7, 739.052750, +0.40, 2, 1, "739 SHG"),
    ]
    REFERENCE = 6
    SHG = 7  # cavity-locked by its DLC pro: try the mode-hop recovery on it
    DAC = 8  # with dac=True: a laser without a digital controller, on a simulated analog output board
    DAC_LASER = (8, 935.17976, 8.0, 2, 3, 0.4, "935 (DAC)")  # ch, nm, GHz/V, output, feed-forward output, GHz/V, name
    SECOND = [  # meters=2: a second wavemeter on the same PC, with lasers of its own (controller 3: a fourth DLC pro)
        (1, 369.524540, +0.30, 3, 1, "369 Yb"),
        (2, 398.910750, +0.30, 3, 2, "399 Yb"),
        (3, 638.610400, +0.40, None, 0, "638"),
    ]
    MODELS = ("simulated WS7", "simulated WS6")
    MASTER, SLAVE = 9, 10  # beat=True: the 739 SHG's sisters on the SLS cavity: a master an SLS Laser Servo locks to
    MASTER_NM = 739.050800  # it (P1029D), a slave an SLS PLL beat-locks BEAT_MHZ above the master (P1029H; or a
    BEAT_MHZ = 80.0         # 3-channel PLL's servo beat_servo; beat_offset: MHz above it instead, an AOM making up the
    #                         rest), with its manual lock; the slave a TA-SHG pro whose TA
    #                         switches itself off after 3 s without seed, that stops lasing 1.3 mA below its current

    def __init__(self, discovery_port=DISCOVERY_PORT, wavemeter=None, exposure=0.02, dac=False, meters=1,
                 serials=None, beat=False, beat_servo=0, beat_offset=None, beat_slow=True, beat_shg=False):
        """meters: 2, a second simulated wavemeter on this PC (SECOND); serials: the simulated wavemeters' serial
        numbers (else 1001, 1002); beat: the master and slave of an SLS beat lock (MASTER, SLAVE: simsls.py), its PLL
        with its slow servo unused if not beat_slow (as on Sirius), its slave with an SHG stage with beat_shg
        (slave_shg)."""
        self.dlcs = [
            FakeDLCPro("SIM-000123", "Ca+ blue", {1: {"product": "DL pro 397"}, 2: {"product": "DL pro 866"}}),
            FakeDLCPro("SIM-000456", "Ca+ red", {1: {"product": "DL pro 854"},
                                                 2: {"product": "DL pro 423", "scan_out": OUT_CC}}),
            FakeDLCPro("SIM-000789", "Yb+ SHG", {1: {"product": "TA-SHG pro 739", "scan": True,
                                                    "feedforward": -0.006}}),  # measured 0.42 mA below set
        ]
        if meters > 1:
            self.dlcs.append(FakeDLCPro("SIM-000999", "Yb+ cooling", {1: {"product": "DL pro 369"},
                                                                      2: {"product": "DL pro 399"}}))
        self.sister = None
        if beat:
            self.sister = FakeDLCPro("SIM-000555", "Yb+ SHG sister", {1: {"product": "TA-SHG pro 739 (slave)"}})
            self.dlcs.append(self.sister)
        try:
            self.responder = FakeDiscovery(self.dlcs, port=discovery_port)
        except OSError:  # port taken: the GUI gets the devices directly instead
            self.responder = None
        self.lasers = [
            SimLaser(ch, wl, k, self.dlcs[c] if c is not None else None, n,
                     drift=0.5 if ch == self.SHG else 3.0,
                     signal=c is not None or ch == self.REFERENCE, cavity=ch == self.REFERENCE)
            for ch, wl, k, c, n, _ in self.CHANNELS
        ]
        for laser in self.lasers:  # the DL pros stop lasing 2 mA above their threshold, and start again only 5 mA above
            if laser.ecdl is not None and laser.ch != self.SHG:  # (where a laser map finds them)
                laser.ecdl.i_stop, laser.ecdl.i_start = laser.ecdl.i_th + 2.0, laser.ecdl.i_th + 5.0
        shg = self.laser(self.SHG)
        e = shg.ecdl  # a master whose modes go multimode well before they hop, quietly for the wavemeter,
        e.multimode, e.hysteresis, e.mm_noise = 0.9, 0.4, 0.004  # and that stops lasing 1.3 mA below its
        e.i_stop, e.i_start = e.i0 - 1.3, e.i0 + 2.4  # current, starting again only 2.4 mA above it
        shg.lock_it(shg=True, lockpoints=True, pdh_dc=0.009, hop_search=SimLocked.SEARCH_S)
        self.dlcs[2].params["laser1:amp:seed-limits:power-min-shutdown-delay"] = 5.0
        shg.lock.settle()
        self.wavemeter = wavemeter or SimWavemeter()
        self.exposure = exposure
        self.names = {ch: name for ch, *_, name in self.CHANNELS}
        self.targets = ["127.0.0.1"]  # never broadcast on the real LAN in demo mode
        self.extra_devices = [] if self.responder else [d.key for d in self.dlcs]
        self.board = None
        if dac:  # an old laser: its piezo driver on output 2 of a simulated board, its current fed forward on 3
            number = max(daclib.SIM_BOARDS, default=-1) + 1
            self.board = daclib.SIM_BOARDS[number] = daclib.SimBoard(number)
            self.dac_key = daclib.key("sim", number)
            ch, nm, ghz, ao, ff, ff_ghz, name = self.DAC_LASER
            self.lasers.append(SimLaser(ch, nm, ghz, offset0=0.3, drift=3.0, dac=(self.board, ao, ff, ff_ghz)))
            self.names[ch] = name
        self.sls, self.pdh, self.pll, self.beat_nm, self.slave_shg = [], None, None, {}, None
        if beat:
            self._beat_pair(beat_servo, beat_offset, beat_slow, beat_shg)
        self.serials = list(serials or [1001 + k for k in range(meters)])[:meters]
        self.meters = {self.serials[0]: (self.MODELS[0], self.lasers, self.wavemeter)}
        self.second_names = {}
        if meters > 1:  # (its own drift: another wavemeter)
            lasers = [SimLaser(ch, wl, k, self.dlcs[c] if c is not None else None, n, drift=3.0)
                      for ch, wl, k, c, n, _ in self.SECOND]
            self.meters[self.serials[1]] = (self.MODELS[1], lasers, SimWavemeter())
            self.second_names = {ch: name for ch, *_, name in self.SECOND}

    def _beat_pair(self, servo: int, offset=None, slow: bool = True, shg: bool = False):
        from .simsls import FakeSls, SimPdh, SimPll

        offset = self.BEAT_MHZ if offset is None else offset
        f_m = C_NM_THZ / self.MASTER_NM
        slave_nm = C_NM_THZ / (f_m + (offset + 25.0) * 1e-6)  # (by itself 25 MHz off its beat point)
        master = SimLaser(self.MASTER, self.MASTER_NM, 0.0, None, 0, cavity=True)
        slave = SimLaser(self.SLAVE, slave_nm, +0.40, self.sister, 1, drift=0.5)
        e = slave.ecdl
        e.i_stop, e.i_start = e.i0 - 1.3, e.i0 + 2.4  # (stops lasing 1.3 mA below, starts again only 2.4 mA above)
        ta = SimTA(self.sister, 1, e, delay=3.0)
        if shg:
            self.slave_shg = SimShg(slave, ta)
        self.pdh = SimPdh(master, FakeSls("P1029D"))
        self.pll = SimPll(FakeSls("P1029F" if servo else "P1029H"), slave, master, self.pdh, beat=self.BEAT_MHZ,
                          servo=servo, offset=offset, slow_servo=slow)
        self.pll.hold()
        self.sls = [self.pdh.sls, self.pll.sls]
        self.lasers += [master, slave]
        self.names.update({self.MASTER: "739 master", self.SLAVE: "739 slave"})
        self.beat_nm = {self.MASTER: self.MASTER_NM, self.SLAVE: C_NM_THZ / (f_m + offset * 1e-6)}

    def make_source(self, sink, serial=None, model="", interval=None, channels=None):
        """A source for the sink: of the first simulated wavemeter, or of the one with that serial number."""
        serial = serial if serial in self.meters else self.serials[0]
        model, lasers, wavemeter = self.meters[serial]
        return SimSource(sink, lasers, self.exposure, wavemeter, serial=serial, model=model, demo=self)

    def meter(self, serial):
        """A simulated wavemeter's (model, lasers, its error), or None."""
        return self.meters.get(serial)

    def scan(self) -> list:
        """The simulated wavemeters of this simulated PC (as WlmHub.scan)."""
        return [Found(k, self.meters[s][0], s) for k, s in enumerate(self.serials)]

    @staticmethod
    def free(serial) -> bool:
        return True

    @staticmethod
    def swap(a, b):
        wa, wb = a.wanted, b.wanted
        a.select(wb)
        b.select(wa)

    def laser(self, ch: int) -> SimLaser:
        return next(laser for laser in self.lasers if laser.ch == ch)

    def wavelength(self, ch: int) -> float:
        if self.board is not None and ch == self.DAC:
            return self.DAC_LASER[1]
        if ch in self.beat_nm:
            return self.beat_nm[ch]
        return next(wl for c, wl, *_ in self.CHANNELS if c == ch)

    def close(self):
        for unit in self.sls:
            unit.close()
        if self.responder:
            self.responder.close()
        for d in self.dlcs:
            d.close()
        if self.board is not None:
            daclib.SIM_BOARDS.pop(self.board.number, None)
