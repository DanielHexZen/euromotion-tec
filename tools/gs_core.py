#!/usr/bin/env python3
"""Logic of the ground-station GUI (tools/gs_gui.py), without Tk: build detection, ports, session log,
H11b checks, doc writer, map tagger. Decisions G-1 ... G-15 in docs/GS_GUI_PLAN.md, D-100.

Builds on tools/gs_log.py (codec, uplink rule, CSV sink, name tables). Standard library only; pyserial is
needed for real ports (PortThread), not for the selftest.

    python3 tools/gs_core.py --selftest
"""
import csv
import io
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gs_log as L          # noqa: E402
import course_gen as CG     # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FW = "Challenge_TestHC/Core/Inc/"
DATA = os.path.join(ROOT, "tools", "data")
DOC4 = os.path.join(ROOT, "docs", "PHASE4_TELEMETRY.md")
SPEC = os.path.join(ROOT, "docs", "FIRMWARE_SPEC.md")


# ---- build detection (G-2) ---------------------------------------------------------------------------

def git(repo, *args):
    r = subprocess.run(["git", "-C", repo] + list(args), capture_output=True, text=True)
    return r.stdout if r.returncode == 0 else None


def hash_forms(h):
    """The firmware sends strtoul(BUILD_GIT, 16): a short hash with a leading zero loses it, so try 7 and 8 digits."""
    return ["%07x" % h, "%08x" % h] if h else []


def resolve_commit(repo, h):
    for c in hash_forms(h):
        out = git(repo, "rev-parse", "--verify", "--quiet", c + "^{commit}")
        if out:
            return out.strip()
    return None


def parse_par_table(text):
    """par_table.h -> list of dict(id, name, default, unit, min, max, flags). A value that is a macro stays None."""
    def num(s):
        try:
            return float(s.strip().strip("()").rstrip("fF"))
        except ValueError:
            return None
    rows = []
    for m in re.finditer(r'X\(\s*(\d+)\s*,\s*(\w+)\s*,\s*([^,]+?)\s*,\s*"([^"]*)"\s*,\s*([^,]+?)\s*,\s*([^,]+?)\s*,'
                         r'\s*([A-Z_|\s]+?)\s*\)', text):
        rows.append(dict(id=int(m[1]), name=m[2], default=num(m[3]), unit=m[4], min=num(m[5]), max=num(m[6]),
                         flags=m[7].replace(" ", "")))
    return rows


def parse_enum(text, tname, prefix=""):
    m = re.search(r"typedef enum\s*\{([^}]*)\}\s*" + tname + r"\s*;", text)
    if not m:
        return []
    body = re.sub(r"/\*.*?\*/", "", m[1], flags=re.S)
    names = [e.split("=")[0].strip() for e in body.split(",") if e.strip()]
    return [n[len(prefix):] if n.startswith(prefix) else n for n in names]


class Build:
    """What the HELLO hash says about the flashed firmware: catalogue, names, phase (G-2)."""

    def __init__(self, ref, label, par_text, msn_text, dirty=False, fw=None):
        self.ref, self.label, self.dirty, self.fw = ref, label, dirty, fw
        self.params = parse_par_table(par_text) if par_text else []
        self.by_id = {p["id"]: p for p in self.params}
        self.by_name = {p["name"]: p for p in self.params}
        self.modes = parse_enum(msn_text, "msn_mode_t", "MSN_") if msn_text else []
        st = parse_enum(msn_text, "msn_state_t", "MSN_") if msn_text else []
        self.states = [s.replace("AUTO_NONE", "NONE") for s in st if s != "AUTO_N"]
        # the phase comes from the catalogue at that commit, not from branch ancestry (phase 4 is an ancestor of 7)
        if 675 in self.by_id or 759 in self.by_id:
            self.phase = "phase7"
        elif 901 in self.by_id:
            self.phase = "phase4"
        else:
            self.phase = "no-binary"
        c = self.by_id.get(901)
        self.com1_default = int(c["default"]) if c and c["default"] is not None else None

    def apply_names(self):
        """Make gs_log name the modes and states of this build (tables are module level lists there)."""
        if self.modes:
            L.MODES[:] = self.modes
        if self.states:
            L.STATES[:] = self.states

    def summary(self):
        return "%s (%s, %d parameters%s)" % (self.label, self.phase, len(self.params),
                                             ", DIRTY: catalogue may not match" if self.dirty else "")


PHASE_REFS = {"phase4": ["origin/phase4-telemetry", "phase4-telemetry"],
              "phase7": ["HEAD", "origin/phase7-integration", "phase7-integration"]}


def load_build(repo, ref, label, dirty=False, fw=None):
    par = git(repo, "show", "%s:%spar_table.h" % (ref, FW))
    msn = git(repo, "show", "%s:%smsn.h" % (ref, FW))
    return Build(ref, label, par, msn, dirty, fw) if par else None


def detect_build(repo, hello, manual=None):
    """hello: dict of the HELLO CSV fields. manual: 'phase4' | 'phase7' when the hash is unknown. -> Build or None."""
    fw = "%d.%d" % (hello["fw_major"], hello["fw_minor"]) if hello else None
    dirty = bool(hello and hello["dirty"])
    sha = resolve_commit(repo, hello["git_hash"]) if hello else None
    if sha:
        return load_build(repo, sha, "%s fw %s" % (sha[:7], fw), dirty, fw)
    for ref in PHASE_REFS.get(manual or "", []):
        b = load_build(repo, ref, "%s (chosen by hand%s)" % (manual, ", hash unknown" if hello else ""), dirty, fw)
        if b:
            return b
    return None


# ---- ports (G-5, G-4, G-6) ---------------------------------------------------------------------------

def printable(d):
    return all(b in (9, 10, 13) or 32 <= b < 127 for b in d)


class Port:
    """One serial port, no thread: feed() takes received bytes, poll_tx() gives the next bytes to send."""

    def __init__(self, name, role, baud, vid, outdir, t0=None):
        self.name, self.role, self.baud, self.vid = name, role, baud, vid     # role: "usb" | "radio"
        self.dir = os.path.join(outdir, name)
        os.makedirs(self.dir, exist_ok=True)
        self.t0 = t0 if t0 is not None else time.monotonic()
        self.dec, self.sink, self.up = L.Decoder(vid), L.Sink(self.dir), L.Uplink()
        self.raw = open(os.path.join(self.dir, "raw.bin"), "wb")
        self.transcript = open(os.path.join(self.dir, "console.txt"), "w", encoding="utf-8")
        self.mode, self.last_frame, self.linebuf = "unknown", -1e9, bytearray()
        self.txq, self.tx_seq, self.wait_until = deque(), 0, 0.0
        self.hist = {"telem_fast": deque(maxlen=6000), "telem_slow": deque(maxlen=600)}
        self.hello, self.out, self.last_desc = None, deque(maxlen=2000), {}
        self.auto_bin, self.bin_tries, self.bin_sent, self.opened = True, 0, -1e9, None
        self.bin_done = False              # auto-BIN works only until the first binary frame after connect
        self.hello_tries, self.hello_t = 0, -1e9
        self.text_only = False
        self.loss_hist, self._loss_t, self._loss_prev = deque(maxlen=7200), 0.0, deque(maxlen=10)
        self.ping_every, self._ping_t = 0.0, None
        self.seen_text, self.bin_probe = False, 0.0
        self.params = {}                   # id -> (value, result, time) of the last PARAM_VAL
        self.param_n = {}                  # id -> how many PARAM_VAL / "P<id> name=value" lines were received
        self.pset_n, self.pset_t, self.pset_r = {}, {}, {}   # id -> PSETs sent, time of the last, reply count at that moment
        self.events = deque(maxlen=200)    # (rel s, text) of EVENT frames, named by gs_log

    # -- receive
    def feed(self, data, now):
        if self.opened is None:
            self.opened = now
        self.raw.write(data)
        rel = now - self.t0
        if self.role == "radio":
            self.up.on_bytes(now)
        if not printable(data) and self.mode != "bin":
            self.bin_probe = now + 0.5               # binary may have started: even printable bytes go to the decoder
        nl = b"\r\n" in data and len(data) >= 4 if self.mode == "bin" else b"\n" in data   # a lone 0x0A is binary data
        as_text = printable(data) and (nl or (now >= self.bin_probe and (
            self.mode == "text" or (self.mode == "unknown" and len(data) >= 6))))
        if as_text:
            if self.mode != "text":
                self.mode = "text"
                self.dec.buf.clear()
            self.seen_text = True
            self._text(data, rel)
            return
        frames = self.dec.feed(data)
        for f in frames:
            if self.mode != "bin":
                self.mode, self.text_only = "bin", False
            self.bin_done = True
            self.last_frame = now
            if self.role == "radio":
                self.up.on_frame()
            m = self.sink.write(f, rel)
            if not m:
                continue
            name, fields, vals = m
            row = dict(zip(fields, vals))
            if name in self.hist:
                self.hist[name].append((rel, row))
            if name == "ack" and row["type"] == 0x2F and row["result"] == 0:
                self.mode = "text"                  # MODE_TEXT acknowledged: the console is back, even if it prints nothing
            if name == "hello":
                self.hello = row
            elif name == "param_val":
                self._pval(int(row["id"]), float(row["value"]), int(row["result"]), now)
            elif name == "event":
                self.events.append((rel, L.event_text(row["code"], row["arg"])))
            line = L.describe(name, fields, vals, last=self.last_desc)
            if line:
                self.out.append(("%8.3f " % rel) + line)
                self.transcript.write("%8.3f %s\n" % (rel, line))
        if now - self._loss_t >= 1.0:
            self._loss_t = now
            self._loss_prev.append((self.sink.seq.rx, self.sink.seq.lost))
            a, b = self._loss_prev[0], self._loss_prev[-1]
            rx, lost = b[0] - a[0], b[1] - a[1]
            self.loss_hist.append((rel, 100.0 * lost / (rx + lost) if rx + lost else 0.0))

    def _pval(self, i, v, res, t):
        self.params[i] = (v, res, t)
        self.param_n[i] = self.param_n.get(i, 0) + 1

    def _text(self, data, rel):
        self.linebuf += data
        while b"\n" in self.linebuf:
            line, _, rest = bytes(self.linebuf).partition(b"\n")
            self.linebuf = bytearray(rest)
            s = line.decode("ascii", "replace").strip("\r")
            if s:
                m = re.match(r"P(\d+) \w+=(\S+) ", s.lstrip("> "))        # console reply to P<id>? / P<id>=<v>
                if m:
                    try:
                        self._pval(int(m[1]), float(m[2]), 0, time.monotonic())
                    except ValueError:
                        pass
                self.out.append(("%8.3f " % rel) + s)
                self.transcript.write("%8.3f %s\n" % (rel, s))

    # -- send (all of these only queue; poll_tx decides when)
    def send_cmd(self, text):
        """gs_log CMD string (PING, MODE=1, PSET=161:0.25, ...)."""
        self.txq.append(L.parse_cmd(text, self.vid))

    def send_console(self, line):
        self.txq.append(("raw", line.encode("ascii") + b"\r\n"))

    def bench_drive(self, cmd):
        """G-15: #TEXT, console command, BIN on one port, so a single port drives and keeps the telemetry."""
        self.txq.extend([("raw", b"#TEXT\r\n"), ("wait", 0.4), ("raw", cmd.encode("ascii") + b"\r\n"),
                         ("wait", 0.4), ("raw", b"BIN\r\n")])

    def stop_all(self):
        """G-6: in front of everything else; text port gets `s`, binary STOP and STOPALL, unknown both."""
        items = []
        if self.mode in ("text", "unknown"):
            items.append(("raw", b"s\r\n"))
        if self.mode in ("bin", "unknown"):
            items += [L.parse_cmd("STOP", self.vid), L.parse_cmd("STOPALL", self.vid)]
        for it in reversed(items):
            self.txq.appendleft(it)

    def poll_tx(self, now):
        """-> bytes to write now, or None. One item per call."""
        if self.ping_every > 0 and self.mode == "bin":
            if self._ping_t is None or now >= self._ping_t:
                self._ping_t = now + self.ping_every
                self.send_cmd("PING")
        if self.mode == "bin" and self.hello is None and self.hello_tries < 3 and not self.txq and now - self.hello_t >= 3.0:
            self.hello_t, self.hello_tries = now, self.hello_tries + 1       # BIN does not send HELLO, PING does (spec 8.4)
            self.send_cmd("PING")
        if self.auto_bin and not self.bin_done and not self.txq and self.mode != "bin" and not self.text_only \
                and self.opened is not None and now - self.opened >= 1.5 and now - self.bin_sent >= 2.0:
            if self.bin_tries >= 3:
                self.text_only = True            # no binary answer after three tries: older build, text console only
            else:
                self.bin_tries += 1
                self.bin_sent = now
                self.txq.append(("raw", b"BIN\r\n"))
        if not self.txq or now < self.wait_until:
            return None
        c = self.txq[0]
        if c[0] == "wait":
            self.txq.popleft()
            self.wait_until = now + c[1]
            return None
        if c[0] == "raw":
            if self.role == "radio" and self.mode == "bin" and not self.up.ready(now, len(c[1]) * 10.0 / self.baud):
                return None                      # a binary radio is half-duplex: stay inside the vehicle's window (8.3)
            self.txq.popleft()
            m = re.match(rb"P(\d+)=", c[1])
            if m:
                i = int(m[1])
                self.pset_n[i], self.pset_t[i], self.pset_r[i] = self.pset_n.get(i, 0) + 1, now, self.param_n.get(i, 0)
            if c[1].startswith(b"#TEXT"):
                self.mode = "text"               # we know it: the vehicle may print nothing after #TEXT
            elif c[1].startswith(b"BIN"):
                self.mode = "unknown"
            return c[1]
        fr = L.encode_frame(c[1], c[2], self.tx_seq, c[3])
        if self.role == "radio" and not self.up.ready(now, len(fr) * 10.0 / self.baud):
            return None
        self.txq.popleft()
        self.tx_seq = (self.tx_seq + 1) & 0xFF
        if self.role == "radio":
            self.up.mark_sent()
        if c[2] == L.UPLINK["PSET"]:
            i = struct.unpack("<H", c[3][:2])[0]
            self.pset_n[i], self.pset_t[i], self.pset_r[i] = self.pset_n.get(i, 0) + 1, now, self.param_n.get(i, 0)
        return fr

    def rows(self, name, win=None):
        """Recorded rows of one message type as dicts, windowed by rx_idx (i0, i1)."""
        return read_rows(self.dir, name, win)

    def flush(self):
        if self.raw.closed:
            return
        self.raw.flush()
        self.transcript.flush()
        for fh, _ in self.sink.files.values():
            fh.flush()

    def close(self):
        if self.raw.closed:
            return
        self.flush()
        self.sink.close()
        self.raw.close()
        self.transcript.close()

    def stats(self):
        buf = io.StringIO()
        L.report(self.dec, self.sink, out=buf)
        return buf.getvalue()


class PortThread(threading.Thread):
    """Runs a Port on a pyserial object (or anything with read/write/in_waiting/close)."""

    def __init__(self, port, ser):
        super().__init__(daemon=True)
        self.port, self.ser, self.stop_flag, self.error = port, ser, False, None

    def run(self):
        p = self.port
        try:
            while not self.stop_flag:
                d = self.ser.read(max(1, getattr(self.ser, "in_waiting", 0) or 1))
                now = time.monotonic()
                if d:
                    p.feed(d, now)
                else:
                    if p.opened is None:
                        p.opened = now
                tx = p.poll_tx(now)
                if tx:
                    self.ser.write(tx)
        except Exception as e:            # port unplugged: report to the GUI, do not die silently
            self.error = e
            p.out.append("PORT ERROR %s" % e)
        finally:
            try:
                self.ser.close()
            except Exception:
                pass


WARN_FLAGS = ("REFLEX", "INTERLOCK", "DEGRADED", "BAT_WARN", "MAN_TIMEOUT")      # level 1; FAULT is level 2


def alerts(p, now, alive=True):
    """Status of one port for the banner. -> (level 0 ok / 1 warning / 2 alarm, text, [(rel s, event text)]).
    Alarm: no frame for 2 s, loss over 1 % in the last 10 s, a fault flag or active faults (G-17)."""
    if p.mode != "bin":
        return (0, "text" if alive else "closed", list(p.events)[-6:])
    lvl, txt = 0, []
    if not alive:
        return (1, "port closed", list(p.events)[-6:])
    if p.last_frame > -1e8 and now - p.last_frame > 2.0:
        lvl = 2
        txt.append("NO FRAMES for %.0f s" % (now - p.last_frame))
    loss = p.loss_hist[-1][1] if p.loss_hist else 0.0
    if loss > 1.0:
        lvl = 2
        txt.append("LOSS %.1f %%" % loss)
    if p.hist["telem_fast"]:
        fl = p.hist["telem_fast"][-1][1]["flags"]
        on = [n for k, n in enumerate(L.FLAGS) if fl & (1 << k)]
        if "FAULT" in on:
            lvl = 2
            txt.append("FAULT")                          # the name follows from TELEM_SLOW (1 Hz)
        warn = [n for n in on if n in WARN_FLAGS]
        if warn:
            lvl = max(lvl, 1)
            txt.append("/".join(warn))
    if p.hist["telem_slow"]:
        sl = p.hist["telem_slow"][-1][1]
        if sl["n_faults"] > 0:
            lvl = 2
            txt = [t for t in txt if t != "FAULT"]
            txt.append("FAULT %s (%d)" % (L.FAULTS.get(sl["fault_first"], "0x%02X" % sl["fault_first"]), sl["n_faults"]))
    return (lvl, ", ".join(txt) or "ok", list(p.events)[-6:])


USB_VIDS = {0x0483: ("usb", 115200), 0x0403: ("radio", 19200)}      # ST-Link VCP, FTDI (HC-12 on FT232RL)


def list_serial():
    """-> list of dict(device, vid, role, baud, desc). Needs pyserial."""
    from serial.tools import list_ports
    out = []
    for p in list_ports.comports():
        role, baud = USB_VIDS.get(p.vid, (None, None))
        out.append(dict(device=p.device, vid=p.vid, role=role, baud=baud, desc=p.description))
    return out


# ---- presets (G-16) ------------------------------------------------------------------------------------

PRESETS = os.path.join(ROOT, "tools", "gs_presets.json")


def load_presets(path=PRESETS):
    import json
    try:
        with open(path, encoding="utf-8") as f:
            return {k: {int(i): float(v) for i, v in d.items() if not i.startswith("_")}
                    for k, d in json.load(f).items() if not k.startswith("_")}
    except FileNotFoundError:
        return {}


def save_preset(name, values, path=PRESETS):
    import json
    try:
        with open(path, encoding="utf-8") as f:
            doc = json.load(f)
    except FileNotFoundError:
        doc = {}
    doc[name] = {str(i): v for i, v in values.items()}
    with open(path, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=2, sort_keys=True)
        f.write("\n")


# ---- session and log folder (G-10) --------------------------------------------------------------------

class Session:
    """tools/data/<date>/.tmp_<time>/ while running; renamed to <label> at the end."""

    def __init__(self, datadir=DATA, vid=0x42, now=None):
        now = now or datetime.now()
        self.date, self.vid = now.strftime("%Y-%m-%d"), vid
        self.dir = os.path.join(datadir, self.date, ".tmp_" + now.strftime("%H%M%S"))
        os.makedirs(self.dir)
        self.t0, self.started = time.monotonic(), now
        self.ports, self.build, self.notes = {}, None, []
        self.marks = None                  # MapTagger, if used
        self.h11b = {}                     # step -> (state, note)
        self.param_log = []                # dict(t_s, port, id, name, old, new, readback, ok) of every Set (G-16)

    def add_port(self, name, role, baud):
        p = Port(name, role, baud, self.vid, self.dir, self.t0)
        self.ports[name] = p
        return p

    def close(self, label):
        for p in self.ports.values():
            p.close()
        if self.marks:
            self.marks.write(self.dir)
        if self.param_log:
            with open(os.path.join(self.dir, "params_changed.csv"), "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(self.param_log[0]))
                w.writeheader()
                w.writerows(self.param_log)
        label = re.sub(r"[^\w.\-]+", "_", label.strip()) or "session"
        final = os.path.join(os.path.dirname(self.dir), label)
        n = 2
        while os.path.exists(final):
            final = os.path.join(os.path.dirname(self.dir), "%s_%d" % (label, n))
            n += 1
        self.write_readme(label)
        os.rename(self.dir, final)
        return final

    def write_readme(self, label):
        b = self.build
        lines = ["# %s (%s)" % (label, self.date), "",
                 "- build: %s" % (b.summary() if b else "unknown (no HELLO, text console only)"),
                 "- started %s, length %.0f s" % (self.started.strftime("%H:%M:%S"), time.monotonic() - self.t0)]
        for p in self.ports.values():
            h = p.hello
            lines.append("- port `%s` (%s, %d Bd): mode at end %s; HELLO %s" % (
                p.name, p.role, p.baud, p.mode, ("fw %d.%d hash %07x%s course %r" % (
                    h["fw_major"], h["fw_minor"], h["git_hash"], " dirty" if h["dirty"] else "", h["course"]))
                if h else "none"))
        for p in self.ports.values():
            lines += ["", "## Link statistics `%s`" % p.name, "", "```", p.stats().rstrip(), "```"]
        dump = []
        for p in self.ports.values():
            p.flush()
            dump += [ln.split(" ", 1)[1] for ln in open(os.path.join(p.dir, "console.txt"), encoding="utf-8")
                     if "#define PAR_" in ln]
        lines += ["", "## `L` dump (parameters, from the console transcripts)", "",
                  "```" if dump else "none: run `L` on a text port (button *Dump L*) during the session"]
        if dump:
            lines += dump + ["```"]
        if self.param_log:
            lines += ["", "## Parameters changed in this session (params_changed.csv)", "",
                      "| t [s] | port | id | name | old | new | read back | ok |", "|---|---|---|---|---|---|---|---|"]
            lines += ["| %s | %s | %s | %s | %s | %s | %s | %s |" % (m["t_s"], m["port"], m["id"], m["name"], m["old"],
                                                                      m["new"], m["readback"], "yes" if m["ok"] else "NO")
                      for m in self.param_log]
        if self.h11b:
            lines += ["", "## H11b", ""] + ["- step %d: %s %s" % (k, v[0], v[1]) for k, v in sorted(self.h11b.items())]
        if self.notes:
            lines += ["", "## Notes", ""] + ["- " + n for n in self.notes]
        with open(os.path.join(self.dir, "README.md"), "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")


# ---- H11b (G-11, G-12) --------------------------------------------------------------------------------

def read_rows(d, name, win=None):
    fn = os.path.join(d, name + ".csv")
    if not os.path.exists(fn):
        return []
    out = []
    with open(fn, newline="") as f:
        for r in csv.DictReader(f):
            if None in r or None in r.values():          # last line still being written by the port thread
                continue
            try:
                if win is None or win[0] <= int(r["rx_idx"]) <= win[1]:
                    out.append(r)
            except ValueError:
                continue
    return out


def loss_from_rows(d, win=None):
    """(received, lost, loss %) from the seq column of every frame CSV in `d` in receive order; HELLO resyncs."""
    frames = []
    for fn in os.listdir(d) if os.path.isdir(d) else []:
        if fn.endswith(".csv") and (not fn.startswith("cap_") or fn == "cap_data.csv"):
            for r in read_rows(d, fn[:-4], win):
                frames.append((int(r["rx_idx"]), int(r["seq"]), fn == "hello.csv"))
    sq = L.SeqStats()
    for _, seq, hello in sorted(frames):
        if hello:
            sq.resync()
        sq.update(seq)
    return sq.rx, sq.lost, 100.0 * sq.loss()


def _span_s(fast):
    return (int(fast[-1]["t_ms"]) - int(fast[0]["t_ms"])) / 1000.0 if len(fast) > 1 else 0.0


def ev_usb_bin(d, win, bat_s_mv=None, min_s=900.0):
    """Step 2: USB binary, 15 min, rows, 0 % loss."""
    fast, slow, hello = (read_rows(d, n, win) for n in ("telem_fast", "telem_slow", "hello"))
    span = _span_s(fast)
    rx, lost, loss = loss_from_rows(d, win)
    res = [("HELLO received", len(hello) >= 1, "%d" % len(hello)),
           ("duration >= %d s" % min_s, span >= min_s - 10, "%.0f s" % span),
           ("TELEM_FAST ~ 10 Hz", span > 0 and len(fast) >= 0.99 * (span * 10 + 1), "%d rows (%.0f expected)" % (len(fast), span * 10 + 1)),
           ("TELEM_SLOW ~ 1 Hz", span > 0 and len(slow) >= 0.97 * span, "%d rows" % len(slow)),
           ("frame loss 0.00 %", rx > 0 and lost == 0, "lost %d of %d (%.2f %%)" % (lost, rx + lost, loss))]
    if bat_s_mv is not None and slow:
        res.append(("bat_mv within 50 mV of S", abs(int(slow[-1]["bat_mv"]) - bat_s_mv) <= 50,
                    "%s vs %d" % (slow[-1]["bat_mv"], bat_s_mv)))
    return res


def ev_back_to_text(d, win, ended_text):
    acks = [r for r in read_rows(d, "ack", win) if int(r["type"]) == 0x2F]
    return [("MODE_TEXT acknowledged, result 0", any(int(r["result"]) == 0 for r in acks), "%d ack" % len(acks)),
            ("port is text again", bool(ended_text), "mode text" if ended_text else "still binary")]


def ev_radio(d, win, min_s=900.0, ping_s=10.0):
    """Step 4: radio, 15 min, ping every 10 s, parameters."""
    fast, slow, hello, ack, pv = (read_rows(d, n, win) for n in ("telem_fast", "telem_slow", "hello", "ack", "param_val"))
    span = _span_s(fast)
    need = max(1, int(span / ping_s) - 1)
    rx, lost, loss = loss_from_rows(d, win)
    ids = {int(r["id"]): r for r in pv}
    return [("duration >= %d s" % min_s, span >= min_s - 10, "%.0f s" % span),
            ("ACK + HELLO every %d s" % ping_s, len(hello) >= need and len(ack) >= need, "%d hello, %d ack, need %d" % (len(hello), len(ack), need)),
            ("param_val 902 and 161, result 0", all(i in ids and int(ids[i]["result"]) == 0 for i in (902, 161)),
             "ids %s" % sorted(ids)),
            ("P161 read back 0.25 after PSET", 161 in ids and any(abs(float(r["value"]) - 0.25) < 1e-6 for r in pv if int(r["id"]) == 161), ""),
            ("frame loss < 1 %", rx > 0 and loss < 1.0, "%.2f %% (lost %d of %d)" % (loss, lost, rx + lost)),
            ("rx_err 0", bool(slow) and max(int(r["rx_err"]) for r in slow) == 0, "max %s" % (max((int(r["rx_err"]) for r in slow), default="-")))]


def ev_stop(d, win):
    acks = [r for r in read_rows(d, "ack", win) if int(r["type"]) == 0x21]
    return [("STOP and STOPALL acknowledged (2 acks, result 0)", len(acks) >= 2 and all(int(r["result"]) == 0 for r in acks),
             "results %s" % [int(r["result"]) for r in acks])]


MODES_EXPECT = [0, 0, 0, 5, 0]      # MODE=1, 0, 2, 3, 0: since D-87 MANUAL from IDLE is valid; AUTO from MANUAL is ST_STATE (app_mode_req)


def ev_modes(d, win):
    got = [int(r["result"]) for r in read_rows(d, "ack", win) if int(r["type"]) == 0x22][-5:]
    return [("MODE 1, 0, 2, 3, 0 -> results %s (D-87)" % MODES_EXPECT, got == MODES_EXPECT, "got %s" % got)]


def ev_events(d, win):
    ev = [r for r in read_rows(d, "event", win) if int(r["code"]) == 0x101]
    slow = read_rows(d, "telem_slow", win)
    drop = max((int(r["ev_drop"]) for r in slow), default=None)
    return [("EV_PARAM (0x101) received", bool(ev), "%d" % len(ev)),
            ("ev_drop 0", drop == 0, "max %s" % drop)]


ST_NODEV = 7


def ev_capture_usb(d, win, has_capture=True):
    """Step 8 on USB: continuous indices from 0, exactly one end frame. Without FEAT_CAPTURE (HELLO features bit 3)
    the vehicle answers ST_NODEV and sends nothing."""
    if not has_capture:
        acks = [int(r["result"]) for r in read_rows(d, "ack", win) if int(r["type"]) == 0x27]
        return [("build without CAPTURE: CAP_GET -> ST_NODEV, no data", acks[-1:] == [ST_NODEV] and not read_rows(d, "cap_data", win), "acks %s" % acks)]
    fr = sorted(read_rows(d, "cap_data", win), key=lambda r: int(r["rx_idx"]))
    nxt, gap, ends, first = None, False, 0, None
    for r in fr:
        idx, n = int(r["index"]), int(r["n"])
        if n == 0:
            ends += 1
            continue
        if first is None:
            first = idx
        elif idx != nxt:
            gap = True
        nxt = idx + n
    return [("CAP_DATA received", bool(fr), "%d frames" % len(fr)),
            ("indices continuous from 0", bool(fr) and first == 0 and not gap, "first %s, next %s" % (first, nxt)),
            ("one end frame", ends == 1, "%d" % ends)]


def ev_capture_radio(d, win):
    acks = [int(r["result"]) for r in read_rows(d, "ack", win) if int(r["type"]) == 0x27]
    return [("radio CAP_GET -> ACK result 5", acks[-1:] == [5], "acks %s" % acks),
            ("no CAP_DATA on the radio", not read_rows(d, "cap_data", win), "")]


def ev_stack(d, win):
    slow = read_rows(d, "telem_slow", win)
    s = min((int(r["stack_free"]) for r in slow), default=None)
    return [("stack_free >= 2048", s is not None and s >= 2048, "min %s" % s)]


def h11b_steps(build):
    """The ten steps of PHASE4_TELEMETRY.md section 4. cmds: (port role, CMD) sent by the helper button."""
    p7 = build is not None and build.com1_default == 0
    return [
        dict(n=1, title="Text console unchanged on USB after boot (?, S, I); boot log ends with `ready`; " + (
            "the radio shows TEXT at boot on this build (com1_mode 0, D-93): the tool's BIN switches it." if p7 else
            "the radio shows no text (binary from boot)."), cmds=[], ev=None),
        dict(n=2, title="USB binary 15 min: HELLO, telem_fast ~ 9000 rows, telem_slow ~ 900, loss 0.00 %; bat_mv within 50 mV of S; x, th, bg agree with EKF.",
             cmds=[("usb", "PING")], ev="usb_bin"),
        dict(n=3, title="Back to text: raw #TEXT, console answers `?`; again binary then MODE_TEXT (ack 0, then text).",
             cmds=[("usb", "MODETEXT")], ev="text"),
        dict(n=4, title="Radio 15 min, ping every 10 s, PGET=902, PSET=161:0.25, PGET=161; loss < 1 %, rx_err 0. Reset P161 afterwards.",
             cmds=[("radio", "PGET=902"), ("radio", "PSET=161:0.25"), ("radio", "PGET=161")], ev="radio"),
        dict(n=5, title="STOP: start D1000 on USB text, then STOP over the radio; again STOPALL (vid 0xFF). Both stop the wheels, ack 0.",
             cmds=[("radio", "STOP"), ("radio", "STOPALL")], ev="stop"),
        dict(n=6, title="Modes: MODE=1, 0, 2, 3, 0 -> results 0, 0, 0, 5, 0 (the checklist said 0, 0, 5, 5 before D-87: MANUAL from IDLE is valid now, AUTO from MANUAL is ST_STATE).",
             cmds=[("radio", "MODE=1"), ("radio", "MODE=0"), ("radio", "MODE=2"), ("radio", "MODE=3"), ("radio", "MODE=0")], ev="modes",
             confirm="Wheels must be free (vehicle on blocks): if MODE=2 is lost, MODE=3 could start AUTO. Send MODE 1, 0, 2, 3, 0?"),
        dict(n=7, title="Events: P161=0.25 on the USB console while the radio logs: event 0x101 in the next windows, ev_drop 0.",
             cmds=[], ev="events"),
        dict(n=8, title="Capture: USB text `CAP 0 1 30`, `D1000`, then CAPGET=0,65535 and TEXT; indices continuous, one end frame; radio CAPGET=0,10 -> result 5, no data. Plot v_ref against v.",
             cmds=[("usb", "@BIN"), ("usb", "CAPGET=0,65535"), ("radio", "CAPGET=0,10")], ev="capture"),
        dict(n=9, title="`I` with both ports binary for 5 min: no new S_CTRL overruns (read `I` after switching USB back with #TEXT); stack_free >= 2048.",
             cmds=[], ev="stack"),
        dict(n=10, title="Result here and in spec H11b; failures as findings.", cmds=[], ev=None),
    ]


def run_eval(name, session, win, **kw):
    """-> list of (check, ok, detail). win: {port name: (i0, i1)}; USB port is named 'usb', radio 'radio'."""
    P = session.ports
    w = lambda k: win.get(k)      # noqa: E731
    if name == "usb_bin" and "usb" in P:
        P["usb"].flush()
        return ev_usb_bin(P["usb"].dir, w("usb"), kw.get("bat_s_mv"))
    if name == "text" and "usb" in P:
        P["usb"].flush()
        return ev_back_to_text(P["usb"].dir, w("usb"), P["usb"].mode == "text")
    if name == "radio" and "radio" in P:
        P["radio"].flush()
        return ev_radio(P["radio"].dir, w("radio"))
    if name in ("stop", "modes") and "radio" in P:
        P["radio"].flush()
        return (ev_stop if name == "stop" else ev_modes)(P["radio"].dir, w("radio"))
    if name == "events" and "radio" in P:                  # the USB port is text in this step
        P["radio"].flush()
        return ev_events(P["radio"].dir, w("radio"))
    if name == "capture":
        out = []
        if "usb" in P:
            P["usb"].flush()
            h = P["usb"].hello
            out += ev_capture_usb(P["usb"].dir, w("usb"), has_capture=not h or bool(h["features"] & 8))
        if "radio" in P:
            P["radio"].flush()
            out += ev_capture_radio(P["radio"].dir, w("radio"))
        return out
    if name == "stack":
        out = []
        for k in P:
            P[k].flush()
            out += [(k + ": " + a, b, c) for a, b, c in ev_stack(P[k].dir, w(k))]
        return out
    return [("port for this step is not open", False, name)]


def write_h11b_docs(results, label, logdir, date, doc4=DOC4, spec=SPEC):
    """G-12: tick the passed steps in PHASE4 section 4, add a result block, update the status row and the spec row.
    results: {step: (state 'pass'|'fail'|'skip', note)}. The commit stays a human step."""
    t = open(doc4, encoding="utf-8").read()
    a, b = t.index("## 4. H11b checklist"), t.index("## 5. H11 checklist")
    sec = t[a:b]
    for n, (state, _) in results.items():
        sec = re.sub(r"^(%d\. )\[[ x]\]" % n, r"\g<1>[%s]" % ("x" if state == "pass" else " "), sec, flags=re.M)
    sec = re.sub(r"\n### Result %s \(.*?(?=\n## |\Z)" % re.escape(date), "", sec, flags=re.S).rstrip() + "\n"
    npass = sum(1 for s, _ in results.values() if s == "pass")
    block = ["", "### Result %s (%s)" % (date, label), "", "Logs: `%s`. %d of 10 steps passed." % (logdir, npass), "",
             "| Step | Result | Note |", "|---|---|---|"]
    block += ["| %d | %s | %s |" % (n, s, note.replace("|", "/")) for n, (s, note) in sorted(results.items())]
    fails = [(n, note) for n, (s, note) in sorted(results.items()) if s == "fail"]
    if fails:
        block += ["", "Findings:"] + ["- step %d: %s" % (n, note or "failed, see log") for n, note in fails]
    t = t[:a] + sec + "\n".join(block) + "\n\n" + t[b:]
    row = "| H11b | vehicle | run %s on %s: %d of 10 steps passed, logs `%s` (§4) |" % (date, label, npass, logdir)
    t, k = re.subn(r"^\| H11b \| vehicle \|.*\|$", lambda m: row, t, flags=re.M)
    if k != 1:
        raise ValueError("status row of H11b not found in " + doc4)
    open(doc4, "w", encoding="utf-8").write(t)
    s = open(spec, encoding="utf-8").read()
    note = " **Result %s (%s):** %d of 10 steps passed, `PHASE4_TELEMETRY.md` §4." % (date, label, npass)
    s, k = re.subn(r"^(\| H11b \| Telemetry on the bench.*?)(?: \*\*Result [^*]*\*\*[^|]*?)?( \| 4 \(before H11\) \|)$",
                   lambda m: m[1] + note + m[2], s, flags=re.M)
    if k != 1:
        raise ValueError("H11b row of the spec not found in " + spec)
    open(spec, "w", encoding="utf-8").write(s)


# ---- map tagger (G-15) --------------------------------------------------------------------------------

CLASS_BND = {"grass": "grass", "edging": "edging", "flat": "none"}      # Kerb (raised, EDGE_UP) -> edging, D-84


class Course:
    """Line legs of a course YAML in the order of the segment list (firmware seg index = YAML leg number - 1)."""

    def __init__(self, path):
        doc = CG.parse(open(path, encoding="utf-8").read())
        self.doc = doc
        segs, lms = CG.build(doc)
        self.lines = [dict(seg=i, leg=s["leg"], len=math.hypot(s["g"][2] - s["g"][0], s["g"][3] - s["g"][1]),
                           p0=s["g"][:2]) for i, s in enumerate(segs) if s["type"] == "line"]
        self.seg_line = {l["seg"]: k for k, l in enumerate(self.lines)}
        pts = [(s["g"][0], s["g"][1]) for s in segs if s["type"] == "line"][:1]
        self.poly = pts + [(s["g"][2], s["g"][3]) for s in segs if s["type"] == "line"]      # corner points in the course frame
        self.lm_pts = [(m["v"][2], m["v"][3]) for m in lms]


class MapTagger:
    """Side feature marks along the course (right side). s = distance from the leg start pose (the pose when
    the leg began: Corner button in BENCH, change of `seg` onto a line in AUTO)."""

    def __init__(self, course):
        self.c, self.k, self.start = course, None, None
        self.base = None            # (class, s0) open base interval on the current leg
        self.bins = None            # s0 of the open bins overlay
        self.pose = (0.0, 0.0)
        self.iv, self.bn, self.marks, self.ends = [], [], [], {}     # closed intervals: (k, class, s0, s1) / (k, s0, s1)
        self.seg = None

    def s(self):
        return 0.0 if self.start is None else math.hypot(self.pose[0] - self.start[0], self.pose[1] - self.start[1]) / 1000.0

    def on_pose(self, x_mm, y_mm, seg=None, auto=False, t=0.0):
        self.pose = (x_mm, y_mm)
        if auto and seg is not None and seg != self.seg:
            self.seg = seg
            if seg in self.c.seg_line and self.c.seg_line[seg] != self.k:
                if self.k is not None:
                    self._leave(t, "seg")
                self._enter(self.c.seg_line[seg])

    def _log(self, t, action, note=""):
        k = self.k
        self.marks.append(dict(t_s="%.2f" % t, action=action, line=0 if k is None else k + 1,
                               yaml_leg=0 if k is None else self.c.lines[k]["leg"], s_m="%.3f" % self.s(),
                               x_mm="%.0f" % self.pose[0], y_mm="%.0f" % self.pose[1], note=note))

    def _enter(self, k, keep=None):
        self.k, self.start, self.base, self.bins = k, self.pose, None, None
        if keep:
            self.base = (keep, 0.0)

    def _close(self, s):
        if self.base and s > self.base[1]:
            self.iv.append((self.k, self.base[0], self.base[1], s))
        if self.bins is not None and s > self.bins:
            self.bn.append((self.k, self.bins, s))

    def _leave(self, t, why):
        s = self.s()
        self.ends[self.k] = s
        self._close(s)
        self._log(t, "leg_end", why)

    def begin(self, k=0, t=0.0):
        """The vehicle is at the start of line `k` (0-based among the lines) now."""
        self._enter(k)
        self._log(t, "begin")

    def press(self, action, t=0.0):
        """action: grass | edging | flat | bins_on | bins_off | corner"""
        if self.k is None:
            raise ValueError("press Begin first")
        s = self.s()
        if action in CLASS_BND:
            if self.base and s > self.base[1]:
                self.iv.append((self.k, self.base[0], self.base[1], s))
            self.base = (action, s)
        elif action == "bins_on":
            if self.bins is None:
                self.bins = s
        elif action == "bins_off":
            if self.bins is not None and s > self.bins:
                self.bn.append((self.k, self.bins, s))
            self.bins = None
        elif action == "corner":
            keep = self.base[0] if self.base else None
            note = "bins closed at the corner" if self.bins is not None else ""
            self._leave(t, "corner")
            if self.k + 1 >= len(self.c.lines):
                self._log(t, "end", "last leg")
                self.k, self.base, self.bins = self.k, None, None
                return
            self._enter(self.k + 1, keep)
            self._log(t, "corner", note)
            return
        else:
            raise ValueError(action)
        self._log(t, action)

    def finish(self, t=0.0):
        if self.k is not None:
            self._leave(t, "finish")
            self.base = self.bins = None

    def write(self, outdir):
        if not self.marks:
            return
        with open(os.path.join(outdir, "map_marks.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(self.marks[0]))
            w.writeheader()
            w.writerows(self.marks)
        with open(os.path.join(outdir, "map_proposal.yaml"), "w") as f:
            f.write(self.proposal())

    def proposal(self):
        """YAML `legs:` block for the whole course with the marked lines split at class changes, plus `landmarks:`.
        Distances are scaled so that a leg closed by Corner ends at its taped length."""
        legs, lms, notes = [], [], []
        n = 0                                                    # YAML leg number being written
        legs_src = self.c.doc["legs"]
        li = {l["leg"]: k for k, l in enumerate(self.c.lines)}
        for i, leg in enumerate(legs_src, 1):
            (kind, a), = leg.items()
            k = li.get(i)
            ivs = sorted((x for x in self.iv if x[0] == k), key=lambda x: x[2]) if k is not None else []
            if kind != "line" or not ivs:
                n += 1
                legs.append("  - %s: %s" % (kind, _flow(a)) + ("   # not marked" if kind == "line" else ""))
                continue
            L_nom = self.c.lines[k]["len"]
            end = self.ends.get(k)
            sc = L_nom / end if end and end > 1.0 else 1.0
            cuts = [(s0 * sc, s1 * sc, cls) for _, cls, s0, s1 in ivs]
            cuts[-1] = (cuts[-1][0], max(cuts[-1][1], L_nom if end else cuts[-1][1]), cuts[-1][2])
            notes.append("# line %d (YAML leg %d, %.3f m): measured end %s, scale %.4f; %s" % (
                k + 1, i, L_nom, "%.3f m" % end if end else "n/a (leg not closed by Corner)", sc,
                " | ".join("%s %.2f-%.2f" % (c, s0, s1) for s0, s1, c in cuts)))
            pos, subs = 0.0, []                                 # fill gaps as unmarked (none), keep order
            for s0, s1, cls in cuts:
                if s0 - pos > 0.02:
                    subs.append((pos, s0, "none", True))
                subs.append((s0, s1, cls, False))
                pos = s1
            if L_nom - pos > 0.02:
                subs.append((pos, L_nom, "none", True))
            first = n + 1
            for s0, s1, cls, gap in subs:
                n += 1
                keys = dict(a)
                keys.update(len=round(s1 - s0, 3), bnd_right=CLASS_BND[cls] if cls in CLASS_BND else cls)
                legs.append("  - line: %s%s   # %.2f-%.2f m of line %d%s" % (
                    _flow(keys), "", s0, s1, k + 1, ", gap between marks" if gap else ""))
                sub_n = n
                for _, b0, b1 in sorted(x for x in self.bn if x[0] == k):
                    b0, b1 = b0 * sc, b1 * sc
                    lo, hi = max(b0, s0), min(b1, s1)
                    if hi - lo > 0.02:
                        lms.append("  - {type: face, leg: %d, side: right, from: %.2f, to: %.2f, p: [TODO, TODO], "
                                   "dir_deg: TODO, sigma: 0.02}   # bins %.2f-%.2f m of line %d" % (
                                       sub_n, lo - s0, hi - s0, lo, hi, k + 1))
        head = ["# Proposal from the map tagger (tools/gs_gui.py, G-15): review before it replaces tools/course_jardin.yaml.",
                "# Lines are split where the right-hand class changes; `leg:` of the landmarks counts the split legs.",
                "# Splitting adds segments, so seg indexes in the telemetry shift. Face positions p and dir_deg still need the tape."]
        return "\n".join(head + notes + ["legs:"] + legs + (["landmarks:"] + lms if lms else [])) + "\n"


def _flow(d):
    def v(x):
        return ("%g" % x) if isinstance(x, float) else str(x)
    return "{" + ", ".join("%s: %s" % (k, v(x)) for k, x in d.items()) + "}"


# ---- selftest -----------------------------------------------------------------------------------------

def selftest():
    import tempfile
    ok = [True]

    def check(c, what):
        if not c:
            ok[0] = False
        print(("  ok   " if c else "  FAIL ") + what)

    repo = ROOT
    print("build detection")
    check(hash_forms(0x24ce55e) == ["024ce55e"[1:], "024ce55e"] and hash_forms(0) == [], "hash forms 7 and 8 digits, 0 = nogit")
    sha = resolve_commit(repo, int("24ce55e", 16))
    check(sha is not None and sha.startswith("24ce55e"), "flashed 24ce55e resolves (full %s)" % (sha or "-")[:12])
    b7 = detect_build(repo, dict(git_hash=int("24ce55e", 16), fw_major=0, fw_minor=4, dirty=1))
    check(b7 and b7.phase == "phase7" and b7.com1_default == 0 and 675 in b7.by_id and b7.dirty, "24ce55e is phase 7, com1_mode 0, dirty flag")
    b4 = detect_build(repo, None, manual="phase4")
    check(b4 and b4.phase == "phase4" and b4.com1_default == 1 and 675 not in b4.by_id, "phase4-telemetry: com1_mode default 1, no lat_en")
    check(b7 and b4 and len(b7.params) > len(b4.params) and b7.states[-1] == "AUTO_EVADE" and "AUTO_EVADE" not in b4.states,
          "catalogues differ (%d / %d parameters), AUTO_EVADE only in phase 7" % (len(b7.params), len(b4.params)))
    check(b7 and b7.by_id[161]["name"] == "drv_v_nom" and b7.by_id[901]["flags"] == "PAR_S" and b7.modes == ["IDLE", "BENCH", "MANUAL", "AUTO", "FAULT"],
          "par_table and msn.h parsed")
    check(detect_build(repo, dict(git_hash=0x7ffffff, fw_major=0, fw_minor=1, dirty=0)) is None, "unknown hash: no build, manual choice needed")
    b7.apply_names()
    check(L.STATES == b7.states, "gs_log names follow the build")

    print("port: binary and text, auto BIN, STOP, bench drive")
    tmp = tempfile.mkdtemp()
    try:
        pu = Port("usb", "usb", 115200, 0x42, tmp, t0=0.0)
        pr = Port("radio", "radio", 19200, 0x42, tmp, t0=0.0)
        pu.feed(b"MR2006B fw 0.7-phase7 abc\r\nready, ? for help\r\n> ", 1.0)
        check(pu.mode == "text" and any("ready" in o for o in pu.out), "text lines recognised")
        pu.feed(b"P161 drv_v_nom=0.25 m/s\r\n", 1.1)
        check(pu.params.get(161, (None,))[0] == 0.25, "text reply P<id> name=value is read as a parameter value")
        check(pu.poll_tx(1.2) is None and pu.poll_tx(2.6) == b"BIN\r\n", "BIN sent after 1.5 s of text")
        fr = L.encode_frame(0x42, 0x02, 1, struct.pack("<IBBHiihhhhhBBhBB", 1000, 1, 0, 0, 100, 200, 4500, 300, 0, 10, 10, 2, 255, 5, 0x09, 40))
        pu.feed(fr + L.encode_frame(0x42, 0x02, 2, struct.pack("<IBBHiihhhhhBBhBB", 1100, 1, 0, 0, 110, 200, 4500, 300, 0, 10, 10, 2, 255, 5, 0x09, 40)), 3.0)
        check(pu.mode == "bin" and len(pu.hist["telem_fast"]) == 2, "binary frames switch the port to bin")
        pu.stop_all()
        a, b = pu.poll_tx(3.1), pu.poll_tx(3.1)
        check(a is not None and b is not None and a != b and L.Decoder(0x42).feed(b)[0][1] == 0x21 and
              L.Decoder(0xFF).feed(b)[0][0] == 0xFF, "STOP, STOPALL queued first on a binary port")
        pr.mode = "bin"
        pr.send_cmd("PGET=902")
        check(pr.poll_tx(5.0) is None, "radio: no uplink before a vehicle frame in the period")
        pr.feed(fr, 5.0)
        check(pr.poll_tx(5.002) is None and pr.poll_tx(5.01) is not None, "radio: sends 5 ms after the vehicle frame")
        pr.feed(fr, 5.95)                                           # a vehicle frame opens the radio window
        pr.bench_drive("D1000")
        out = []
        for t in (6.0, 6.1, 6.6, 6.7, 7.2, 7.3):
            x = pr.poll_tx(t)
            out.append(x)
        check([x for x in out if x] == [b"#TEXT\r\n", b"D1000\r\n", b"BIN\r\n"], "bench drive: #TEXT, command, BIN with pauses")
        pb = Port("bytewise", "usb", 115200, 0x42, tmp, t0=0.0)
        pb.feed(b"ready\r\n> ", 0.0)
        blob = L.encode_frame(0x42, 0x01, 1, struct.pack("<BBBBIBB8sII", 1, 0, 7, 2, 0x24ce55e, 1, 5, b"jardin", 0, 0)) + fr
        for k, b in enumerate(blob):
            pb.feed(bytes([b]), 0.1 + k * 0.0001)                   # one byte per read, some of them printable
        check(pb.mode == "bin" and pb.hello and pb.hello["git_hash"] == 0x24ce55e and len(pb.hist["telem_fast"]) == 1,
              "text -> binary, byte by byte: HELLO and TELEM_FAST decode (printable bytes do not leak into the text path)")
        pb.feed(b"console\r\n> ", 5.0)
        check(pb.mode == "text" and any("console" in o for o in pb.out), "binary -> text: a text line with CRLF switches back at once")
        pb.close()
        ps = Port("old", "usb", 115200, 0x42, tmp, t0=0.0)
        ps.feed(b"MR2006B fw 0.1-phase0 7019e63\r\n", 0.0)
        sent = [ps.poll_tx(t) for t in (2.0, 4.1, 6.2, 8.3, 10.4)]
        check(sent.count(b"BIN\r\n") == 3 and ps.text_only, "text-only build: three BIN tries, then text only")
        for p in (pu, pr, ps):
            p.close()
    finally:
        shutil.rmtree(tmp)

    print("session folder")
    tmp = tempfile.mkdtemp()
    try:
        s = Session(tmp, now=datetime(2026, 12, 3, 10, 0, 0))
        p = s.add_port("usb", "usb", 115200)
        p.feed(fr, 1.0)
        s.build = b7
        d = s.close("my label/x")
        check(os.path.basename(os.path.dirname(d)) == "2026-12-03" and os.path.basename(d) == "my_label_x" and
              os.path.exists(os.path.join(d, "README.md")) and os.path.exists(os.path.join(d, "usb", "raw.bin")) and
              os.path.exists(os.path.join(d, "usb", "telem_fast.csv")), "date folder, label at the end, README, raw.bin, CSV")
        s2 = Session(tmp, now=datetime(2026, 12, 3, 11, 0, 0))
        check(os.path.basename(s2.close("my label/x")) == "my_label_x_2", "an existing label gets a number")
        pr = Port("r", "usb", 115200, 0x42, tmp, t0=0.0)
        pr.close()
    finally:
        shutil.rmtree(tmp)

    print("H11b evaluators on synthetic logs")
    tmp = tempfile.mkdtemp()
    try:
        u = Port("usb", "usb", 115200, 0x42, tmp, t0=0.0)
        r = Port("radio", "radio", 19200, 0x42, tmp, t0=0.0)
        hello = L.encode_frame(0x42, 0x01, 0, struct.pack("<BBBBIBB8sII", 1, 0, 7, 2, 0x24ce55e, 0, 5, b"jardin", 0, 0))
        u.feed(hello, 0.1)
        seq = 0
        for k in range(9001):
            seq = (seq + 1) & 255
            u.feed(L.encode_frame(0x42, 0x02, seq, struct.pack("<IBBHiihhhhhBBhBB", k * 100, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 255, 0, 0, 255)), 1.0 + k * 0.1)
            if k % 10 == 0:
                seq = (seq + 1) & 255
                u.feed(L.encode_frame(0x42, 0x03, seq, struct.pack("<IHHHHhhhHBBHHHHHBBB", k * 100, 7400, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0, 0, 0, 0, 3000, 0, 7, 0)), 1.0 + k * 0.1)
        res = ev_usb_bin((u.flush(), u.dir)[1], None, bat_s_mv=7430)
        check(all(x[1] for x in res), "usb: 15 min, 10 Hz, 1 Hz, 0 %% loss, battery within 50 mV: %s" % ([x[1] for x in res],))
        # a log with a gap must fail the loss check
        g = Port("gap", "usb", 115200, 0x42, tmp, t0=0.0)
        for k, sq in enumerate([1, 2, 3, 5, 6]):
            g.feed(L.encode_frame(0x42, 0x02, sq, struct.pack("<IBBHiihhhhhBBhBB", k * 100, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 255, 0, 0, 255)), 1.0 + k)
        g.flush()
        check(not ev_usb_bin(g.dir, None)[-1][1] and loss_from_rows(g.dir)[1] == 1, "usb: a seq gap is lost frame and fails the check")
        for k, (typ, res_) in enumerate([(0x21, 0), (0x21, 0), (0x22, 0), (0x22, 0), (0x22, 0), (0x22, 5), (0x22, 0), (0x27, 5)]):
            r.feed(L.encode_frame(0x42, 0x05, 10 + k, struct.pack("<BBB", typ, k, res_)), 1.0 + k)
        r.flush()
        check(ev_stop(r.dir, None)[0][1] and ev_modes(r.dir, None)[0][1], "radio: STOP acks 0/0 and MODE results 0,0,0,5,0")
        check(ev_capture_radio(r.dir, None)[0][1] and ev_capture_radio(r.dir, None)[1][1], "radio: CAPGET -> 5, no CAP_DATA")
        for k, (idx, n) in enumerate([(0, 3), (3, 3), (6, 3), (9, 0)]):
            u.feed(L.encode_frame(0x42, 0x07, 100 + k, struct.pack("<HBB", idx, 0, n) + bytes(24 * n)), 20000.0 + k)
        u.flush()
        check(all(x[1] for x in ev_capture_usb(u.dir, None)), "usb capture: continuous from 0, one end frame")
        g2 = Port("gap2", "usb", 115200, 0x42, tmp, t0=0.0)
        for k, (idx, n) in enumerate([(0, 3), (6, 3), (9, 0)]):
            g2.feed(L.encode_frame(0x42, 0x07, 1 + k, struct.pack("<HBB", idx, 0, n) + bytes(24 * n)), 1.0 + k)
        g2.flush()
        check(not ev_capture_usb(g2.dir, None)[1][1], "usb capture: a missing frame fails the continuity check")
        g2.close()
        check(all(x[1] for x in ev_stack(u.dir, None)), "stack_free 3000 >= 2048")
        u.close(); r.close(); g.close()
    finally:
        shutil.rmtree(tmp)

    print("doc writer on copies")
    tmp = tempfile.mkdtemp()
    try:
        d4, sp = os.path.join(tmp, "p4.md"), os.path.join(tmp, "spec.md")
        shutil.copy(DOC4, d4)
        shutil.copy(SPEC, sp)
        write_h11b_docs({1: ("pass", ""), 2: ("pass", "ok"), 3: ("fail", "MODE_TEXT no ack")}, "24ce55e fw 0.4", "tools/data/x/y", "2026-12-03", d4, sp)
        write_h11b_docs({1: ("pass", ""), 2: ("pass", "ok"), 3: ("fail", "MODE_TEXT no ack")}, "24ce55e fw 0.4", "tools/data/x/y", "2026-12-03", d4, sp)
        t, s = open(d4).read(), open(sp).read()
        check("1. [x]" in t and "2. [x]" in t and "3. [ ]" in t and t.count("### Result 2026-12-03") == 1 and "step 3: MODE_TEXT no ack" in t,
              "ticks the passed steps, one result block after a rerun, failure as finding")
        check(re.search(r"^\| H11b \| vehicle \| run 2026-12-03 .*2 of 10", t, re.M) and s.count("**Result 2026-12-03") == 1 and "| 4 (before H11) |" in s,
              "status row and spec row carry the result once")
    finally:
        shutil.rmtree(tmp)

    print("map tagger")
    c = Course(os.path.join(ROOT, "tools", "course_jardin.yaml"))
    check(len(c.lines) == 6 and c.lines[2]["leg"] == 5 and abs(c.lines[2]["len"] - 33.84) < 1e-6 and c.seg_line[4] == 2, "course: six lines, third is YAML leg 5, seg 4")
    m = MapTagger(c)
    m.on_pose(0, 0)
    m.begin(2)
    for x, act in [(0, "flat"), (4775, "grass"), (10410, "edging"), (18800, "bins_on"), (20200, "bins_off"), (33000, "corner")]:
        m.on_pose(float(x), 0.0)
        m.press(act, t=x / 1000.0)
    iv = [(k, cl, round(s0, 2), round(s1, 2)) for k, cl, s0, s1 in m.iv]
    check(iv == [(2, "flat", 0.0, 4.78), (2, "grass", 4.78, 10.41), (2, "edging", 10.41, 33.0)] if False else
          iv[:3] == [(2, "flat", 0.0, 4.78), (2, "grass", 4.78, 10.41), (2, "edging", 10.41, 33.0)], "intervals per press: %s" % iv[:3])
    check(len(m.bn) == 1 and round(m.bn[0][1], 2) == 18.8 and round(m.bn[0][2], 2) == 20.2 and m.base == ("edging", 0.0) and m.k == 3,
          "bins overlay on top; the kerb runs on behind it and over the corner")
    prop = m.proposal()
    check("bnd_right: edging" in prop and "bnd_right: grass" in prop and "type: face" in prop and "scale 1.0255" in prop,
          "proposal splits the leg, edging for the kerb, a face for the bins, scaled to the taped length")
    tmp = tempfile.mkdtemp()
    try:
        p = os.path.join(tmp, "c.yaml")
        yaml = open(os.path.join(ROOT, "tools", "course_jardin.yaml")).read()
        # the proposal must be a valid course: substitute its legs block into the survey yaml and build it
        head = yaml[:yaml.index("legs:")]
        body = prop[prop.index("legs:"):]
        body = body.split("landmarks:")[0]
        lms = prop.split("landmarks:")[1] if "landmarks:" in prop else ""
        lms = re.sub(r"p: \[TODO, TODO\], dir_deg: TODO", "p: [0.0, -1.0], dir_deg: 90", lms)
        open(p, "w").write(head + body + ("landmarks:" + lms if lms else ""))
        try:
            Course(p)
            valid = True
        except Exception as e:
            valid = False
            print("   ", e)
        check(valid, "the proposal builds with course_gen (checks of map_validate)")
    finally:
        shutil.rmtree(tmp)
    # AUTO: the leg follows seg
    m = MapTagger(c)
    m.on_pose(0, 0, seg=0, auto=True)
    check(m.k == 0, "AUTO: seg 0 is line 1")
    m.on_pose(16450, 0, seg=1, auto=True)
    m.on_pose(16500, 10, seg=2, auto=True)
    check(m.k == 1 and m.start == (16500, 10) and m.s() == 0.0, "AUTO: new line seg starts the next leg at the current pose")
    print("port rules")
    selftest_port_rules(check)
    print("alerts, presets, parameter log, course polygon")
    selftest_features(check)
    print("PASS" if ok[0] else "FAIL")
    return ok[0]


def selftest_features(check):
    import json
    import tempfile
    tmp = tempfile.mkdtemp()
    try:
        def fast(sq, flags, t=1000):
            return L.encode_frame(0x42, 0x02, sq, struct.pack("<IBBHiihhhhhBBhBB", t, 1, 0, flags, 0, 0, 0, 0, 0, 0, 0, 0, 255, 0, 0, 255))

        def slow(sq, nf, ff):
            return L.encode_frame(0x42, 0x03, sq, struct.pack("<IHHHHhhhHBBHHHHHBBB", 1000, 7400, 0, 0, 0, 0, 0, 0, ff, nf, 5, 0, 0, 0, 0, 3000, 7, 7, 0))
        p = Port("a", "usb", 115200, 0x42, tmp, t0=0.0)
        check(alerts(p, 1.0)[0] == 0, "text port: level 0")
        p.feed(fast(1, 0), 1.0)
        check(alerts(p, 1.5)[:2] == (0, "ok"), "binary, no flags: ok")
        p.feed(fast(2, 0x0001 | 0x0040), 1.1)
        lv, tx, _ = alerts(p, 1.2)
        check(lv == 1 and "REFLEX" in tx and "BAT_WARN" in tx, "reflex and battery warning: level 1 (%s)" % tx)
        p.feed(fast(3, 0x0080), 1.2)
        lv, tx, _ = alerts(p, 1.3)
        check(lv == 2 and "FAULT" in tx, "fault flag: level 2 and the text says FAULT (%s)" % tx)
        p.feed(slow(4, 1, 0x0A), 1.3)
        lv, tx, _ = alerts(p, 1.4)
        check(lv == 2 and "FAULT F_BAT_LOW (1)" in tx and tx.count("FAULT") == 1, "TELEM_SLOW names the fault once (%s)" % tx)
        check(alerts(p, 4.0)[0] == 2 and "NO FRAMES" in alerts(p, 4.0)[1], "no frame for 2 s: alarm")
        check(alerts(p, 1.4, alive=False)[:2] == (1, "port closed"), "closed port: warning")
        q = Port("b", "usb", 115200, 0x42, tmp, t0=0.0)
        for k, sq in enumerate([1, 2, 3, 20, 21]):
            q.feed(fast(sq, 0), 1.0 + k * 0.1)
        q.feed(fast(22, 0), 2.1)
        q.feed(fast(23, 0), 3.2)
        check(alerts(q, 3.3)[0] == 2 and "LOSS" in alerts(q, 3.3)[1], "17 lost frames: LOSS alarm (%s)" % alerts(q, 3.3)[1])
        ev = L.encode_frame(0x42, 0x04, 9, struct.pack("<IHi", 5000, 0x101, 161))
        p.feed(ev, 1.5)
        check(any("EV_PARAM" in e[1] for e in p.events), "EVENT frames are kept with their names")
        pv = L.encode_frame(0x42, 0x06, 10, struct.pack("<HfB", 161, 0.25, 0))
        p.feed(pv + pv, 1.6)
        p.feed(b"> P161 drv_v_nom=0.3 m/s\r\n", 1.7)
        check(p.param_n[161] == 3 and p.params[161][0] == 0.3, "reply counter counts binary and text replies")
        for x in (p, q):
            x.close()
        pf = os.path.join(tmp, "pre.json")
        json.dump({"_about": "x", "one": {"675": 1, "_note": "y"}}, open(pf, "w"))
        check(load_presets(pf) == {"one": {675: 1.0}}, "presets: comments with a leading underscore are skipped")
        save_preset("two", {759: 1.0}, pf)
        check(load_presets(pf) == {"one": {675: 1.0}, "two": {759: 1.0}} and "_about" in json.load(open(pf)), "save_preset keeps the others")
        check(load_presets(os.path.join(tmp, "none.json")) == {}, "missing presets file is empty")
        ship = load_presets()
        b = detect_build(ROOT, dict(git_hash=int("24ce55e", 16), fw_major=0, fw_minor=4, dirty=1))
        check(ship and all(i in b.by_id and b.by_id[i]["min"] <= v <= b.by_id[i]["max"] for d in ship.values() for i, v in d.items()),
              "shipped presets: every id exists in the catalogue and the value is in range")
        s = Session(tmp, now=datetime(2026, 12, 3, 12, 0, 0))
        s.add_port("usb", "usb", 115200)
        s.param_log.append(dict(t_s="3.0", port="usb", id=161, name="drv_v_nom", old="0.3", new="0.25", readback="0.25", ok=True))
        d = s.close("plog")
        rows = list(csv.DictReader(open(os.path.join(d, "params_changed.csv"))))
        check(rows[0]["new"] == "0.25" and "| drv_v_nom | 0.3 | 0.25 | 0.25 | yes |" in open(os.path.join(d, "README.md")).read(),
              "params_changed.csv and the README table")
        c = Course(os.path.join(ROOT, "tools", "course_jardin.yaml"))
        check(len(c.poly) == 7 and math.hypot(*c.poly[-1]) < 2e-3, "course polygon: 6 lines, closes within 2 mm")
    finally:
        shutil.rmtree(tmp)


def selftest_port_rules(check):
    """Auto-BIN, HELLO by PING, radio window for raw bytes (advisor findings, G-4, 8.3)."""
    import tempfile
    tmp = tempfile.mkdtemp()
    try:
        fr = L.encode_frame(0x42, 0x02, 1, struct.pack("<IBBHiihhhhhBBhBB", 1000, 1, 0, 0, 100, 200, 4500, 300, 0, 10, 10, 2, 255, 5, 0x09, 40))
        u = Port("u", "usb", 115200, 0x42, tmp, t0=0.0)
        u.feed(b"ready\r\n> ", 0.0)
        check([u.poll_tx(t) for t in (0.5, 1.6)] == [None, b"BIN\r\n"] and u.mode == "unknown", "auto-BIN after 1.5 s of text")
        u.feed(fr, 2.0)
        sent = [u.poll_tx(2.0 + k * 0.5) for k in range(5)]
        check(u.bin_done and sum(1 for x in sent if x) == 1 and L.Decoder(0x42).feed(next(x for x in sent if x))[0][1] == 0x20,
              "binary without HELLO: one PING asked for it")
        more = [u.poll_tx(5.0 + k) for k in range(60)]
        check(sum(1 for x in more if x) == 2, "...retried every 3 s, three PINGs in all, then it stops")
        u.send_console("#TEXT")
        got = [u.poll_tx(10.0 + k) for k in range(2)]
        check(got[0] == b"#TEXT\r\n" and u.mode == "text", "operator #TEXT: the port is text at once")
        u.feed(b"console\r\n> ", 11.0)
        later = [u.poll_tx(12.0 + k) for k in range(40)]
        check(all(x is None for x in later) and u.mode == "text" and not u.text_only,
              "40 s in text after the operator's #TEXT: no BIN is sent, no false text-only")
        r = Port("r", "radio", 19200, 0x42, tmp, t0=0.0)
        r.feed(fr, 1.0)
        r.bench_drive("D1000")
        r.up.sent = True                                       # this period's uplink slot is used
        check(r.poll_tx(1.01) is None, "binary radio: a raw #TEXT waits for the window like a frame")
        r.up.on_bytes(1.10)
        r.up.on_frame()
        first = r.poll_tx(1.108)
        check(first == b"#TEXT\r\n" and r.mode == "text", "...and goes out inside it; the port counts as text from then on")
        out = [r.poll_tx(t) for t in (1.2, 1.7, 2.2, 2.7)]
        check([x for x in out if x] == [b"D1000\r\n", b"BIN\r\n"], "the following text commands need no window")
        for p in (u, r):
            p.close()
    finally:
        shutil.rmtree(tmp)


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(0 if selftest() else 1)
    print(__doc__)
