#!/usr/bin/env python3
"""Capture buffer download for the ground-station GUI (spec 7.25, REQ-TLM-01/02, D-33, D-89; docs/GS_GUI.md). No Tk.

    python3 tools/gs_cap.py --selftest

The vehicle records one of four record sets into a 48 KB buffer (`CAPTURE set decim duration`) and streams it on the
USB port only (`CAP_GET from count`: ACK, CAP_DATA frames of 3 or 5 records, one end frame with n = 0). This module keeps
the records per set and index, finds lost frames, drives the download with re-fetches of missing ranges, and writes
deduplicated CSV files. The raw log of every frame stays in the Sink's cap_*.csv.
"""
import csv
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gs_log as L   # noqa: E402

T_CAPTURE, T_CAP_GET = 0x26, 0x27
RATE_HZ = 50.0                                           # S_CTRL, sets 0..2
SETS = {0: dict(name="WHEEL", size=24, n_max=3, records=2048),
        1: dict(name="EST", size=24, n_max=3, records=2048),
        2: dict(name="NAV", size=24, n_max=3, records=2048),
        3: dict(name="VL", size=16, n_max=5, records=3072)}
RESULT = {0: "ok", 5: "not allowed now: AUTO is running or paused (go to IDLE), the radio port, or a capture is busy",
          7: "no capture in this build, or set 3 without the VL sensors"}
TWO32 = 1 << 32


def max_seconds(cset, decim):
    """Longest recording of a set at this decimation in seconds, or None where the rate is not fixed (set 3: per new VL result)."""
    if cset == 3:
        return None
    return SETS[cset]["records"] * max(1, decim) / RATE_HZ


def explain(result):
    return RESULT.get(result, "result %d" % result)


class CapStore:
    """Records per set and buffer index (the index is the identity: a repeated frame or a re-fetch overwrites)."""

    def __init__(self):
        self.recs, self.total, self.end_n, self.last_end, self.frames, self.last_set = {}, {}, {}, {}, 0, None

    def clear(self, cset=None):
        if cset is None:
            self.last_set = None
        for d in (self.recs, self.total, self.end_n, self.last_end):
            for k in ([cset] if cset is not None else list(d)):
                d.pop(k, None)

    def add(self, payload):
        """One CAP_DATA payload (index u16, set u8, n u8, records). -> (set, index, n) or None if it does not fit the set."""
        if len(payload) < 4:
            return None
        index, cset, n = struct.unpack("<HBB", payload[:4])
        if cset not in SETS:
            return None
        size = SETS[cset]["size"]
        if len(payload) != 4 + n * size:
            return None
        self.frames += 1
        self.last_set = cset
        if n == 0:
            self.end_n[cset] = self.end_n.get(cset, 0) + 1
            self.last_end[cset] = index
            self.total.setdefault(cset, index)           # the first end frame after a clear is the whole buffer
            return cset, index, 0
        d = self.recs.setdefault(cset, {})
        for k in range(n):
            d[index + k] = bytes(payload[4 + k * size:4 + (k + 1) * size])
        return cset, index, n

    def missing(self, cset):
        """[(from, count)] runs of indices below the buffer end that did not arrive; None before the first end frame."""
        end = self.total.get(cset)
        if end is None:
            return None
        have, out, k = self.recs.get(cset, {}), [], 0
        while k < end:
            if k in have:
                k += 1
                continue
            j = k
            while j < end and j not in have:
                j += 1
            out.append((k, j - k))
            k = j
        return out

    def complete(self, cset):
        m = self.missing(cset)
        return m is not None and not m and self.total.get(cset, 0) > 0

    def table(self, cset):
        """{column: [values]} sorted by index, with `index` and `t_s` (time since the first record, u32 wrap of t_us removed)."""
        name, fmt, fields = L.CAP_SET[cset]
        rows = [(i, struct.unpack(fmt, r)) for i, r in sorted(self.recs.get(cset, {}).items())]
        cols = {"index": [i for i, _ in rows]}
        for k, f in enumerate(fields):
            cols[f] = [v[k] for _, v in rows]
        t, off, prev = [], 0, None
        for v in cols["t_us"]:
            if prev is not None and v < prev:
                off += TWO32
            prev = v
            t.append(v + off)
        cols["t_s"] = [(x - t[0]) * 1e-6 for x in t] if t else []
        return cols

    def write_csv(self, outdir, n, cset):
        """capture_<n>_<name>.csv, sorted and without duplicates, wire units as in the column names. -> path"""
        cols = self.table(cset)
        keys = [k for k in cols if k != "t_s"]
        path = os.path.join(outdir, "capture_%d_%s.csv" % (n, SETS[cset]["name"].lower()))
        os.makedirs(outdir, exist_ok=True)
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(keys + ["t_s"])
            for r in range(len(cols["index"])):
                w.writerow([cols[k][r] for k in keys] + ["%.6f" % cols["t_s"][r]])
        return path


class CapDownload:
    """CAP_GET 0..65535 on one port, then re-fetches of the missing ranges (at most `max_retries`). Poll with tick().
    While it runs, nothing else may send CAP_GET or CAPTURE on that port: either one ends the stream (spec 7.25)."""

    def __init__(self, port, cset, max_retries=3, quiet_s=3.0):
        """`cset` is what the operator expects. The buffer holds whatever set was recorded last (a console `CAP 1 ...` does not touch the
        tab): the set of the first frame wins, and `note` says so."""
        self.port, self.cset, self.max_retries, self.quiet_s = port, cset, max_retries, quiet_s
        self.state, self.reason, self.retries, self.note, self.expected = "idle", "", 0, "", cset

    def start(self, now):
        s = self.port.capstore
        s.clear()
        self.retries, self.reason, self.state = 0, "", "streaming"
        self._sent(now)
        self.port.send_cmd("CAPGET=0,65535")

    def _sent(self, now):
        self.t_last = now
        self.frames0 = self.port.capstore.frames
        self.ends0 = self.port.capstore.end_n.get(self.cset, 0)
        self.ack0 = self.port.acks.get(T_CAP_GET, (None, 0))[1]

    def active(self):
        return self.state == "streaming"

    def tick(self, now):
        if self.state != "streaming":
            return self.state
        s, p = self.port.capstore, self.port
        if s.frames != self.frames0:
            self.frames0, self.t_last = s.frames, now
        if s.last_set is not None and s.last_set != self.cset and self.retries == 0:
            self.cset = s.last_set                                  # the buffer holds another set than the tab showed
            self.ends0 = 0
            self.note = "the buffer holds set %d %s, not set %d %s" % (self.cset, SETS[self.cset]["name"], self.expected, SETS[self.expected]["name"])
        res, n = p.acks.get(T_CAP_GET, (None, 0))
        if n > self.ack0 and res != 0:
            self.state, self.reason = "failed", "the vehicle answered: " + explain(res)
        elif s.end_n.get(self.cset, 0) > self.ends0:               # an end frame: the stream is over
            miss = s.missing(self.cset)
            if not miss:
                self.state = "done"
            elif self.retries >= self.max_retries:
                self.state, self.reason = "failed", "%d record(s) still missing after %d re-fetches" % (sum(c for _, c in miss), self.retries)
            else:
                self.retries += 1
                self._sent(now)
                a = miss[0][0]
                c = miss[-1][0] + miss[-1][1] - a                  # one request from the first to the end of the last gap
                p.send_cmd("CAPGET=%d,%d" % (a, c))
        elif now - self.t_last > self.quiet_s:
            self.state, self.reason = "failed", "no data for %.0f s (is the port binary and the vehicle out of AUTO?)" % self.quiet_s
        return self.state


# ---- selftest ----------------------------------------------------------------------------------------------

def _frame(cset, index, n, recs):
    return struct.pack("<HBB", index, cset, n) + b"".join(recs)


def selftest(check=None):
    import shutil
    import tempfile
    ok = [True]

    def chk(c, what):
        if not c:
            ok[0] = False
        (check or (lambda c_, w_: print(("  ok   " if c_ else "  FAIL ") + w_)))(c, what)
    rec0 = lambda i: struct.pack(L.CAP_SET[0][1], (i * 20000) & 0xFFFFFFFF, 300, 290 + i % 7, 300, 290, 1, 2, 3, 4, 5, 6)      # noqa: E731
    chk(abs(max_seconds(0, 1) - 40.96) < 1e-9 and abs(max_seconds(1, 11) - 450.56) < 1e-9 and max_seconds(3, 1) is None,
        "2048 records at 50 Hz: 40.96 s at decim 1, 450.6 s at decim 11 (a jardin circuit needs about 11 or more), set 3 has no fixed rate")
    chk("AUTO" in explain(5) and "no capture" in explain(7) and explain(0) == "ok", "ACK results are explained")
    s = CapStore()
    for a in range(0, 10, 3):
        s.add(_frame(0, a, min(3, 10 - a), [rec0(i) for i in range(a, min(a + 3, 10))]))
    s.add(_frame(0, 10, 0, []))
    chk(s.complete(0) and s.missing(0) == [] and len(s.recs[0]) == 10, "10 records in 4 frames and the end frame: complete")
    s2 = CapStore()
    for a in (0, 6, 9):
        s2.add(_frame(0, a, 3 if a < 9 else 1, [rec0(i) for i in range(a, a + (3 if a < 9 else 1))]))
    s2.add(_frame(0, 10, 0, []))
    chk(s2.missing(0) == [(3, 3)] and not s2.complete(0), "a lost frame is found as a missing range: %s" % s2.missing(0))
    s2.add(_frame(0, 3, 3, [rec0(i) for i in range(3, 6)]))
    s2.add(_frame(0, 6, 0, []))
    chk(s2.complete(0) and s2.total[0] == 10, "the re-fetch fills it; its end frame does not change the buffer end")
    s2.add(_frame(0, 3, 3, [rec0(i) for i in range(3, 6)]))
    chk(len(s2.recs[0]) == 10, "a duplicate frame overwrites by index")
    chk(s.add(b"\x00") is None and s.add(_frame(0, 0, 2, [rec0(0)])) is None and s.add(_frame(9, 0, 0, [])) is None, "short, wrong-length and unknown-set payloads are rejected")
    t = CapStore()
    for i, tu in enumerate([4294967000, 4294967200, 100, 300, 500]):
        t.recs.setdefault(0, {})[i] = struct.pack(L.CAP_SET[0][1], tu, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10)
    tc = t.table(0)["t_s"]
    chk(all(abs(a - b) < 1e-9 for a, b in zip(tc, [0.0, 0.0002, 0.000396, 0.000596, 0.000796])),
        "t_us wrap-around is removed from the time axis: %s" % [round(x, 6) for x in tc])
    tmp = tempfile.mkdtemp()
    try:
        path = s2.write_csv(tmp, 2, 0)
        rows = list(csv.DictReader(open(path)))
        chk(os.path.basename(path) == "capture_2_wheel.csv" and [int(r["index"]) for r in rows] == list(range(10)) and "v_ref_l_mmps" in rows[0],
            "capture_<n>_<set>.csv is sorted, one row per index, columns in wire units")
    finally:
        shutil.rmtree(tmp)

    # the download state machine against a stub port
    class StubPort:
        def __init__(self):
            self.capstore, self.acks, self.sent = CapStore(), {}, []

        def send_cmd(self, c):
            self.sent.append(c)
    p = StubPort()
    d = CapDownload(p, 0)
    d.start(0.0)
    chk(p.sent == ["CAPGET=0,65535"] and d.active(), "start sends CAP_GET 0,65535")
    for a in (0, 6, 9):
        p.capstore.add(_frame(0, a, 3 if a < 9 else 1, [rec0(i) for i in range(a, a + (3 if a < 9 else 1))]))
    p.acks[T_CAP_GET] = (0, 1)
    p.capstore.add(_frame(0, 10, 0, []))
    d.tick(0.5)
    chk(p.sent[-1] == "CAPGET=3,3" and d.retries == 1 and d.active(), "after the end frame the missing range is fetched again: %s" % p.sent[-1])
    p.capstore.add(_frame(0, 3, 3, [rec0(i) for i in range(3, 6)]))
    p.capstore.add(_frame(0, 6, 0, []))
    d.tick(1.0)
    chk(d.state == "done" and p.capstore.complete(0), "the re-fetch completes the download")
    pm = StubPort()
    dm = CapDownload(pm, 0, max_retries=1)
    dm.start(0.0)
    for a in (0, 6, 12, 15):
        pm.capstore.add(_frame(0, a, 3, [rec0(i) for i in range(a, a + 3)]))
    pm.acks[T_CAP_GET] = (0, 1)
    pm.capstore.add(_frame(0, 18, 0, []))
    dm.tick(0.5)
    chk(pm.sent[-1] == "CAPGET=3,9" and dm.active(), "gaps at 3-5 and 9-11: one request from the first to the end of the last gap (%s), so many gaps do not use up the retries" % pm.sent[-1])
    pm.capstore.add(_frame(0, 3, 3, [rec0(i) for i in range(3, 6)]))
    pm.capstore.add(_frame(0, 9, 3, [rec0(i) for i in range(9, 12)]))
    pm.capstore.add(_frame(0, 12, 0, []))
    dm.tick(1.0)
    chk(dm.state == "done" and dm.retries == 1, "four-gap case needs one re-fetch")
    pw = StubPort()
    dw = CapDownload(pw, 0)
    dw.start(0.0)
    pw.capstore.add(_frame(1, 0, 3, [struct.pack(L.CAP_SET[1][1], i * 20000, i, i, 0, 0, 0, 0, 0, 0, 0) for i in range(3)]))
    pw.acks[T_CAP_GET] = (0, 1)
    pw.capstore.add(_frame(1, 3, 0, []))
    dw.tick(0.5)
    chk(dw.state == "done" and dw.cset == 1 and "holds set 1 EST, not set 0 WHEEL" in dw.note and pw.capstore.complete(1),
        "the buffer holds set 1 while the tab showed set 0 (H11b step 8 starts captures from the console): the set of the frames wins: %s" % dw.note)
    p2 = StubPort()
    d2 = CapDownload(p2, 0)
    d2.start(0.0)
    p2.acks[T_CAP_GET] = (5, 1)
    d2.tick(0.2)
    chk(d2.state == "failed" and "AUTO" in d2.reason, "ACK 5 ends the download with the reason: %s" % d2.reason[:40])
    p3 = StubPort()
    d3 = CapDownload(p3, 0, quiet_s=2.0)
    d3.start(0.0)
    d3.tick(1.0)
    ok3 = d3.active()
    d3.tick(2.5)
    chk(ok3 and d3.state == "failed" and "no data" in d3.reason, "no frame for the quiet time: failed with a hint")
    p4 = StubPort()
    d4 = CapDownload(p4, 0, max_retries=2)
    d4.start(0.0)
    for r in range(3):
        if r == 0:
            p4.capstore.add(_frame(0, 0, 1, [rec0(0)]))
        p4.capstore.add(_frame(0, 4, 0, []))
        p4.acks[T_CAP_GET] = (0, 1)
        d4.tick(0.1 * (r + 1))
    chk(d4.state == "failed" and "missing" in d4.reason and d4.retries == 2, "the re-fetches are limited: %s" % d4.reason)
    return ok[0]


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        print("capture store and download")
        sys.exit(0 if selftest() else 1)
    print(__doc__)
