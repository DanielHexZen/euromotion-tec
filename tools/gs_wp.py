#!/usr/bin/env python3
"""Waypoint evaluation of an AUTO run for the gates H12, H14, H15 (spec 14.3, PHASE7_INTEGRATION.md 4.4). No Tk.

    python3 tools/gs_wp.py --selftest

Reads the CSV logs of one port (telem_fast, telem_slow, event) and finds the waypoints of the last AUTO run:

* A waypoint is reached when TELEM_FAST shows `state` AUTO_HOLD with `wp` = its id (`wp` is the id of the next waypoint
  from the current segment on, so during the hold it is the waypoint itself). The EV_WP_ARRIVED event confirms it and gives the
  vehicle time; the binary event carries only the id.
* The estimate is the EKF pose (axle midpoint, spec 7.17) in the first telemetry row at or after the event time (matched by the
  vehicle clock `t_ms`, not by receive time, because radio events wait for the window). A text port also prints `WP <id> x= y=`,
  which is exact and is used when present.
* Tape: the offset of the vehicle's axle midpoint from the chalk mark, along the leg and to the left, in cm.

Result file `waypoints.csv` has fixed columns (below); the offline optimisation tool of phase 7 (`tools/optim.py`, package 4) is meant to read it.
"""
import csv
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gs_log as L   # noqa: E402

STILL = 1 << 2
FAULT_FLAG = 1 << 7
NONE_WP = 255
COLUMNS = ["gate", "id", "t_ms", "est_x_m", "est_y_m", "sigma_m", "source", "n_arrivals", "nominal_x_m", "nominal_y_m",
           "tape_along_cm", "tape_left_cm", "tape_x_m", "tape_y_m", "est_err_m", "miss_m", "limit_m", "ok"]
# Limits of spec 14.3 (H12 closes within 30 cm, estimates within 10 cm of the tape; H14 40 cm; H15 20 cm and the obstacle passed by rerouting)
GATES = {"H12": dict(title="Rectangle 10 x 10 m", course="course_rect10.yaml", metric="est_err", limit=0.10, closure=0.30, finished=False, evade=False),
         "H14": dict(title="Full circuit, no obstacles", course="course_jardin.yaml", metric="miss", limit=0.40, closure=None, finished=True, evade=False),
         "H15": dict(title="Full system, static obstacle", course="course_jardin.yaml", metric="miss", limit=0.20, closure=None, finished=True, evade=True)}


def _num(v):
    try:
        return int(v)
    except (TypeError, ValueError):
        try:
            return float(v)
        except (TypeError, ValueError):
            return v


def read_csv(dirpath, name):
    fn = os.path.join(dirpath, name + ".csv")
    if not os.path.exists(fn):
        return []
    out = []
    with open(fn, newline="") as f:
        for r in csv.DictReader(f):
            if None in r or None in r.values():                  # a half-written last line
                continue
            out.append({k: _num(v) for k, v in r.items()})
    return out


def _idx(table, name):
    return table.index(name) if name in table else None


def find_runs(fast):
    """Indices of the rows where a run starts: the mode changes into AUTO (or the log starts in AUTO). The mode stays AUTO for the whole run,
    so 10 Hz cannot miss it (AUTO_INIT may be shorter than a telemetry period); a resume from AUTO_STOPPED stays in the same run."""
    auto = _idx(L.MODES, "AUTO")
    out, prev = [], None
    for i, r in enumerate(fast):
        if r["mode"] == auto and prev != auto:
            out.append(i)
        prev = r["mode"]
    return out


def analyse(fast, slow, events, wp_text, course, run=-1):
    """-> dict(summary..., hits=[...], runs=n). fast/slow/events: rows as read_csv gives them; wp_text: [(rx_time_s, id, x_mm, y_mm)]."""
    runs = find_runs(fast)
    if not runs:
        return dict(runs=0, hits=[], error="no AUTO run in this log (the mode never changes to AUTO in TELEM_FAST)")
    r0 = runs[run]
    r1 = runs[runs.index(r0) + 1] if runs.index(r0) + 1 < len(runs) else len(fast)
    rows = fast[r0:r1]
    t0, t1 = rows[0]["t_ms"], rows[-1]["t_ms"]
    hold, recov, evade = _idx(L.STATES, "AUTO_HOLD"), _idx(L.STATES, "AUTO_RECOVER"), _idx(L.STATES, "AUTO_EVADE")
    ev = [e for e in events if t0 - 1000 <= e["t_ms"] <= t1 + 5000]
    ARR, FIN = 0x100 + L.EVENTS.index("EV_WP_ARRIVED"), 0x100 + L.EVENTS.index("EV_FINISHED")
    OBS = 0x100 + L.EVENTS.index("EV_OBSTACLE")
    # hold windows
    wins, cur = [], None
    for r in rows:
        if r["state"] == hold and r["wp"] != NONE_WP:
            if cur is None or cur["id"] != r["wp"]:
                cur = dict(id=r["wp"], rows=[])
                wins.append(cur)
            cur["rows"].append(r)
        else:
            cur = None
    hits, used = {}, set()
    for w in wins:
        first = w["rows"][0]
        e = next((e for e in ev if e["code"] == ARR and e["arg"] == w["id"] and abs(e["t_ms"] - first["t_ms"]) <= 1500 and id(e) not in used), None)
        if e is not None:
            used.add(id(e))
        est = next((r for r in w["rows"] if r["t_ms"] >= e["t_ms"]), first) if e is not None else first
        still = [r for r in w["rows"] if r["flags"] & STILL] or w["rows"]
        sl = min(slow, key=lambda s: abs(s["t_ms"] - est["t_ms"])) if slow else None
        txt = next((t for t in wp_text if t[1] == w["id"] and (first.get("rx_time_s") in ("", None) or abs(t[0] - float(first["rx_time_s"] or 0)) < 30.0)), None)
        h = hits.get(w["id"], dict(n=0))
        n = h["n"] + 1
        hits[w["id"]] = dict(id=w["id"], n=n, t_ms=est["t_ms"],
                             x=(txt[2] if txt else est["x_mm"]) / 1000.0, y=(txt[3] if txt else est["y_mm"]) / 1000.0,
                             x_med=statistics.median(r["x_mm"] for r in still) / 1000.0, y_med=statistics.median(r["y_mm"] for r in still) / 1000.0,
                             sigma=(math.hypot(sl["sig_x_mm"], sl["sig_y_mm"]) / 1000.0 if sl else None),
                             source=("text line" if txt else "event + telemetry" if e is not None else "telemetry (hold state, event lost)"))
    for e in ev:                                                      # an event without any hold row
        if e["code"] == ARR and e["arg"] not in hits:
            hits[e["arg"]] = dict(id=e["arg"], n=1, t_ms=e["t_ms"], x=None, y=None, x_med=None, y_med=None, sigma=None,
                                  source="event only (no pose in the telemetry)")
    for t in wp_text:
        if t[1] not in hits:
            hits[t[1]] = dict(id=t[1], n=1, t_ms=None, x=t[2] / 1000.0, y=t[3] / 1000.0, x_med=None, y_med=None, sigma=None, source="text line only")
    out = []
    for q in course.wp_pts:
        h = hits.pop(q[0], None) or dict(id=q[0], n=0, t_ms=None, x=None, y=None, x_med=None, y_med=None, sigma=None, source="not reached")
        h.update(nom_x=q[1], nom_y=q[2], heading=q[3])
        out.append(h)
    out += [dict(h, nom_x=None, nom_y=None, heading=0.0, source=h["source"] + ", not a waypoint of this course") for h in hits.values()]
    states = [r["state"] for r in rows]
    fl = [bool(r["flags"] & FAULT_FLAG) for r in rows]
    fin = next((e for e in ev if e["code"] == FIN), None)
    done = _idx(L.STATES, "AUTO_FINISHED")
    frow = next((r for r in rows if r["state"] == done), None)
    nseg = len(course.segs)
    warns = []
    if max(r["seg"] for r in rows) >= nseg and max(r["seg"] for r in rows) != 255:
        warns.append("this run reached segment %d, the course has only %d segments: wrong course selected?" % (max(r["seg"] for r in rows), nseg))
    foreign = sorted({r["wp"] for r in rows if r["wp"] != NONE_WP} - {q[0] for q in course.wp_pts})
    if foreign:
        warns.append("the telemetry names waypoint id(s) %s, which the selected course does not have: wrong course selected?" % foreign)
    return dict(runs=len(runs), run=runs.index(r0) + 1, hits=out, error="", warnings=warns,
                finished=(fin is not None or frow is not None), finish_s=(fin["arg"] if fin else ((frow["t_ms"] - t0) / 1000.0 if frow else None)),
                finish_src=("EV_FINISHED" if fin else "telemetry state AUTO_FINISHED, event lost" if frow else None), duration_s=(t1 - t0) / 1000.0,
                recover_n=sum(1 for a, b in zip([None] + states, states) if b == recov and a != recov),
                fault_n=sum(1 for a, b in zip([False] + fl, fl) if b and not a),
                fault_codes=sorted({L.FAULTS.get(e["code"], "0x%02X" % e["code"]) for e in ev if 0 < e["code"] < 0x100}),
                evade_seen=any(s == evade for s in states), obstacle_n=sum(1 for e in ev if e["code"] == OBS),
                end_x=rows[-1]["x_mm"] / 1000.0, end_y=rows[-1]["y_mm"] / 1000.0)


def tape_xy(h, along_cm, left_cm):
    """Taped position of the axle midpoint in the course frame: the chalk mark (nominal waypoint) plus the offset rotated by the leg heading."""
    c, s = math.cos(h["heading"]), math.sin(h["heading"])
    a, l_ = along_cm / 100.0, left_cm / 100.0
    return h["nom_x"] + a * c - l_ * s, h["nom_y"] + a * s + l_ * c


def evaluate(gate, res, tape, closure_cm=None):
    """Apply the tape offsets {id: (along_cm, left_cm)} and the limits of the gate. Returns the rows (dicts with COLUMNS) and a verdict dict.
    The verdict uses the WORST waypoint; OQ-7 (worst, mean or per waypoint) is open and is not settled here."""
    g = GATES[gate]
    rows = []
    for h in res["hits"]:
        t = tape.get(h["id"])
        r = dict(gate=gate, id=h["id"], t_ms=h["t_ms"], est_x_m=h["x"], est_y_m=h["y"], sigma_m=h["sigma"], source=h["source"], n_arrivals=h["n"],
                 nominal_x_m=h.get("nom_x"), nominal_y_m=h.get("nom_y"), tape_along_cm=None, tape_left_cm=None, tape_x_m=None, tape_y_m=None,
                 est_err_m=None, miss_m=None, limit_m=g["limit"], ok=None)
        if t is not None and h.get("nom_x") is not None:
            r["tape_along_cm"], r["tape_left_cm"] = t
            r["tape_x_m"], r["tape_y_m"] = tape_xy(h, *t)
            r["miss_m"] = math.hypot(*t) / 100.0
            if h["x"] is not None:
                r["est_err_m"] = math.hypot(h["x"] - r["tape_x_m"], h["y"] - r["tape_y_m"])
        val = r["est_err_m"] if g["metric"] == "est_err" else r["miss_m"]
        r["ok"] = None if val is None else bool(val <= g["limit"])
        rows.append(r)
    vals = [r["est_err_m"] if g["metric"] == "est_err" else r["miss_m"] for r in rows]
    known = [v for v in vals if v is not None]
    lines, ok = [], True
    name = "estimate error against the tape" if g["metric"] == "est_err" else "miss against the waypoint"
    if len(known) < len(rows):
        lines.append("INCOMPLETE: %d of %d waypoints have no %s (not reached, no pose, or no tape offset entered)" % (len(rows) - len(known), len(rows), name))
        ok = False
    if known:
        lines.append("%s: worst %.3f m, mean %.3f m, limit %.2f m (verdict on the worst waypoint; OQ-7, worst/mean/per waypoint, is open)" % (
            name, max(known), sum(known) / len(known), g["limit"]))
        ok = ok and max(known) <= g["limit"]
    if g["closure"] is not None:
        if closure_cm is None:
            lines.append("INCOMPLETE: no end offset from the start cross entered (closure limit %.2f m)" % g["closure"])
            ok = False
        else:
            cl = math.hypot(*closure_cm) / 100.0
            lines.append("closure: %.3f m from the start cross, limit %.2f m" % (cl, g["closure"]))
            ok = ok and cl <= g["closure"]
    if g["finished"]:
        lines.append("completed: %s" % (("yes, %s %.0f s (%s)" % ("run time" if res["finish_src"] == "EV_FINISHED" else "about", res["finish_s"], res["finish_src"]))
                                       if res["finished"] else "NO (no EV_FINISHED event and no AUTO_FINISHED state in the telemetry)"))
        ok = ok and res["finished"]
    if g["evade"]:
        lines.append("AUTO_EVADE in the log: %s; EV_OBSTACLE events: %d (rerouting around the obstacle is for you to confirm)" % (
            "yes" if res["evade_seen"] else "NO", res["obstacle_n"]))
        ok = ok and res["evade_seen"]
    lines += ["WARNING: " + w for w in res.get("warnings", [])]
    lines.append("run %d of %d, %.0f s, AUTO_RECOVER entered %d time(s), fault flag raised %d time(s)%s" % (
        res["run"], res["runs"], res["duration_s"], res["recover_n"], res["fault_n"], (", faults " + ", ".join(res["fault_codes"])) if res["fault_codes"] else ""))
    return rows, dict(ok=ok, lines=lines, worst=max(known) if known else None, mean=(sum(known) / len(known)) if known else None)


def write_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        for r in rows:
            w.writerow(["" if r[c] is None else ("%.4f" % r[c] if isinstance(r[c], float) else r[c]) for c in COLUMNS])
    return path


def markdown(gate, label, course_name, logdir, rows, verdict):
    """A block ready to paste into PHASE7_INTEGRATION.md (H14, H15) or the H12 section."""
    g = GATES[gate]
    out = ["### %s %s, %s" % (gate, g["title"], label), "",
           "Course `%s`, logs `%s`. **%s** (worst waypoint; OQ-7 open)." % (course_name, logdir, "PASS" if verdict["ok"] else "FAIL or incomplete"), "",
           "| WP | arrival t [s] | estimate (m) | σ [m] | tape along / left [cm] | est. error [m] | miss [m] | limit [m] | ok |", "|---|---|---|---|---|---|---|---|---|"]
    f = lambda v, n=3: "-" if v is None else ("%.*f" % (n, v))      # noqa: E731
    for r in rows:
        out.append("| %s | %s | %s, %s | %s | %s / %s | %s | %s | %s | %s |" % (
            r["id"], f(None if r["t_ms"] is None else r["t_ms"] / 1000.0, 1), f(r["est_x_m"]), f(r["est_y_m"]), f(r["sigma_m"]),
            "-" if r["tape_along_cm"] is None else "%g" % r["tape_along_cm"], "-" if r["tape_left_cm"] is None else "%g" % r["tape_left_cm"],
            f(r["est_err_m"]), f(r["miss_m"]), "%.2f" % r["limit_m"], {None: "-", True: "yes", False: "NO"}[r["ok"]]))
    return "\n".join(out + [""] + ["- " + l for l in verdict["lines"]] + ["- positions: EKF pose of the axle midpoint; tape offsets of the same point from the chalk mark. Boundaries and waypoints marked on the bench stay `[VERIFY]` against the tape."]) + "\n"


# ---- selftest ----------------------------------------------------------------------------------------------

def selftest(check=None):
    import shutil
    import tempfile
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import gs_map as M
    ok = [True]

    def chk(c, what):
        if not c:
            ok[0] = False
        (check or (lambda c_, w_: print(("  ok   " if c_ else "  FAIL ") + w_)))(c, what)
    here = os.path.dirname(os.path.abspath(__file__))
    course = M.Course(os.path.join(here, "course_rect10.yaml"))
    ST = {n: L.STATES.index(n) for n in ("AUTO_INIT", "AUTO_DRIVE", "AUTO_HOLD", "AUTO_RECOVER", "AUTO_EVADE", "AUTO_FINISHED")}
    ARR, FIN = 0x100 + L.EVENTS.index("EV_WP_ARRIVED"), 0x100 + L.EVENTS.index("EV_FINISHED")

    def run(drop_event=(), text=False, start_ms=0, evade=False, recover=False, finish=True, init_row=True, finish_row=True, seg=0):
        fast, ev, slow, t = [], [], [], start_ms
        def row(state, x, y, wp=NONE_WP, flags=0, mode=3):
            nonlocal t
            fast.append(dict(rx_idx=len(fast), rx_time_s=t / 1000.0, seq=0, t_ms=t, mode=mode, state=state, flags=flags, x_mm=x, y_mm=y, th_cdeg=0, v_mmps=0,
                             w_mradps=0, duty_l=0, duty_r=0, seg=seg, wp=wp, e_y_mm=0, gnd=0, fwd_cm=255))
            t += 100
        row(0, 0, 0, mode=0)
        row(0, 0, 0, mode=0)
        if init_row:
            row(ST["AUTO_INIT"], 0, 0)
        for wid, (px, py) in ((1, (10000, 0)), (2, (10000, 10000)), (3, (0, 10000))):
            for k in range(5):
                row(ST["AUTO_DRIVE"], px - 500 + k * 100, py, wp=wid)
            if recover and wid == 2:
                row(ST["AUTO_RECOVER"], px - 100, py, wp=wid)
            if evade and wid == 2:
                row(ST["AUTO_EVADE"], px - 300, py, wp=wid)
            ta = t
            if wid not in drop_event:
                ev.append(dict(rx_idx=0, rx_time_s=ta / 1000.0 + 0.3, seq=0, t_ms=ta, code=ARR, arg=wid))
            for k in range(8):
                row(ST["AUTO_HOLD"], px + (wid * 20) + (3 if k == 0 else 0), py - 40 * (wid % 2), wp=wid, flags=0 if k == 0 else 4)
            slow.append(dict(t_ms=ta + 50, sig_x_mm=30, sig_y_mm=40))
        if finish:
            ev.append(dict(rx_idx=0, rx_time_s=t / 1000.0, seq=0, t_ms=t, code=FIN, arg=212))
        if finish_row:
            row(ST["AUTO_FINISHED"], 0, 0)
        row(0, 0, 0, mode=0)
        return fast, slow, ev, ([(1.9, 1, 10023.0, -40.0)] if text else [])

    f, s, e, tx = run()
    res = analyse(f, s, e, tx, course)
    h = {x["id"]: x for x in res["hits"]}
    chk(res["runs"] == 1 and [x["id"] for x in res["hits"]] == [1, 2, 3] and h[1]["source"] == "event + telemetry" and res["finished"] and res["finish_s"] == 212,
        "three hold windows, matched to their events, EV_FINISHED found: %s" % [x["source"] for x in res["hits"]])
    chk(abs(h[1]["x"] - 10.023) < 1e-9 and abs(h[1]["y"] - (-0.04)) < 1e-9 and abs(h[1]["sigma"] - 0.05) < 1e-9 and h[1]["nom_x"] == 10.0,
        "the estimate is the first row at the event time (10.023, -0.040) m, σ from TELEM_SLOW 0.050 m, nominal from the course")
    f2, s2, e2, tx2 = run(drop_event=(2,))
    h2 = {x["id"]: x for x in analyse(f2, s2, e2, tx2, course)["hits"]}
    chk(h2[2]["source"].startswith("telemetry (hold state") and abs(h2[2]["x"] - 10.043) < 1e-9 and h2[1]["source"] == "event + telemetry",
        "event lost: the hold state with wp = id still finds waypoint 2: %s" % h2[2]["source"])
    f3, s3, e3, tx3 = run(text=True)
    h3 = {x["id"]: x for x in analyse(f3, s3, e3, tx3, course)["hits"]}
    chk(h3[1]["source"] == "text line" and abs(h3[1]["x"] - 10.023) < 1e-9, "a `WP id x= y=` text line is preferred when present")
    f4, s4, e4, tx4 = run()
    f4 = [r for r in f4 if not (r["state"] == ST["AUTO_HOLD"] and r["wp"] == 3)]
    h4 = {x["id"]: x for x in analyse(f4, s4, e4, tx4, course)["hits"]}
    chk(h4[3]["source"].startswith("event only") and h4[3]["x"] is None, "an event without telemetry gives no pose, and says so")
    f5, s5, e5, _ = run()
    f5 = [r for r in f5 if r["wp"] != 3 or r["state"] != ST["AUTO_HOLD"]]
    e5 = [e_ for e_ in e5 if not (e_["code"] == ARR and e_["arg"] == 3)]
    h5 = {x["id"]: x for x in analyse(f5, s5, e5, [], course)["hits"]}
    chk(h5[3]["source"] == "not reached" and h5[3]["nom_x"] == 0.0, "a waypoint of the course that was not reached is listed")
    fa, sa, ea, _ = run(start_ms=0)
    fb, sb, eb, _ = run(start_ms=100000)
    two = analyse(fa + fb, sa + sb, ea + eb, [], course)
    last = analyse(fa + fb, sa + sb, ea + eb, [], course, run=-1)
    first = analyse(fa + fb, sa + sb, ea + eb, [], course, run=0)
    chk(two["runs"] == 2 and last["run"] == 2 and first["run"] == 1 and last["hits"][0]["t_ms"] > 100000 and first["hits"][0]["t_ms"] < 100000, "two runs in one log: the last one by default, the first on request")
    chk(analyse([], [], [], [], course)["runs"] == 0 and "mode never changes" in analyse([], [], [], [], course)["error"], "no AUTO run: a clear message")
    fn, sn, en, _ = run(init_row=False)
    rn = analyse(fn, sn, en, [], course)
    chk(rn["runs"] == 1 and len(rn["hits"]) == 3 and rn["hits"][0]["source"] == "event + telemetry",
        "a run whose telemetry never shows AUTO_INIT (shorter than 100 ms) is still found: the run starts at the mode change")
    fp, sp, ep, _ = run()
    rp_ = analyse(fp[:6] + [dict(r, mode=3, state=ST["AUTO_DRIVE"]) for r in fp[6:12]] + fp[12:], sp, ep, [], course)
    chk(rp_["runs"] == 1, "a resume inside AUTO (state changes, mode stays AUTO) does not start a second run")
    ff, sf, ef, _ = run(finish=False)
    rf = analyse(ff, sf, ef, [], course)
    chk(rf["finished"] and rf["finish_src"].startswith("telemetry") and "event lost" in rf["finish_src"],
        "EV_FINISHED dropped: the run is still completed, from the telemetry state AUTO_FINISHED, and the source is named")
    rows_f, v_f = evaluate("H14", rf, {1: (1.0, 1.0), 2: (1.0, 1.0), 3: (1.0, 1.0)})
    chk(v_f["ok"] and any("completed: yes, about" in l and "event lost" in l for l in v_f["lines"]), "H14 with the event dropped says completed, with the source: %s" % [l for l in v_f["lines"] if "completed" in l])
    fz, sz, ez, _ = run(finish=False, finish_row=False)
    chk(not analyse(fz, sz, ez, [], course)["finished"], "neither the event nor the state: not completed")
    fw_, sw_, ew_, _ = run(seg=20)
    rw_ = analyse(fw_, sw_, ew_, [], course)
    chk(any("segment 20" in w for w in rw_["warnings"]), "a segment number beyond the course warns about the wrong course: %s" % rw_["warnings"])
    fx = [dict(r, wp=7) if r["wp"] == 3 else r for r in run()[0]]
    chk(any("id(s) [7]" in w for w in analyse(fx, sn, en, [], course)["warnings"]), "a waypoint id the course does not have warns about the wrong course")
    chk(any("WARNING" in l for l in evaluate("H12", rw_, {})[1]["lines"]), "the warning is part of the verdict text")
    fr, sr, er, _ = run(recover=True, evade=True)
    rr = analyse(fr, sr, er, [], course)
    chk(rr["recover_n"] == 1 and rr["evade_seen"], "AUTO_RECOVER entries and AUTO_EVADE are counted")

    # tape and verdicts: along-track and left are rotated with the leg heading (wp 2 stands on leg 2, heading +90 deg)
    hh = {x["id"]: x for x in res["hits"]}
    x, y = tape_xy(hh[2], 5.0, 10.0)
    chk(abs(x - (10.0 - 0.10)) < 1e-9 and abs(y - (10.0 + 0.05)) < 1e-9, "tape (5 cm along, 10 cm left) on a leg heading +90 deg: x -10 cm, y +5 cm: (%.3f, %.3f)" % (x, y))
    x3, y3 = tape_xy(hh[3], 5.0, 10.0)
    chk(abs(x3 - (0.0 - 0.05)) < 1e-9 and abs(y3 - (10.0 - 0.10)) < 1e-9, "on a leg heading 180 deg: along is -x, left is -y")
    tape = {1: (3.0, -2.0), 2: (-4.0, 1.0), 3: (0.0, 5.0)}
    rows, v = evaluate("H14", res, tape)
    chk(v["ok"] and abs(rows[0]["miss_m"] - math.hypot(3, 2) / 100.0) < 1e-12 and "worst" in v["lines"][0] and "OQ-7" in v["lines"][0], "H14: misses of 3.6 / 4.1 / 5 cm, completed: pass, labelled worst-case with OQ-7 open")
    rows, v = evaluate("H14", res, {**tape, 2: (0.0, 50.0)})
    chk(not v["ok"] and abs(v["worst"] - 0.5) < 1e-9, "H14: one waypoint 50 cm off fails the whole gate (worst case)")
    rows, v = evaluate("H15", res, {1: (1.0, 1.0), 2: (1.0, 1.0), 3: (1.0, 1.0)})
    chk(not v["ok"] and any("AUTO_EVADE in the log: NO" in l for l in v["lines"]), "H15 needs AUTO_EVADE in the log (and says it is yours to confirm)")
    rr2 = dict(rr, finished=True)
    rows, v = evaluate("H15", rr2, {1: (1.0, 1.0), 2: (1.0, 1.0), 3: (1.0, 25.0)})
    chk(not v["ok"], "H15: 25 cm miss is over the 20 cm limit")
    rows, v = evaluate("H12", res, tape, closure_cm=(10.0, 5.0))
    chk(v["ok"] and rows[0]["est_err_m"] is not None and rows[0]["est_err_m"] < 0.10 and v["worst"] < 0.10,
        "H12: estimates 2 to 5 cm from the tape and a closure of 11 cm: pass (est. errors %s)" % [round(r["est_err_m"], 3) for r in rows])
    e1 = math.hypot(hh[1]["x"] - rows[0]["tape_x_m"], hh[1]["y"] - rows[0]["tape_y_m"])
    chk(abs(rows[0]["est_err_m"] - e1) < 1e-12, "est. error = distance between the estimate and the taped position")
    rows, v = evaluate("H12", res, {1: (-2.3, 4.0), 2: (0.0, 0.0), 3: (0.0, 0.0)}, closure_cm=(10.0, 5.0))
    chk(any("closure: 0.112" in l for l in v["lines"]), "H12 closure from the end offset: 11.2 cm of 30 cm")
    rows, v = evaluate("H12", res, {1: (0.0, 0.0)}, closure_cm=None)
    chk(not v["ok"] and any("INCOMPLETE" in l for l in v["lines"]), "missing tape offsets or a missing end offset make the verdict incomplete, never a pass")
    tmp = tempfile.mkdtemp()
    try:
        rows, v = evaluate("H14", res, tape)
        path = write_csv(os.path.join(tmp, "waypoints.csv"), rows)
        back = list(csv.DictReader(open(path)))
        md = markdown("H14", "demo", "course_jardin.yaml", "tools/data/x/y", rows, v)
        chk(list(back[0]) == COLUMNS and back[1]["id"] == "2" and "| 1 |" in md and "PASS" in md and "OQ-7" in md, "waypoints.csv has the fixed columns, the markdown block is ready to paste")
        # read_csv: a CSV the Sink wrote and a half-written last line
        with open(os.path.join(tmp, "t.csv"), "w") as fh:
            fh.write("rx_idx,a,b\n1,2,x\n3,4\n")
        rd = read_csv(tmp, "t")
        chk(rd == [{"rx_idx": 1, "a": 2, "b": "x"}], "a half-written last CSV line is skipped")
    finally:
        shutil.rmtree(tmp)
    return ok[0]


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        print("waypoint evaluation")
        sys.exit(0 if selftest() else 1)
    print(__doc__)
