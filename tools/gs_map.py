#!/usr/bin/env python3
"""Map tagger and course YAML generator of the ground-station GUI (docs/GS_GUI.md, G-15, G-20 ... G-24). No Tk.

    python3 tools/gs_map.py --selftest

A course is a list of YAML legs (spec 7.18.5). The tagger works on **physical legs**: a run of `line` and `waypoint`
legs with no `turn` between them is one stretch of path. After a first generation a physical leg is several YAML lines
(one per class change, split at waypoints); marking and regenerating always starts from the physical leg again.
Marks are kept as a log; everything derived (intervals, bins, waypoints) is replayed from it, which gives Undo and Delete.
"""
import csv
import difflib
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import course_gen as CG   # noqa: E402

CLASS_BND = {"grass": "grass", "edging": "edging", "flat": "none"}      # Kerb (raised, the S2 EDGE_UP stretch, D-84) -> edging
UNIT = 10000                    # lengths are carried as whole 0.1 mm: sums stay exact, the circuit still closes
CONNECT_U = 10                  # MAP_CONNECT_M, 1 mm (map.c)
MARK_FIELDS = ["t_s", "action", "line", "yaml_leg", "s_m", "x_mm", "y_mm", "wp_id", "hold_s", "still", "note"]
STRUCT = ("begin", "corner", "enter", "leg_end", "end")
ENTRY_RE = re.compile(r"^(\s*-\s*)(line|turn|waypoint|pause|finish)\s*:\s*(\{[^#]*\})\s*(#.*)?$")
GEOM = ("line", "waypoint", "pause")
SCALE_TOL = 0.10                # a Corner more than 10 % away from the taped length is a mistake, not a measurement [DECIDE]
SCALE_TOL_ONE = 1.0


class GenError(Exception):
    pass


# ---- the course as the tagger sees it --------------------------------------------------------------------

class Course:
    """Course YAML with geometry and physical legs. `legs[k]`: lines (seg, yaml_leg, off, len) and total len in m;
    `seg_pos[seg] = (k, off)` for every line segment (firmware seg index = YAML leg number - 1)."""

    def __init__(self, path=None, text=None):
        self.text = open(path, encoding="utf-8").read() if path else text
        self.doc = CG.parse(self.text)
        segs, lms = CG.build(self.doc)
        self.segs, self.legs, self.seg_pos, self.wp_pts = segs, [], {}, []
        cur, end, head = None, (float(self.doc["start"]["x"]), float(self.doc["start"]["y"])), 0.0
        for i, sg in enumerate(segs):
            t = sg["type"]
            if t in GEOM:
                if cur is None:
                    cur = dict(k=len(self.legs), lines=[], len=0.0, p0=None)
                    self.legs.append(cur)
                if t == "line":
                    x0, y0, x1, y1 = sg["g"]
                    n = math.hypot(x1 - x0, y1 - y0)
                    cur["p0"] = cur["p0"] or (x0, y0)
                    cur["p1"] = (x1, y1)
                    head = math.atan2(y1 - y0, x1 - x0)
                    cur["lines"].append(dict(seg=i, yaml_leg=sg["leg"], off=cur["len"], len=n))
                    self.seg_pos[i] = (cur["k"], cur["len"])
                    cur["len"] += n
                    end = (x1, y1)
                elif t == "waypoint":
                    self.wp_pts.append((sg["g"][0], end[0], end[1], head))      # id, x, y, heading of the leg it stands on [rad]
            else:
                cur = None
        self.lines = [dict(l, k=g["k"]) for g in self.legs for l in g["lines"]]
        self.poly = [self.legs[0]["p0"]] + [(s["g"][2], s["g"][3]) for s in segs if s["type"] == "line"] if self.legs else []
        self.lm_pts = [(m["v"][2], m["v"][3]) for m in lms]

    def describe(self):
        return [round(g["len"], 3) for g in self.legs]


def courses_differ(a, b):
    """'' if both courses have the same physical legs (within 1 mm), else a sentence for the operator."""
    if a is None or b is None:
        return "no course to compare"
    if len(a.legs) != len(b.legs):
        return "%d physical legs in the flashed course, %d in the working copy" % (len(a.legs), len(b.legs))
    for k, (x, y) in enumerate(zip(a.legs, b.legs)):
        if abs(x["len"] - y["len"]) > 0.001:
            return "leg %d is %.3f m in the flashed course, %.3f m in the working copy" % (k + 1, x["len"], y["len"])
    return ""


# ---- the tagger ----------------------------------------------------------------------------------------

class MapTagger:
    """Marks along the course (right side). A mark row has the position `s` along its physical leg (`s_m`, metres); the
    live position is the leg offset plus the straight distance since the pose at the start of the current piece."""

    def __init__(self, course, fw_course=None):
        self.c, self.fw = course, fw_course or course
        self.k, self.start, self.off, self.pose, self.seg, self.done = None, None, 0.0, (0.0, 0.0), None, False
        self.marks = []
        self._reset()

    def _reset(self):
        self.iv, self.bn, self.wps, self.ends, self.pressed = [], [], [], {}, set()
        self.base, self.bins, self.carry = None, None, None

    # -- position
    def s(self):
        if self.start is None:
            return 0.0
        return self.off + math.hypot(self.pose[0] - self.start[0], self.pose[1] - self.start[1]) / 1000.0

    def _snap(self):
        return (self.k, self.start, self.off, self.seg, self.done)

    def _add(self, action, t, k=None, s=None, note="", wp=None, still=None, snap=None):
        k = self.k if k is None else k
        row = dict(t_s="%.2f" % t, action=action, line=0 if k is None else k + 1,
                   yaml_leg=0 if k is None else self.c.legs[k]["lines"][0]["yaml_leg"],
                   s_m="%.3f" % (self.s() if s is None else s), x_mm="%.0f" % self.pose[0], y_mm="%.0f" % self.pose[1],
                   wp_id="" if wp is None else wp[0], hold_s="" if wp is None else wp[1],
                   still="" if still is None else int(bool(still)), note=note, _snap=snap or self._snap())
        self.marks.append(row)
        self._apply(row)
        return row

    def _apply(self, r):
        a, k, s = r["action"], r["line"] - 1, float(r["s_m"])
        if a in CLASS_BND or a in ("bins_on", "bins_off", "waypoint"):
            self.pressed.add(k)                                    # a carried class alone is not a press
        if a in CLASS_BND:
            if self.base and s > self.base[1]:
                self.iv.append((k, self.base[0], self.base[1], s))
            self.base = (a, s)
        elif a == "bins_on":
            self.bins = s if self.bins is None else self.bins
        elif a == "bins_off":
            if self.bins is not None and s > self.bins:
                self.bn.append((k, self.bins, s))
            self.bins = None
        elif a == "waypoint":
            self.wps.append(dict(k=k, s=s, id=int(r["wp_id"]), hold=float(r["hold_s"]), x=float(r["x_mm"]),
                                 y=float(r["y_mm"]), still=r["still"], note=r["note"]))
        elif a in ("corner", "leg_end", "end"):
            if self.base and s > self.base[1]:
                self.iv.append((k, self.base[0], self.base[1], s))
            if self.bins is not None and s > self.bins:
                self.bn.append((k, self.bins, s))
            self.carry = self.base[0] if self.base else None
            self.base, self.bins = None, None
            if a != "end":                                         # only a leg change gives the measured length; End mapping stops anywhere
                self.ends[k] = s
        elif a == "begin":
            self.base, self.bins, self.carry = None, None, None
        elif a == "enter":
            self.base, self.bins = ((self.carry, s) if self.carry else None), None

    def rebuild(self):
        self._reset()
        for r in self.marks:
            self._apply(r)

    # -- live input
    def begin(self, k=0, t=0.0, off=0.0):
        """The vehicle is at distance `off` along physical leg k now."""
        snap = self._snap()
        self.k, self.start, self.off, self.done = k, self.pose, off, False
        self._add("begin", t, s=off, snap=snap)

    def on_pose(self, x_mm, y_mm, seg=None, auto=False, t=0.0):
        self.pose = (x_mm, y_mm)
        if not (auto and seg is not None and seg != self.seg):
            return
        snap = self._snap()
        self.seg = seg
        pos = self.fw.seg_pos.get(seg)
        if pos is None or self.k is None or self.done:
            return
        k2, off2 = pos
        if k2 != self.k:                                          # a turn was driven: the next physical leg
            self._add("leg_end", t, snap=snap, note="seg %d" % seg)
            self.k, self.start, self.off = k2, self.pose, off2
            self._add("enter", t, s=off2, snap=snap, note="seg %d" % seg)
        else:                                                      # next piece of the same leg: the offset replaces the drift
            self.start, self.off = self.pose, off2

    def press(self, action, t=0.0, wp=None, still=None, note=""):
        """grass | edging | flat | bins_on | bins_off | waypoint (wp=(id, hold_s)) | corner | pause | continue"""
        if self.k is None or self.done:
            raise ValueError("press Begin first")
        snap = self._snap()
        if action == "corner":
            self._add("corner", t, snap=snap)
            if self.k + 1 >= len(self.c.legs):
                self.done = True
                self._add("end", t, snap=snap, note="last leg")
                return
            self.k, self.start, self.off = self.k + 1, self.pose, 0.0
            self._add("enter", t, s=0.0, snap=snap)
            return
        if action == "waypoint" and wp is None:
            raise ValueError("a waypoint needs an id and a hold time")
        if action not in CLASS_BND and action not in ("bins_on", "bins_off", "waypoint", "pause", "continue"):
            raise ValueError(action)
        self._add(action, t, wp=wp, still=still, snap=snap, note=note)

    def finish(self, t=0.0):
        if self.k is not None and not self.done:
            snap = self._snap()
            self.done = True
            self._add("end", t, snap=snap)

    def undo(self):
        """Remove the last mark (a Corner is two rows) and go back to the state before it. -> the removed row or None."""
        if not self.marks:
            return None
        row = self.marks.pop()
        first = row
        if row["action"] in ("enter", "end") and self.marks and self.marks[-1]["action"] in ("corner", "leg_end"):
            first = self.marks.pop()
        self.k, self.start, self.off, self.seg, self.done = first["_snap"]
        self.rebuild()
        return first

    def delete(self, i):
        """Remove one mark from the middle; leg changes cannot be deleted (use Undo)."""
        if self.marks[i]["action"] in STRUCT:
            raise ValueError("a leg change can only be undone (Undo last)")
        del self.marks[i]
        self.rebuild()

    def write(self, outdir):
        if not self.marks:
            return
        with open(os.path.join(outdir, "map_marks.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=MARK_FIELDS, extrasaction="ignore")
            w.writeheader()
            w.writerows(self.marks)


# ---- generator ---------------------------------------------------------------------------------------------

def _u(m):
    return int(round(m * UNIT))


def _fm(units):
    """whole 0.1 mm -> '16.45' (no float formatting: the sum of the pieces stays exact)"""
    sign = "-" if units < 0 else ""
    w, f = divmod(abs(units), UNIT)
    s = ("%d.%04d" % (w, f)).rstrip("0")
    return sign + (s + "0" if s.endswith(".") else s)


def _val(v):
    return ("%.6g" % v) if isinstance(v, float) else str(v)


def _flow(d):
    return "{" + ", ".join("%s: %s" % (k, _val(v)) for k, v in d.items()) + "}"


def generate_course(text, tg, label, nav_final=0.30, hold_range=None, edge_expected=False, bins_none=True):
    """Course YAML text + marks -> (new YAML text, report lines). Raises GenError, writes nothing. Header, name, start, defaults,
    comments of unchanged legs and the landmarks are kept; only legs with new marks or waypoints are rewritten.
    edge_expected: the target build has D-101 (parameter 815), where an `edging` boundary is an expected raised edge; it only changes the wording of
    the report. bins_none: the table entry under a bins window is `none` (the plan of D-101 for leg 3); the class resumes behind the bins."""
    lines = text.split("\n")
    li = next((i for i, l in enumerate(lines) if re.match(r"^legs:\s*(#.*)?$", l)), None)
    if li is None:
        raise GenError("no 'legs:' block in the course file")
    ents, pre, last = [], [], li
    for j in range(li + 1, len(lines)):
        m = ENTRY_RE.match(lines[j])
        if m:
            ents.append(dict(raw=lines[j], indent=m[1], kind=m[2], args=CG._flow(m[3]), comment=(m[4] or "").lstrip("#").strip(), pre=pre))
            pre, last = [], j
        elif lines[j].strip() == "" or lines[j].startswith("#"):
            pre.append(lines[j])
        elif re.match(r"^\S", lines[j]):
            break
        else:
            raise GenError("line %d: this leg layout is not supported (one flow mapping per line): %s" % (j + 1, lines[j].strip()))
    course = Course(text=text)
    if len(ents) != len(course.doc["legs"]):
        raise GenError("could not read every leg of the course file line by line")
    tail = lines[last + 1:]
    defaults = course.doc.get("defaults", {})
    report, nav_u = [], _u(nav_final)
    if tg.base is not None and not tg.done:
        raise GenError("an interval (%s since %.2f m of leg %d) is still open: press End mapping first, then Generate" % (
            tg.base[0], tg.base[1], (tg.k or 0) + 1))
    if tg.bins is not None and not tg.done:
        raise GenError("the bins overlay is still on: press Bins again or End mapping first")

    # physical legs from the entries (the same grouping as Course)
    groups, cur = [], None
    for i, e in enumerate(ents):
        if e["kind"] in GEOM:
            if cur is None:
                cur = []
                groups.append(cur)
            cur.append(i)
        else:
            cur = None
    if len(groups) != len(course.legs):
        raise GenError("internal: physical legs differ from the course geometry")
    first_entry = {g[0]: k for k, g in enumerate(groups)}
    in_group = {i: k for k, g in enumerate(groups) for i in g}

    # per leg: existing pieces and waypoints in whole 0.1 mm
    info = []
    for k, g in enumerate(groups):
        pos, pcs, items = 0, [], []
        for i in g:
            e = ents[i]
            if e["kind"] == "line":
                n = _u(e["args"]["len"]) if "len" in e["args"] else _u(course.segs[i]["g"] and math.hypot(
                    course.segs[i]["g"][2] - course.segs[i]["g"][0], course.segs[i]["g"][3] - course.segs[i]["g"][1]))
                eff = {kk: e["args"].get(kk, defaults.get(kk)) for kk in CG.SEG_KEYS}
                pcs.append(dict(i=i, u0=pos, u1=pos + n, eff=eff, args=e["args"]))
                pos += n
            else:
                items.append(dict(i=i, u=pos, kind=e["kind"], id=int(e["args"].get("id", -1)), hold=e["args"].get("hold_s"), new=False))
        info.append(dict(L=pos, pcs=pcs, items=items))

    # waypoints of the marks: snap to the end of a leg (nav_final_dist), then to the previous leg's end
    new_wp = {}
    scale = {}
    for k in range(len(groups)):
        end = tg.ends.get(k)
        scale[k] = (info[k]["L"] / UNIT) / end if end and end > 0.0 else 1.0
        if end and abs(scale[k] - SCALE_TOL_ONE) > SCALE_TOL:
            raise GenError("leg %d: Corner was pressed at %.2f m, the taped length is %.3f m (scale %.3f, more than %d %% off): "
                           "Undo and press Corner at the real end of the leg" % (k + 1, end, info[k]["L"] / UNIT, scale[k], int(SCALE_TOL * 100)))
    for w in tg.wps:
        k, su = w["k"], max(0, min(info[w["k"]]["L"], _u(w["s"] * scale[w["k"]])))
        note = ""
        if info[k]["L"] - su <= nav_u:
            su, note = info[k]["L"], "snapped to the end of leg %d" % (k + 1)
            nxt = groups[k][-1] + 1
            if nxt >= len(ents) or ents[nxt]["kind"] == "finish":
                raise GenError("waypoint %d would stand at the end of the last leg, right before FINISH: not allowed (spec 7.18.4, the segment before FINISH "
                               "must end at the start point). Mark it earlier on this leg (more than %.2f m before the end) or on the previous leg" % (w["id"], nav_final))
        elif su <= nav_u:
            if k == 0:
                raise GenError("waypoint %d is at the start of the course (within nav_final_dist %.2f m): not possible" % (w["id"], nav_final))
            k, su, note = k - 1, info[k - 1]["L"], "snapped to the end of leg %d (the corner)" % k
        new_wp.setdefault(k, []).append(dict(w, u=su, snap=note))
        report.append("waypoint %d: leg %d at %s m%s, EKF pose (%.2f, %.2f) m%s" % (
            w["id"], k + 1, _fm(su), (" (" + note + ")") if note else "", w["x"] / 1000.0, w["y"] / 1000.0,
            "" if w["still"] in ("", 1, "1") else ", NOT still at the press"))
    ids_new = {w["id"] for v in new_wp.values() for w in v}
    if len(ids_new) != sum(len(v) for v in new_wp.values()):
        raise GenError("two new waypoints have the same id")

    # which legs change?
    for k in sorted({kk for kk, *_ in tg.iv} - tg.pressed):
        report.append("leg %d: only the carried class from the previous leg and no press on it: left unchanged" % (k + 1))
    marked = {k for k, *_ in tg.iv if k in tg.pressed} | set(new_wp) | ({k for k, _, _ in tg.bn if k in tg.pressed} if bins_none else set())
    ids_old = {it["id"]: k for k in range(len(groups)) for it in info[k]["items"] if it["kind"] == "waypoint"}
    for i in ids_new & set(ids_old):
        marked.add(ids_old[i])
        report.append("waypoint %d replaces the one on leg %d" % (i, ids_old[i] + 1))
    out, pieces, changed = [], {}, []
    stamp = "map tagger %s" % label

    for idx, e in enumerate(ents):
        if idx in first_entry:
            k = first_entry[idx]
            inf = info[k]
            L = inf["L"]
            old_items = [it for it in inf["items"] if not (it["kind"] == "waypoint" and it["id"] in ids_new)]
            new_items = [dict(u=w["u"], kind="waypoint", id=w["id"], hold=w["hold"], new=True, w=w) for w in new_wp.get(k, [])]
            allitems = sorted(old_items + new_items, key=lambda it: (it["u"], it["new"]))
            for a, b in zip(allitems, allitems[1:]):
                if a["u"] == b["u"] and a["kind"] == b["kind"] == "waypoint":
                    raise GenError("waypoints %s and %s are at the same place on leg %d" % (a["id"], b["id"], k + 1))
            hard = {0, L} | {p["u0"] for p in inf["pcs"]} | {p["u1"] for p in inf["pcs"]} | {it["u"] for it in allitems}
            soft = set()
            ivs = []
            for kk, cls, s0, s1 in tg.iv:
                if kk != k or k not in tg.pressed:
                    continue
                u0, u1 = max(0, min(L, _u(s0 * scale[k]))), max(0, min(L, _u(s1 * scale[k])))
                if u1 - u0 > CONNECT_U:
                    ivs.append((u0, u1, cls))
            binw = []
            if bins_none:
                for kk, b0, b1 in tg.bn:
                    u0, u1 = max(0, min(L, _u(b0 * scale[k]))), max(0, min(L, _u(b1 * scale[k])))
                    if kk == k and u1 - u0 > CONNECT_U:
                        binw.append((u0, u1))
                        report.append("leg %d: bins window %s-%s m: bnd_right none under the bins (the plan of D-101); the class resumes behind them" % (k + 1, _fm(u0), _fm(u1)))
            for u0, u1, cls in ivs + [(a, b, None) for a, b in binw]:
                for u in (u0, u1):
                    if all(abs(u - h) > CONNECT_U for h in hard | soft):
                        soft.add(u)
            snapped = lambda u: min(hard | soft, key=lambda h: abs(h - u))      # noqa: E731
            ivs = [(snapped(a), snapped(b), c) for a, b, c in ivs]
            binw = [(snapped(a), snapped(b)) for a, b in binw]
            bps = sorted(hard | soft)
            elem = []
            for a, b in zip(bps, bps[1:]):
                src = next(p for p in inf["pcs"] if p["u0"] <= a < p["u1"])
                keys = dict(src["eff"])
                owner = dict(src["args"])
                cls = None
                for u0, u1, c in ivs:
                    if u0 <= a and b <= u1:
                        keys["bnd_right"], cls = CLASS_BND[c], c
                for u0, u1 in binw:
                    if u0 <= a and b <= u1:
                        keys["bnd_right"], cls = "none", "flat"           # under a bin face: no boundary in the table
                elem.append(dict(u0=a, u1=b, eff=keys, src=src, cls=cls, owner=owner))
            # soft breakpoints that change nothing disappear
            merged = []
            for el in elem:
                if merged and el["u0"] in soft and merged[-1]["eff"] == el["eff"] and not any(it["u"] == el["u0"] for it in allitems):
                    merged[-1]["u1"] = el["u1"]
                else:
                    merged.append(el)
            same = (len(merged) == len(inf["pcs"]) and all(
                m["u0"] == p["u0"] and m["u1"] == p["u1"] and m["eff"] == p["eff"] for m, p in zip(merged, inf["pcs"])) and
                not new_items and len(old_items) == len(inf["items"]))
            ind = ents[groups[k][0]]["indent"]
            if same:
                for i in groups[k]:
                    out.append(dict(lines=ents[i]["pre"] + [ents[i]["raw"]], kind=ents[i]["kind"], k=k,
                                    u0=next((p["u0"] for p in inf["pcs"] if p["i"] == i), None),
                                    u1=next((p["u1"] for p in inf["pcs"] if p["i"] == i), None)))
                continue
            changed.append(k)
            seq = []
            for el in merged:
                seq.append(("line", el))
                for it in allitems:
                    if it["u"] == el["u1"] and (it["u"] > 0):
                        seq.append(("item", it))
            for it in allitems:
                if it["u"] == 0:
                    seq.insert(0, ("item", it))
            # a leg whose last piece is followed by an item at L is handled by the loop above
            prev_end = None
            for kind, o in seq:
                if kind == "item":
                    e0 = ents[o["i"]] if not o["new"] else None
                    if e0:
                        out.append(dict(lines=e0["pre"] + [e0["raw"]], kind=e0["kind"], k=k, u0=None, u1=None))
                    else:
                        w = o["w"]
                        hold = w["hold"]
                        if hold_range and not hold_range[0] <= hold <= hold_range[1]:
                            raise GenError("waypoint %d: hold %.1f s is outside %g .. %g s" % (w["id"], hold, hold_range[0], hold_range[1]))
                        out.append(dict(lines=["%s%s: %s   # %s, EKF (%.2f, %.2f) m%s%s [VERIFY] tape-measure the miss" % (
                            ind, "waypoint", _flow({"id": w["id"], "hold_s": hold}), stamp, w["x"] / 1000.0, w["y"] / 1000.0,
                            "" if w["still"] in ("", 1, "1") else ", NOT still at the press",
                            (", " + w["snap"]) if w["snap"] else "")], kind="waypoint", k=k, u0=None, u1=None))
                    continue
                el = o
                p = el["src"]
                if p["u0"] == el["u0"] and p["u1"] == el["u1"] and p["eff"] == el["eff"] and "len" in p["args"]:
                    e0 = ents[p["i"]]
                    out.append(dict(lines=e0["pre"] + [e0["raw"]], kind="line", k=k, u0=el["u0"], u1=el["u1"]))
                    continue
                keys = {kk: v for kk, v in p["args"].items() if kk not in ("len", "to")}
                if el["cls"]:
                    keys["bnd_right"] = CLASS_BND[el["cls"]]
                body = _flow(dict(len=(el["u1"] - el["u0"]) / UNIT, **keys)).replace(
                    "len: %s" % _val((el["u1"] - el["u0"]) / UNIT), "len: %s" % _fm(el["u1"] - el["u0"]))
                orig = ents[p["i"]]["comment"] if p["u0"] == el["u0"] else ""
                out.append(dict(lines=ents[p["i"]]["pre"] if p["u0"] == el["u0"] else [], kind="line", k=k, u0=el["u0"], u1=el["u1"], gen=True,
                                text="%s%s: %s   # %s%s %s m of leg %d, [VERIFY] tape" % (
                                    ind, "line", body, (orig + " | ") if orig else "", stamp, "%s-%s" % (_fm(el["u0"]), _fm(el["u1"])), k + 1)))
            continue
        if idx in in_group:
            continue
        out.append(dict(lines=e["pre"] + [e["raw"]], kind=e["kind"], k=None, u0=None, u1=None))

    # numbering of the new entries, then the landmark windows
    n = 0
    for o in out:
        n += 1
        o["n"] = n
        if o.get("gen"):
            o["lines"] = o["lines"] + [o["text"]]
    piece_of = {}                                           # k -> [(u0, u1, new leg number)]
    for o in out:
        if o["kind"] == "line":
            piece_of.setdefault(o["k"], []).append((o["u0"], o["u1"], o["n"]))
    new_tail, notes = [], []
    for ln in tail:
        s = ln.lstrip("# ").lstrip()
        if "type:" in ln and re.search(r"\bleg:\s*\d+", ln) and re.search(r"\bfrom:\s*[-\d.]+", ln) and re.search(r"\bto:\s*[-\d.]+", ln):
            old_n = int(re.search(r"\bleg:\s*(\d+)", ln)[1])
            f, t = float(re.search(r"\bfrom:\s*([-\d.]+)", ln)[1]), float(re.search(r"\bto:\s*([-\d.]+)", ln)[1])
            pos = course.seg_pos.get(old_n - 1)
            active = not ln.lstrip().startswith("#")
            res = None
            if pos:
                a, b = _u(course.legs[pos[0]]["lines"][0]["off"] + 0 + pos[1] + f) if False else _u(pos[1] + f), _u(pos[1] + t)
                for u0, u1, nn in piece_of.get(pos[0], []):
                    if u0 - CONNECT_U <= a and b <= u1 + CONNECT_U:
                        res = (nn, max(0, a - u0) / UNIT, min(u1 - u0, b - u0) / UNIT)
            if res:
                ln = re.sub(r"\bleg:\s*\d+", "leg: %d" % res[0], ln, 1)
                ln = re.sub(r"\bfrom:\s*[-\d.]+", "from: %s" % _fm(_u(res[1])), ln, 1)
                ln = re.sub(r"\bto:\s*[-\d.]+", "to: %s" % _fm(_u(res[2])), ln, 1)
            elif active:
                raise GenError("landmark on leg %d (%.2f-%.2f m) would cross a new boundary or waypoint: mark the boundary elsewhere "
                               "or move the landmark first" % (old_n, f, t))
            else:
                ln += "   # [leg/from/to NOT updated by the map tagger: the window crosses a split]"
        new_tail.append(ln)
    # new bins faces as commented lines (p and dir_deg need the tape)
    have = set()
    for ln in new_tail:
        m = re.search(r"type:\s*face[^}]*?\bleg:\s*(\d+)[^}]*?\bfrom:\s*([-\d.]+)[^}]*?\bto:\s*([-\d.]+)", ln)
        if m:
            have.add((int(m[1]), round(float(m[2]), 3), round(float(m[3]), 3)))
    faces = []
    for kk, b0, b1 in tg.bn:
        a, b = _u(b0 * scale[kk]), _u(b1 * scale[kk])
        for u0, u1, nn in piece_of.get(kk, []):
            lo, hi = max(a, u0), min(b, u1)
            if hi - lo > CONNECT_U and (nn, round((lo - u0) / UNIT, 3), round((hi - u0) / UNIT, 3)) not in have:
                faces.append("# - {type: face, leg: %d, side: right, from: %s, to: %s, p: [TODO, TODO], dir_deg: TODO, sigma: 0.02}"
                             "   # bins %s-%s m of leg %d, %s [VERIFY] tape" % (nn, _fm(lo - u0), _fm(hi - u0), _fm(lo), _fm(hi), kk + 1, stamp))
    if faces:
        new_tail += ["# bins marked by the map tagger (%s): p and dir_deg of the face still need the tape; uncomment when measured" % label] + faces
        report.append("%d bins face line(s) written as comments" % len(faces))
    head = [l for l in lines[:li] if not re.match(r"^# map tagger .* re-marked on the bench", l)]      # one provenance line, the newest
    head += ["# %s: legs %s re-marked on the bench; boundaries and waypoints from bench runs are [VERIFY] against the tape survey." % (
        stamp, ", ".join(str(k + 1) for k in sorted(set(changed))) or "none")]
    body = []
    for o in out:
        body += o["lines"]
    new = "\n".join(head + [lines[li]] + body + new_tail)

    # checks: the new text must be a valid course with the same corners and lengths
    try:
        doc = CG.parse(new)
        CG.build(doc)
        c2 = Course(text=new)
    except (CG.CourseError, KeyError, ValueError) as e:
        raise GenError("the generated course is not valid, nothing written: %s" % e)
    if len(c2.legs) != len(course.legs):
        raise GenError("internal: the number of physical legs changed")
    for g1, g2 in zip(course.legs, c2.legs):
        for a, b in ((g1["p0"], g2["p0"]), (g1["p1"], g2["p1"])):
            if math.hypot(a[0] - b[0], a[1] - b[1]) > 1e-6:
                raise GenError("internal: a corner of the course moved by %.6f m, nothing written" % math.hypot(a[0] - b[0], a[1] - b[1]))
    n_bnd = sum(1 for s in c2.segs if s["type"] == "line" and s.get("bnd_right", "none") != "none")
    n_edge = sum(1 for s in c2.segs if s["type"] == "line" and s.get("bnd_right", "none") in ("edging", "kerb_drop", "step_drop", "wall"))
    if n_bnd:
        wr = float(course.doc.get("defaults", {}).get("w_right", 0.0))
        report.append("WARNING before flashing: %d line piece(s) have a right boundary. In AUTO any class except none switches on the S2 edge update (msn_aid_edges) "
                      "against a boundary at w_right from the path line; w_right is still the default %.2f m and not measured (D-15, D-85)." % (n_bnd, wr))
        if edge_expected:
            report.append("D-101 is in the target build: the %d `edging` piece(s) are an EXPECTED raised edge. A right EDGE_UP does not trip the interlock while the EKF heading "
                          "is within msn_edge_psi_max towards the edge and the contact is shorter than msn_edge_t_max; the path is shifted left by msn_edge_bias_m while S2 touches it; "
                          "edge updates use the gate ekf_gate_edge; and the right cross-track bound sits at w_right + gnd_ey_max, so w_right must be measured before flashing. "
                          "`grass` and `none` behave as before." % n_edge if n_edge else
                          "D-101 is in the target build, but this table has no `edging` piece: only `grass` (edge updates, no tolerance for a raised edge).")
        else:
            report.append("The target build has no D-101 (parameter 815 missing): `edging` behaves like `grass` there, and a raised edge seen by S2 trips the interlock (D-84).")
    ids = [s["g"][0] for s in c2.segs if s["type"] == "waypoint"]
    if len(ids) != len(set(ids)):
        raise GenError("duplicate waypoint ids in the course: %s" % sorted(ids))
    for i, s in enumerate(c2.segs[1:], 1):
        if s["type"] == "waypoint" and c2.segs[i - 1]["type"] == "line":
            ln = math.hypot(c2.segs[i - 1]["g"][2] - c2.segs[i - 1]["g"][0], c2.segs[i - 1]["g"][3] - c2.segs[i - 1]["g"][1])
            if ln < nav_final:
                report.append("WARNING: the piece before waypoint %d is %.2f m, shorter than nav_final_dist %.2f m [VERIFY]" % (s["g"][0], ln, nav_final))
    report.insert(0, "legs rewritten: %s; unchanged legs, header, name, start, defaults and landmarks are kept" % (
        ", ".join(str(k + 1) for k in sorted(set(changed))) or "none"))
    return new, report


def diff_text(old, new, name="course.yaml"):
    return "".join(difflib.unified_diff([l + "\n" for l in old.split("\n")], [l + "\n" for l in new.split("\n")],
                                        "a/" + name, "b/" + name, n=1))


# ---- selftest ----------------------------------------------------------------------------------------------

def selftest(check=None):
    import hashlib
    ok = [True]

    def chk(c, what):
        if not c:
            ok[0] = False
        (check or (lambda c_, w_: print(("  ok   " if c_ else "  FAIL ") + w_)))(c, what)

    here = os.path.dirname(os.path.abspath(__file__))
    real = os.path.join(here, "course_jardin.yaml")
    sha0 = hashlib.sha256(open(real, "rb").read()).hexdigest()
    text = open(real, encoding="utf-8").read()
    # Fixture: leg 3 as one unmarked line, as before its boundaries were taped (2026-12-03), so the tagger
    # scenarios below mark a clean leg. The real file is only read (sha check at the end).
    text, n3 = re.subn(r"  - line: +\{len: 4\.775\}.*\n(?:  - line: +\{len: [\d.]+(?:,[^}]*)?\}.*\n)+", "  - line:     {len: 33.840}\n", text)
    chk(n3 == 1, "fixture: leg 3 of course_jardin.yaml folded back into one line")
    # ... and the landmarks as they were then: two commented lines with TODO positions (the real entry names leg 8 of the split leg 3)
    text = text.split("# landmarks: D-90")[0] + (
        "# landmarks: D-90 waste bins, right side (F-10). Positions of the faces from the path still missing;\n"
        "# lat_en 675 stays 0 until they are in.\n"
        "# - {type: face, leg: 8, side: right, from: 0.0, to: 1.4, p: [TODO, TODO], dir_deg: TODO, sigma: 0.02}\n"
        "# - {type: face, leg: 12, side: right, from: 28.6, to: 29.13, p: [TODO, TODO], dir_deg: TODO, sigma: 0.02}\n")
    c = Course(text=text)
    chk(len(c.legs) == 6 and c.legs[2]["lines"][0]["yaml_leg"] == 5 and abs(c.legs[2]["len"] - 33.84) < 1e-9 and c.seg_pos[4] == (2, 0.0),
        "course: 6 physical legs, the third is YAML leg 5 (33.84 m), seg 4 = (leg 2, offset 0)")
    chk(len(c.poly) == 7 and math.hypot(*c.poly[-1]) < 2e-3, "course polygon closes within 2 mm")

    def run(tg, poses):
        for x, act in poses:
            tg.on_pose(float(x), 0.0)
            if isinstance(act, tuple):
                tg.press(act[0], t=x / 1000.0, wp=act[1], still=act[2])
            else:
                tg.press(act, t=x / 1000.0)

    def scenario(wp_s=25000, wp_snap=33700, bins=True, wp_id=1, fin=True):
        tg = MapTagger(c)
        tg.on_pose(0, 0)
        tg.begin(2)
        seq = [(0, "flat"), (4775, "grass"), (10410, "edging")]
        if bins:
            seq += [(18800, "bins_on"), (20200, "bins_off")]
        if wp_s:
            seq += [(wp_s, ("waypoint", (wp_id, 10.5), True))]
        if wp_snap:
            seq += [(wp_snap, ("waypoint", (wp_id + 1, 10.5), False))]
        seq += [(33840, "corner")]
        run(tg, seq)
        if fin:
            tg.finish(34.0)                                    # End mapping, as the operator does
        return tg

    tg = scenario(fin=False)
    iv = [(k, cl, round(a, 2), round(b, 2)) for k, cl, a, b in tg.iv]
    chk(iv == [(2, "flat", 0.0, 4.78), (2, "grass", 4.78, 10.41), (2, "edging", 10.41, 33.84)] and len(tg.bn) == 1 and tg.k == 3 and
        tg.base == ("edging", 0.0) and len(tg.wps) == 2, "tagger: intervals, bins overlay, two waypoints, the kerb runs on over the corner")
    n = len(tg.marks)
    tg.undo()
    chk(tg.k == 2 and len(tg.marks) == n - 2 and tg.base == ("edging", 10.41) and 2 not in tg.ends, "undo of a Corner takes back both rows and the state")
    tg.press("corner", t=34.0)
    chk(tg.k == 3, "...and the corner can be pressed again")
    i_g = next(i for i, m in enumerate(tg.marks) if m["action"] == "grass")
    tg.delete(i_g)
    chk(all(cl != "grass" for _, cl, _, _ in tg.iv) and tg.iv[0][1] == "flat", "delete one mark in the middle: the intervals are replayed")
    try:
        tg.delete(next(i for i, m in enumerate(tg.marks) if m["action"] == "corner"))
        chk(False, "a Corner row cannot be deleted")
    except ValueError:
        chk(True, "a Corner row cannot be deleted (only undone)")

    # AUTO: the leg follows seg, pieces of one leg re-anchor the offset
    tg2 = MapTagger(c)
    tg2.on_pose(0, 0, seg=0, auto=True)
    tg2.begin(0)
    tg2.on_pose(16450, 0, seg=1, auto=True)
    tg2.on_pose(16500, 10, seg=2, auto=True)
    chk(tg2.k == 1 and tg2.start == (16500, 10) and tg2.s() == 0.0 and tg2.marks[-1]["action"] == "enter", "AUTO: a line seg of the next leg ends the old leg and enters the new one")
    tg2.on_pose(18500, 10, seg=2, auto=True)
    chk(abs(tg2.s() - 2.0) < 1e-6, "AUTO: s counts from the start of the piece")

    new, rep = generate_course(text, scenario(), "demo 2026-12-03")
    c2 = Course(text=new)
    L3 = [g for g in c2.legs][2]
    n_lines = len(L3["lines"])
    chk(n_lines == 6 and abs(L3["len"] - 33.84) < 1e-9 and c2.describe() == c.describe(),
        "marks -> YAML: leg 3 has %d pieces (flat, grass, kerb, none under the bins, kerb behind them, kerb behind the waypoint), every leg keeps its length" % n_lines)
    bl = [l for l in new.split("\n") if "bnd_right: none" in l and "18.8-20.2" in l]
    chk(len(bl) == 1 and "len: 1.4" in bl[0] and any("bins window 18.8-20.2 m: bnd_right none" in r_ for r_ in rep), "the table entry under the bins window 18.8-20.2 m is none (D-101 plan)")
    chk(new.count("bnd_right: edging") == 3, "the kerb resumes behind the bins without a new press: three kerb lines (before the bins, behind them, behind the waypoint), found %d" % new.count("bnd_right: edging"))
    chk(all(math.hypot(a[0] - b[0], a[1] - b[1]) < 1e-9 for g1, g2 in zip(c.legs, c2.legs) for a, b in ((g1["p0"], g2["p0"]), (g1["p1"], g2["p1"]))),
        "the corners of the course did not move (closure exact with several splits)")
    wps = [s["g"][0] for s in c2.segs if s["type"] == "waypoint"]
    chk(wps == [1, 2], "two waypoints: %s, the second snapped to the leg end (33.70 m is within nav_final_dist of 33.84 m)" % wps)
    chk(any("snapped to the end of leg 3" in r for r in rep), "the report says what was snapped")
    ent = new.split("\n")
    i_w = next(i for i, l in enumerate(ent) if "waypoint: {id: 2" in l)
    chk("- turn:" in ent[i_w + 1], "the snapped waypoint stands before the turn")
    chk(text.split("\n")[0] in new and "name: jardin" in new and "defaults:" in new and "# landmarks: D-90" in new, "header comments, name and defaults survive")
    chk(sum("[VERIFY] tape" in l for l in ent) >= 3 and "bnd_right: edging" in new and "bnd_right: grass" in new, "provenance and [VERIFY] comments, grass and edging written")
    wr_in = sorted(l for l in text.split("legs:")[1].split("\n") if "w_right" in l)
    wr_out = sorted(l for l in new.split("legs:")[1].split("\n") if "w_right" in l)
    chk("ref_side: right" not in new and len(wr_out) == len(wr_in), "no ref_side set and no corridor width added (the team's own w_right entries stay: %d)" % len(wr_in))
    todo = [l for l in ent if l.startswith("# - {type: face") and "p: [TODO, TODO]" in l]
    chk(len(todo) == 2, "bins already listed as a commented line (18.8-20.2 m) are not written a second time: %d TODO face lines" % len(todo))
    t_new = MapTagger(c)
    t_new.on_pose(0, 0)
    t_new.begin(2)
    run(t_new, [(0, "flat"), (4775, "grass"), (12000, "bins_on"), (13000, "bins_off"), (33840, "corner")])
    t_new.finish(34.0)
    n_new, _ = generate_course(text, t_new, "newbins")
    fl = [l for l in n_new.split("\n") if l.startswith("# - {type: face") and "map tagger newbins" in l]
    chk(len(fl) == 1 and "p: [TODO, TODO]" in fl[0] and "[VERIFY] tape" in fl[0], "a bin that is not in the file yet becomes one commented face line with TODO position: %s" % (fl[0][:70] if fl else ""))
    chk("leg: 5" not in "\n".join(l for l in ent if l.startswith("# - {type: face") and "dir_deg: TODO" in l and "bins marked" in l), "commented lines of the old file are remapped or marked, new ones carry new numbers")
    old_com = [l for l in ent if l.startswith("# - {type: face") and "bins marked" not in l and "TODO" in l and "p: [TODO, TODO]" in l]
    chk(len(old_com) >= 2, "the two old commented landmark lines are still there (%d lines)" % len(old_com))

    # the 36.7843 m leg with seven pieces and two waypoints: still exact
    tl = MapTagger(c)
    tl.on_pose(0, 0)
    tl.begin(3)
    run(tl, [(0, "grass"), (3333, "edging"), (7777, "flat"), (11111, "grass"), (15000, ("waypoint", (3, 10.5), True)), (19999, "edging"),
             (23456, "flat"), (28000, ("waypoint", (4, 10.5), True)), (31234, "grass"), (36784, "corner")])
    tl.finish(40.0)
    nl4, _ = generate_course(text, tl, "many")
    c4 = Course(text=nl4)
    chk(len(c4.legs[3]["lines"]) >= 7 and abs(c4.legs[3]["len"] - 36.7843) < 1e-12 and
        math.hypot(c4.legs[3]["lines"][-1]["off"] + c4.legs[3]["lines"][-1]["len"] - 36.7843, 0) < 1e-12,
        "36.7843 m leg split into %d pieces: the sum is exactly 36.7843 m" % len(c4.legs[3]["lines"]))
    chk(c4.describe() == c.describe(), "...and the closure of the circuit is unchanged (course_gen check passed)")

    # idempotent: the same marks on the new file give the same pieces
    c3 = Course(text=new)
    tgb = MapTagger(c3)
    tgb.on_pose(0, 0)
    tgb.begin(2)
    run(tgb, [(0, "flat"), (4775, "grass"), (10410, "edging"), (18800, "bins_on"), (20200, "bins_off"), (25000, ("waypoint", (1, 10.5), True)),
              (33700, ("waypoint", (2, 10.5), False)), (33840, "corner")])
    tgb.finish(34.0)
    new2, _ = generate_course(new, tgb, "demo 2026-12-03")
    strip = lambda t: [l.split("#")[0].rstrip() for l in t.split("\n") if l.strip() and not l.lstrip().startswith("#")]      # noqa: E731
    chk(strip(new2) == strip(new), "marking an already split file again gives the same physical legs and pieces")

    # waypoint at the start of the next leg -> end of the previous one
    tw = MapTagger(c)
    tw.on_pose(0, 0)
    tw.begin(3)
    run(tw, [(100, ("waypoint", (7, 10.5), True)), (36784, "corner")])
    tw.finish(40.0)
    n3, r3 = generate_course(text, tw, "w")
    cw = Course(text=n3)
    i7 = [i for i, s in enumerate(cw.segs) if s["type"] == "waypoint"]
    chk(len(i7) == 1 and cw.segs[i7[0] - 1]["type"] == "line" and cw.segs[i7[0] + 1]["type"] == "turn" and any("leg 3" in r for r in r3),
        "a waypoint 0.10 m after a corner becomes a waypoint at the end of the previous leg")
    t0 = MapTagger(c)
    t0.on_pose(0, 0)
    t0.begin(0)
    run(t0, [(100, ("waypoint", (1, 10.5), True))])
    try:
        generate_course(text, t0, "w")
        chk(False, "a waypoint at the start of the course is refused")
    except GenError as e:
        chk("start of the course" in str(e), "a waypoint at the start of the course is refused: %s" % str(e)[:50])
    tm = MapTagger(c)
    tm.on_pose(0, 0)
    tm.begin(2)
    run(tm, [(1000, ("waypoint", (1, 10.5), True)), (2000, ("waypoint", (1, 10.5), True))])
    try:
        generate_course(text, tm, "w")
        chk(False, "duplicate ids refused")
    except GenError as e:
        chk("same id" in str(e), "two new waypoints with one id are refused")

    # an active landmark: remapped when its window stays inside a piece, refused when a boundary would cross it
    lm = "\nlandmarks:\n  - {type: face, leg: 5, side: right, from: 18.8, to: 20.2, p: [20.0, -1.0], dir_deg: 90, sigma: 0.02}\n"
    t_lm = text.rstrip("\n") + lm
    nl, _ = generate_course(t_lm, scenario(bins=False, wp_snap=0), "lm")
    act = [l for l in nl.split("\n") if l.startswith("  - {type: face") and "sigma" in l]
    cl = Course(text=nl)
    chk(len(act) == 1 and "dir_deg: 90" in act[0] and "p: [20.0, -1.0]" in act[0], "an active landmark survives with its position and direction")
    leg_n = int(re.search(r"leg: (\d+)", act[0])[1])
    chk(cl.segs[leg_n - 1]["type"] == "line" and "from: 8.39" in act[0] and "to: 9.79" in act[0], "...with the new leg number and a window relative to its piece (%s)" % act[0].strip()[:80])
    try:
        generate_course(t_lm, scenario(bins=False, wp_s=20000, wp_snap=0), "lm")
        chk(False, "a waypoint inside a landmark window is refused")
    except GenError as e:
        chk("cross" in str(e), "a boundary through an active landmark window is refused: %s" % str(e)[:60])

    # --- the findings of the second review ---
    # End mapping in the middle of a leg: no scale, the grass interval is not stretched
    th = MapTagger(c)
    th.on_pose(0, 0)
    th.begin(2)
    run(th, [(0, "flat"), (4775, "grass")])
    th.on_pose(15000.0, 0.0)
    th.finish(16.0)
    nh, rh = generate_course(text, th, "half")
    ch = Course(text=nh)
    ls = [round(l["len"], 3) for l in ch.legs[2]["lines"]]
    chk(ls[:2] == [4.775, 10.225] and abs(sum(ls) - 33.84) < 1e-9, "End mapping at 15 m: grass 4.775-15.0 is written there (not stretched to 10.8 m): %s" % ls)
    # Corner, a short drive, End mapping: the carried class must not rewrite leg 4
    tc = scenario(fin=False)
    tc.on_pose(33840.0 + 500.0, 0.0)
    tc.finish(40.0)
    nc, rc = generate_course(text, tc, "carry")
    chk(strip(nc).count("bnd_right: edging") == strip(new).count("bnd_right: edging") and Course(text=nc).describe() == c.describe() and
        len(Course(text=nc).legs[3]["lines"]) == 1 and any("carried class" in r_ for r_ in rc),
        "Corner, 0.5 m drive, End mapping: leg 4 stays one line, and the report says why")
    # a forgotten End mapping is refused
    to = scenario(fin=False)
    try:
        generate_course(text, to, "open")
        chk(False, "open interval refused")
    except GenError as e:
        chk("End mapping" in str(e), "Generate with an open interval (End mapping forgotten) is refused: %s" % str(e)[:60])
    # a Corner far from the taped length is an error, not a warning
    tb = MapTagger(c)
    tb.on_pose(0, 0)
    tb.begin(2)
    run(tb, [(0, "grass"), (20000, "corner")])
    tb.finish(25.0)
    try:
        generate_course(text, tb, "short")
        chk(False, "scale error")
    except GenError as e:
        chk("Corner was pressed at 20.00 m" in str(e), "a Corner 41 %% short of the taped length is refused: %s" % str(e)[:55])
    # a waypoint at the end of the last leg
    tz = MapTagger(c)
    tz.on_pose(0, 0)
    tz.begin(5)
    run(tz, [(16700, ("waypoint", (5, 10.5), True)), (16800, "corner")])
    try:
        generate_course(text, tz, "last")
        chk(False, "last leg waypoint")
    except GenError as e:
        chk("FINISH" in str(e) and "previous leg" in str(e), "a waypoint at the end of the last leg is explained: %s" % str(e)[:50])
    # no stacking: generating again adds neither a second face nor a second provenance line
    faces1 = [l for l in new.split("\n") if "type: face" in l and l.startswith("#") and "from: 0.0," in l and "to: 1.4," in l]
    new3, _ = generate_course(new, MapTagger(c3), "again") if False else (None, None)
    tg3 = MapTagger(c3)
    tg3.on_pose(0, 0)
    tg3.begin(2)
    run(tg3, [(0, "flat"), (4775, "grass"), (10410, "edging"), (18800, "bins_on"), (20200, "bins_off"), (25000, ("waypoint", (1, 10.5), True)),
              (33700, ("waypoint", (2, 10.5), False)), (33840, "corner")])
    tg3.finish(34.0)
    n3b, _ = generate_course(new, tg3, "second")
    faces2 = [l for l in n3b.split("\n") if "type: face" in l and l.startswith("#") and "from: 0.0," in l and "to: 1.4," in l]
    chk(len(faces1) == 1 and len(faces2) == 1, "the bins face is not written twice, also when an older commented line stands for it (%d, %d)" % (len(faces1), len(faces2)))
    chk(sum(1 for l in n3b.split("\n") if "re-marked on the bench" in l) == 1, "one provenance line, the newest, after two generations")
    chk(any("right boundary" in r_ and "w_right" in r_ for r_ in generate_course(text, scenario(), "w")[1]),
        "the report warns what a right boundary does in AUTO (S2 edge update with the unmeasured w_right)")

    # wording by the target build (D-101 present or not) and the option to keep the class under the bins
    r_new = generate_course(text, scenario(), "d101", edge_expected=True)[1]
    r_old = generate_course(text, scenario(), "pre101", edge_expected=False)[1]
    chk(any("EXPECTED raised edge" in r_ and "w_right + gnd_ey_max" in r_ and "msn_edge_bias_m" in r_ for r_ in r_new) and not any("no D-101" in r_ for r_ in r_new),
        "target with D-101 (parameter 815): the report explains the expected raised edge, the path shift, the bound at w_right + gnd_ey_max and gate 524")
    chk(any("no D-101" in r_ and "trips the interlock" in r_ for r_ in r_old) and not any("EXPECTED" in r_ for r_ in r_old),
        "target without D-101: the report says edging behaves like grass and a raised edge trips the interlock")
    n_keep, r_keep = generate_course(text, scenario(), "keep", bins_none=False)
    chk(Course(text=n_keep).legs[2]["lines"].__len__() == 4 and not any("bins window" in r_ for r_ in r_keep), "bins_none off: the class is written straight through the bins (4 pieces, as before)")
    t_b = MapTagger(c)
    t_b.on_pose(0, 0)
    t_b.begin(2)
    run(t_b, [(0, "flat"), (18800, "bins_on"), (20200, "bins_off"), (33840, "corner")])
    t_b.finish(34.0)
    n_b, _ = generate_course(text, t_b, "binsonly")
    chk(abs(Course(text=n_b).legs[2]["len"] - 33.84) < 1e-9 and len(Course(text=n_b).legs[2]["lines"]) == 1,
        "flat edge on both sides of the bins: none under the bins changes nothing, so the leg stays one piece")

    # nothing marked -> nothing changes except the header comment
    tn = MapTagger(c)
    nn, rn = generate_course(text, tn, "none")
    chk(strip(nn) == strip(text), "no marks: the legs are unchanged")
    chk(courses_differ(c, c2) == "", "courses_differ: the generated file has the same physical legs")
    import copy
    other = copy.deepcopy(c)
    other.legs[4]["len"] += 0.01
    short = copy.deepcopy(c)
    short.legs.pop()
    chk("leg 5" in courses_differ(c, other) and "legs" in courses_differ(c, short), "courses_differ names the leg whose length differs and a different leg count")
    chk(hashlib.sha256(open(real, "rb").read()).hexdigest() == sha0, "the real course_jardin.yaml is byte-identical after the tests")
    return ok[0]


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        print("map tagger and generator")
        sys.exit(0 if selftest() else 1)
    print(__doc__)
