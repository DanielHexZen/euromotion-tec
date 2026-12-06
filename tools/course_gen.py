#!/usr/bin/env python3
"""Course YAML -> Core/Src/course_<name>.c (spec §7.18.5, REQ-MAP-04). Python 3 standard library.

    python3 tools/course_gen.py tools/course_jardin.yaml      # writes Challenge_TestHC/Core/Src/course_jardin.c
    python3 tools/course_gen.py --selftest

Reads the YAML subset the course files use: top-level `key: value`, the lists `legs:` and
`landmarks:` with one flow mapping per line, `#` comments. Besides the spec schema a leg may give
`line: {len: L}` (along the current heading) and `turn: {by_deg: a}` (relative, + = CCW / left,
- = CW / right), the form a tape survey delivers. Runs the checks of map_validate (§7.18.4) and
writes nothing if one fails.
"""
import json
import math
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "Challenge_TestHC/Core/Src"
CONNECT_M, TURN_TOL_DEG, W_MIN_M = 0.001, 0.1, 0.25    # map.c MAP_CONNECT_M, MAP_TURN_TOL, MAP_W_MIN_M
PLACE_M = 0.20                                          # §7.18.3 / D-15 placement distance
SEG_KEYS = ("v_max", "w_left", "w_right", "bnd_left", "bnd_right", "ref_side")
BND = {"none": "BND_NONE", "grass": "BND_GRASS", "edging": "BND_EDGING", "kerb_drop": "BND_KERB_DROP",
       "step_drop": "BND_STEP_DROP", "wall": "BND_WALL"}
SIDE = {"none": 0, "left": 1, "right": -1}


class CourseError(Exception):
    pass


def _flow(s):
    """One-line YAML flow value -> Python (bare words become strings)."""
    return json.loads(re.sub(r"(?<![\w.])[A-Za-z_]\w*", lambda m: '"%s"' % m.group(0), s))


def parse(text):
    logical, buf = [], ""
    for n, raw in enumerate(text.splitlines(), 1):
        buf += " " + raw.split("#", 1)[0].strip() if buf else raw.split("#", 1)[0].rstrip()
        if buf.strip() and buf.count("{") == buf.count("}") and buf.count("[") == buf.count("]"):
            logical.append((n, buf))
            buf = ""
    doc, cur = {}, None
    for n, line in logical:
        try:
            if line.lstrip().startswith("- "):
                item = line.lstrip()[2:].strip()
                if item.startswith("{"):
                    cur.append(_flow(item))
                else:
                    k, v = item.split(":", 1)
                    cur.append({k.strip(): _flow(v.strip())})
            else:
                k, v = line.split(":", 1)
                if v.strip():
                    doc[k.strip()] = _flow(v.strip())
                else:
                    doc[k.strip()] = cur = []
        except (ValueError, AttributeError) as e:
            raise CourseError("line %d: cannot read '%s' (%s)" % (n, line.strip(), e))
    return doc


def build(doc):
    """YAML document -> (segments, landmarks) as dicts; raises CourseError on a §7.18.4 violation."""
    for k in doc.get("defaults", {}):
        if k not in SEG_KEYS:
            raise CourseError("unknown default '%s'" % k)
    st = doc["start"]
    x, y, h = float(st["x"]), float(st["y"]), math.radians(float(st["theta_deg"]))
    segs, leg_seg = [], {}
    for i, leg in enumerate(doc["legs"], 1):
        (kind, a), = leg.items()
        if kind == "line":
            if "to" in a:
                x1, y1 = (float(v) for v in a["to"])
            else:
                x1, y1 = x + a["len"] * math.cos(h), y + a["len"] * math.sin(h)
            s = dict(doc["defaults"], **{k: v for k, v in a.items() if k in SEG_KEYS})
            rs = SIDE[s["ref_side"]]
            if rs and ("w_left" if rs > 0 else "w_right") not in a:
                s["w_left" if rs > 0 else "w_right"] = PLACE_M
            s.update(type="line", g=(x, y, x1, y1), leg=i)
            h, x, y = math.atan2(y1 - y, x1 - x), x1, y1
        elif kind == "turn":
            h = math.radians(a["to_deg"]) if "to_deg" in a else h + math.radians(a["by_deg"])
            h = math.atan2(math.sin(h), math.cos(h))
            s = {"type": "turn", "g": (h,)}
        elif kind == "waypoint":
            s = {"type": "waypoint", "g": (int(a["id"]), float(a["hold_s"]))}
        elif kind == "pause":
            s = {"type": "pause", "g": (float(a["t_s"]),)}
        elif kind == "finish":
            s = {"type": "finish", "g": (0.0,)}
        else:
            raise CourseError("leg %d: unsupported leg type '%s'" % (i, kind))
        s["flags"] = []
        if kind in ("waypoint", "turn", "finish") and segs:
            segs[-1]["flags"].append("SEG_F_STOP_AT_END")
        leg_seg[i] = len(segs)
        segs.append(s)

    lms = []
    for lm in sorted(doc.get("landmarks") or [], key=lambda m: m["leg"]):
        s = segs[leg_seg[lm["leg"]]]
        if s["type"] != "line":
            raise CourseError("landmark on leg %d, which is not a line" % lm["leg"])
        x0, y0, x1, y1 = s["g"]
        if not 0.0 <= lm["from"] <= lm["to"] <= math.hypot(x1 - x0, y1 - y0):
            raise CourseError("landmark window %.2f..%.2f outside leg %d" % (lm["from"], lm["to"], lm["leg"]))
        d = math.radians(lm.get("dir_deg", 0.0))
        s.setdefault("lm", []).append(len(lms))
        lms.append({"type": "LM_FACE" if lm["type"] == "face" else "LM_POST", "side": SIDE[lm["side"]],
                    "v": (lm["from"], lm["to"], lm["p"][0], lm["p"][1], math.cos(d), math.sin(d),
                          lm.get("r", 0.0), lm["sigma"])})
    check(doc, segs)
    return segs, lms


def check(doc, segs):
    vmax = float(re.search(r"drv_v_max,\s*([\d.]+)f", (ROOT / "Challenge_TestHC/Core/Inc/par_table.h").read_text())[1])
    st = doc["start"]
    for i, s in enumerate(segs):
        if s["type"] == "line":
            if not 0.0 < s["v_max"] <= vmax:
                raise CourseError("leg %d: v_max outside (0, %.2f]" % (s["leg"], vmax))
            rs = SIDE[s["ref_side"]]
            if (rs != 1 and s["w_left"] < W_MIN_M) or (rs != -1 and s["w_right"] < W_MIN_M):
                raise CourseError("leg %d: corridor width below 0.25 m" % s["leg"])
        if s["type"] == "turn":
            nxt = next((t for t in segs[i + 1:] if t["type"] == "line"), None)
            if nxt is None:
                raise CourseError("TURN not followed by a LINE")
            x0, y0, x1, y1 = nxt["g"]
            d = math.degrees(math.atan2(y1 - y0, x1 - x0) - s["g"][0])
            if abs((d + 180.0) % 360.0 - 180.0) > TURN_TOL_DEG:
                raise CourseError("TURN to %.2f deg, but leg %d heads %.2f deg"
                                  % (math.degrees(s["g"][0]), nxt["leg"], math.degrees(s["g"][0]) + d))
    if segs[-1]["type"] != "finish" or segs[-2]["type"] != "line":
        raise CourseError("last leg must be a line followed by finish")
    ex, ey = segs[-2]["g"][2] - float(st["x"]), segs[-2]["g"][3] - float(st["y"])
    if math.hypot(ex, ey) > CONNECT_M:
        raise CourseError("circuit does not close: last line ends %.3f m from the start (dx %+.3f, dy %+.3f)"
                          % (math.hypot(ex, ey), ex, ey))


def _f(v):
    s = "%.9g" % (v + 0.0)
    return (s if ("." in s or "e" in s) else s + ".0") + "f"


def emit(doc, segs, lms, yaml_name, gen_hash):
    rows = []
    for s in segs:
        g = ", ".join(_f(v) if isinstance(v, float) else "%dU" % v for v in s["g"])
        u = {"line": "line", "turn": "turn", "waypoint": "wp", "pause": "pause", "finish": "turn"}[s["type"]]
        if s["type"] == "line":
            tail = (_f(s["v_max"]), _f(s["w_left"]), _f(s["w_right"]), BND[s["bnd_left"]], BND[s["bnd_right"]],
                    str(SIDE[s["ref_side"]]))
        else:
            tail = ("0.0f", "0.0f", "0.0f", "BND_NONE", "BND_NONE", "0")
        lm = s.get("lm", [])
        rows.append("    { SEG_%s, { .%s = { %s } }, %s, %s, %dU, %dU },"
                    % (s["type"].upper(), u, g, ", ".join(tail), " | ".join(s["flags"]) or "0",
                       lm[0] if lm else 0, len(lm)))
    name = doc["name"]
    out = ["/* course_%s.c — GENERATED by tools/course_gen.py from tools/%s, do not edit (REQ-MAP-04). */"
           % (name, yaml_name), "#include <stddef.h>", "", '#include "map.h"', "",
           "static const seg_t SEG[] = {"] + rows + ["};", ""]
    if lms:
        out += ["static const lm_t LM[] = {"]
        out += ["    { %s, %d, %s }," % (m["type"], m["side"], ", ".join(_f(v) for v in m["v"])) for m in lms]
        out += ["};", ""]
    st = doc["start"]
    out += ["const course_t course_%s = {" % name, '    "%s", "%s",' % (name, gen_hash),
            "    %s, %s, %s," % (_f(float(st["x"])), _f(float(st["y"])), _f(math.radians(float(st["theta_deg"])))),
            "    SEG, (uint16_t)(sizeof SEG / sizeof SEG[0]),",
            "    LM, (uint16_t)(sizeof LM / sizeof LM[0])," if lms else "    NULL, 0U,", "};", ""]
    return "\n".join(out)


def generate(path):
    path = Path(path)
    doc = parse(path.read_text())
    segs, lms = build(doc)
    try:
        h = subprocess.run(["git", "hash-object", str(path)], capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        h = "no git"
    return doc["name"], emit(doc, segs, lms, path.name, h)


def selftest():
    # the committed rect10 table is the generator's output for course_rect10.yaml
    name, c = generate(ROOT / "tools/course_rect10.yaml")
    assert c == (SRC / "course_rect10.c").read_text(), "course_rect10.c is stale: regenerate it"
    # len/by_deg give the same table as to/to_deg
    rel = """name: t
start: {x: 0.0, y: 0.0, theta_deg: 0.0}
defaults: {v_max: 0.30, w_left: 0.60, w_right: 0.60, bnd_left: none, bnd_right: none, ref_side: none}
legs:
  - line: {len: 4.0}
  - turn: {by_deg: -90}
  - line: {len: 3.0}
  - turn: {by_deg: -126.8698976}
  - line: {len: 5.0, ref_side: right, bnd_right: grass}
  - finish: {}
"""
    segs, _ = build(parse(rel))
    assert abs(segs[2]["g"][3] + 3.0) < 1e-9 and segs[4]["w_right"] == PLACE_M
    assert "SEG_F_STOP_AT_END" in segs[0]["flags"] and not segs[1]["flags"]
    for bad, why in ((rel.replace("len: 5.0", "len: 4.9"), "does not close"),
                     (rel.replace("{len: 3.0}", "{to: [4.1, -3.0]}"), "TURN to"),
                     (rel.replace("w_left: 0.60", "w_left: 0.20"), "corridor")):
        try:
            build(parse(bad))
            raise AssertionError("accepted: " + why)
        except CourseError as e:
            assert why in str(e), str(e)
    print("course_gen selftest ok")


if __name__ == "__main__":
    if sys.argv[1:] == ["--selftest"]:
        selftest()
    elif len(sys.argv) == 2:
        try:
            name, c = generate(sys.argv[1])
        except CourseError as e:
            sys.exit("course_gen: %s; nothing written" % e)
        (SRC / ("course_%s.c" % name)).write_text(c)
        print("wrote", SRC / ("course_%s.c" % name))
    else:
        sys.exit(__doc__)
