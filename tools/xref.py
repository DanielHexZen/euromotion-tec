#!/usr/bin/env python3
"""Cross-reference index of the project identifiers (deterministic, stdlib only).

Indexed identifiers:
  D-<n>            decisions; defined by a row `| D-n | ...` in FIRMWARE_SPEC.md (section 18.2)
  REQ-<AREA>-<nn>  requirements; defined by the first spec line that *starts* with the ID
                   (table row, bullet or bare line start); ranges `REQ-X-01..03` are expanded
  H<n>[b]          hardware gates; defined by a row `| H<n> | ...` in FIRMWARE_SPEC.md
  F_<NAME>         status/fault flags; defined by an enum entry `F_X = 0x..` in sys_fault.h
  parameters       defined by a par_table.h row `X(id, name, ...)`; mentioned by name,
                   `P_name` or `P<id>`
  [MEASURE] [VERIFY] [DECIDE] markers, with file:line and text

Usage:
  python3 tools/xref.py --out docs/analysis/xref     write xref.json and xref.md
  python3 tools/xref.py --id D-85                    print everything about one ID
"""
import argparse
import glob
import json
import os
import re
import subprocess
import sys
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SPEC = "docs/FIRMWARE_SPEC.md"
VENDOR = re.compile(r"(stm32f4xx_(hal|it)|system_stm32|syscalls|sysmem|VL53L1X_(api|calibration)|vl53l1_platform)")

# Boundaries: no letter/digit/underscore/hyphen before, no digit after.
RE_D = re.compile(r"(?<![A-Za-z0-9_-])D-(\d+)(?![0-9])")
RE_REQ = re.compile(r"(?<![A-Za-z0-9_])REQ-([A-Z]+)-(\d+[a-z]?)(?:\.\.(\d+))?(?![A-Za-z0-9])")
RE_H = re.compile(r"(?<![A-Za-z0-9_-])H(\d{1,2}b?)(?![A-Za-z0-9_])")
RE_F = re.compile(r"(?<![A-Za-z0-9_])(F_[A-Z][A-Z0-9_]*)")
RE_P = re.compile(r"(?<![A-Za-z0-9_])P(\d{3})(?![A-Za-z0-9_])")
RE_MARK = re.compile(r"\[(MEASURE|VERIFY|DECIDE)\]")
RE_PAR_ROW = re.compile(r'^\s*X\(\s*(\d+)\s*,\s*(\w+)\s*,\s*([^,]+),\s*"([^"]*)"\s*,\s*([^,]+),\s*([^,]+),\s*(\w+)')
RE_FLAG_DEF = re.compile(r"\b(F_[A-Z][A-Z0-9_]*)\s*=\s*(0x[0-9A-Fa-f]+|\d+)")
RE_D_DEF = re.compile(r"^\|\s*D-(\d+)\s*\|\s*(.*)$")
RE_H_DEF = re.compile(r"^\|\s*H(\d{1,2}b?)\s*\|\s*([^|]*)\|")
RE_REQ_DEF = re.compile(r"^\s*(?:[-*|]\s*)?\**\s*REQ-([A-Z]+)-(\d+[a-z]?)")


def sh(args):
    return subprocess.run(args, cwd=ROOT, capture_output=True, text=True, check=True).stdout


def source_files():
    """Return (docs, code, tests, tools) file lists as sorted repo-relative paths."""
    core = "Challenge_TestHC/Core" if os.path.isdir(os.path.join(ROOT, "Challenge_TestHC/Core")) else "Core"
    pats = ["docs/*.md", "CLAUDE.md", core + "/Src/*.c", core + "/Inc/*.h",
            "test/*.c", "test/*.h", "tools/*.py", "tools/*.yaml"]
    out = set()
    for p in pats:
        for f in glob.glob(os.path.join(ROOT, p)):
            rel = os.path.relpath(f, ROOT)
            if VENDOR.search(os.path.basename(rel)) or rel == "tools/xref.py":
                continue
            out.add(rel)
    return sorted(out), core


def short(text, n=200):
    text = " ".join(text.strip().split())
    return text if len(text) <= n else text[: n - 3] + "..."


def d_title(rest):
    m = re.match(r"\*\*(.+?)\*\*", rest)
    return short(m.group(1) if m else rest.split("|")[0], 140)


def read_commits():
    raw = sh(["git", "log", "--format=%x1e%h%x09%ad%x09%s%n%b", "--date=short"])
    commits = []  # newest first (git log order)
    for rec in raw.split("\x1e")[1:]:
        head, _, body = rec.partition("\n")
        h, d, s = head.split("\t", 2)
        commits.append({"hash": h, "date": d, "subject": s, "text": head + "\n" + body})
    return commits


def expand_req(m):
    """REQ match -> list of IDs (ranges expanded)."""
    area, a, b = m.group(1), m.group(2), m.group(3)
    if not b:
        return ["REQ-%s-%s" % (area, a)]
    lo, hi, w = int(a), int(b), len(a)
    return ["REQ-%s-%0*d" % (area, w, i) for i in range(lo, hi + 1)] if hi >= lo else ["REQ-%s-%s" % (area, a)]


def build():
    files, core = source_files()
    commits = read_commits()
    idx = {k: defaultdict(lambda: {"defs": [], "mentions": [], "commits": [], "refs": []})
           for k in ("D", "REQ", "H", "F", "PAR")}
    markers = []
    lines = {}
    for f in files:
        with open(os.path.join(ROOT, f), encoding="utf-8", errors="replace") as fh:
            lines[f] = fh.read().split("\n")

    # ---- definitions -------------------------------------------------
    for i, ln in enumerate(lines[SPEC], 1):
        m = RE_D_DEF.match(ln)
        if m:
            e = idx["D"]["D-" + m.group(1)]
            e["defs"].append({"file": SPEC, "line": i, "title": d_title(m.group(2)), "text": ln})
        m = RE_H_DEF.match(ln)
        if m:
            e = idx["H"]["H" + m.group(1)]
            e["defs"].append({"file": SPEC, "line": i, "title": short(m.group(2), 140), "text": ln})
    first_req = {}
    for i, ln in enumerate(lines[SPEC], 1):
        m = RE_REQ_DEF.match(ln)
        if m:
            rid = "REQ-%s-%s" % (m.group(1), m.group(2))
            if rid not in first_req:
                first_req[rid] = i
                body = re.sub(r"^\s*(?:[-*|]\s*)?\**\s*REQ-[A-Z]+-\d+[a-z]?\**\s*\|?\s*", "", ln)
                idx["REQ"][rid]["defs"].append({"file": SPEC, "line": i, "title": short(body, 140), "text": ln})
    par_by_id, par_by_name = {}, {}
    ptab = core + "/Inc/par_table.h"
    for i, ln in enumerate(lines.get(ptab, []), 1):
        m = RE_PAR_ROW.match(ln)
        if m:
            pid, name = int(m.group(1)), m.group(2)
            par_by_id[pid] = name
            par_by_name[name] = pid
            e = idx["PAR"][name]
            e["id"] = pid
            e["meta"] = {"default": m.group(3).strip(), "unit": m.group(4), "min": m.group(5).strip(),
                         "max": m.group(6).strip(), "flags": m.group(7)}
            e["defs"].append({"file": ptab, "line": i, "title": "id %d, default %s %s" % (pid, m.group(3).strip(), m.group(4)), "text": ln.strip()})
    for i, ln in enumerate(lines.get(core + "/Inc/sys_fault.h", []), 1):
        for m in RE_FLAG_DEF.finditer(ln):
            e = idx["F"][m.group(1)]
            e["code"] = m.group(2)
            e["defs"].append({"file": core + "/Inc/sys_fault.h", "line": i, "title": "= " + m.group(2), "text": ln.strip()})

    name_re = None
    if par_by_name:
        alt = "|".join(sorted(map(re.escape, par_by_name), key=lambda s: (-len(s), s)))
        name_re = re.compile(r"(?<![A-Za-z0-9_])(?:P_)?(%s)(?![A-Za-z0-9_])" % alt)

    def scan(text, is_core, is_code_only_ok=True):
        """Return {kind: set(ids)} found in one line of text."""
        found = defaultdict(set)
        for m in RE_D.finditer(text):
            found["D"].add("D-" + m.group(1))
        for m in RE_REQ.finditer(text):
            found["REQ"].update(expand_req(m))
        if not is_core:
            for m in RE_H.finditer(text):
                found["H"].add("H" + m.group(1))
        for m in RE_F.finditer(text):
            found["F"].add(m.group(1))
        for m in RE_P.finditer(text):
            if int(m.group(1)) in par_by_id:
                found["PAR"].add(par_by_id[int(m.group(1))])
        if name_re:
            for m in name_re.finditer(text):
                found["PAR"].add(m.group(1))
        return found

    # ---- mentions in files -------------------------------------------
    for f in files:
        is_core = f.startswith(core)
        for i, ln in enumerate(lines[f], 1):
            for m in RE_MARK.finditer(ln):
                markers.append({"marker": m.group(1), "file": f, "line": i, "text": short(ln)})
            for kind, ids in scan(ln, is_core).items():
                for ident in ids:
                    e = idx[kind][ident]
                    is_def = any(d["file"] == f and d["line"] == i for d in e["defs"])
                    if is_def:
                        continue
                    e["mentions"].append({"file": f, "line": i, "text": short(ln, 160)})

    # ---- REQ without a line-start definition: first spec mention outside the test table
    for rid, e in idx["REQ"].items():
        if e["defs"]:
            e["defs"][0]["kind"] = "explicit"
            continue
        for m in e["mentions"]:
            if m["file"] == SPEC and not m["text"].startswith("| `t_"):
                e["mentions"].remove(m)
                e["defs"].append({"file": m["file"], "line": m["line"], "kind": "implicit",
                                  "title": m["text"], "text": lines[SPEC][m["line"] - 1]})
                break

    # ---- D/REQ cross references inside definition text ----------------
    for kind in ("D", "REQ"):
        for ident, e in idx[kind].items():
            refs = set()
            for d in e["defs"]:
                found = scan(d["text"], True)
                refs |= (found.get("D", set()) | found.get("REQ", set())) - {ident}
            e["refs"] = sorted(refs, key=natkey)

    # ---- commits ------------------------------------------------------
    for pos, c in enumerate(commits):
        seen = defaultdict(set)
        for ln in c["text"].split("\n"):
            for kind, ids in scan(ln, False).items():
                seen[kind] |= ids
        for kind, ids in seen.items():
            for ident in ids:
                idx[kind][ident]["commits"].append(
                    {"hash": c["hash"], "date": c["date"], "subject": c["subject"], "pos": pos})
    return idx, markers, commits, files, core, par_by_id


def natkey(s):
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", s)]


def finalize(idx, markers, commits, files, core):
    """Sort everything and compute the anomaly lists."""
    out = {"kinds": {}, "markers": [], "marker_counts": {}, "anomalies": {}, "meta": {}}
    for kind, d in idx.items():
        out["kinds"][kind] = {}
        for ident in sorted(d, key=natkey):
            e = d[ident]
            e["mentions"].sort(key=lambda m: (m["file"], m["line"]))
            e["commits"].sort(key=lambda c: -c["pos"])  # oldest first
            for c in e["commits"]:
                c.pop("pos")
            out["kinds"][kind][ident] = e
    markers.sort(key=lambda m: (m["file"], m["line"], m["marker"]))
    out["markers"] = markers
    counts = defaultdict(lambda: {"MEASURE": 0, "VERIFY": 0, "DECIDE": 0})
    for m in markers:
        counts[m["file"]][m["marker"]] += 1
    out["marker_counts"] = {f: counts[f] for f in sorted(counts)}

    # `D-500`, `D-250` are console move commands, not decisions: drop undefined D-IDs above the
    # highest defined number (undefined small IDs stay and are reported as anomalies).
    maxd = max([int(i[2:]) for i, e in out["kinds"]["D"].items() if e["defs"]] or [0])
    ignored = [i for i, e in out["kinds"]["D"].items() if not e["defs"] and int(i[2:]) > maxd]
    for i in ignored:
        del out["kinds"]["D"][i]
    K = out["kinds"]
    D, R, H, F, P = K["D"], K["REQ"], K["H"], K["F"], K["PAR"]
    nums = sorted(int(i[2:]) for i, e in D.items() if e["defs"])
    gaps = [n for n in range(1, nums[-1] + 1) if n not in set(nums)] if nums else []
    base_cov = lambda rid: re.sub(r"[a-z]$", "", rid)
    tested = {rid for rid, e in R.items() if any(m["file"].startswith("test/") for m in e["mentions"])}
    an = out["anomalies"]
    an["d_ignored_console_like_above_max_defined"] = ignored
    an["d_mentioned_not_defined"] = [i for i in D if not D[i]["defs"]]
    an["d_defined_never_mentioned"] = [i for i in D if D[i]["defs"] and not D[i]["mentions"]]
    an["d_defined_never_mentioned_incl_commits"] = [i for i in an["d_defined_never_mentioned"] if not D[i]["commits"]]
    an["d_missing_numbers"] = ["D-%d" % n for n in gaps]
    an["d_defined_more_than_once"] = [i for i in D if len(D[i]["defs"]) > 1]
    an["req_mentioned_not_defined"] = [i for i in R if not R[i]["defs"]]
    an["req_defined_not_in_tests"] = [i for i in R if R[i]["defs"] and i not in tested]
    an["req_not_in_tests_even_by_base_id"] = [i for i in an["req_defined_not_in_tests"]
                                              if base_cov(i) == i or base_cov(i) not in tested]
    an["h_mentioned_not_defined"] = [i for i in H if not H[i]["defs"]]
    an["h_defined_never_mentioned"] = [i for i in H if H[i]["defs"] and not H[i]["mentions"] and not H[i]["commits"]]
    an["flags_defined_never_used_outside_sys_fault"] = [
        i for i in F if F[i]["defs"] and not any(not m["file"].endswith(("sys_fault.h", "sys_fault.c")) for m in F[i]["mentions"])]
    an["params_never_mentioned_outside_par_table"] = [
        i for i in P if not any(not m["file"].endswith("par_table.h") for m in P[i]["mentions"])]
    for k in an:
        an[k] = sorted(an[k], key=natkey)
    out["meta"] = {"commits_scanned": len(commits), "files_scanned": files, "core_dir": core,
                   "counts": {k: len(v) for k, v in K.items()}}
    return out


def loc(d):
    return "%s:%d" % (d["file"], d["line"])


def render_md(x):
    K, an = x["kinds"], x["anomalies"]
    md = ["# Cross-reference index", "",
          "Generated by `tools/xref.py` (deterministic; rerun to refresh). Full data in `xref.json`.", "",
          "Scanned %d files and %d commits." % (len(x["meta"]["files_scanned"]), x["meta"]["commits_scanned"]),
          "Counts: " + ", ".join("%s %d" % (k, v) for k, v in sorted(x["meta"]["counts"].items())), ""]

    def cell(s):
        return s.replace("|", "\\|")

    md += ["## Decisions (D-IDs)", "",
           "| ID | Title | Defined at | Mentions | Docs mentioning | First commit | Last commit |", "|---|---|---|---|---|---|---|"]
    for i, e in K["D"].items():
        docs = sorted({os.path.basename(m["file"]) for m in e["mentions"] if m["file"].endswith(".md")})
        dl = loc(e["defs"][0]) if e["defs"] else "(undefined)"
        cs = e["commits"]
        fc = "%s %s" % (cs[0]["hash"], cs[0]["date"]) if cs else "-"
        lc = "%s %s" % (cs[-1]["hash"], cs[-1]["date"]) if cs else "-"
        md.append("| %s | %s | %s | %d | %s | %s | %s |" % (
            i, cell(e["defs"][0]["title"]) if e["defs"] else "-", dl, len(e["mentions"]),
            cell(", ".join(docs)) or "-", fc, lc))
    md += ["", "## Requirement coverage (REQ-IDs)", "",
           "| ID | Defined at | Mentions | Test files | Commits |", "|---|---|---|---|---|"]
    for i, e in K["REQ"].items():
        tests = sorted({os.path.basename(m["file"]) for m in e["mentions"] if m["file"].startswith("test/")})
        md.append("| %s | %s | %d | %s | %d |" % (i, loc(e["defs"][0]) if e["defs"] else "(undefined)",
                                                  len(e["mentions"]), ", ".join(tests) or "**none**", len(e["commits"])))
    md += ["", "## Hardware gates (H-IDs)", "", "| ID | Title | Defined at | Mentions | Commits |", "|---|---|---|---|---|"]
    for i, e in K["H"].items():
        md.append("| %s | %s | %s | %d | %d |" % (i, cell(e["defs"][0]["title"]) if e["defs"] else "-",
                                                  loc(e["defs"][0]) if e["defs"] else "(undefined)",
                                                  len(e["mentions"]), len(e["commits"])))
    md += ["", "## Status flags (F_*)", "", "| Flag | Code | Mentions | Commits |", "|---|---|---|---|"]
    for i, e in K["F"].items():
        md.append("| %s | %s | %d | %d |" % (i, e.get("code", "(undefined)"), len(e["mentions"]), len(e["commits"])))
    md += ["", "## Parameters (par_table.h)", "", "| ID | Name | Default | Unit | Mentions | Commits |", "|---|---|---|---|---|---|"]
    for i, e in sorted(K["PAR"].items(), key=lambda kv: kv[1].get("id", 0)):
        md.append("| %d | %s | %s | %s | %d | %d |" % (e.get("id", 0), i, e["meta"]["default"], cell(e["meta"]["unit"]),
                                                       len(e["mentions"]), len(e["commits"])))
    md += ["", "## Markers per file", "", "| File | [MEASURE] | [VERIFY] | [DECIDE] |", "|---|---|---|---|"]
    tot = {"MEASURE": 0, "VERIFY": 0, "DECIDE": 0}
    for f, c in x["marker_counts"].items():
        md.append("| %s | %d | %d | %d |" % (f, c["MEASURE"], c["VERIFY"], c["DECIDE"]))
        for k in tot:
            tot[k] += c[k]
    md.append("| **total** | %d | %d | %d |" % (tot["MEASURE"], tot["VERIFY"], tot["DECIDE"]))
    md += ["", "## Marker occurrences", "", "| Marker | Location | Text |", "|---|---|---|"]
    for m in x["markers"]:
        md.append("| %s | %s:%d | %s |" % (m["marker"], m["file"], m["line"], cell(m["text"])))
    md += ["", "## Anomalies", ""]
    for k, v in an.items():
        md.append("- **%s** (%d): %s" % (k, len(v), ", ".join(v) if v else "none"))
    return "\n".join(md) + "\n"


def show(x, ident, par_by_id):
    ident = ident.strip()
    if re.fullmatch(r"\d+", ident) and int(ident) in par_by_id:
        ident = par_by_id[int(ident)]
    cand = [ident, ident.upper(), "D-" + ident if ident.isdigit() else ident, ident[0].upper() + ident[1:]]
    for kind, d in x["kinds"].items():
        for c in cand:
            if c in d:
                e = d[c]
                print("%s  [%s]" % (c, kind))
                for k in ("id", "code", "meta"):
                    if k in e:
                        print("  %s: %s" % (k, e[k]))
                print("Defined:" if e["defs"] else "Defined: (not defined)")
                for df in e["defs"]:
                    print("  %s  %s" % (loc(df), df["title"]))
                    if kind == "D":
                        print("  text: " + short(df["text"], 600))
                if e["refs"]:
                    print("References: " + ", ".join(e["refs"]))
                print("Mentions (%d):" % len(e["mentions"]))
                for m in e["mentions"]:
                    print("  %s:%d  %s" % (m["file"], m["line"], m["text"]))
                print("Commits (%d, oldest first):" % len(e["commits"]))
                for cm in e["commits"]:
                    print("  %s %s %s" % (cm["hash"], cm["date"], cm["subject"]))
                return 0
    print("ID not found: " + ident, file=sys.stderr)
    return 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", help="output directory for xref.json and xref.md")
    ap.add_argument("--id", help="print everything about one ID (D-85, REQ-MAP-04, H11b, F_GND_STALE, name or number of a parameter)")
    a = ap.parse_args()
    if not a.out and not a.id:
        ap.error("give --out and/or --id")
    idx, markers, commits, files, core, par_by_id = build()
    x = finalize(idx, markers, commits, files, core)
    if a.out:
        os.makedirs(a.out, exist_ok=True)
        with open(os.path.join(a.out, "xref.json"), "w", encoding="utf-8") as fh:
            json.dump(x, fh, indent=1, sort_keys=True, ensure_ascii=False)
            fh.write("\n")
        with open(os.path.join(a.out, "xref.md"), "w", encoding="utf-8") as fh:
            fh.write(render_md(x))
        print("wrote %s/xref.json and xref.md; counts %s" % (a.out, x["meta"]["counts"]))
    if a.id:
        return show(x, a.id, par_by_id)
    return 0


if __name__ == "__main__":
    sys.exit(main())
