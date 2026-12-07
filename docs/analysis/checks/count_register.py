#!/usr/bin/env python3
"""Count the entries of docs/analysis/PROBLEM_REGISTER.md by their main status (first status word)."""
import collections, pathlib, re, sys
text = pathlib.Path(__file__).resolve().parents[1].joinpath("PROBLEM_REGISTER.md").read_text(encoding="utf-8")
STAT = ("FIXED-V", "FIXED-H", "MITIGATED", "OPEN", "ACCEPTED")
rows, counts = [], collections.Counter()
for line in text.splitlines():
    m = re.match(r"\| (P-\d+) \|", line)
    if not m:
        continue
    status = line.split("|")[4].strip()
    first = next((s for s in sorted(STAT, key=lambda s: status.find(s) if s in status else 99) if s in status), None)
    if first is None:
        sys.exit(f"{m.group(1)}: no status in '{status}'")
    rows.append(m.group(1)); counts[first] += 1
ids = [int(r[2:]) for r in rows]
assert ids == list(range(1, len(ids) + 1)), "IDs not consecutive"
print(f"{len(rows)} entries (P-01 … P-{len(rows):02d})")
for s in STAT:
    print(f"| {s} | {counts[s]} |")
