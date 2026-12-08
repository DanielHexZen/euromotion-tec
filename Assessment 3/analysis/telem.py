"""Loaders for the ground-station CSVs and the USB console logs."""
import csv, re, pathlib, subprocess
import numpy as np
REPO = pathlib.Path(__file__).resolve().parents[2]
MAIN = pathlib.Path(subprocess.check_output(['git', '-C', str(REPO), 'rev-parse', '--path-format=absolute', '--git-common-dir'], text=True).strip()).parent
DATA = next(d for d in (REPO / 'tools/data', MAIN / 'tools/data') if (d / '2026-12-04/.tmp_102617').exists())   # sessions not committed yet: main checkout

def load(rel, kind='fast'):
    rows = list(csv.DictReader(open(DATA / rel / f'telem_{kind}.csv')))
    num = lambda v: float(v) if v else np.nan          # rx_time_s is empty in CSVs rebuilt from raw.bin
    return {k: np.array([num(r[k]) for r in rows if r['t_ms']]) for k in rows[0]}

def console(rel):
    """Auto-print records: t s, x y mm, th deg, vl vr mm/s, f1 f2 mm (nan = status != 0)."""
    out, cur = [], {}
    for l in (DATA / rel).read_text(errors='replace').splitlines():
        if m := re.search(r'L=-?\d+ \(\S+ mm, (-?\d+) mm/s\)\s+R=-?\d+ \(\S+ mm, (-?\d+) mm/s\)\s+(\w+) (\w+)', l): cur = dict(vl=int(m[1]), vr=int(m[2]), mode=m[3], ph=m[4])
        elif m := re.search(r'POSE t (\d+) x (-?\d+) y (-?\d+) th (-?[\d.]+)', l):
            cur |= dict(t=int(m[1])/1e3, x=int(m[2]), y=int(m[3]), th=float(m[4]))
            if 'vl' in cur: out.append(cur)
        elif (m := re.search(r'VL F1 (\S+?)/(\d+) F2 (\S+?)/(\d+)', l)) and cur:
            cur['f1'], cur['f2'] = (float(m[i]) if m[i+1] == '0' else np.nan for i in (1, 3))
    return out
