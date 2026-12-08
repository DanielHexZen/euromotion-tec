"""Plot panel of tools/gs_gui.py fed with the recorded serial bytes of one AUTO run (offline replay, no vehicle)."""
import os, sys, tempfile, pathlib
os.environ['GS_THEME'] = 'light'
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'tools'))
import tkinter as tk
import gs_gui as G, gs_core as C
from telem import DATA
tmp = tempfile.mkdtemp(prefix='gs_replay_')
root = tk.Tk(); root.withdraw()
app = G.App(root, datadir=tmp, devices=[])
p = C.Port('usb', 'usb', 115200, 0x42, tmp, t0=0.0)
raw = (DATA / '2026-12-03/auto-test-3/usb/raw.bin').read_bytes()
t = t_run = 0.0
for i in range(0, len(raw), 32):
    p.feed(raw[i:i+32], t)
    if p.hist['telem_fast']: t = max(t, p.hist['telem_fast'][-1][1]['t_ms'] / 1e3 - 1030)
T0 = 60                                                  # the run starts at 1093.6 s vehicle time
for k in p.hist: p.hist[k] = [(r - T0, x) for r, x in p.hist[k] if r >= T0]
p.loss_hist = [(r - T0, x) for r, x in p.loss_hist if r >= T0]
app.port = lambda role: p
app.span.set('0'); app.pcourse.set('course_jardin.yaml'); app.replot()
app.ax[0].set_aspect('auto'); app.ax[0].set_xlim(-45, 32); app.ax[0].set_ylim(-37, 4)          # course outline fills the panel, legend stays left of it
app.fig.set_size_inches(9.6, 4.3); app.fig.tight_layout()
app.fig.savefig(HERE.parent / 'figs/gui.pdf', bbox_inches='tight', pad_inches=0.03)
print(flush=True, *(len(p.hist['telem_fast']), p.hist['telem_fast'][-1][0], max(x for _, x in p.loss_hist)))
os._exit(0)
