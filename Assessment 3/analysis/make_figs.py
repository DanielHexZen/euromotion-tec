"""All numbers (numbers.tex) and data figures of the paper, from the logs in tools/data."""
import pathlib
import numpy as np, matplotlib
matplotlib.use('pdf')
import matplotlib.pyplot as plt
from ident import *
from telem import load, console
OUT = pathlib.Path(__file__).resolve().parents[1]
C1, C2, C3, INK, GREY = '#2a78d6', '#eb6834', '#1baf7a', '#0b0b0b', '#8a8a86'
plt.rcParams.update({'font.family': 'serif', 'font.serif': ['STIXGeneral'], 'mathtext.fontset': 'stix', 'font.size': 8, 'axes.labelsize': 8,
    'xtick.labelsize': 7, 'ytick.labelsize': 7, 'legend.fontsize': 7, 'axes.linewidth': .6, 'lines.linewidth': 1.1, 'grid.linewidth': .4,
    'grid.color': '#dddddd', 'axes.grid': True, 'axes.axisbelow': True, 'legend.frameon': False, 'pdf.fonttype': 42,
    'axes.spines.top': False, 'axes.spines.right': False})
N = {}
def num(k, v, f='%.3f'): N[k] = (f % v).replace('-', r'\ensuremath{-}')
def save(fig, n): fig.savefig(OUT / 'figs' / n, bbox_inches='tight', pad_inches=.02); plt.close(fig)

# ---------------------------------------------------------------- identification
R = runs(); th = fit(R['P']['v'], R['P']['u']); tl = fit(R['D']['r'], R['D']['d'], R['D']['u'])
for k, v in zip(('Aone', 'Bzero', 'Bone'), th): num('Lon' + k, v, '%.4f')
for k, v in zip(('Aone', 'Bzero', 'Bone', 'Ezero', 'Eone'), tl): num('Lat' + k, v, '%.4f')
num('LonTau', -T/np.log(th[0])*1e3, '%.0f'); num('LatTau', -T/np.log(tl[0])*1e3, '%.0f')
num('LonK', sum(th[1:])/(1-th[0])); num('LatK', sum(tl[1:3])/(1-tl[0]), '%.2f'); num('LatKchk', 2*sum(th[1:])/(1-th[0])/B, '%.2f')
for k, n in zip('PSN', ('Train', 'Step', 'Chirp')): num('RLon'+n, r2(R[k]['v'], free(th, R[k]['v'], R[k]['u']), R[k]['u']))
for k, n in zip('DL', ('Train', 'Val')): num('RLat'+n, r2(R[k]['r'], free(tl, R[k]['r'], R[k]['d'], R[k]['u']), R[k]['u']))
fig, ax = plt.subplots(1, 2, figsize=(3.5, 1.5), gridspec_kw=dict(wspace=.38))
for a, k, y, sim, lab in ((ax[0], 'S', R['S']['v'], free(th, R['S']['v'], R['S']['u']), '$v$ (m/s)'),
                          (ax[1], 'L', R['L']['r'], free(tl, R['L']['r'], R['L']['d'], R['L']['u']), '$r$ (rad/s)')):
    a.plot(R[k]['t'], y, color=GREY, lw=1.6, label='measured'); a.plot(R[k]['t'], sim, '--', color=C2, lw=1, label='model'); a.set(xlabel='$t$ (s)', ylabel=lab)
ax[0].set_ylim(-.02, .34); ax[0].legend(loc='upper right', ncol=2, handlelength=1.2, columnspacing=.8, bbox_to_anchor=(1.05, 1.16)); save(fig, 'ident.pdf')

# ---------------------------------------------------------------- Test 1: design
p = np.roots(charpoly(th)); pd = p[np.argmax(p.imag)]; s = np.log(pd)/T
num('PolRe', pd.real); num('PolIm', pd.imag); num('PolThree', p[np.argmin(p.real)].real); num('PolWn', abs(s), '%.1f'); num('PolZeta', -s.real/abs(s), '%.2f')
num('PIzero', 1-KI*T/KP)
WN, ZT = 10.0, 0.85
zd = np.exp(T*WN*complex(-ZT, (1-ZT**2)**.5)); kpp, kip = place(th, zd)
num('DesRe', zd.real); num('DesIm', zd.imag); num('PPkp', kpp, '%.3f'); num('PPki', kip, '%.2f'); num('DevKp', 100*(KP/kpp-1), '%.0f'); num('DevKi', 100*(KI/kip-1), '%.0f')
c = charpoly(th, kpp, kip); num('PPthree', np.roots(c)[np.argmin(np.roots(c).real)].real)
y, _ = loop(th, np.ones(150)); num('StepOs', 100*(y.max()-1), '%.1f'); num('StepTs', T*(1+np.flatnonzero(abs(y-1) > .02)[-1]), '%.2f')
rl = []
for k in np.r_[0, np.geomspace(1e-3, 60, 4000)]: rl.append(np.roots(charpoly(th, KP*k, KI*k)))
kg = np.geomspace(1, 60, 20000); kcr = next(k for k in kg if abs(np.roots(charpoly(th, KP*k, KI*k))).max() >= 1); num('GainMargin', kcr, '%.1f')
fig, ax = plt.subplots(figsize=(3.0, 2.15)); rl = np.array(rl)
w = np.linspace(0, 2*np.pi, 400); ax.plot(np.cos(w), np.sin(w), color=INK, lw=.7)
wn = np.linspace(0, np.pi/T/np.sqrt(1-.85**2), 300); q = np.exp(T*wn*(-.85+1j*np.sqrt(1-.85**2))); ax.plot(q.real, q.imag, ':', color=GREY, lw=.9); ax.plot(q.real, -q.imag, ':', color=GREY, lw=.9)
ax.plot(rl.real.ravel(), rl.imag.ravel(), '.', color=C1, ms=.9, rasterized=False)
ax.plot([1, th[0], 1-ALPHA], [0]*3, 'x', color=INK, ms=5, mew=1, label='open-loop poles'); ax.plot([1-KI*T/KP, -th[2]/th[1]], [0, 0], 'o', mfc='white', color=INK, ms=4.5, mew=.9, label='open-loop zeros')
ax.plot(p.real, p.imag, 's', color=C2, ms=4.2, label='deployed gains'); ax.plot([zd.real]*2, [zd.imag, -zd.imag], '+', color=C3, ms=8, mew=1.4, label='pole-placement target')
ax.text(.30, .50, r'$\zeta=0.85$', fontsize=7, color=INK); ax.set(xlim=(-.8, 1.08), ylim=(-.75, .75), aspect='equal', xlabel='Re $z$', ylabel='Im $z$')
ax.legend(loc='lower left', fontsize=6.2, handletextpad=.3, borderpad=0, labelspacing=.25); save(fig, 'rlocus.pdf')

def cascade(vt, v0=0.):
    """Reference limiter, position P, feedforward and speed PI of drv.c / whl.c on the ARX plant (mean wheel)."""
    ks, kv, taum = (.0524+.0612)/2, (1.3605+1.3077)/2, .04975; a, b0, b1 = th
    y = vr = vh = v0; x = xr = 0.; u0 = v0*(1-a)/(b0+b1); u1 = u0; I = u0-ks-kv*v0 if v0 else 0.; Y, Rf, U = [], [], []
    for v in vt:
        x += y*T; vh += ALPHA*(y-vh); dv = np.clip(v-vr, -.5*T, .3*T); xr += (vr+dv/2)*T; vr += dv; xr = x+np.clip(xr-x, -.05, .05)
        vc = vr+np.clip(2*(xr-x), -.1, .1); e = vc-vh; u = np.sign(vc)*ks+kv*vc+kv*taum*dv/T+KP*e+I; I = np.clip(I+KI*T*e, -.3, .3)
        Y.append(vh); Rf.append(vr); U.append(u); y = a*y+b0*u+b1*u1; u1 = u
    return np.array(Rf), np.array(Y), np.array(U)

# ---------------------------------------------------------------- Test 1: results
AUTO = {'A': '2026-12-03/auto-run-1', 'B': '2026-12-03/auto-test-3/usb', 'C': '2026-12-03/.tmp_202536/usb', 'D': '2026-12-03/new-p-test/usb', 'E': '2026-12-04/stopped-test-run-right-drift/usb'}
EV2 = '2026-12-04/.tmp_102617/usb'
F = {k: load(v) for k, v in AUTO.items()}; E2 = load(EV2)
def held(c, n):
    k, o = 0, np.zeros(len(c), bool)
    for i, x in enumerate(c): k = k+1 if x else 0; o[i] = k > n
    return o
v30 = np.concatenate([r['v_mmps'][held((r['mode'] == 3) & (r['state'] == 3) & (r['fwd_cm'] > 62), 25)] for r in F.values()])
ev5 = [q for q in console('2026-12-3/test-auto-evade5-short-path.log') if q['mode'] == 'AUTO']
def unblocked(t, v, lo, hi): return v[(t >= lo) & (t <= hi)]
t2 = E2['t_ms']/1e3; e5t = np.array([q['t'] for q in ev5]); e5v = np.array([(q['vl']+q['vr'])/2 for q in ev5])
# EVADE with a free front: fixed time windows, entry transient and the two short holds beside the box left out
v25 = np.concatenate([unblocked(t2, E2['v_mmps'], 36.8, 39.9), unblocked(t2, E2['v_mmps'], 41.6, 45.0), unblocked(e5t, e5v, 56.3, 59.1), unblocked(e5t, e5v, 60.8, 64.8)])
c2 = [q for q in console('2026-12-2/Auto-test2.log') if 179 < q['t'] < 276]; v20 = np.array([(q['vl']+q['vr'])/2 for q in c2])     # leg 3, degraded speed
for k, v, r in (('Twenty', v20, 200), ('TwentyFive', v25, 250), ('Thirty', v30, 300)):
    num('V'+k, v.mean(), '%.1f'); num('E'+k, 100*(v.mean()/r-1), '%+.2f'); num('S'+k, v.std(), '%.1f'); num('N'+k, len(v), '%d')
pk, ramps = [], []
for n, r in F.items():
    st = r['state']
    for i in np.flatnonzero((st[1:] == 3) & (st[:-1] != 3) & (r['mode'][1:] == 3) & (st[1:] != 12))+1:
        w = (r['t_ms'] >= r['t_ms'][i]) & (r['t_ms'] < r['t_ms'][i]+2600) & (st == 3)
        if w.sum() > 20 and (r['fwd_cm'][w] >= 60).all(): ramps.append(((r['t_ms'][w]-r['t_ms'][i])/1e3, r['v_mmps'][w])); pk.append(r['v_mmps'][w].max())
pk = np.array(pk); num('Nramp', len(pk), '%d'); num('PkMean', 100*(pk.mean()/300-1), '%.1f'); num('PkMax', 100*(pk.max()/300-1), '%.1f')
rf, ys, us = cascade(np.full(130, .3)); num('SimPk', 100*(ys.max()/.3-1), '%.1f')
r = F['D']; t0 = 158.43; t = r['t_ms']/1e3-t0
fig, ax = plt.subplots(3, 1, figsize=(3.5, 2.5), sharex=True, gridspec_kw=dict(height_ratios=[2, 1, 1], hspace=.14)); w = (t > -.3) & (t < 16.5)
vt = np.interp(np.arange(0, 16.5, T), t, np.arange(len(t))).astype(int); vt = np.where(r['fwd_cm'][vt] < 60, .25, .30)      # governor law, 10 Hz range
rr, ysim, usim = cascade(vt); ts = np.arange(len(vt))*T
ax[0].plot(t[w], r['v_mmps'][w], color=C1, marker='.', ms=3.5, lw=1.4, alpha=.75, label='measured'); ax[0].plot(ts, rr*1e3, color=INK, lw=.7, label='reference (reconstructed)'); ax[0].plot(ts, ysim*1e3, '--', color=C2, lw=.8, label='model')
ax[0].set_ylabel('$v$ (mm/s)'); ax[0].legend(loc='lower right'); ax[0].set_ylim(-10, 330)
e = np.interp(t[w], ts, rr*1e3, left=0)-r['v_mmps'][w]; ax[1].plot(t[w], e, color=C1, lw=.9); ax[1].set_ylabel('$e_v$ (mm/s)')
ax[2].plot(t[w], r['duty_l'][w]/10, color=C1, lw=.9, label='left'); ax[2].plot(t[w], r['duty_r'][w]/10, color=C2, lw=.9, label='right'); ax[2].set(ylabel='duty (%)', xlabel='$t$ (s)', xlim=(-.3, 16.5)); ax[2].legend(loc='lower right', ncol=2)
fig.align_ylabels(); save(fig, 'speed.pdf')

# ---------------------------------------------------------------- path loop: pole placement, then with the real yaw-rate loop
v, wn_, z_ = .30, 1.5, .7; A = np.array([[1, v*T], [0, 1]]); Bm = np.array([v*T*T/2, T]); Kc = np.array([wn_**2/v, 2*z_*wn_])
pz = np.exp(T*wn_*np.array([-z_+1j*(1-z_**2)**.5, -z_-1j*(1-z_**2)**.5])); al = np.poly(pz).real
Kd = np.array([0, 1]) @ np.linalg.inv(np.column_stack([Bm, A@Bm])) @ (A@A+al[1]*A+al[2]*np.eye(2))        # Ackermann
pa = np.linalg.eigvals(A-np.outer(Bm, Kc)); pa = pa[np.argmax(pa.imag)]; sa = np.log(pa)/T
for k, x, f in (('KyC', Kc[0], '%.2f'), ('KpsiC', Kc[1], '%.2f'), ('KyD', Kd[0], '%.2f'), ('KpsiD', Kd[1], '%.2f'), ('PathRe', pz[0].real, '%.4f'), ('PathIm', pz[0].imag, '%.4f'), ('PathDRe', pa.real, '%.4f'), ('PathDIm', pa.imag, '%.4f'), ('PathDZ', -sa.real/abs(sa), '%.2f')): num(k, x, f)
def prop(s, yoff=0.):
    """One 20 ms step of the linear lateral cascade; wheel-difference half speed d = r b/2, its loop equals the wheel loop."""
    ey, eps, d, vh, I, u1, ex, wr1 = s; a, b0, b1 = th; kv = (1.3605+1.3077)/2
    w = -Kc[1]*eps-Kc[0]*(ey-yoff); dr = w*B/2; vh = vh+ALPHA*(d-vh); ex = ex+((dr+wr1)/2-d)*T; vc = dr+2*ex+3*ex; er = vc-vh      # whl_kp_x + drv_k_sync
    u = kv*vc+kv*.04975*(dr-wr1)/T+KP*er+I; dn = a*d+b0*u+b1*u1; rn = dn*2/B
    return np.array([ey+v*(eps*T+rn*T*T/2), eps+rn*T, dn, vh, I+KI*T*er, u, ex, dr])
M = np.column_stack([prop(e) for e in np.eye(8)]); ev = np.linalg.eigvals(M); sv = np.log(ev[abs(ev) > 1e-6].astype(complex))/T
dom = sorted([x for x in sv if x.imag > 1e-6], key=abs)[0]; num('CasMax', abs(ev).max(), '%.4f'); num('CasWn', abs(dom), '%.2f'); num('CasZ', -dom.real/abs(dom), '%.2f')
s_, Yo = np.zeros(8), []
for k in range(600): Yo.append(s_[0]); s_ = prop(s_, .1)
Yo = np.array(Yo)/.1; num('CasOs', 100*(Yo.max()-1), '%.0f'); num('CasTs', T*(1+np.flatnonzero(abs(Yo-1) > .05)[-1]), '%.1f')

# ---------------------------------------------------------------- Test 2
x5, y5, h5 = (np.array([q[k] for q in ev5], float) for k in ('x', 'y', 'th')); m5 = e5t < 66.3; m2 = E2['mode'] == 3
fig, ax = plt.subplots(4, 1, figsize=(3.5, 3.6), gridspec_kw=dict(height_ratios=[1.5, 1, 1, 1], hspace=.62))
ax[0].plot(x5[m5]/1e3, y5[m5]/1e3, color=C2, marker='.', ms=2.5, lw=.9, label='E1'); ax[0].plot(E2['x_mm'][m2]/1e3, E2['y_mm'][m2]/1e3, color=C1, lw=1.1, label='E2')
ax[0].plot([0, 2.6], [0, 0], '--', color=GREY, lw=.8); ax[0].axhline(-.405, color=GREY, ls=':', lw=.8)
i = np.flatnonzero(E2['state'] == 14)[0]; xo = (E2['x_mm'][i]/1e3+.20+E2['fwd_cm'][i]/100); num('TrigR', E2['fwd_cm'][i]/100, '%.2f'); num('ObsX', xo, '%.2f')
ax[0].plot([xo, xo], [-.08, .08], color=INK, lw=2.5, solid_capstyle='butt'); ax[0].annotate('detected face (E2)', (xo, .02), (xo+.12, .05), fontsize=6.5, va='bottom')
ax[0].text(.02, -.40, 'planned offset', fontsize=6.5, va='bottom'); ax[0].set(xlabel='$x$ (m)', ylabel='$y$ (m)', xlim=(0, 2.6), ylim=(-.48, .16)); ax[0].legend(loc='lower right', ncol=2, bbox_to_anchor=(1, .98), borderpad=0)
tt = t2[m2]-t2[m2][0]; f_ = E2['fwd_cm'][m2].copy(); f_[f_ == 255] = np.nan
for a, yv, l in ((ax[1], f_/100, 'range (m)'), (ax[2], E2['th_cdeg'][m2]/100, r'$\theta$ (deg)'), (ax[3], E2['v_mmps'][m2], '$v$ (mm/s)')):
    a.plot(tt, yv, color=C1, lw=1, marker='.' if a is ax[1] else None, ms=2); a.set_ylabel(l); a.set_xlim(0, tt[-1]); a.axvspan(36.067-t2[m2][0], 45.427-t2[m2][0], color='#f0efec', zorder=0)
ax[1].set_ylim(0, 1.1); ax[3].set_xlabel('$t$ (s), run E2; shaded: EVADE state')
for a in ax[1:3]: a.tick_params(labelbottom=False)
fig.align_ylabels(); p3 = [a.get_position() for a in ax]
for a, b0_ in zip(ax[1:], (.36, .215, .07)): q = a.get_position(); a.set_position([q.x0, b0_, q.width, .125])
q = ax[0].get_position(); ax[0].set_position([q.x0, .59, q.width, .29]); save(fig, 'evade.pdf')
num('YoffA', -y5[m5].min()/10, '%.1f'); num('YoffB', -E2['y_mm'][m2].min()/10, '%.1f'); num('ThA', abs(h5[m5]).max(), '%.0f'); num('ThB', abs(E2['th_cdeg'][m2]).max()/100, '%.0f')
num('EvT', 45.427-36.067, '%.1f'); num('BackB', abs(E2['y_mm'][m2][-1]), '%.0f'); k = np.flatnonzero((x5 > 2000) & (abs(y5) < 75) & m5)[0]; num('BackA', x5[k]/1e3, '%.2f'); num('VminB', E2['v_mmps'][(t2 > 39) & (t2 < 42)].min(), '%.0f')

# ---------------------------------------------------------------- Test 3
V = [np.array([0., 0.])]; h = 0.
for L_, dth in ((16.45, -45), (13.475, -90), (33.84, -89.4815), (36.7843, -90), (10.555, -45), (16.8, 0)): V.append(V[-1]+L_*np.array([np.cos(np.radians(h)), np.sin(np.radians(h))])); h += dth
V = np.array(V); num('Lap', 16.45+13.475+33.84+36.7843+10.555+16.8, '%.1f'); num('Closure', np.hypot(*(V[-1]-V[0]))*1e3, '%.0f')
fig, ax = plt.subplots(1, 2, figsize=(7.16, 2.1), gridspec_kw=dict(width_ratios=[1.05, 1.3], wspace=.2))
a = ax[0]; a.plot(*V.T, '--', color=GREY, lw=1, label='course'); a.plot(*V[:-1].T, 'o', mfc='white', color=INK, ms=4)
for i, q in enumerate(V[:-1]): a.annotate('start' if i == 0 else f'W{i}', q, (5, 4), textcoords='offset points', fontsize=7)
a2 = [q for q in console('2026-12-2/Auto-test2.log') if q['mode'] in ('AUTO', 'FAULT')]
a.plot([q['x']/1e3 for q in a2], [q['y']/1e3 for q in a2], color=C3, lw=1.1, label='2 Dec, run 0')
for k, c in (('B', C2), ('D', C1)):
    m = (F[k]['mode'] == 3) & (F[k]['state'] != 12); x, y = F[k]['x_mm'][m]/1e3, F[k]['y_mm'][m]/1e3
    gap = np.diff(F[k]['t_ms'][m]) > 5000; x, y = (np.insert(q, np.flatnonzero(gap)+1, np.nan) for q in (x, y)); a.plot(x, y, color=c, lw=1.1, label=f'3 Dec, run {k}')
    num('GapLog', np.diff(F['D']['t_ms']).max()/1e3, '%.0f')
a.set(aspect='equal', xlabel='$x$ (m)', ylabel='$y$ (m)'); a.set_xlim(-27, 32); a.legend(loc='center', fontsize=6.5, bbox_to_anchor=(.42, .52))
a = ax[1]; TAPE = {'run 1 (2 Dec)': ([8, 16], [8, 32]), 'run 2 (2 Dec)': ([8, 16], [40, 105]), 'run A': ([16.45], [30]), 'run B': ([16.45], [180]), 'run D': ([2, 4, 8, 16], [15, 45, 70, 130])}
m = held((F['D']['mode'] == 3) & (F['D']['state'] == 3) & (F['D']['seg'] == 0), 1); a.plot(F['D']['x_mm'][m]/1e3, -F['D']['e_y_mm'][m], color=C1, lw=1.1)
a.annotate('estimated $e_y$ (run D, EKF)', (9, 1), (9, -17), fontsize=7, ha='center')
for (n, (sx, yy)), mk, c, off in zip(TAPE.items(), 'os^Dv', (GREY, GREY, C3, C2, C1), ((-22, 8), (5, -3), (6, -3), (-30, -3), (-30, 2))):
    a.plot(sx, yy, mk+('-' if len(sx) > 1 else ''), color=c, ms=4.5, lw=.9); a.annotate(n, (sx[-1], yy[-1]), off, textcoords='offset points', fontsize=7)
a.axhline(150, color=INK, lw=.8, ls=':'); a.text(.2, 153, '0.15 m threshold', fontsize=7); a.set(xlabel='distance along leg 1 (m)', ylabel='offset to the right (mm)', xlim=(0, 19.6), ylim=(-25, 200)); save(fig, 'nav.pdf')
e = np.concatenate([F[k]['e_y_mm'][held((F[k]['mode'] == 3) & (F[k]['state'] == 3) & (F[k]['seg'] <= 2), 30)] for k in ('D',)]); num('EyRms', (e**2).mean()**.5, '%.1f'); num('EyMax', abs(e).max(), '%d')
miss = []
for k, r in F.items():
    for sg, i in ((1, 1), (3, 2)):
        j = np.flatnonzero((r['mode'] == 3) & (r['state'] == 5) & (r['seg'] == sg))
        if len(j): miss.append(np.hypot(r['x_mm'][j[-1]]/1e3-V[i][0], r['y_mm'][j[-1]]/1e3-V[i][1])*1e3)
num('MissMax', max(miss), '%.0f'); num('MissN', len(miss), '%d')
q = load(AUTO['D'], 'slow'); i = np.argmax(np.diff(q['t_ms'])); num('AidN', q['ekf_acc'][i+1]-q['ekf_acc'][i], '%d')      # accepted updates across the logging gap
num('AidEy', abs(F['D']['e_y_mm'][F['D']['seg'] == 6]).max()/1e3, '%.2f')
num('OvrMax', max(load(f, 'slow')['ovr_ctrl'].max() for f in [*AUTO.values(), EV2]), '%d'); num('CpuMax', max(load(f, 'slow')['cpu'].max() for f in [*AUTO.values(), EV2]), '%d')
(OUT / 'numbers.tex').write_text('% generated by analysis/make_figs.py\n' + ''.join('\\newcommand{\\%s}{%s}\n' % kv for kv in N.items()))
print(*('%s=%s' % kv for kv in N.items()), sep='\n')
