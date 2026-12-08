"""ARX least squares on the Assessment-1 floor runs and the discrete speed loop of the firmware (whl.c)."""
import re, pathlib
import numpy as np
REPO = pathlib.Path(__file__).resolve().parents[2]
T, KAPPA, B, ALPHA, KP, KI = 0.02, 6.35444e-5, 0.22325, 0.5, 0.45, 8.98   # par_table.h 200, 110, 111

def runs():
    out, cur, rows = {}, None, []
    for l in (REPO / 'tools/data/assessment1/2026-11-18_SPNLD_1.log').read_text(errors='replace').splitlines():
        l = l.strip()
        m = re.match(r'# X ([SPNLD]) base_pct', l)
        if m: cur, rows = m[1], []
        elif re.fullmatch(r'X(,-?\d+){5}', l): rows.append([int(x) for x in l.split(',')[1:]])
        elif l == 'DONE X' and cur:
            r = np.array(rows, float); ul, ur = r[:, 1] / 1e3, r[:, 2] / 1e3
            vl, vr = r[:, 3] * KAPPA / T, r[:, 4] * KAPPA / T
            out[cur] = dict(t=r[:, 0] / 1e3, u=(ul + ur) / 2, d=(ur - ul) / 2, v=(vl + vr) / 2, r=(vr - vl) / B)
            cur = None
    return out

def fit(y, *us):
    """y[j] = a y[j-1] + sum_i (b0_i u_i[j] + b1_i u_i[j-1]); u[j] is the duty applied during interval j."""
    Phi = np.column_stack([y[:-1]] + [c for u in us for c in (u[1:], u[:-1])])
    return np.linalg.lstsq(Phi, y[1:], rcond=None)[0]

def free(th, y, *us):
    s = np.zeros_like(y)
    for j in range(1, len(y)):
        s[j] = th[0] * s[j-1] + sum(th[1+2*i] * u[j] + th[2+2*i] * u[j-1] for i, u in enumerate(us))
    return s

def r2(y, s, u):
    i = np.flatnonzero(u)[0]
    return 1 - np.sum((y[i:] - s[i:])**2) / np.sum((y[i:] - y[i:].mean())**2)

def charpoly(th, kp=KP, ki=KI):
    """(z-1)(z-a)(z-(1-alpha)) + alpha (b0 z + b1)(kp (z-1) + ki T)"""
    a, b0, b1 = th
    return np.polyadd(np.poly([1, a, 1 - ALPHA]), ALPHA * np.polymul([b0, b1], [kp, ki * T - kp]))

def place(th, p):
    """PI gains that put a pole pair at p, conj(p): the polynomial is linear in (kp, ki)."""
    base = np.polyval(np.poly([1, th[0], 1 - ALPHA]), p); g = ALPHA * np.polyval(th[1:], p)
    M = np.array([[(g*(p-1)).real, (g*T).real], [(g*(p-1)).imag, (g*T).imag]])
    return np.linalg.solve(M, [-base.real, -base.imag])

def loop(th, r, kp=KP, ki=KI, ff=0.0):
    """Linear speed loop exactly as in whl.c (filter, PI with the integrator used before its update)."""
    a, b0, b1 = th; y = np.zeros(len(r) + 1); vh = I = u1 = 0.0; U = []
    for k, rk in enumerate(r):
        vh += ALPHA * (y[k] - vh); e = rk - vh
        u = ff * rk + kp * e + I; I += ki * T * e
        y[k+1] = a * y[k] + b0 * u + b1 * u1; u1 = u; U.append(u)
    return y[:-1], np.array(U)

if __name__ == '__main__':
    R = runs(); th = fit(R['P']['v'], R['P']['u'])
    tl = fit(R['D']['r'], R['D']['d'], R['D']['u'])
    print('lon', th, 'tau', -T/np.log(th[0]), 'K', sum(th[1:])/(1-th[0]), {k: round(r2(R[k]['v'], free(th, R[k]['v'], R[k]['u']), R[k]['u']), 4) for k in 'PSN'})
    print('lat', tl, 'tau', -T/np.log(tl[0]), 'K', sum(tl[1:3])/(1-tl[0]), {k: round(r2(R[k]['r'], free(tl, R[k]['r'], R[k]['d'], R[k]['u']), R[k]['u']), 4) for k in 'DL'})
    p = np.roots(charpoly(th)); print('deployed poles', p, abs(p), 'zero', 1-KI*T/KP)
    for q in p:
        s = np.log(complex(q))/T; print('  s', s, 'wn', abs(s), 'zeta', -s.real/abs(s))
    for wn in (6,7,8,9,10,12):
        for z in (.7,.8,.9): 
            k = place(th, np.exp(T*wn*complex(-z, (1-z*z)**.5))); print(wn, z, k.round(3), abs(np.roots(charpoly(th,*k))).round(3))
    y, _ = loop(th, np.ones(150)); print('step: overshoot %.1f %%' % (100*(y.max()-1)), 'settle 2%%: %.2f s' % (T*(1+np.flatnonzero(abs(y-1)>.02)[-1])))
    for g in (.8,1.2): print(g, abs(np.roots(charpoly(th*np.array([1,g,g])))))
