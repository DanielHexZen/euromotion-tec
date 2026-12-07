#!/usr/bin/env python3
"""Recompute derived numbers quoted in docs/FIRMWARE_SPEC.md §18.2 (analysis branch).

Each check states the source, the documented value and the recomputed value.
Run: python3 docs/analysis/checks/check_numbers.py   (stdlib only, exit 1 on a mismatch)
"""
import math

FAIL = []


def check(name, documented, computed, rel_tol=0.02, abs_tol=0.0):
    ok = math.isclose(documented, computed, rel_tol=rel_tol, abs_tol=abs_tol)
    print(f"[{'OK ' if ok else 'BAD'}] {name}: documented {documented:.6g}, recomputed {computed:.6g}")
    if not ok:
        FAIL.append(name)


def lsq(rows, cols):
    """Least squares for y = sum(c_k * f_k(s)), rows = [(s, y)], cols = [f_k]. Returns coeffs, residual RMS."""
    n = len(cols)
    a = [[sum(f(s) * g(s) for s, _ in rows) for g in cols] for f in cols]
    b = [sum(f(s) * y for s, y in rows) for f in cols]
    for i in range(n):                                  # Gauss-Jordan, tiny systems only
        p = a[i][i]
        for j in range(n):
            a[i][j] /= p
        b[i] /= p
        for k in range(n):
            if k != i:
                m = a[k][i]
                for j in range(n):
                    a[k][j] -= m * a[i][j]
                b[k] -= m * b[i]
    res = [y - sum(c * f(s) for c, f in zip(b, cols)) for s, y in rows]
    return b, math.sqrt(sum(r * r for r in res) / len(rows))


# D-96: S2 at 30 deg, h 0.088 m
th, h = math.radians(30.0), 0.088
check("D-96 flat slant range lat_h/sin(theta) [m]", 0.176, h / math.sin(th))
check("D-96 D_obs = lat_h/tan(theta) [m]", 0.152, h / math.tan(th))
check("D-96 S2 placement lat_y + D_obs [m]", 0.367, 0.215 + h / math.tan(th))
check("D-96 old-parameter height 158 mm * sin 15 deg [mm]", 41.0, 158 * math.sin(math.radians(15)))
# Not documented: what the measured 158-162 mm implies with the new parameters
for r in (0.158, 0.162):
    print(f"[INFO] D-96 measured slant {r*1000:.0f} mm at 30 deg -> h = {r*math.sin(th)*1000:.1f} mm "
          f"(documented 88); at h 88 mm -> theta = {math.degrees(math.asin(h/r)):.1f} deg (documented 30)")

# D-97: y_err = e*L*T/2
L, T, y = 5.0, 17.7, 0.062
check("D-97 e = 2*y/(L*T) [rad/s]", 1.4e-3, 2 * y / (L * T))
for yi in (0.005, 0.047, 0.117, 0.078):
    print(f"[INFO] D-97 single run {yi*1000:.0f} mm -> e = {2*yi/(L*T):.2e} rad/s")

# D-100 / D-108: y = alpha*s + w*s^2/(2v), v = 0.30 m/s, two points each
v = 0.30
for name, pts, doc_w, doc_a in (("AUTO-8-16m", [(8, 0.008), (16, 0.032)], 7.5e-5, 0.0),
                                ("AUTO-8-16m-2", [(8, 0.040), (16, 0.105)], 11.7e-5, math.radians(0.20))):
    (a, w), _ = lsq(pts, [lambda s: s, lambda s: s * s / (2 * v)])
    check(f"D-108 {name} omega_d [rad/s]", doc_w, w, rel_tol=0.03)
    check(f"D-108 {name} alignment [rad]", doc_a, a, rel_tol=0.05, abs_tol=2e-4)
check("D-108 auto-run-1 30 mm at 16.45 m, pure quadratic [rad/s]", 6.7e-5, 2 * v * 0.030 / 16.45 ** 2, rel_tol=0.03)
mean = (7.5e-5 + 11.7e-5 + 6.7e-5) / 3
check("D-108 mean omega_d [rad/s]", 8.6e-5, mean, rel_tol=0.02)
check("D-108 new ekf_bg_drive [rad/s]", -1.31e-3, -1.4e-3 + mean, rel_tol=0.01)
check("D-108 auto-test-3 180 mm at 16 m quadratic [rad/s]", 40e-5, 2 * v * 0.180 / 16 ** 2, rel_tol=0.08)
print(f"[INFO] D-108 correction {mean:.2e} rad/s is {mean/1.4e-3*100:.0f} % of the D-97 value, "
      f"D-97 single-run spread spans {2*0.005/(L*T):.1e} .. {2*0.117/(L*T):.1e} rad/s")

# D-109: 15/45/70/130 mm at 2/4/8/16 m
pts = [(2, 0.015), (4, 0.045), (8, 0.070), (16, 0.130)]
(k,), r1 = lsq(pts, [lambda s: s])
check("D-109 slope through zero [m/m]", 8.4e-3, k, rel_tol=0.01)
check("D-109 crab angle [deg]", 0.48, math.degrees(k), rel_tol=0.02)
(a, w), r2 = lsq(pts, [lambda s: s, lambda s: s * s / (2 * v)])
(c0, k1), r3 = lsq(pts, [lambda s: 1.0, lambda s: s])
print(f"[INFO] D-109 model comparison (4 points): linear through 0 RMS {r1*1000:.1f} mm; "
      f"linear+quadratic a={a:.2e} rad w={w:.2e} rad/s RMS {r2*1000:.1f} mm; "
      f"linear+offset c={c0*1000:.1f} mm k={k1:.2e} RMS {r3*1000:.1f} mm")
print(f"[INFO] D-109 point slopes [mm/m]: " + ", ".join(f"{y/s*1000:.2f}" for s, y in pts))
print(f"[INFO] D-109 a start misalignment of 0.20 deg (D-100 bar limit) gives "
      f"{math.radians(0.2)*16*1000:.0f} mm at 16 m, i.e. {math.radians(0.2)/k*100:.0f} % of the crab slope")

# D-103: lateral manoeuvre length (documented ~0.6 m to clear a 0.3 m box)
print("[INFO] D-103 ~0.6 m clearance travel depends on the evd profile; not recomputed here")

# D-105: 1/r^2 argument: signal at 0.1 m vs 1.1 m for the same target
check("D-105 signal ratio (1.1/0.1)^2", 121.0, (1.1 / 0.1) ** 2)

print("\nRESULT:", "all documented values reproduced" if not FAIL else f"{len(FAIL)} mismatch(es): {FAIL}")
raise SystemExit(1 if FAIL else 0)
