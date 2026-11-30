#!/usr/bin/env python3
"""Course drive log -> track plot and leg list for course_jardin.yaml (D-92). Plot needs matplotlib.

Input: a console log (screen -L) of a drive with auto-print on (`a`). Used lines:
    POSE t <ms> x <mm> y <mm> th <deg>     EKF pose, every 250 ms (auto-print)
    > W<deg>                               echo of a turn command: a leg ends here
    > #<free text>                         operator note (e.g. `#WP1`, `#bin left`); the leading # makes
                                           sure the console never reads a note as a command
The track is shown in the course frame: origin at `#START` (else the first pose), x along the start
heading, y to the left. Legs are the stretches between turns; legs shorter than --min-leg are dropped.

  track_plot.py LOG [--out track.png|.svg|.pdf] [--min-leg 0.10]
  track_plot.py --selftest
"""
import argparse
import math
import re
import sys

POSE = re.compile(r"POSE t (\d+) x (-?\d+) y (-?\d+) th (-?[\d.]+)")
ECHO = re.compile(r"> (.*)")


def parse(lines):
    """-> (poses [(t_s, x_m, y_m)], turns [pose index], notes [(pose index, text)])."""
    poses, turns, notes = [], [], []
    for ln in lines:
        ln = ln.replace("\r", "").strip()
        m = POSE.search(ln)
        if m:
            t, x, y, _ = m.groups()
            poses.append((int(t) / 1000.0, int(x) / 1000.0, int(y) / 1000.0))
            continue
        m = ECHO.match(ln)
        if not m:
            continue
        txt = m.group(1).strip()
        if re.fullmatch(r"(?i)W-?\d+", txt):
            turns.append(len(poses))
        elif txt.startswith("#") and len(txt) > 1:
            notes.append((max(len(poses) - 1, 0), txt[1:].strip()))    # at the latest pose
    return poses, turns, notes


def to_start_frame(poses, notes):
    """Shift and rotate so that the first pose (or the note START) is the origin, heading +x."""
    k = next((i for i, n in notes if n.upper() == "START"), 0)
    k = min(k, len(poses) - 1)
    # heading at the origin from the next 0.3 m of track (the EKF theta may carry an arbitrary offset)
    x0, y0 = poses[k][1], poses[k][2]
    th0 = 0.0
    for _, x, y in poses[k:]:
        if math.hypot(x - x0, y - y0) > 0.3:
            th0 = math.atan2(y - y0, x - x0)
            break
    c, s = math.cos(-th0), math.sin(-th0)
    return [(t, c * (x - x0) - s * (y - y0), s * (x - x0) + c * (y - y0)) for t, x, y in poses]


def legs(poses, turns, min_leg):
    """Stretches between turn commands -> [(i0, i1, length_m, heading_deg)]."""
    cuts = sorted({0, len(poses)} | {i for i in turns if 0 < i < len(poses)})
    out = []
    for a, b in zip(cuts, cuts[1:]):
        a = max(a - 1, 0)                            # a leg starts at the last pose before its turn
        seg = poses[a:b]
        if len(seg) < 2:
            continue
        (_, xa, ya), (_, xb, yb) = seg[0], seg[-1]
        length = math.hypot(xb - xa, yb - ya)
        if length >= min_leg:
            out.append((a, b - 1, length, math.degrees(math.atan2(yb - ya, xb - xa))))
    return out


def plot(poses, notes, lg, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MultipleLocator
    fig, ax = plt.subplots(figsize=(11, 11))
    ax.plot([p[1] for p in poses], [p[2] for p in poses], color="#1f5fbf", lw=1.8, label="EKF pose (D-92)")
    for n, (a, b, length, hd) in enumerate(lg, 1):
        mx, my = (poses[a][1] + poses[b][1]) / 2, (poses[a][2] + poses[b][2]) / 2
        ax.annotate(f"L{n} {length:.2f} m {hd:.0f}°", (mx, my), xytext=(6, 6), textcoords="offset points",
                    color="#1f5fbf", fontsize=9)
    for i, txt in notes:
        x, y = poses[min(i, len(poses) - 1)][1:]
        ax.plot(x, y, "o", color="#d0362b", ms=6)
        ax.annotate(txt, (x, y), xytext=(6, -12), textcoords="offset points", color="#d0362b", fontsize=9)
    ax.plot(0.0, 0.0, "k^", ms=10, label="start (origin, x = start heading)")
    ax.plot(poses[-1][1], poses[-1][2], "ks", ms=7, label="end")
    ax.set_aspect("equal")
    ax.xaxis.set_minor_locator(MultipleLocator(1.0))
    ax.yaxis.set_minor_locator(MultipleLocator(1.0))
    ax.xaxis.set_major_locator(MultipleLocator(5.0))
    ax.yaxis.set_major_locator(MultipleLocator(5.0))
    ax.grid(which="major", color="#bbb")
    ax.grid(which="minor", color="#eee")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("Course drive, start frame")
    ax.legend(loc="best", fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def report(poses, turns, notes, min_leg, plot_path, out=print):
    if len(poses) < 2:
        out("no POSE lines: was auto-print (`a`) on, on firmware with D-92?")
        return 1
    p = to_start_frame(poses, notes)
    lg = legs(p, turns, min_leg)
    dist = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(p, p[1:]))
    out(f"{len(p)} poses over {p[-1][0] - p[0][0]:.0f} s, path {dist:.1f} m, "
        f"end ({p[-1][1]:+.2f}, {p[-1][2]:+.2f}) m from the start")
    out("leg   from (x, y) m       to (x, y) m      length  heading  turn before")
    prev = None
    for n, (a, b, length, hd) in enumerate(lg, 1):
        turn = "" if prev is None else f"{(hd - prev + 180.0) % 360.0 - 180.0:+.0f} deg"
        out(f"L{n:<3} ({p[a][1]:6.2f}, {p[a][2]:6.2f})  ({p[b][1]:6.2f}, {p[b][2]:6.2f})  "
            f"{length:6.2f}  {hd:7.1f}  {turn}")
        prev = hd
    out("notes:")
    for i, txt in notes:
        i = min(i, len(p) - 1)
        out(f"  ({p[i][1]:6.2f}, {p[i][2]:6.2f}) m  {txt}")
    out("YAML legs (course frame = start frame; check against the tape survey):")
    for n, (a, b, length, hd) in enumerate(lg):
        if n > 0:
            out(f"  - turn:     {{to_deg: {hd:.0f}}}")
        out(f"  - line:     {{to: [{p[b][1]:.2f}, {p[b][2]:.2f}]}}")
    if plot_path:
        plot(p, notes, lg, plot_path)
        out(f"plot: {plot_path}")
    return 0


def selftest():
    """A 4 x 2 m rectangle driven counter-clockwise from a start rotated by 30 deg, with notes."""
    log, t, x, y, th = ["> a", "Auto print ON"], 0, 1.0, 2.0, math.radians(30.0)

    def drive(d):
        nonlocal t, x, y
        for _ in range(int(d / 0.1)):
            x += 0.1 * math.cos(th)
            y += 0.1 * math.sin(th)
            t += 250
            log.append(f"POSE t {t} x {round(x * 1000)} y {round(y * 1000)} th {math.degrees(th):.2f}")
    log.append(f"POSE t {t} x {round(x * 1000)} y {round(y * 1000)} th 30.00")
    log += ["> #START", "ERR unknown, ? for help"]
    for d, note in ((4.0, "WP1"), (2.0, None), (4.0, "bin"), (2.0, None)):
        log.append("> D%d" % (d * 1000))
        drive(d)
        if note:
            log += [f"> #{note}", "ERR unknown, ? for help", "> WP9", "ERR syntax, use W<deg>"]
        log.append("> W90")
        th += math.pi / 2
    poses, turns, notes = parse(log)
    p = to_start_frame(poses, notes)
    lg = legs(p, turns, 0.1)
    ok = True

    def chk(c, msg):
        nonlocal ok
        print(("ok    " if c else "FAIL  ") + msg)
        ok &= c
    chk([n for _, n in notes] == ["START", "WP1", "bin"], "notes are the # lines; a mistyped WP9 is neither a note nor a turn")
    chk(len(lg) == 4, f"four legs between the W turns ({len(lg)})")
    chk(all(abs(l[2] - e) < 0.02 for l, e in zip(lg, (4, 2, 4, 2))), "leg lengths 4/2/4/2 m")
    chk(all(abs((l[3] - e + 180) % 360 - 180) < 1.0 for l, e in zip(lg, (0, 90, 180, -90))),
        "headings 0/90/180/-90 deg in the start frame")
    chk(math.hypot(p[-1][1], p[-1][2]) < 0.02, "rectangle closes at the origin")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log", nargs="?")
    ap.add_argument("--out", help="plot file, .png/.svg/.pdf (matplotlib)")
    ap.add_argument("--min-leg", type=float, default=0.10)
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.log:
        ap.error("LOG required")
    with open(a.log, errors="replace") as f:
        poses, turns, notes = parse(f)
    return report(poses, turns, notes, a.min_leg, a.out)


if __name__ == "__main__":
    sys.exit(main())
