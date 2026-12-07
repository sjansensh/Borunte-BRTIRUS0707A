"""Contact sensing from joint torque, for tools that touch the work (pen now, torch tips later).

Two measurements make it work despite unsigned, noisy torque readings:

1. A stationary PROBE. The pen is lowered onto the table in small steps, settling at rest
   at each one, and the average torque of every joint is recorded. Above the surface the
   readings stay flat; once the tip presses, some joints change in proportion to how far it
   is pushed. A hinge fit gives the contact height and, per joint, counts per mm of press
   and the noise. Saved to probe.json.

       python borunte_contact.py probe <ip> [--u 6 --v 6] [--top 1.0 --bottom -1.0 --step 0.25]

2. A free-air BASELINE along the path: the dry run with --baseline-out records the torque
   at every point of the path (indexed by distance along it). During the inked run the
   same motion happens again, so gravity, friction and acceleration largely repeat; the
   difference from the baseline at the same distance is mostly the tip touching. Projected
   onto the probe's per-joint sensitivities it becomes an estimate of press in mm.

The writer (`borunte_write.py draw --adjust`) uses that estimate to nudge the pen height a
little on every piece it sends, within hard limits. This module holds the pieces and the
probe command.

THE PROBE MOVES THE ARM and leaves a dot (the marker valve opens when pressed). Someone
must be at the emergency stop.
"""
import argparse
import json
import math
import pathlib
import socket
import statistics
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
PROBE = HERE / "probe.json"
TORQ = [f"curTorque-{i}" for i in range(6)]


# ------------------------------------------------------------------- path tracking


class PathTracker:
    """Distance along a polyline of XY waypoints, tracked forward from the last match."""

    def __init__(self, pts):
        clean = [pts[0]]
        for p in pts[1:]:
            if math.dist(p, clean[-1]) > 1e-6:
                clean.append(p)
        self.p = clean
        self.cum = [0.0]
        for a, b in zip(clean, clean[1:]):
            self.cum.append(self.cum[-1] + math.dist(a, b))
        self.i = 0

    @property
    def length(self):
        return self.cum[-1]

    def update(self, x, y, window=6, max_off=4.0):
        """Return (s, distance off the path); s is None if nothing within max_off mm."""
        best = None
        for i in range(self.i, min(self.i + window, len(self.p) - 1)):
            (ax, ay), (bx, by) = self.p[i], self.p[i + 1]
            dx, dy = bx - ax, by - ay
            L2 = dx * dx + dy * dy or 1e-12
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
            d = math.hypot(x - (ax + t * dx), y - (ay + t * dy))
            if best is None or d < best[0] - 1e-9:
                best = (d, i, t)
        if best is None or best[0] > max_off:
            return None, (best[0] if best else None)
        d, i, t = best
        self.i = i
        return self.cum[i] + t * (self.cum[i + 1] - self.cum[i]), d


# ------------------------------------------------------------------- baseline


def build_baseline(samples, bin_mm=0.5, min_speed=2.0):
    """samples: dicts with t, s, x, y, tq[6]. Keep samples moving in XY, bin by s, average."""
    rows = [r for r in samples if r.get("s") is not None]
    bins = {}
    for a, b in zip(rows, rows[1:]):
        dt = b["t"] - a["t"]
        if dt <= 0:
            continue
        if math.hypot(b["x"] - a["x"], b["y"] - a["y"]) / dt < min_speed:
            continue
        k = int(b["s"] / bin_mm)
        bins.setdefault(k, []).append(b["tq"])
    out = []
    for k in sorted(bins):
        tqs = bins[k]
        out.append({"s": (k + 0.5) * bin_mm, "n": len(tqs),
                    "tq": [statistics.mean(t[j] for t in tqs) for j in range(6)]})
    return {"bin_mm": bin_mm, "min_speed": min_speed, "bins": out}


class Baseline:
    def __init__(self, data):
        self.s = [b["s"] for b in data["bins"]]
        self.tq = [b["tq"] for b in data["bins"]]
        self.min_speed = data.get("min_speed", 2.0)

    def at(self, s):
        """Linear interpolation; None outside the recorded range or across a gap > 2 mm."""
        if not self.s or s < self.s[0] or s > self.s[-1]:
            return None
        lo, hi = 0, len(self.s) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if self.s[mid] <= s:
                lo = mid
            else:
                hi = mid
        s0, s1 = self.s[lo], self.s[hi]
        if s1 - s0 > 2.0:
            return None
        f = 0.0 if s1 == s0 else (s - s0) / (s1 - s0)
        return [a + f * (b - a) for a, b in zip(self.tq[lo], self.tq[hi])]


# ------------------------------------------------------------------- probe fit


def fit_probe(offsets, means, stds):
    """Hinge fit. offsets: mm relative to the taught surface (positive = above).
    means/stds: per step, six values each. Returns contact offset and per-joint slopes
    in counts per mm of press (press = contact offset - commanded offset)."""
    n = len(offsets)
    noise = [max(statistics.median(s[j] for s in stds), 1.0) for j in range(6)]
    best = None
    for c in offsets[1:-1]:                       # knee must have points on both sides
        h = [min(o - c, 0.0) for o in offsets]    # 0 above the knee, negative below
        sse = 0.0
        coefs = []
        for j in range(6):
            y = [m[j] for m in means]
            mh, my = sum(h) / n, sum(y) / n
            shh = sum((a - mh) ** 2 for a in h) or 1e-12
            b = sum((a - mh) * (v - my) for a, v in zip(h, y)) / shh
            a0 = my - b * mh
            sse += sum((v - (a0 + b * a)) ** 2 for a, v in zip(h, y)) / noise[j] ** 2
            coefs.append((a0, b))
        if best is None or sse < best[0]:
            best = (sse, c, coefs)
    _, c, coefs = best
    joints = []
    for j in range(6):
        y = [m[j] for m in means]
        h = [min(o - c, 0.0) for o in offsets]
        a0, b = coefs[j]
        res = [v - (a0 + b * a) for a, v in zip(h, y)]
        # Noise is the larger of the jitter within a step and the scatter between steps: on this
        # arm the holding torque settles differently after every small move (20-30 counts on J2
        # and J3), which is far bigger than the jitter of one step's average.
        scatter = statistics.pstdev(res) * (n / max(n - 3, 1)) ** 0.5
        nz = max(noise[j], scatter)
        above = [v for o, v in zip(offsets, y) if o > c]
        below = [v for o, v in zip(offsets, y) if o < c - 0.4]
        change = (statistics.mean(below) - statistics.mean(above)) if above and below else 0.0
        slope = -b                                # counts per mm of press
        joints.append({"joint": j + 1, "slope": slope, "noise": nz, "change": change,
                       "snr": abs(slope) / nz,
                       # usable: 1 mm of press moves it by 2x its noise, and the readings well below
                       # contact really are shifted from those above it (not one stray point)
                       "usable": abs(slope) / nz >= 2.0 and abs(change) >= 2.0 * nz})
    return {"contact_offset": c, "joints": joints}


class ContactEstimator:
    """Press estimate in mm from torque minus baseline, using the probe's sensitivities."""

    def __init__(self, probe):
        self.use = [j for j in probe["joints"] if j["usable"]]
        if not self.use:
            raise ValueError("the probe found no joint that senses the contact above its noise")
        self.den = sum(j["slope"] ** 2 / j["noise"] ** 2 for j in self.use)

    def press(self, tq, base):
        # weighted least squares for p in  d_j = slope_j * p + noise
        num = sum(j["slope"] * (tq[j["joint"] - 1] - base[j["joint"] - 1]) / j["noise"] ** 2 for j in self.use)
        return num / self.den


# ------------------------------------------------------------------- probe command


def cmd_probe(args):
    from borunte_guard import require_watch
    from borunte_query import JOINTS, WORLD, query, query_raw
    from borunte_move_test import STATE, add_rcc
    import borunte_write as w
    require_watch()
    job = w.load_job()
    c1 = job["corner1"]
    side = w.frame(job)[2]
    if not (0 <= args.u <= side and 0 <= args.v <= side):
        sys.exit("refused: probe spot must be inside the taught box")
    if not (-1.5 <= args.bottom < args.top <= 3 and 0.05 <= args.step <= 1):
        sys.exit("refused: limits are -1.5 <= bottom < top <= 3 mm, step 0.05 to 1 mm")
    x, y, zs = w.to_world(job, args.u, args.v)
    orient = [c1["u"], c1["v"], c1["w"]]
    steps = []
    o = args.top
    while o >= args.bottom - 1e-9:
        steps.append(round(o, 4)); o -= args.step

    def lin(sock, z, mmps, pack):
        import contextlib, io
        m = {"oneshot": "1", "action": "10", "m0": f"{x:.3f}", "m1": f"{y:.3f}", "m2": f"{z:.3f}",
             "m3": f"{orient[0]:.3f}", "m4": f"{orient[1]:.3f}", "m5": f"{orient[2]:.3f}",
             "m6": "0", "m7": "0", "ckStatus": "0x3F", "speed": "1.0", "delay": "0.0",
             "coord": "0", "tool": "0", "smooth": "0"}
        sp = {"oneshot": "1", "action": "51", "isUse": "1", "speed": str(int(mmps * 1000))}
        with contextlib.redirect_stdout(io.StringIO()):
            rep = add_rcc(sock, [sp, m], pack, empty_list=True)
        if rep.get("cmdReply", [None, None])[-1] != "ok":
            sys.exit(f"controller refused a move: {rep}")
        t0 = time.time(); started = False
        while time.time() - t0 < 60:
            v = query(sock, ["isMoving", "RemoteCmdLen", "curAlarm"], pack + 1)
            if v["curAlarm"] != "0":
                sys.exit(f"ALARM {v['curAlarm']}")
            started = started or v["isMoving"] == "1"
            if (started or time.time() - t0 > 1.0) and v["isMoving"] == "0" and v["RemoteCmdLen"] == "0":
                return
            time.sleep(0.02)
        sys.exit("move did not finish")

    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + WORLD, 0)
        here = [float(st[a]) for a in WORLD]
        print("BEFORE", {k: st[k] for k in STATE}, "W=", [round(h, 2) for h in here])
        if st["curMode"] != "7" or st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: need mode 7, no alarm, not moving, empty queue")
        if max(abs((a - b + 180) % 360 - 180) for a, b in zip(here[3:], orient)) > 2.0:
            sys.exit("refused: tool orientation differs from the taught one")
        if math.dist(here[:3], (x, y, zs + 8)) > 150:
            sys.exit("refused: the arm is too far from the probe spot")
        print(f"probe spot u={args.u} v={args.v} mm in the box: X {x:.2f} Y {y:.2f}, taught surface Z {zs:.2f}")
        lin(sock, zs + 8, 15, 10)
        lin(sock, zs + args.top + 2, 5, 20)
        means, stds = [], []
        for i, off in enumerate(steps):
            lin(sock, zs + off, 1, 30 + 2 * i)
            time.sleep(args.settle)
            rows = []
            t0 = time.time()
            while time.time() - t0 < args.sample:
                rows.append([float(a) for a in query_raw(sock, TORQ, 500 + i)])
            m = [statistics.mean(r[j] for r in rows) for j in range(6)]
            s = [statistics.pstdev(r[j] for r in rows) for j in range(6)]
            means.append(m); stds.append(s)
            print(f"offset {off:+5.2f} mm  n={len(rows):3d}  " +
                  "  ".join(f"J{j + 1} {m[j]:7.1f}±{s[j]:4.1f}" for j in range(6)), flush=True)
        lin(sock, zs + 8, 5, 90)
        print("lifted to +8 mm")

    fit = fit_probe(steps, means, stds)
    fit.update({"spot": {"u": args.u, "v": args.v, "x": x, "y": y, "z_surface_taught": zs},
                "offsets": steps, "means": means, "stds": stds, "time": time.strftime("%Y-%m-%d %H:%M:%S")})
    PROBE.write_text(json.dumps(fit, indent=2))
    print(f"\ncontact found at {fit['contact_offset']:+.2f} mm relative to the taught surface")
    for j in fit["joints"]:
        print(f"  J{j['joint']}: {j['slope']:+7.1f} counts per mm of press, noise {j['noise']:5.1f}, "
              f"signal/noise {j['snr']:5.1f}  {'USABLE' if j['usable'] else ''}")
    if not any(j["usable"] for j in fit["joints"]):
        print("no joint senses this contact clearly; torque adjust will refuse to run with this probe")
    print(f"saved {PROBE.name}")


# ------------------------------------------------------------------- touch-off (bed-probe style)

SURFACE = HERE / "surface_map.json"


def fit_plane(pts):
    """Least-squares z = a + b*u + c*v through (u, v, z) points (3 or more)."""
    n = len(pts)
    mu, mv, mz = (sum(p[k] for p in pts) / n for k in range(3))
    suu = sum((p[0] - mu) ** 2 for p in pts); svv = sum((p[1] - mv) ** 2 for p in pts)
    suv = sum((p[0] - mu) * (p[1] - mv) for p in pts)
    suz = sum((p[0] - mu) * (p[2] - mz) for p in pts); svz = sum((p[1] - mv) * (p[2] - mz) for p in pts)
    det = suu * svv - suv * suv
    if abs(det) < 1e-9:
        raise ValueError("probe points are in a line; need a spread of points to fit a plane")
    b = (suz * svv - svz * suv) / det
    c = (svz * suu - suz * suv) / det
    a = mz - b * mu - c * mv
    res = [p[2] - (a + b * p[0] + c * p[1]) for p in pts]
    return {"a": a, "b": b, "c": c, "residuals": res}


def first_contact(offsets, readings, n_ref=3, threshold=25.0, k=4.0, confirm=2):
    """Bed-probe style detection on one joint's at-rest readings taken while stepping down.
    The first n_ref readings are free air. Contact is the first step of `confirm` consecutive
    steps that sit more than max(threshold, k x free-air scatter) away from the free-air mean.
    Returns (index or None, free-air mean, trip level)."""
    ref = readings[:n_ref]
    mean = statistics.mean(ref)
    spread = statistics.pstdev(ref) if len(ref) > 1 else 0.0
    level = max(threshold, k * spread)
    run = 0
    for i in range(n_ref, len(readings)):
        if abs(readings[i] - mean) > level:
            run += 1
            if run >= confirm:
                return i - confirm + 1, mean, level
        else:
            run = 0
    return None, mean, level


def cmd_touchoff(args):
    from borunte_guard import require_watch
    from borunte_query import WORLD, query, query_raw
    from borunte_move_test import STATE, add_rcc
    import borunte_write as w
    require_watch()
    probe = json.loads(PROBE.read_text())
    good = [j for j in probe["joints"] if j["usable"]]
    if not good:
        sys.exit("refused: the probe found no joint that feels the contact")
    sense = max(good, key=lambda j: j["snr"])
    jidx = sense["joint"] - 1
    job = w.load_job()
    c1 = job["corner1"]
    side = w.frame(job)[2]
    m = args.margin
    spots = [(m, m), (side - m, m), (side - m, side - m), (m, side - m)]
    orient = [c1["u"], c1["v"], c1["w"]]
    if not (0.05 <= args.step <= 0.5 and 0.5 <= args.start <= 3 and -2 <= args.limit < 0):
        sys.exit("refused: limits are step 0.05-0.5 mm, start 0.5-3 mm above, limit -2 to 0 mm")
    print(f"sensing with J{sense['joint']} ({sense['slope']:+.0f} counts per mm of press at the probe)")

    def lin(sock, xyz, mmps, pack):
        import contextlib, io
        mv = {"oneshot": "1", "action": "10", "m0": f"{xyz[0]:.3f}", "m1": f"{xyz[1]:.3f}", "m2": f"{xyz[2]:.3f}",
              "m3": f"{orient[0]:.3f}", "m4": f"{orient[1]:.3f}", "m5": f"{orient[2]:.3f}",
              "m6": "0", "m7": "0", "ckStatus": "0x3F", "speed": "1.0", "delay": "0.0",
              "coord": "0", "tool": "0", "smooth": "0"}
        sp = {"oneshot": "1", "action": "51", "isUse": "1", "speed": str(int(mmps * 1000))}
        with contextlib.redirect_stdout(io.StringIO()):
            rep = add_rcc(sock, [sp, mv], pack, empty_list=True)
        if rep.get("cmdReply", [None, None])[-1] != "ok":
            sys.exit(f"controller refused a move: {rep}")
        t0, started = time.time(), False
        while time.time() - t0 < 60:
            v = query(sock, ["isMoving", "RemoteCmdLen", "curAlarm"], pack + 1)
            if v["curAlarm"] != "0":
                sys.exit(f"ALARM {v['curAlarm']}")
            started = started or v["isMoving"] == "1"
            if (started or time.time() - t0 > 1.0) and v["isMoving"] == "0" and v["RemoteCmdLen"] == "0":
                return
            time.sleep(0.02)
        sys.exit("move did not finish")

    def read(sock, pack):
        vals, t0 = [], time.time()
        while time.time() - t0 < args.sample:
            vals.append(float(query_raw(sock, [f"curTorque-{jidx}"], pack)[0]))
        return statistics.mean(vals)

    found = []
    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + WORLD, 0)
        here = [float(st[a]) for a in WORLD]
        print("BEFORE", {k: st[k] for k in STATE}, "W=", [round(h, 2) for h in here])
        if st["curMode"] != "7" or st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: need mode 7, no alarm, not moving, empty queue")
        if max(abs((a - b + 180) % 360 - 180) for a, b in zip(here[3:], orient)) > 2.0:
            sys.exit("refused: tool orientation differs from the taught one")
        pack = 10
        for n_spot, (u, v) in enumerate(spots, start=1):
            x, y, zt = w.to_world(job, u, v)
            lin(sock, (x, y, zt + 8), 20, pack); pack += 2
            offs = []
            o = args.start
            while o >= args.limit - 1e-9:
                offs.append(round(o, 4)); o -= args.step
            readings, hit = [], None
            for i, off in enumerate(offs):
                lin(sock, (x, y, zt + off), 2 if i else 5, pack); pack += 2
                time.sleep(args.settle)
                readings.append(read(sock, pack)); pack += 1
                if i >= 3:
                    idx, ref, level = first_contact(offs[:i + 1], readings, threshold=args.threshold)
                    if idx is not None:
                        hit = (idx, ref, level)
                        break
            lin(sock, (x, y, zt + 8), 5, pack); pack += 2
            trace = " ".join(f"{o:+.2f}:{r:.0f}" for o, r in zip(offs, readings))
            if hit is None:
                print(f"spot {n_spot} (u {u:.0f}, v {v:.0f}): NO CONTACT down to {args.limit:+.2f} mm  [{trace}]")
                continue
            idx, ref, level = hit
            # contact happened somewhere in the last step above the first triggered one
            c_off = offs[idx] + args.step / 2
            found.append((u, v, zt + c_off))
            print(f"spot {n_spot} (u {u:.0f}, v {v:.0f}): contact at {c_off:+.2f} mm vs taught "
                  f"(Z {zt + c_off:.2f}); free air {ref:.0f}, trip {level:.0f}  [{trace}]", flush=True)

    if len(found) < 3:
        sys.exit(f"only {len(found)} contacts found; need 3 for a plane. Nothing saved.")
    pl = fit_plane(found)
    tilt = max(abs(pl["b"]), abs(pl["c"])) * side
    corners = [pl["a"] + pl["b"] * uu + pl["c"] * vv for uu, vv in ((0, 0), (side, 0), (side, side), (0, side))]
    print(f"plane: residuals {', '.join(f'{r:+.2f}' for r in pl['residuals'])} mm; height change across the box "
          f"{max(corners) - min(corners):.2f} mm; vs taught at corner 1 {corners[0] - c1['z']:+.2f} mm")
    if max(abs(r) for r in pl["residuals"]) > 0.5 or tilt > 3:
        sys.exit("refused to save: the points do not sit on a plane (residual > 0.5 mm or tilt > 3 mm)")
    SURFACE.write_text(json.dumps({"plane": pl, "points": found, "joint": sense["joint"],
                                   "time": time.strftime("%Y-%m-%d %H:%M:%S"), "side": side}, indent=2))
    print(f"saved {SURFACE.name}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("touchoff", help="bed-probe style: find the surface at the four box margins, fit a plane")
    t.add_argument("host"); t.add_argument("--port", type=int, default=9760)
    t.add_argument("--margin", type=float, default=6.0, help="mm in from the box edges")
    t.add_argument("--start", type=float, default=1.5, help="mm above the taught height to start stepping")
    t.add_argument("--step", type=float, default=0.15)
    t.add_argument("--limit", type=float, default=-1.0, help="give up this far below the taught height")
    t.add_argument("--settle", type=float, default=1.0); t.add_argument("--sample", type=float, default=0.6)
    t.add_argument("--threshold", type=float, default=25.0, help="torque counts that count as contact")
    p = sub.add_parser("probe"); p.add_argument("host"); p.add_argument("--port", type=int, default=9760)
    p.add_argument("--u", type=float, default=6.0); p.add_argument("--v", type=float, default=6.0)
    p.add_argument("--top", type=float, default=1.0); p.add_argument("--bottom", type=float, default=-1.0)
    p.add_argument("--step", type=float, default=0.25)
    p.add_argument("--settle", type=float, default=1.5); p.add_argument("--sample", type=float, default=1.0)
    args = ap.parse_args()
    cmd_touchoff(args) if args.cmd == "touchoff" else cmd_probe(args)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
