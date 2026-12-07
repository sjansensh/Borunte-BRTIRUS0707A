"""Write a word with a pen taped to the flange, inside a box taught on the table.

THE `dry` AND `draw` MODES MOVE THE ARM. Someone must be at the emergency stop.

Workflow
    1. Jog the pen tip onto the BOTTOM-LEFT corner of the box (as the text
       will be read), touching the surface, then:   python borunte_write.py teach 1 <ip>
    2. Jog to the BOTTOM-RIGHT corner, touching, then:  python borunte_write.py teach 2 <ip>
    3. python borunte_write.py preview --text Steve      (picture only, no robot)
    4. Restart the remote-command program (AUTO, START), then
       python borunte_write.py dry <ip> --text Steve     (whole path, pen held above the surface)
    5. python borunte_write.py draw <ip> --text Steve

The box is taken as a square whose bottom edge runs from corner 1 to corner 2,
with "up" 90 degrees counter-clockwise seen from above. The flange keeps the
orientation it had at corner 1, so the pen tip simply follows the same X/Y/Z
offsets as the flange. Table height is interpolated between the two corners.

Limits enforced: every target stays inside the box (plus 3 mm) in X/Y and
between `surface - press` and `surface + lift` in Z; refuses if J5 is within
15 degrees of the wrist singularity; draw speed <= 30 mm/s.
"""
import argparse
import json
import math
import statistics
import pathlib
import socket
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
JOB = HERE / "write_job.json"

# ---------------------------------------------------------------- stroke font
# Units: cap height = 1.0, baseline y = 0. Each glyph: (advance width, [strokes]),
# a stroke is a list of (x, y, sharp) where sharp=True means stop exactly there.


def arc(cx, cy, rx, ry, a0, a1, n=14):
    return [(cx + rx * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
             cy + ry * math.sin(math.radians(a0 + (a1 - a0) * i / n)), False) for i in range(n + 1)]


def line(*pts):
    return [(x, y, True) for x, y in pts]


XH = 0.62  # x-height
GLYPHS = {
    "S": (0.60, [arc(0.30, 0.75, 0.25, 0.25, 30, 270) + arc(0.30, 0.25, 0.25, 0.25, 90, -150)[1:]]),
    "t": (0.46, [line((0.20, 0.92), (0.20, 0.15)) + arc(0.35, 0.15, 0.15, 0.15, 180, 290, 6)[1:],
                 line((0.02, XH), (0.42, XH))]),
    "e": (0.60, [line((0.05, 0.31), (0.56, 0.31)) + arc(0.30, 0.31, 0.26, 0.31, 0, 320, 18)[1:]]),
    "v": (0.54, [line((0.02, XH), (0.27, 0.0), (0.52, XH))]),
    "T": (0.60, [line((0.02, 1.0), (0.58, 1.0)), line((0.30, 1.0), (0.30, 0.0))]),
    "E": (0.55, [line((0.52, 1.0), (0.05, 1.0), (0.05, 0.0), (0.52, 0.0)), line((0.05, 0.5), (0.42, 0.5))]),
    "V": (0.62, [line((0.02, 1.0), (0.31, 0.0), (0.60, 1.0))]),
    " ": (0.35, []),
}
GAP = 0.13


def layout(text):
    """Strokes in font units plus total width."""
    x = 0.0
    strokes = []
    for i, ch in enumerate(text):
        if ch not in GLYPHS:
            sys.exit(f"no glyph for {ch!r}; available: {''.join(sorted(GLYPHS))!r}")
        adv, gs = GLYPHS[ch]
        for s in gs:
            st = [(x + px, py, sharp) for px, py, sharp in s]
            st[0] = (st[0][0], st[0][1], True)
            st[-1] = (st[-1][0], st[-1][1], True)
            strokes.append(st)
        x += adv + (GAP if i < len(text) - 1 else 0)
    return strokes, x


def place(text, side, margin=0.15):
    """Strokes in box coordinates (mm): u along the bottom edge, v up, origin at corner 1."""
    strokes, width = layout(text)
    scale = min(side * (1 - 2 * margin) / width, side * (1 - 2 * margin) / 1.0)
    u0 = (side - width * scale) / 2
    v0 = (side - 1.0 * scale) / 2
    return [[(u0 + x * scale, v0 + y * scale, sharp) for x, y, sharp in s] for s in strokes], scale


def trim_strokes(strokes, start_mm):
    """Drop the first start_mm of drawn line; the stroke it lands in starts at the cut point."""
    out, done = [], 0.0
    for st in strokes:
        seg = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(st, st[1:])]
        length = sum(seg)
        if done + length <= start_mm:
            done += length
            continue
        if done >= start_mm:
            out.append(st)
            continue
        need, acc = start_mm - done, 0.0
        for i, L in enumerate(seg):
            if acc + L >= need:
                t = (need - acc) / (L or 1e-9)
                a, b = st[i], st[i + 1]
                cut = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), True)
                out.append([cut] + st[i + 1:])
                break
            acc += L
        done += length
    return out


# ------------------------------------------------------------------ job file


def load_job():
    if not JOB.exists():
        sys.exit(f"no taught corners yet ({JOB.name} missing); run `teach 1` and `teach 2`")
    return json.loads(JOB.read_text())


def frame(job):
    c1, c2 = job["corner1"], job["corner2"]
    dx, dy = c2["x"] - c1["x"], c2["y"] - c1["y"]
    side = math.hypot(dx, dy)
    ux, uy = dx / side, dy / side          # along the bottom edge
    vx, vy = -uy, ux                       # "up" on the page: 90 deg CCW seen from above
    return c1, c2, side, (ux, uy), (vx, vy)


def orient_diff(a, b):
    """Largest difference between two taught tool orientations, degrees, wrap-safe."""
    return max(abs((a[k] - b[k] + 180) % 360 - 180) for k in ("u", "v", "w"))


def to_world(job, u, v):
    c1, c2, side, (ux, uy), (vx, vy) = frame(job)
    x = c1["x"] + u * ux + v * vx
    y = c1["y"] + u * uy + v * vy
    if "surface" in job:                             # touched-off plane (borunte_contact.py touchoff)
        pl = job["surface"]
        z = pl["a"] + pl["b"] * u + pl["c"] * v
    else:
        z = c1["z"] + (c2["z"] - c1["z"]) * (u / side)   # table height interpolated along the baseline
    return x, y, z


# ------------------------------------------------------------------- commands


def cmd_teach(args):
    from borunte_query import JOINTS, WORLD, query
    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        v = query(sock, WORLD + JOINTS + ["curMode", "isMoving"], 0)
    if v["isMoving"] != "0":
        sys.exit("refused: arm is moving")
    pose = [float(v[a]) for a in WORLD]
    job = json.loads(JOB.read_text()) if JOB.exists() else {}
    job[f"corner{args.n}"] = {"x": pose[0], "y": pose[1], "z": pose[2], "u": pose[3], "v": pose[4], "w": pose[5],
                              "joints": [float(v[a]) for a in JOINTS], "t": time.strftime("%Y-%m-%d %H:%M:%S")}
    JOB.write_text(json.dumps(job, indent=2))
    print(f"corner {args.n} saved: X {pose[0]:.2f}  Y {pose[1]:.2f}  Z {pose[2]:.2f}   "
          f"U {pose[3]:.2f} V {pose[4]:.2f} W {pose[5]:.2f}   J5 {job[f'corner{args.n}']['joints'][4]:.1f}")
    if "corner1" in job and "corner2" in job:
        c1, c2, side, u, _ = frame(job)
        print(f"box bottom edge: {side:.1f} mm long, direction ({u[0]:+.3f}, {u[1]:+.3f}), "
              f"height difference {c2['z'] - c1['z']:+.2f} mm")
        turn = orient_diff(c1, c2)
        if turn > 1.0:
            print(f"WARNING: the tool angle changed by {turn:.1f} deg between the corners. The flange, not the pen "
                  f"tip, is what gets recorded, so re-teach using only the X/Y/Z jog keys between corners.")


def cmd_preview(args):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    side = args.side
    if JOB.exists() and "corner2" in json.loads(JOB.read_text()):
        side = frame(load_job())[2]
    strokes, scale = place(args.text, side)
    fig, ax = plt.subplots(figsize=(5, 5), dpi=160)
    ax.plot([0, side, side, 0, 0], [0, 0, side, side, 0], color="0.6", lw=1)
    for i, s in enumerate(strokes):
        ax.plot([p[0] for p in s], [p[1] for p in s], color="k", lw=2.5, solid_capstyle="round")
        ax.annotate(str(i + 1), (s[0][0], s[0][1]), color="tab:red", fontsize=7,
                    xytext=(-6, 5), textcoords="offset points")
    ax.plot(0, 0, "o", color="tab:blue"); ax.annotate("corner 1", (0, 0), xytext=(4, -12), textcoords="offset points", fontsize=8)
    ax.plot(side, 0, "o", color="tab:blue"); ax.annotate("corner 2", (side, 0), xytext=(-44, -12), textcoords="offset points", fontsize=8)
    ax.set_aspect("equal"); ax.set_xlim(-8, side + 8); ax.set_ylim(-14, side + 8)
    ax.set_title(f'"{args.text}" in a {side:.0f} mm box, letters {scale:.1f} mm tall, {len(strokes)} pen strokes', fontsize=9)
    ax.set_xlabel("mm along the bottom edge"); ax.set_ylabel("mm")
    out = pathlib.Path(args.out)
    fig.savefig(out, bbox_inches="tight")
    n = sum(len(s) for s in strokes)
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for s in strokes for a, b in zip(s, s[1:]))
    print(f"wrote {out}  ({len(strokes)} strokes, {n} points, {length:.0f} mm of line, letters {scale:.1f} mm tall)")


def cmd_run(args, ink):
    from borunte_query import JOINTS, WORLD, query
    from borunte_move_test import STATE, add_rcc
    from borunte_guard import require_watch
    require_watch()
    job = load_job()
    c1, c2, side, _, _ = frame(job)
    if not (20 <= side <= 250):
        sys.exit(f"refused: taught box edge is {side:.1f} mm; expected 20 to 250 mm")
    if abs(c2["z"] - c1["z"]) > 5:
        sys.exit(f"refused: the two corners differ in height by {c2['z'] - c1['z']:+.1f} mm; re-teach")
    if not (0 < args.mmps <= 30):
        sys.exit("refused: draw speed must be 0 < mmps <= 30")
    if orient_diff(c1, c2) > 2.0:
        sys.exit(f"refused: tool angle differs by {orient_diff(c1, c2):.1f} deg between the taught corners; re-teach")
    if args.map:
        from borunte_contact import SURFACE
        if not SURFACE.exists():
            sys.exit("refused: --map needs surface_map.json (run borunte_contact.py touchoff first)")
        sm = json.loads(SURFACE.read_text())
        if abs(sm.get("side", side) - side) > 0.5:
            sys.exit("refused: surface_map.json was made for a different box; touch off again")
        job["surface"] = sm["plane"]
        z_corner1 = sm["plane"]["a"]
        print(f"using the touched-off surface (made {sm['time']}): at corner 1 it is "
              f"{z_corner1 - c1['z']:+.2f} mm from the taught height")
        if abs(z_corner1 - c1["z"]) > 3:
            sys.exit("refused: the touched-off surface is more than 3 mm from the taught height")
    strokes, scale = place(args.text, side)
    if args.start_mm > 0:
        strokes = trim_strokes(strokes, args.start_mm)
        print(f"resuming {args.start_mm:.1f} mm along the line: {len(strokes)} strokes left")
    orient = [c1["u"], c1["v"], c1["w"]]
    lift = args.lift
    hover = args.hover if args.hover is not None else lift
    draw_off = -args.press if ink else hover          # height of the drawing moves above the surface
    adjust = ink and args.adjust
    if adjust:
        from borunte_contact import Baseline, ContactEstimator, PROBE
        if not args.baseline or not pathlib.Path(args.baseline).exists():
            sys.exit("refused: --adjust needs --baseline <file> from a dry run made with --baseline-out")
        if not PROBE.exists():
            sys.exit("refused: --adjust needs probe.json (run borunte_contact.py probe first)")
        base = Baseline(json.loads(pathlib.Path(args.baseline).read_text()))
        est = ContactEstimator(json.loads(PROBE.read_text()))
        if not (0 <= args.max_press <= 1.5 and args.press <= args.max_press):
            sys.exit("refused: max-press must be 0 to 1.5 mm and at least --press")

    # targets: (x, y, z, smooth, mm_per_s, contact); contact = pen-down move whose height may be adjusted
    targets = []

    def draw_to(p0, p1, sm):
        n = max(1, math.ceil(math.dist(p0[:2], p1[:2]) / args.piece))
        for i in range(1, n + 1):
            f = i / n
            targets.append((p0[0] + f * (p1[0] - p0[0]), p0[1] + f * (p1[1] - p0[1]),
                            p0[2] + f * (p1[2] - p0[2]) + draw_off, sm if i == n else "9", args.mmps, ink))

    for st_ in strokes:
        p = to_world(job, st_[0][0], st_[0][1])
        targets.append((p[0], p[1], p[2] + lift, "0", args.travel, False))      # travel above the start
        targets.append((p[0], p[1], p[2] + draw_off, "0", args.plunge, ink))    # pen down (or to hover height)
        for (u, v, sharp) in st_[1:]:
            q = to_world(job, u, v)
            draw_to(p, q, "0" if sharp else "9")
            p = q
        targets.append((p[0], p[1], p[2] + lift, "0", args.plunge, False))     # pen up
    p = to_world(job, side / 2, side / 2)
    targets.append((p[0], p[1], p[2] + lift + 20, "0", args.travel, False))  # finish above the box centre

    # safety envelope, including the deepest the adjuster may go
    deepest = args.max_press if adjust else args.press
    surf = [to_world(job, uu, vv)[2] for uu, vv in ((0, 0), (side, 0), (side, side), (0, side))]
    zmin = min(surf) - deepest - 0.01
    zmax = max(surf) + max(lift, hover) + 20.01
    _, _, _, (ux, uy), (vx, vy) = frame(job)
    for (x, y, z, _sm, _sp, contact) in targets:
        du, dv = x - c1["x"], y - c1["y"]
        u, v = du * ux + dv * uy, du * vx + dv * vy
        zc = z - (deepest - args.press) if contact else z
        if not (-3 <= u <= side + 3 and -3 <= v <= side + 3 and zmin <= zc <= zmax):
            sys.exit(f"refused: target ({x:.1f}, {y:.1f}, {zc:.1f}) is outside the taught box envelope")

    # distance along the path from the XY of every target (vertical moves add nothing)
    from borunte_contact import PathTracker, build_baseline
    tracker = PathTracker([(t[0], t[1]) for t in targets])

    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + WORLD + JOINTS, 0)
        print("BEFORE", {k: st[k] for k in STATE}, "W=", [round(float(st[a]), 2) for a in WORLD])
        if st["curMode"] != "7":
            sys.exit(f"refused: controller is in mode {st['curMode']}, need 7 (auto-running)")
        if st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: alarm present, arm moving, or queue not empty")
        if abs(float(st["axis-4"])) < 15:
            sys.exit(f"refused: J5 is {float(st['axis-4']):.1f} deg, too close to the wrist singularity")
        here = [float(st[a]) for a in WORLD]
        if max(abs((a - b + 180) % 360 - 180) for a, b in zip(here[3:], orient)) > 2.0:
            sys.exit(f"refused: tool orientation {here[3:]} differs from the taught one {orient}")
        hop = math.dist(here[:3], targets[0][:3])
        if hop > 150:
            sys.exit(f"refused: the arm is {hop:.0f} mm from the first point; jog it near the box first")

        adj = 0.0          # extra mm of press added by the adjuster (positive = deeper)
        est_f = None       # filtered press estimate, mm

        def move_inst(t):
            x, y, z, sm, _sp, contact = t
            if contact and adjust:
                z = z - adj
            return {"oneshot": "1", "action": "10", "m0": f"{x:.3f}", "m1": f"{y:.3f}", "m2": f"{z:.3f}",
                    "m3": f"{orient[0]:.3f}", "m4": f"{orient[1]:.3f}", "m5": f"{orient[2]:.3f}",
                    "m6": "0", "m7": "0", "ckStatus": "0x3F", "speed": "1.0", "delay": "0.0",
                    "coord": "0", "tool": "0", "smooth": sm}

        def spd(val):
            return {"oneshot": "1", "action": "51", "isUse": "1", "speed": str(int(round(val * 1000)))}

        # the plan as items; moves become instructions only when sent, so their heights can change
        items, cur = [], None
        for t in targets:
            if t[4] != cur:
                items.append(("spd", t[4])); cur = t[4]
            items.append(("mv", t))
        items.append(("off", None))
        qlimit, batch = (3, 1) if adjust else (args.queue, args.batch)
        mode_name = "DRAW" if ink else "DRY RUN"
        where = f"{args.press:.2f} mm into" if ink else f"{hover:.1f} mm above"
        print(f"{mode_name}{' with torque adjust' if adjust else ''}: {len(strokes)} strokes, {len(targets)} moves, "
              f"{len(items)} instructions, letters {scale:.1f} mm tall, pen {where} the surface while drawing")

        import io, contextlib
        from borunte_guard import STATUS
        names = ["isMoving", "RemoteCmdLen", "curAlarm", "world-0", "world-1", "world-2"] + [f"curTorque-{j}" for j in range(6)]
        trips0 = json.loads(STATUS.read_text()).get("trips", 0)
        samples = []
        sent, first, pack, t0 = 0, True, 1, time.time()
        last_print = 0.0
        while True:
            v = query(sock, names, 5000 + pack)
            t = time.time() - t0
            x, y, z = float(v["world-0"]), float(v["world-1"]), float(v["world-2"])
            tq = [float(v[f"curTorque-{j}"]) for j in range(6)]
            sdist, _off = tracker.update(x, y)
            row = {"t": t, "x": x, "y": y, "z": z, "s": sdist, "tq": tq, "adj": adj, "est": None, "q": v["RemoteCmdLen"]}
            if adjust and sdist is not None and samples:
                prev = samples[-1]
                dt = t - prev["t"]
                xy_speed = math.hypot(x - prev["x"], y - prev["y"]) / dt if dt > 0 else 0.0
                b = base.at(sdist)
                in_contact_zone = z < max(surf) + 1.0
                if b is not None and in_contact_zone and xy_speed > max(base.min_speed, 0.4 * args.mmps):
                    e = est.press(tq, b)
                    est_f = e if est_f is None else est_f + 0.25 * (e - est_f)
                    row["est"] = e
            samples.append(row)
            if v["curAlarm"] != "0":
                print("ALARM", v["curAlarm"], "- stopping the stream"); break
            try:
                ws = json.loads(STATUS.read_text())
            except Exception:
                ws = {"trips": trips0, "time": time.time()}
            if ws.get("trips", 0) != trips0:
                print("the torque watch stopped the arm - abandoning this run (the rest of the path is NOT sent)")
                break
            if time.time() - ws.get("time", 0) > 2.0:
                print("the torque watch heartbeat went stale - stopping the stream"); break
            q = int(v["RemoteCmdLen"])
            if sent < len(items) and q < qlimit:
                chunk = items[sent:sent + batch]
                insts = []
                for kind, val in chunk:
                    if kind == "spd":
                        insts.append(spd(val))
                    elif kind == "off":
                        insts.append({"oneshot": "1", "action": "51", "isUse": "0", "speed": "0"})
                    else:
                        if adjust and val[5] and est_f is not None:
                            want = args.target - est_f                     # > 0: pressing too lightly
                            step = max(-args.rate, min(args.rate, args.gain * want))
                            adj = max(-0.5 - args.press, min(args.max_press - args.press, adj + step))
                        insts.append(move_inst(val))
                with contextlib.redirect_stdout(io.StringIO()):
                    rep = add_rcc(sock, insts, pack, empty_list=first)
                if rep.get("cmdReply", [None, None])[-1] != "ok":
                    print("controller did not accept a batch:", rep); break
                sent += len(chunk); first = False; pack += 1
            if t - last_print >= 2.0:
                extra = f" press est {est_f:+.2f} mm, adj {adj:+.2f} mm" if adjust and est_f is not None else ""
                s_txt = "-" if sdist is None else f"{sdist:.1f}"
                print(f"t={t:5.1f}s sent {sent}/{len(items)} queue {q} at X {x:.1f} Y {y:.1f} Z {z:.2f} s {s_txt}{extra}",
                      flush=True)
                last_print = t
            if sent == len(items) and q == 0 and v["isMoving"] == "0" and t > 1.0:
                print(f"finished in {t:.1f} s"); break
            if t > args.timeout:
                print("timeout"); break
            time.sleep(0.004)
        end = query(sock, STATE + WORLD, 9999)
        print("AFTER ", {k: end[k] for k in STATE}, "W=", [round(float(end[a]), 2) for a in WORLD])

    stamp = time.strftime("%Y%m%d-%H%M%S")
    log = HERE / f"write_log_{'draw' if ink else 'dry'}_{stamp}.json"
    log.write_text(json.dumps({"args": vars(args), "samples": samples}))
    rate = len(samples) / max(samples[-1]["t"], 1e-6) if samples else 0
    print(f"{len(samples)} samples ({rate:.0f} Hz) logged to {log.name}")
    if not ink and args.baseline_out:
        bl = build_baseline(samples)
        pathlib.Path(args.baseline_out).write_text(json.dumps(bl))
        print(f"baseline: {len(bl['bins'])} bins over {tracker.length:.0f} mm of path -> {args.baseline_out}")
    if adjust:
        ests = [r["est"] for r in samples if r["est"] is not None]
        if ests:
            print(f"press estimate while drawing: median {statistics.median(ests):+.2f} mm, "
                  f"range {min(ests):+.2f} to {max(ests):+.2f}; final adjustment {adj:+.2f} mm")

def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("teach"); t.add_argument("n", type=int, choices=[1, 2]); t.add_argument("host"); t.add_argument("--port", type=int, default=9760)
    p = sub.add_parser("preview"); p.add_argument("--text", required=True); p.add_argument("--side", type=float, default=90.0)
    p.add_argument("--out", default=str(HERE / "write_preview.png"))
    for name in ("dry", "draw"):
        r = sub.add_parser(name); r.add_argument("host"); r.add_argument("--port", type=int, default=9760)
        r.add_argument("--text", required=True)
        r.add_argument("--mmps", type=float, default=15.0, help="drawing speed")
        r.add_argument("--travel", type=float, default=25.0, help="speed between strokes")
        r.add_argument("--plunge", type=float, default=5.0, help="pen down / up speed")
        r.add_argument("--lift", type=float, default=8.0, help="mm above the surface between strokes")
        r.add_argument("--press", type=float, default=0.5, help="mm below the taught surface while drawing")
        r.add_argument("--queue", type=int, default=6, help="keep fewer than this many instructions queued")
        r.add_argument("--batch", type=int, default=4)
        r.add_argument("--timeout", type=float, default=240.0)
        r.add_argument("--start-mm", dest="start_mm", type=float, default=0.0,
                       help="skip this many mm of line (to finish an interrupted drawing)")
        r.add_argument("--piece", type=float, default=2.0, help="split drawing moves into pieces this long, mm")
        r.add_argument("--map", action="store_true", help="use the touched-off surface (surface_map.json) for heights")
        r.add_argument("--hover", type=float, default=None, help="dry run: drawing height above the surface (default --lift)")
        r.add_argument("--baseline-out", dest="baseline_out", help="dry run: save the free-air torque baseline here")
        r.add_argument("--baseline", help="draw --adjust: baseline file from a dry run")
        r.add_argument("--adjust", action="store_true", help="draw: adjust pen height live from torque")
        r.add_argument("--target", type=float, default=0.3, help="adjust: wanted press, mm past first contact")
        r.add_argument("--gain", type=float, default=0.3, help="adjust: mm of height change per mm of press error")
        r.add_argument("--rate", type=float, default=0.1, help="adjust: largest height change per piece, mm")
        r.add_argument("--max-press", dest="max_press", type=float, default=1.0,
                       help="adjust: never deeper than this below the taught surface, mm")
    args = ap.parse_args()
    if args.cmd == "teach":
        cmd_teach(args)
    elif args.cmd == "preview":
        cmd_preview(args)
    else:
        if not (0 <= args.press <= 2 and 3 <= args.lift <= 20):
            sys.exit("refused: press must be 0 to 2 mm and lift 3 to 20 mm")
        cmd_run(args, ink=(args.cmd == "draw"))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
