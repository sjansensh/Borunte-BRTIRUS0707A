"""Free-air torque sweep: trace a circle and a square in the air at a range of speeds and log
every joint's angle and torque, to learn what the joints read when nothing is touching.

THIS SCRIPT MOVES THE ARM, UP TO 250 mm/s. Everyone must stay outside the arm's full reach;
someone must be at the emergency stop.

    python borunte_sweep.py <ip> --radius 464 [--z 150] [--speeds 10,250,10] [--shapes circle,square]

The location is a point at --radius mm from the base, at the azimuth the arm is at now, at
height --z (flange). The circle (radius --circle-r) and the square (side --square) lie in the
horizontal plane around it; the tool keeps its current orientation. Speeds run slowest first.
Corners of the square are exact stops (smooth 0), the circle is blended (smooth 9).

Stops the whole sweep on any alarm, on a torque-watch trip (it never restarts after one: that
could have been a person), if |J5| drops below 10 degrees, or if the program stops.
Every sample goes to sweep_<location>_<time>.json.
"""
import argparse
import json
import math
import socket
import sys
import time

from borunte_guard import STATUS, require_watch
from borunte_impact import EXPECT, command, expect_contact, move_to

# The watch stays armed during the sweep, with limits about twice the normal ones: a free-air data run
# with everyone clear, whose purpose is to find out what the limits should be.
SWEEP_LIMITS = {"rest": 260.0, "steady": 600.0, "transient": 2800.0}
from borunte_move_test import STATE
from borunte_query import JOINTS, WORLD, query
from borunte_touch import line_inst, quiet_rcc, speed_inst

NAMES = ["isMoving", "RemoteCmdLen", "curAlarm", "curMode"] + WORLD[:3] + JOINTS + [f"curTorque-{j}" for j in range(6)]


def shape_points(kind, cx, cy, args):
    if kind == "circle":
        n = args.circle_segments
        return [(cx + args.circle_r * math.cos(2 * math.pi * k / n), cy + args.circle_r * math.sin(2 * math.pi * k / n),
                 "9" if 0 < k < n else "0") for k in range(n + 1)]
    h = args.square / 2
    corners = [(cx - h, cy - h), (cx + h, cy - h), (cx + h, cy + h), (cx - h, cy + h), (cx - h, cy - h)]
    return [(x, y, "0") for x, y in corners]


def run_path(sock, pts, z, orient, mmps, trips0, label):
    first = pts[0]
    insts = [speed_inst(min(mmps, 50.0)), line_inst([first[0], first[1], z, *orient], "0"), speed_inst(mmps)]
    insts += [line_inst([x, y, z, *orient], sm) for x, y, sm in pts[1:]]
    insts.append(speed_inst(mmps, False))
    sent, first_batch, pack = 0, True, 1
    rows, t0, started, minj5 = [], time.time(), False, 999.0
    stop = None
    while True:
        vals = query(sock, NAMES, 3000 + len(rows))
        t = time.time() - t0
        rows.append([round(t, 4)] + [float(vals[k]) for k in NAMES[4:]] + [vals["isMoving"] == "1"])
        j5 = abs(float(vals["axis-4"]))
        minj5 = min(minj5, j5)
        if vals["curAlarm"] != "0":
            quiet_rcc(sock, [], 909, True)     # an alarm keeps the queue; clearing the alarm would run it
            stop = f"alarm {vals['curAlarm']} (queue emptied)"; break
        try:
            ws = json.loads(STATUS.read_text())
        except Exception:
            ws = {"trips": trips0, "time": time.time()}
        if ws.get("trips", 0) != trips0:
            stop = "torque watch tripped"; break
        if time.time() - ws.get("time", 0) > 2.0:
            command(sock, "actionStop", 901); stop = "watch heartbeat stale"; break
        if vals["curMode"] != "7":
            stop = f"program stopped (mode {vals['curMode']})"; break
        if j5 < 10:
            command(sock, "actionStop", 902); quiet_rcc(sock, [], 903, True)
            stop = f"J5 reached {j5:.1f} deg (wrist singularity)"; break
        q = int(vals["RemoteCmdLen"])
        if sent < len(insts) and q < 6:
            quiet_rcc(sock, insts[sent:sent + 4], pack, first_batch)
            sent = min(len(insts), sent + 4); first_batch = False; pack += 1
        started = started or vals["isMoving"] == "1"
        if sent == len(insts) and q == 0 and vals["isMoving"] == "0" and t > 0.5:
            break
        if t > 600:
            command(sock, "actionStop", 904); stop = "timeout"; break
        time.sleep(0.002)
    return rows, stop, minj5


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host"); ap.add_argument("--port", type=int, default=9760)
    ap.add_argument("--radius", type=float, required=True, help="distance of the location from the base axis, mm")
    ap.add_argument("--z", type=float, default=150.0)
    ap.add_argument("--name", default=None)
    ap.add_argument("--azimuth", type=float, default=None, help="degrees; default: where the arm points now")
    ap.add_argument("--speeds", default="10,250,10", help="min,max,count (geometric steps), mm/s")
    ap.add_argument("--shapes", default="circle,square")
    ap.add_argument("--circle-r", dest="circle_r", type=float, default=50.0)
    ap.add_argument("--square", type=float, default=100.0)
    ap.add_argument("--circle-segments", dest="circle_segments", type=int, default=72,
                    help="pieces per circle; the controller runs about 7 pieces a second, which caps the speed")
    args = ap.parse_args()
    lo, hi, n = args.speeds.split(",")
    lo, hi, n = float(lo), float(hi), int(n)
    if not (0 < lo < hi <= 250 and 2 <= n <= 20):
        sys.exit("refused: speeds must be 0 < min < max <= 250 mm/s, 2 to 20 steps")
    if not (200 <= args.radius <= 620 and 80 <= args.z <= 400 and args.circle_r <= 80 and args.square <= 160):
        sys.exit("refused: radius 200-620 mm, z 80-400, circle radius <= 80, square <= 160")
    speeds = [round(lo * (hi / lo) ** (k / (n - 1)), 1) for k in range(n)]
    require_watch()
    name = args.name or f"r{int(args.radius)}"
    log = {"args": vars(args), "speeds": speeds, "columns": ["t", "x", "y", "z"] + [f"J{i}" for i in range(1, 7)]
           + [f"T{i}" for i in range(1, 7)] + ["moving"], "runs": []}
    out = f"sweep_{name}_{time.strftime('%Y%m%d-%H%M%S')}.json"
    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + WORLD + JOINTS, 0)
        if st["curMode"] != "7" or st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: need mode 7, no alarm, not moving, empty queue (after a watch trip a person restarts it)")
        here = [float(st[a]) for a in WORLD]
        orient = here[3:]
        az = math.atan2(here[1], here[0]) if args.azimuth is None else math.radians(args.azimuth)
        cx, cy = args.radius * math.cos(az), args.radius * math.sin(az)
        print(f"location {name}: centre X {cx:.1f} Y {cy:.1f} Z {args.z:.0f} (azimuth {math.degrees(az):.1f} deg); "
              f"speeds {speeds} mm/s; orientation kept at {[round(o, 1) for o in orient]}", flush=True)
        expect_contact(120, SWEEP_LIMITS)
        if here[2] < args.z - 1:
            move_to(sock, [here[0], here[1], args.z, *orient], 20)            # straight up first
        move_to(sock, [cx, cy, args.z, *orient], 30)                         # then across at height
        trips0 = json.loads(STATUS.read_text()).get("trips", 0)
        stopped = None
        for kind in args.shapes.split(","):
            pts = shape_points(kind, cx, cy, args)
            for v in speeds:
                length = sum(math.dist(a[:2], b[:2]) for a, b in zip(pts, pts[1:]))
                expect_contact(length / v + 60, SWEEP_LIMITS)
                rows, stop, minj5 = run_path(sock, pts, args.z, orient, v, trips0, f"{kind}@{v}")
                moving = [r for r in rows if r[-1]]
                dur = (moving[-1][0] - moving[0][0]) if len(moving) > 1 else 0.0
                peaks = [max(abs(r[10 + j]) for r in rows) for j in range(6)]
                sp = []
                for a, b in zip(rows[::3], rows[3::3]):
                    if a[-1] and b[-1] and b[0] > a[0]:
                        sp.append(math.hypot(b[1] - a[1], b[2] - a[2]) / (b[0] - a[0]))
                sp.sort()
                cruise = sp[int(0.9 * (len(sp) - 1))] if sp else 0.0
                log["runs"].append({"shape": kind, "speed": v, "stop": stop, "min_j5": minj5, "rows": rows})
                print(f"  {kind:6s} {v:6.1f} mm/s (top measured {cruise:6.1f}): {len(rows):5d} samples, moving {dur:5.1f} s, "
                      f"min |J5| {minj5:5.1f}; "
                      f"peak torque " + " ".join(f"J{j + 1} {peaks[j]:.0f}" for j in range(6))
                      + (f"   STOPPED: {stop}" if stop else ""), flush=True)
                with open(out, "w") as f:
                    json.dump(log, f)
                if stop:
                    stopped = stop
                    break
                time.sleep(0.8)
            if stopped:
                break
        EXPECT.unlink(missing_ok=True)
        end = query(sock, STATE + WORLD + JOINTS, 999)
        print("AFTER ", {k: end[k] for k in STATE}, "W=", [round(float(end[a]), 2) for a in WORLD],
              "J=", [round(float(end[a]), 1) for a in JOINTS])
    print(f"logged to {out}" + (f"; sweep stopped early: {stopped}" if stopped else "; sweep complete"))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
