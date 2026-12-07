"""Test the arc instruction (AddRCC action 17, "posture curve") in the air.

THIS SCRIPT MOVES THE ARM, UP TO 250 mm/s. Everyone outside the arm's reach; someone at
the emergency stop.

    python borunte_arc_test.py <ip> --cx -137 --cy -444 --r 50 --z 150 --speeds 30,60,120,250

The manual gives action 17 a pose in m0..m7 and a "curve end position" in m0_p..m7_p and
says nothing more. Taken here as: from the current position, through m (middle point) to
m_p (end). All three points lie on the same circle, so whichever way the controller reads
them, the path stays on that circle (it could only go round the other way).

1. A half circle at 10 mm/s as ONE instruction: checks the reading of the fields.
2. A full circle as TWO instructions (two half circles, the first blended into the second)
   at each speed in --speeds: measures speed, roundness, and any slowdown at the join.
Stops on any alarm, watch trip, program stop, or a path more than 3 mm off the circle.
Log: arc_test_<time>.json.
"""
import argparse
import json
import math
import socket
import statistics
import sys
import time

from borunte_guard import STATUS, require_watch
from borunte_impact import command, move_to
from borunte_move_test import STATE
from borunte_query import JOINTS, WORLD, query
from borunte_touch import line_inst, quiet_rcc, speed_inst

NAMES = ["isMoving", "RemoteCmdLen", "curAlarm", "curMode", "world-0", "world-1", "world-2", "axis-4",
         "world-3", "world-4", "world-5"] + [f"axis-{i}" for i in range(6)]


def arc_inst(mid, end, orient, sm="0"):
    m = {"oneshot": "1", "action": "17"}
    for i, v in enumerate(list(mid) + list(orient)):
        m[f"m{i}"] = f"{v:.3f}"
    m.update({"m6": "0", "m7": "0"})
    for i, v in enumerate(list(end) + list(orient)):
        m[f"m{i}_p"] = f"{v:.3f}"
    m.update({"m6_p": "0", "m7_p": "0", "ckStatus": "0x3F", "speed": "1.0", "delay": "0.0",
              "coord": "0", "tool": "0", "smooth": sm})
    return m


def run(sock, insts, cx, cy, r, trips0, args_leadin=0.0):
    rep = quiet_rcc(sock, insts, 1, True)
    reply = rep.get("cmdReply")
    rows, t0, started, stop = [], time.time(), False, None
    while True:
        v = query(sock, NAMES, 2000 + len(rows))
        t = time.time() - t0
        x, y, z = float(v["world-0"]), float(v["world-1"]), float(v["world-2"])
        rows.append((t, x, y, z, v["isMoving"] == "1", float(v["world-3"]), float(v["world-4"]), float(v["world-5"]),
                     [float(v[f"axis-{i}"]) for i in range(6)]))
        if v["curAlarm"] != "0":
            quiet_rcc(sock, [], 909, True)     # an alarm keeps the queue; clearing the alarm would run it
            stop = f"alarm {v['curAlarm']} (queue emptied)"; break
        try:
            ws = json.loads(STATUS.read_text())
        except Exception:
            ws = {"trips": trips0}
        if ws.get("trips", 0) != trips0:
            stop = "torque watch tripped"; break
        if v["curMode"] != "7":
            stop = f"program stopped (mode {v['curMode']})"; break
        if abs(float(v["axis-4"])) < 10:
            command(sock, "actionStop", 901); quiet_rcc(sock, [], 902, True); stop = "J5 near the singularity"; break
        off = abs(math.hypot(x - cx, y - cy) - r)
        if started and off > 3.0 + (args_leadin if math.hypot(x - cx, y - cy) < r else 0.0):
            command(sock, "actionStop", 903); quiet_rcc(sock, [], 904, True)
            stop = f"path {off:.1f} mm off the circle"; break
        started = started or v["isMoving"] == "1"
        if started and v["isMoving"] == "0" and v["RemoteCmdLen"] == "0":
            break
        if not started and t > 3:
            stop = f"never started (reply {reply})"; break
        if t > 120:
            command(sock, "actionStop", 905); stop = "timeout"; break
        time.sleep(0.002)
    mv = [rw for rw in rows if rw[4]]
    res = {"reply": reply, "stop": stop, "rows": rows}
    if len(mv) > 10:
        rad = [math.hypot(rw[1] - cx, rw[2] - cy) - r for rw in mv]
        sp = []
        for a, b in zip(mv[::3], mv[3::3]):
            if b[0] > a[0]:
                sp.append(math.hypot(b[1] - a[1], b[2] - a[2]) / (b[0] - a[0]))
        ang = [math.degrees(math.atan2(rw[2] - cy, rw[1] - cx)) for rw in mv]
        swept = sum(((b - a + 180) % 360 - 180) for a, b in zip(ang, ang[1:]))
        mid_sp = [s for s, rw in zip(sp, mv[::3]) if abs(((math.degrees(math.atan2(rw[2] - cy, rw[1] - cx)) - 180) + 180) % 360 - 180) < 15]
        res.update({"duration": mv[-1][0] - mv[0][0], "rad_max": max(abs(e) for e in rad),
                    "rad_rms": math.sqrt(statistics.mean(e * e for e in rad)), "swept_deg": swept,
                    "speed_p90": sorted(sp)[int(0.9 * (len(sp) - 1))] if sp else 0.0,
                    "speed_near_180": min(mid_sp) if mid_sp else None,
                    "z_range": max(rw[3] for rw in mv) - min(rw[3] for rw in mv),
                    "end": rows[-1][1:4], "uvw0": mv[0][5:8], "uvw1": mv[-1][5:8],
                    "j0": mv[0][8], "j1": mv[-1][8]})
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host"); ap.add_argument("--port", type=int, default=9760)
    ap.add_argument("--cx", type=float, required=True); ap.add_argument("--cy", type=float, required=True)
    ap.add_argument("--r", type=float, default=50.0); ap.add_argument("--z", type=float, default=150.0)
    ap.add_argument("--speeds", default="30,60,120,250")
    ap.add_argument("--order", choices=["mid_end", "end_mid"], default="mid_end",
                    help="mid_end: m = middle point, m_p = end; end_mid: the other way round")
    ap.add_argument("--half-only", dest="half_only", action="store_true")
    ap.add_argument("--arcs", type=int, default=2, help="arcs per full circle (each 360/arcs degrees)")
    ap.add_argument("--repeat", type=int, default=1, help="run each speed this many times")
    ap.add_argument("--no-half", dest="no_half", action="store_true")
    ap.add_argument("--leadin", type=float, default=0.0,
                    help="mm: start this far inside the circle and run a straight lead-in to it in the same batch")
    args = ap.parse_args()
    speeds = [float(s) for s in args.speeds.split(",")]
    if not (20 <= args.r <= 80 and 80 <= args.z <= 300 and max(speeds) <= 250):
        sys.exit("refused: r 20-80 mm, z 80-300, speeds <= 250 mm/s")
    require_watch()
    cx, cy, r, z = args.cx, args.cy, args.r, args.z
    P = lambda deg: (cx + r * math.cos(math.radians(deg)), cy + r * math.sin(math.radians(deg)), z)
    log = {"args": vars(args), "runs": []}
    out = f"arc_test_{time.strftime('%Y%m%d-%H%M%S')}.json"
    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + WORLD + JOINTS, 0)
        if st["curMode"] != "7" or st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: need mode 7, no alarm, not moving, empty queue")
        here = [float(st[a]) for a in WORLD]
        orient = here[3:]
        trips0 = json.loads(STATUS.read_text()).get("trips", 0)
        if here[2] < z - 1:
            move_to(sock, [here[0], here[1], z, *orient], 20)
        start = P(0) if not args.leadin else (cx + r - args.leadin, cy, z)
        move_to(sock, [*start, *orient], 30)
        A = (lambda m, e, sm: (m, e, sm)) if args.order == "mid_end" else (lambda m, e, sm: (e, m, sm))
        tests = [] if args.no_half else [("half circle, one instruction", 10.0, [A(P(90), P(180), "0")])]
        step = 360.0 / args.arcs
        circle = [A(P(step * k + step / 2), P(step * (k + 1)), "9" if k < args.arcs - 1 else "0") for k in range(args.arcs)]
        tests += [] if args.half_only else [(f"full circle, {args.arcs} arcs", v, circle)
                                            for v in speeds for _ in range(args.repeat)]
        for name, v, arcs in tests:
            here = [float(a) for a in query(sock, ["world-0", "world-1", "world-2"], 5).values()]
            if math.dist(here, start) > 1.0:
                move_to(sock, [*start, *orient], 30)
            lead = [line_inst([*P(0), *orient], "9")] if args.leadin else []
            insts = [speed_inst(v)] + lead + [arc_inst(m[:3], e[:3], orient, sm) for m, e, sm in arcs] + [speed_inst(v, False)]
            res = run(sock, insts, cx, cy, r, trips0, args.leadin)
            log["runs"].append({"name": name, "speed": v, **res})
            with open(out, "w") as f:
                json.dump(log, f)
            if "duration" in res:
                j = res["speed_near_180"]
                print(f"{name} at {v:.0f} mm/s: reply {res['reply']}; swept {res['swept_deg']:+.0f} deg in {res['duration']:.2f} s; "
                      f"top speed {res['speed_p90']:.1f} mm/s; off the circle max {res['rad_max']:.2f} mm, rms {res['rad_rms']:.2f}; "
                      f"Z wander {res['z_range']:.2f} mm; ended at X {res['end'][0]:.2f} Y {res['end'][1]:.2f}"
                      + (f"; slowest near the join {j:.1f} mm/s" if j is not None and len(arcs) > 1 else ""), flush=True)
                print("  tool angles U V W: start " + " ".join(f"{a:.2f}" for a in res["uvw0"]) + "  end "
                      + " ".join(f"{a:.2f}" for a in res["uvw1"]) + ";  joints start " + " ".join(f"{a:.1f}" for a in res["j0"])
                      + "  end " + " ".join(f"{a:.1f}" for a in res["j1"]), flush=True)
            else:
                print(f"{name} at {v:.0f} mm/s: reply {res['reply']}; no motion measured", flush=True)
            if res["stop"]:
                print(f"  STOPPED: {res['stop']}"); break
            time.sleep(0.5)
        end = query(sock, STATE + WORLD + JOINTS, 99)
        print("AFTER ", {k: end[k] for k in STATE}, "W=", [round(float(end[a]), 2) for a in WORLD])
    print(f"logged to {out}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
