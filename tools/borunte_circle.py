"""Draw a circle on the table with the pen, near the taught box, holding the taught pen angle.

THIS SCRIPT MOVES THE ARM. Someone must be at the emergency stop.

    python borunte_circle.py <ip> --cx -144.3 --cy -467.8 --r 25.4 [--cw] [--press 0.2]

Height: the taught surface of corner 1 in write_job.json (flat-table assumption).
Travel happens --travel-z mm above the table; the circle is drawn in --segments pieces,
blended, starting at the point of the circle nearest the robot base.
Refuses if the centre is more than 250 mm from the taught corner, the radius is over 60 mm,
or the watch is not running. Abandons the run if the watch trips.
"""
import argparse
import contextlib
import io
import json
import math
import socket
import sys
import time

import borunte_write as w
from borunte_guard import STATUS, require_watch
from borunte_move_test import STATE, add_rcc
from borunte_query import JOINTS, WORLD, query


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host"); ap.add_argument("--port", type=int, default=9760)
    ap.add_argument("--cx", type=float, required=True); ap.add_argument("--cy", type=float, required=True)
    ap.add_argument("--r", type=float, default=25.4)
    ap.add_argument("--cw", action="store_true", help="clockwise seen from above (default counter-clockwise)")
    ap.add_argument("--press", type=float, default=0.2, help="mm below the taught surface while drawing")
    ap.add_argument("--travel-z", dest="travel_z", type=float, default=40.0)
    ap.add_argument("--mmps", type=float, default=15.0); ap.add_argument("--segments", type=int, default=72)
    args = ap.parse_args()
    require_watch()
    job = w.load_job()
    c1 = job["corner1"]
    zt = c1["z"]
    orient = [c1["u"], c1["v"], c1["w"]]
    if math.dist((args.cx, args.cy), (c1["x"], c1["y"])) > 250 or not (2 <= args.r <= 60):
        sys.exit("refused: centre more than 250 mm from the taught corner, or radius outside 2-60 mm")
    if not (0 <= args.press <= 1.0 and 10 <= args.travel_z <= 80 and 0 < args.mmps <= 20):
        sys.exit("refused: press 0-1 mm, travel 10-80 mm above, speed <= 20 mm/s")
    # start at the point nearest the base, then go round
    a0 = math.atan2(-args.cy, -args.cx)
    sgn = -1.0 if args.cw else 1.0
    pts = [(args.cx + args.r * math.cos(a0 + sgn * 2 * math.pi * k / args.segments),
            args.cy + args.r * math.sin(a0 + sgn * 2 * math.pi * k / args.segments)) for k in range(args.segments + 1)]
    zd = zt - args.press

    def mv(x, y, z, sm="0"):
        return {"oneshot": "1", "action": "10", "m0": f"{x:.3f}", "m1": f"{y:.3f}", "m2": f"{z:.3f}",
                "m3": f"{orient[0]:.3f}", "m4": f"{orient[1]:.3f}", "m5": f"{orient[2]:.3f}",
                "m6": "0", "m7": "0", "ckStatus": "0x3F", "speed": "1.0", "delay": "0.0",
                "coord": "0", "tool": "0", "smooth": sm}

    def spd(v):
        return {"oneshot": "1", "action": "51", "isUse": "1", "speed": str(int(v * 1000))}

    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + WORLD + JOINTS, 0)
        here = [float(st[a]) for a in WORLD]
        print("BEFORE", {k: st[k] for k in STATE}, "W=", [round(h, 2) for h in here])
        if st["curMode"] != "7" or st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: need mode 7, no alarm, not moving, empty queue")
        if max(abs((a - b + 180) % 360 - 180) for a, b in zip(here[3:], orient)) > 2.0:
            sys.exit("refused: tool orientation differs from the taught one")
        if abs(float(st["axis-4"])) < 15:
            sys.exit("refused: J5 too close to the wrist singularity")
        sx, sy = pts[0]
        insts = [spd(20), mv(here[0], here[1], max(here[2], zt + args.travel_z)),   # straight up first
                 mv(sx, sy, zt + args.travel_z), spd(10), mv(sx, sy, zt + 5), spd(3), mv(sx, sy, zd), spd(args.mmps)]
        insts += [mv(x, y, zd, "9" if k < len(pts) - 1 else "0") for k, (x, y) in enumerate(pts[1:], start=1)]
        insts += [spd(5), mv(pts[-1][0], pts[-1][1], zt + 10), spd(20), mv(pts[-1][0], pts[-1][1], zt + args.travel_z),
                  {"oneshot": "1", "action": "51", "isUse": "0", "speed": "0"}]
        print(f"circle centre X {args.cx:.1f} Y {args.cy:.1f}, radius {args.r:.1f} mm, "
              f"{'clockwise' if args.cw else 'counter-clockwise'}, pen {args.press:.2f} mm below the taught height, "
              f"{len(insts)} instructions")
        trips0 = json.loads(STATUS.read_text()).get("trips", 0)
        sent, first, pack, t0, minj5, last = 0, True, 1, time.time(), 999.0, 0.0
        while True:
            v = query(sock, ["isMoving", "RemoteCmdLen", "curAlarm", "world-0", "world-1", "world-2", "axis-4"], 100 + pack)
            minj5 = min(minj5, abs(float(v["axis-4"])))
            if v["curAlarm"] != "0":
                print("ALARM", v["curAlarm"]); break
            try:
                ws = json.loads(STATUS.read_text())
            except Exception:
                ws = {"trips": trips0, "time": time.time()}
            if ws.get("trips", 0) != trips0:
                print("the torque watch stopped the arm - abandoning the circle"); break
            if time.time() - ws.get("time", 0) > 2.0:
                print("the torque watch heartbeat went stale - stopping"); break
            q = int(v["RemoteCmdLen"])
            if sent < len(insts) and q < 6:
                with contextlib.redirect_stdout(io.StringIO()):
                    rep = add_rcc(sock, insts[sent:sent + 4], pack, empty_list=first)
                if rep.get("cmdReply", [None, None])[-1] != "ok":
                    print("controller refused:", rep); break
                sent = min(len(insts), sent + 4); first = False; pack += 1
            t = time.time() - t0
            if t - last > 3:
                print(f"t={t:5.1f}s sent {sent}/{len(insts)} at X {float(v['world-0']):.1f} Y {float(v['world-1']):.1f} "
                      f"Z {float(v['world-2']):.1f}", flush=True)
                last = t
            if sent == len(insts) and q == 0 and v["isMoving"] == "0" and t > 1.0:
                print(f"finished in {t:.1f} s"); break
            if t > 180:
                print("timeout"); break
            time.sleep(0.01)
        end = query(sock, STATE + WORLD + JOINTS, 999)
        print("AFTER ", {k: end[k] for k in STATE}, "W=", [round(float(end[a]), 2) for a in WORLD],
              "J=", [round(float(end[a]), 2) for a in JOINTS])
        print(f"smallest |J5| during the run: {minj5:.1f} deg")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
