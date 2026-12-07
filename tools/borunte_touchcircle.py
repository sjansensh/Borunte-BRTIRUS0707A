"""Find the table at N points around a circle with the bare flange: travel fast, come down fast
to a few mm above where the table is expected, then a short slow torque touch.

THIS SCRIPT MOVES THE ARM FAST AND INTO CONTACT. Everyone outside the arm's reach; someone
at the emergency stop.

    python borunte_touchcircle.py <ip> --cx -137 --cy -444 --r 60 --n 10 --first-z 60

Point 1: from --first-z, a long slow touch (it does not know the height yet). Later points:
up to the clearance height, across at --travel mm/s, down at --travel to --gap mm above the
predicted contact (last contact, or a plane through the contacts once there are three), then
a slow touch (--touch mm/s, free air learned in the first fraction of a mm). After each
contact the script stops the arm (actionStop), restarts the program from the PC and goes on.
It stops on any alarm, on a torque-watch trip (no automatic restart after those), and if no
contact is found within --max mm of the predicted height.

Results: contact heights, a plane fit with residuals, and a log in touchcircle_<time>.json.
"""
import argparse
import json
import math
import socket
import sys
import time
import types

from borunte_contact import fit_plane
from borunte_guard import STATUS, require_watch
from borunte_impact import EXPECT, CONTACT_LIMITS, expect_contact, move_to, restart, touch, wait_still
from borunte_move_test import STATE
from borunte_query import JOINTS, WORLD, query


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host"); ap.add_argument("--port", type=int, default=9760)
    ap.add_argument("--cx", type=float, required=True); ap.add_argument("--cy", type=float, required=True)
    ap.add_argument("--r", type=float, default=60.0); ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--first-z", dest="first_z", type=float, required=True, help="flange Z to start point 1 from")
    ap.add_argument("--first-max", dest="first_max", type=float, default=80.0)
    ap.add_argument("--clear", type=float, default=15.0, help="mm above the highest contact for travel")
    ap.add_argument("--travel", type=float, default=200.0, help="mm/s between points and down to the gap")
    ap.add_argument("--gap", type=float, default=2.5, help="mm above the predicted contact to start touching")
    ap.add_argument("--touch", type=float, default=1.0, help="nominal touch speed, mm/s")
    ap.add_argument("--max", type=float, default=6.0, help="mm past the gap start to give up")
    args = ap.parse_args()
    if not (20 <= args.r <= 120 and 3 <= args.n <= 20 and args.travel <= 250 and args.touch <= 1.5
            and 1.5 <= args.gap <= 10 and 5 <= args.clear <= 50):
        sys.exit("refused: r 20-120, n 3-20, travel <= 250, touch <= 1.5, gap 1.5-10, clear 5-50")
    require_watch()
    # touch() settings: short free-air learning for the gap touches, longer for the first
    first = types.SimpleNamespace(max=args.first_max, skip=1.5, learn_s=1.5, k=5.0, floor=150.0, onset=100.0)
    later = types.SimpleNamespace(max=args.gap + args.max, skip=0.6, learn_s=0.9, k=5.0, floor=150.0, onset=100.0)

    pts = [(args.cx + args.r * math.cos(2 * math.pi * k / args.n), args.cy + args.r * math.sin(2 * math.pi * k / args.n))
           for k in range(args.n)]
    found, log = [], {"args": vars(args), "points": []}
    out = f"touchcircle_{time.strftime('%Y%m%d-%H%M%S')}.json"
    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + WORLD + JOINTS, 0)
        if st["curMode"] != "7" or st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: need mode 7, no alarm, not moving, empty queue")
        if abs(float(st["axis-4"])) < 15:
            sys.exit("refused: J5 too close to the wrist singularity")
        here = [float(st[a]) for a in WORLD]
        orient = here[3:]
        trips0 = json.loads(STATUS.read_text()).get("trips", 0)
        travel_z = max(here[2], args.first_z)
        expect_contact(120, CONTACT_LIMITS)
        move_to(sock, [here[0], here[1], travel_z, *orient], 30)
        t_start = time.time()
        for k, (x, y) in enumerate(pts, start=1):
            expect_contact(90, CONTACT_LIMITS)
            if found:
                if len(found) >= 3:
                    pl = fit_plane([(px, py, pz) for px, py, pz in found])
                    zp = pl["a"] + pl["b"] * x + pl["c"] * y
                else:
                    zp = found[-1][2]
                travel_z = max(p[2] for p in found) + args.clear
                move_to(sock, [x, y, travel_z, *orient], args.travel)          # across, high
                start = [x, y, zp + args.gap, *orient]
                move_to(sock, start, args.travel)                              # down fast to the gap
                cfg, speed = later, args.touch
            else:
                move_to(sock, [x, y, travel_z, *orient], 30)
                start = [x, y, args.first_z, *orient]
                move_to(sock, start, 20)
                cfg, speed, zp = first, args.touch, None
            t0 = time.time()
            r = touch(sock, start, speed, cfg)
            dt = time.time() - t0
            entry = {"n": k, "x": x, "y": y, "predicted": zp, "speed": speed, "trip": r["trip"],
                     "z_end": r.get("z_end"), "peak": r.get("peak"), "alarm": r["alarm"], "touch_s": dt,
                     "base": r.get("base"), "levels": r.get("levels"), "samples": r.get("samples")}
            log["points"].append(entry)
            with open(out, "w") as f:
                json.dump(log, f)
            if not r["trip"]:
                print(f"point {k}: NO CONTACT within {cfg.max:.1f} mm of Z {start[2]:.2f} - stopping"); break
            z = r["trip"]["z"]
            found.append((x, y, z))
            pk = max(r["peak"])
            pred = f"predicted {zp:.2f}, off by {z - zp:+.2f}" if zp is not None else "first point"
            print(f"point {k}: contact Z {z:.2f} ({pred}); touch took {dt:.1f} s; peak load {pk:.0f} "
                  f"({100 * pk / 2580:.0f}% of rated) on J{1 + r['peak'].index(pk)}", flush=True)
            if r["alarm"] != "0":
                print("alarm - stopping"); break
            wait_still(sock)
            try:
                trips = json.loads(STATUS.read_text()).get("trips", trips0)
            except Exception:
                trips = trips0
            if trips != trips0:
                print("the torque watch tripped - stopping (a person restarts after a watch trip)"); break
            if not restart(sock):
                break
            move_to(sock, [x, y, z + args.clear, *orient], args.travel)       # lift clear
        total = time.time() - t_start
        if query(sock, STATE, 98)["curMode"] == "7" and found:
            move_to(sock, [args.cx, args.cy, max(p[2] for p in found) + 40, *orient], 30)
        EXPECT.unlink(missing_ok=True)
        end = query(sock, STATE + WORLD, 99)
        print("AFTER ", {k2: end[k2] for k2 in STATE}, "W=", [round(float(end[a]), 2) for a in WORLD])
    if len(found) >= 3:
        pl = fit_plane(found)
        res = pl["residuals"]
        tilt_x, tilt_y = pl["b"] * 1000, pl["c"] * 1000
        print(f"{len(found)} contacts in {total:.0f} s ({total / len(found):.1f} s per point). Plane: slope "
              f"{tilt_x:+.2f} mm/m along X, {tilt_y:+.2f} mm/m along Y; residuals "
              + " ".join(f"{e:+.2f}" for e in res) + f"  (largest {max(abs(e) for e in res):.2f} mm)")
        log["plane"] = pl
        with open(out, "w") as f:
            json.dump(log, f)
    print(f"logged to {out}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
