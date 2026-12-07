"""Straight-line positioning and a torque-feedback touch-down.

THIS SCRIPT MOVES THE ARM. Someone must be at the emergency stop.

    lin   <ip> --x --y --z [--mmps]     straight line of the flange to absolute world X/Y/Z
                                        (any omitted axis holds), orientation unchanged
    touch <ip> [--mmps 4] [--max 300]   descend straight down, feeling for contact with the
                                        joint torques, and stop on contact

How `touch` works: the descent is streamed in short pieces (default 1.5 mm, blended)
with one piece of look-ahead. Joint torques J2, J3 and J5 are polled at about 40 Hz.
For each, a straight line is fitted to the recent past and compared with the average
of the newest samples. The first --learn mm are assumed to be free air and set the
trip level per joint. On a trip the look-ahead is cleared, so the arm finishes the
piece it is on (at most one piece length) and stops; the program stays running.

Limits: lin step <= 300 mm, speeds <= 30 mm/s, touch speed <= 6 mm/s, refuses if
J5 is within 15 degrees of the wrist singularity.
"""
import argparse
import math
import socket
import statistics
import sys
import time

from borunte_query import JOINTS, WORLD, query
from borunte_move_test import STATE, add_rcc

WATCH = [1, 2, 4]  # J2, J3, J5 (zero-based)


def quiet_rcc(sock, insts, pack, empty):
    import contextlib, io
    with contextlib.redirect_stdout(io.StringIO()):
        return add_rcc(sock, insts, pack, empty_list=empty)


def line_inst(pose, sm="0"):
    m = {"oneshot": "1", "action": "10"}
    for k, val in enumerate(pose):
        m[f"m{k}"] = f"{val:.3f}"
    m.update({"m6": "0", "m7": "0", "ckStatus": "0x3F", "speed": "1.0", "delay": "0.0",
              "coord": "0", "tool": "0", "smooth": sm})
    return m


def speed_inst(mmps, on=True):
    return {"oneshot": "1", "action": "51", "isUse": "1" if on else "0", "speed": str(int(round(mmps * 1000)))}


def precheck(sock):
    from borunte_guard import require_watch
    require_watch()
    st = query(sock, STATE + WORLD + JOINTS, 0)
    print("BEFORE", {k: st[k] for k in STATE}, "W=", [round(float(st[a]), 2) for a in WORLD],
          "J=", [round(float(st[a]), 2) for a in JOINTS])
    if st["curMode"] != "7":
        sys.exit(f"refused: controller is in mode {st['curMode']}, need 7 (auto-running)")
    if st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
        sys.exit("refused: alarm present, arm moving, or queue not empty")
    if abs(float(st["axis-4"])) < 15:
        sys.exit(f"refused: J5 is {float(st['axis-4']):.1f} deg, too close to the wrist singularity")
    return [float(st[a]) for a in WORLD]


def report(sock):
    end = query(sock, STATE + WORLD + JOINTS, 9999)
    print("AFTER ", {k: end[k] for k in STATE}, "W=", [round(float(end[a]), 2) for a in WORLD],
          "J=", [round(float(end[a]), 2) for a in JOINTS])
    return end


def cmd_lin(args):
    if not (0 < args.mmps <= 30):
        sys.exit("refused: 0 < mmps <= 30")
    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        pose = precheck(sock)
        tgt = pose[:]
        for i, v in enumerate((args.x, args.y, args.z)):
            if v is not None:
                tgt[i] = v
        dist = math.dist(pose[:3], tgt[:3])
        if dist > 300:
            sys.exit(f"refused: that is a {dist:.0f} mm step; limit is 300")
        print(f"straight line of {dist:.1f} mm to X {tgt[0]:.1f} Y {tgt[1]:.1f} Z {tgt[2]:.1f} at {args.mmps} mm/s")
        rep = quiet_rcc(sock, [speed_inst(args.mmps), line_inst(tgt), speed_inst(args.mmps, False)], 1, True)
        if rep.get("cmdReply", [None, None])[-1] != "ok":
            sys.exit(f"controller refused: {rep}")
        t0, started, pack, minj5 = time.time(), False, 100, 999.0
        while time.time() - t0 < dist / args.mmps + 15:
            v = query(sock, ["isMoving", "RemoteCmdLen", "curAlarm", "axis-4"], pack)
            pack += 1
            minj5 = min(minj5, abs(float(v["axis-4"])))
            if v["curAlarm"] != "0":
                print("ALARM", v["curAlarm"]); break
            started = started or v["isMoving"] == "1"
            if started and v["isMoving"] == "0" and v["RemoteCmdLen"] == "0":
                break
            time.sleep(0.03)
        print(f"smallest |J5| during the move: {minj5:.1f} deg")
        report(sock)


def fit_predict(ts, ys, t_new):
    n = len(ts)
    mt, my = sum(ts) / n, sum(ys) / n
    sxx = sum((t - mt) ** 2 for t in ts) or 1e-9
    b = sum((t - mt) * (y - my) for t, y in zip(ts, ys)) / sxx
    a = my - b * mt
    res = [y - (a + b * t) for t, y in zip(ts, ys)]
    return a + b * t_new, statistics.pstdev(res)


def cmd_touch(args):
    if not (0 < args.mmps <= 6) or not (0 < args.max <= 400) or not (0.05 <= args.piece <= 3):
        sys.exit("refused: limits are mmps <= 6, max <= 400 mm, piece 0.05 to 3 mm")
    if args.hard and (args.mmps > 1.5 or args.piece > 0.25):
        sys.exit("refused: --hard (rigid contact) needs mmps <= 1.5 and piece <= 0.25 mm")
    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        pose = precheck(sock)
        z0 = pose[2]
        n_pieces = int(args.max / args.piece)

        def piece(i):
            tgt = pose[:]
            tgt[2] = z0 - args.piece * (i + 1)
            return line_inst(tgt, "9")

        rep = quiet_rcc(sock, [speed_inst(args.mmps), piece(0), piece(1)], 1, True)
        if rep.get("cmdReply", [None, None])[-1] != "ok":
            sys.exit(f"controller refused: {rep}")
        sent, pack = 2, 10
        names = ["isMoving", "RemoteCmdLen", "curAlarm", "world-2"] + [f"curTorque-{j}" for j in WATCH]
        T, Z, Q = [], [], {j: [] for j in WATCH}
        learn_max = {j: 0.0 for j in WATCH}
        trip = None
        hits = {j: 0 for j in WATCH}
        level = {j: None for j in WATCH}
        t0 = time.time()
        last_print = 0.0
        tripped_at = None
        while True:
            v = query(sock, names, 5000 + len(T))
            t = time.time() - t0
            z = float(v["world-2"])
            T.append(t); Z.append(z)
            for j in WATCH:
                Q[j].append(float(v[f"curTorque-{j}"]))
            if v["curAlarm"] != "0":
                print("ALARM", v["curAlarm"]); break
            q = int(v["RemoteCmdLen"])
            dz = z0 - z
            if tripped_at is None:
                # keep one piece of look-ahead
                if sent < n_pieces and q <= 1 and v["isMoving"] == "1":
                    quiet_rcc(sock, [piece(sent)], pack, False); sent += 1; pack += 1
                if len(T) >= 80:
                    for j in WATCH:
                        pred, sd = fit_predict(T[-72:-10], Q[j][-72:-10], sum(T[-8:]) / 8)
                        r = sum(Q[j][-8:]) / 8 - pred
                        if dz < args.learn:
                            if t > args.skip:            # ignore the start-up transient
                                learn_max[j] = max(learn_max[j], abs(r))
                        else:
                            if level[j] is None:
                                level[j] = max(args.margin * learn_max[j], args.floor)
                            hits[j] = hits[j] + 1 if abs(r) > level[j] else 0
                            if hits[j] >= 2 or abs(r) > 2 * level[j]:
                                trip = (j, r, level[j])
                    if trip:
                        if args.hard:                         # rigid contact: stop now, not after this piece
                            import json as _json
                            from borunte_query import DSID, read_json_object
                            sock.sendall(_json.dumps({"dsID": DSID, "reqType": "command", "packID": "901",
                                                      "cmdData": ["actionStop"]}).encode("ascii"))
                            read_json_object(sock, 3.0)
                        quiet_rcc(sock, [], 900, True)       # drop the look-ahead; current piece finishes
                        tripped_at = (t, z)
                        print(f"CONTACT on J{trip[0] + 1}: torque off trend by {trip[1]:+.0f} (trip level {trip[2]:.0f}) "
                              f"at t={t:.1f}s, Z={z:.2f} ({dz:.1f} mm below the start)", flush=True)
                if t - last_print >= 5.0:
                    lv = {f"J{j + 1}": (round(level[j]) if level[j] else None) for j in WATCH}
                    print(f"t={t:5.1f}s down {dz:6.1f} mm  torque J2 {Q[1][-1]:.0f} J3 {Q[2][-1]:.0f} J5 {Q[4][-1]:.0f}  trip levels {lv}", flush=True)
                    last_print = t
                if sent >= n_pieces and v["isMoving"] == "0" and q == 0:
                    print(f"reached the {args.max} mm limit without feeling contact"); break
            else:
                if v["isMoving"] == "0" and q == 0:
                    break
                if t - tripped_at[0] > 5:
                    print("arm did not settle within 5 s of contact"); break
            if t > args.max / args.mmps + 30:
                print("timeout"); break
            time.sleep(0.004)

        print("free-air torque wander used for the trip levels:",
              {f"J{j + 1}": round(learn_max[j], 1) for j in WATCH},
              f"  samples {len(T)} ({len(T) / max(T[-1], 1e-6):.0f} Hz)")
        if tripped_at:
            print(f"stopped at Z={Z[-1]:.2f}: {tripped_at[1] - Z[-1]:.2f} mm past the point where contact was felt")
            base = {j: sum(Q[j][-140:-100]) / 40 if len(T) > 140 else float('nan') for j in WATCH}
            print("torque now vs ~3 s earlier:", {f"J{j + 1}": f"{sum(Q[j][-5:]) / 5:.0f} vs {base[j]:.0f}" for j in WATCH})
        # leave physical speed off for whatever comes next
        quiet_rcc(sock, [speed_inst(args.mmps, False)], 950, False)
        time.sleep(0.3)
        report(sock)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    l = sub.add_parser("lin"); l.add_argument("host"); l.add_argument("--port", type=int, default=9760)
    l.add_argument("--x", type=float); l.add_argument("--y", type=float); l.add_argument("--z", type=float)
    l.add_argument("--mmps", type=float, default=20.0)
    t = sub.add_parser("touch"); t.add_argument("host"); t.add_argument("--port", type=int, default=9760)
    t.add_argument("--mmps", type=float, default=4.0)
    t.add_argument("--max", type=float, default=300.0, help="give up after descending this far, mm")
    t.add_argument("--piece", type=float, default=1.5, help="length of each streamed piece, mm")
    t.add_argument("--learn", type=float, default=20.0, help="first mm treated as free air")
    t.add_argument("--margin", type=float, default=2.0, help="trip level = margin x free-air wander")
    t.add_argument("--floor", type=float, default=35.0, help="lowest trip level allowed, torque counts")
    t.add_argument("--skip", type=float, default=1.5, help="seconds at the start ignored when learning free air")
    t.add_argument("--hard", action="store_true",
                   help="rigid tool: on contact send actionStop at once (ends the program; START needed after)")
    args = ap.parse_args()
    cmd_lin(args) if args.cmd == "lin" else cmd_touch(args)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
