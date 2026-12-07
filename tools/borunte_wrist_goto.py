"""Wrist-only joint move: send J4, J5, J6 to absolute angles, J1-J3 untouched.

THIS SCRIPT MOVES THE ARM. Someone must be at the emergency stop.

Queues "physical speed off" followed by one joint move (AddRCC action 4) whose
J1-J3 targets are the angles just read back, so only the wrist turns. Use it to
get off the wrist singularity (J5 = 0) before straight-line work.

Hard limits: speed <= 10 %, |J4| and |J6| <= 180, |J5| <= 90.

Usage:
    python borunte_wrist_goto.py <robot-ip> --j4 0 --j5 30 --j6 0 --speed 5
"""
import argparse
import socket
import sys
import time

from borunte_query import JOINTS, WORLD, query
from borunte_move_test import STATE, add_rcc


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host")
    ap.add_argument("--port", type=int, default=9760)
    ap.add_argument("--j4", type=float, required=True)
    ap.add_argument("--j5", type=float, required=True)
    ap.add_argument("--j6", type=float, required=True)
    ap.add_argument("--speed", type=float, default=5.0, help="percent")
    ap.add_argument("--timeout", type=float, default=60.0)
    args = ap.parse_args()
    if not (0 < args.speed <= 10) or abs(args.j4) > 180 or abs(args.j6) > 180 or abs(args.j5) > 90:
        sys.exit("refused: limits are speed <= 10 %, |J4|,|J6| <= 180, |J5| <= 90")

    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + JOINTS, 0)
        joints = [float(st[a]) for a in JOINTS]
        print("BEFORE", {k: st[k] for k in STATE}, "J=", [round(j, 3) for j in joints])
        if st["curMode"] != "7":
            sys.exit(f"refused: controller is in mode {st['curMode']}, need 7 (auto-running)")
        if st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: alarm present, arm moving, or queue not empty")

        target = joints[:3] + [args.j4, args.j5, args.j6]
        move = {"oneshot": "1", "action": "4"}
        for i, val in enumerate(target):
            move[f"m{i}"] = f"{val:.3f}"
        move.update({"m6": "0", "m7": "0", "ckStatus": "0x3F", "speed": f"{args.speed:.1f}",
                     "delay": "0.0", "coord": "0", "tool": "0", "smooth": "0"})
        off = {"oneshot": "1", "action": "51", "isUse": "0", "speed": "0"}
        add_rcc(sock, [off, move], 1, empty_list=True)

        t0 = time.time()
        last_print = -1.0
        started = False
        pack = 100
        while time.time() - t0 < args.timeout:
            v = query(sock, STATE + JOINTS, pack)
            pack += 1
            t = time.time() - t0
            if t - last_print >= 0.5:
                print(f"t={t:6.2f}s alarm={v['curAlarm']} moving={v['isMoving']} queue={v['RemoteCmdLen']} "
                      f"J=" + " ".join(f"{float(v[a]):8.3f}" for a in JOINTS), flush=True)
                last_print = t
            if v["curAlarm"] != "0":
                print("ALARM", v["curAlarm"])
                break
            started = started or v["isMoving"] == "1"
            if started and v["isMoving"] == "0" and v["RemoteCmdLen"] == "0":
                break
            time.sleep(0.02)

        end = query(sock, STATE + JOINTS + WORLD, 999)
        print("AFTER ", {k: end[k] for k in STATE})
        print("joints", [round(float(end[a]), 3) for a in JOINTS])
        print("world ", [round(float(end[a]), 3) for a in WORLD])
        err = [float(end[a]) - tgt for a, tgt in zip(JOINTS, target)]
        print("joint error vs target", [round(e, 3) for e in err], f"elapsed {time.time() - t0:.1f} s")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
