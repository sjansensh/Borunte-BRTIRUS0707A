"""Joint move to absolute angles for any subset of J1..J6; unspecified joints hold.

THIS SCRIPT MOVES THE ARM. Someone must be at the emergency stop.

Queues "physical speed off" then one joint move (AddRCC action 4).

Hard limits: speed <= 10 %; J1 +-172, J2 +-60, J3 -60..+80, J4 +-180, J5 +-100, J6 +-180.

Usage:
    python borunte_joint_goto.py <robot-ip> --j3 60 --speed 5
"""
import argparse
import socket
import sys
import time

from borunte_query import JOINTS, WORLD, query
from borunte_move_test import STATE, add_rcc

LIMITS = [(-172, 172), (-60, 60), (-60, 80), (-180, 180), (-100, 100), (-180, 180)]


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host")
    ap.add_argument("--port", type=int, default=9760)
    for i in range(1, 7):
        ap.add_argument(f"--j{i}", type=float)
    ap.add_argument("--speed", type=float, default=5.0, help="percent")
    ap.add_argument("--timeout", type=float, default=120.0)
    args = ap.parse_args()
    want = [getattr(args, f"j{i}") for i in range(1, 7)]
    if all(w is None for w in want):
        sys.exit("nothing to do: give at least one --jN")
    if not (0 < args.speed <= 10):
        sys.exit("refused: speed must be 0 < speed <= 10 %")
    for i, (w, (lo, hi)) in enumerate(zip(want, LIMITS), start=1):
        if w is not None and not (lo <= w <= hi):
            sys.exit(f"refused: J{i} target {w} is outside this script's limit {lo}..{hi}")

    from borunte_guard import require_watch
    require_watch()
    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + JOINTS, 0)
        joints = [float(st[a]) for a in JOINTS]
        print("BEFORE", {k: st[k] for k in STATE}, "J=", [round(j, 3) for j in joints])
        if st["curMode"] != "7":
            sys.exit(f"refused: controller is in mode {st['curMode']}, need 7 (auto-running)")
        if st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: alarm present, arm moving, or queue not empty")

        target = [j if w is None else w for j, w in zip(joints, want)]
        move = {"oneshot": "1", "action": "4"}
        for i, val in enumerate(target):
            move[f"m{i}"] = f"{val:.3f}"
        move.update({"m6": "0", "m7": "0", "ckStatus": "0x3F", "speed": f"{args.speed:.1f}",
                     "delay": "0.0", "coord": "0", "tool": "0", "smooth": "0"})
        off = {"oneshot": "1", "action": "51", "isUse": "0", "speed": "0"}
        rep = add_rcc(sock, [off, move], 1, empty_list=True)

        t0 = time.time()
        last_print = -9.0
        started = False
        pack = 100
        while time.time() - t0 < args.timeout:
            v = query(sock, STATE + JOINTS, pack)
            pack += 1
            t = time.time() - t0
            if t - last_print >= 2.0:
                print(f"t={t:6.2f}s alarm={v['curAlarm']} moving={v['isMoving']} "
                      f"J=" + " ".join(f"{float(v[a]):8.2f}" for a in JOINTS), flush=True)
                last_print = t
            if v["curAlarm"] != "0":
                print("ALARM", v["curAlarm"])
                break
            started = started or v["isMoving"] == "1"
            if started and v["isMoving"] == "0" and v["RemoteCmdLen"] == "0":
                break
            if not started and t > 3.0:
                print("the move never started")
                break
            time.sleep(0.02)

        end = query(sock, STATE + JOINTS + WORLD, 999)
        print("AFTER ", {k: end[k] for k in STATE}, f"elapsed {time.time() - t0:.1f} s")
        print("joints", [round(float(end[a]), 3) for a in JOINTS])
        print("world ", [round(float(end[a]), 3) for a in WORLD])


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
