"""Set-speed test: one straight move in world Z with "use physical speed" (action 51).

THIS SCRIPT MOVES THE ARM. Someone must be at the emergency stop.

Queues three one-shot instructions: action 51 on with the requested speed,
an action-10 straight line of --dz mm in world Z, then action 51 off. The
line's own percent speed is set to --percent so the two can be told apart:
if the measured cruise speed matches --mmps the physical speed is in force,
if it matches the percent speed it was ignored.

The action-51 speed value is in thousandths of a mm/s ("5000" = 5 mm/s).
Measured on this robot 2026-11-13: "5" gave 0.005 mm/s. The protocol manual's
"1234 = 1.234 m/s" is wrong by a factor of 1000.

Emptying the queue does NOT stop a move that is already executing; use the
`actionStop` command (RemoteMonitor) for that, which also stops the program.

Hard limits: |dz| <= 30 mm, mmps <= 20, percent <= 10.

Usage:
    python borunte_speed_test.py <robot-ip> --dz -10 --mmps 5 --percent 1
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
    ap.add_argument("--dz", type=float, required=True, help="mm in world Z, negative is down")
    ap.add_argument("--mmps", type=float, default=5.0)
    ap.add_argument("--percent", type=float, default=1.0)
    ap.add_argument("--timeout", type=float, default=60.0)
    args = ap.parse_args()
    if not (0 < abs(args.dz) <= 30) or not (0 < args.mmps <= 20) or not (0 < args.percent <= 10):
        sys.exit("refused: limits are |dz| <= 30 mm, 0 < mmps <= 20, 0 < percent <= 10")

    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + WORLD, 0)
        print("BEFORE", {k: st[k] for k in STATE}, "W=", [round(float(st[a]), 3) for a in WORLD])
        if st["curMode"] != "7":
            sys.exit(f"refused: controller is in mode {st['curMode']}, need 7 (auto-running)")
        if st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: alarm present, arm moving, or queue not empty")

        pose = [float(st[a]) for a in WORLD]
        z0 = pose[2]
        tgt = pose[:]
        tgt[2] = z0 + args.dz
        move = {"oneshot": "1", "action": "10"}
        for k, val in enumerate(tgt):
            move[f"m{k}"] = f"{val:.3f}"
        move.update({"m6": "0", "m7": "0", "ckStatus": "0x3F", "speed": f"{args.percent:.1f}",
                     "delay": "0.0", "coord": "0", "tool": "0", "smooth": "0"})
        on = {"oneshot": "1", "action": "51", "isUse": "1", "speed": str(int(round(args.mmps * 1000)))}
        off = {"oneshot": "1", "action": "51", "isUse": "0", "speed": str(int(round(args.mmps * 1000)))}

        t0 = time.time()
        add_rcc(sock, [on, move, off], 1, empty_list=True)
        samples = []
        pack = 100
        started = False
        while time.time() - t0 < args.timeout:
            v = query(sock, ["isMoving", "RemoteCmdLen", "curAlarm", "world-2"], pack)
            pack += 1
            samples.append((time.time() - t0, float(v["world-2"])))
            if v["curAlarm"] != "0":
                print("ALARM", v["curAlarm"])
                break
            started = started or v["isMoving"] == "1"
            if started and v["isMoving"] == "0" and v["RemoteCmdLen"] == "0":
                break
            time.sleep(0.01)

        end = query(sock, STATE + WORLD, 999)
        print("AFTER ", {k: end[k] for k in STATE}, "W=", [round(float(end[a]), 3) for a in WORLD])

    speeds = []
    for a, b in zip(samples, samples[5:]):  # ~120 ms windows to tame readout jitter
        dt = b[0] - a[0]
        if dt > 0:
            speeds.append(((a[0] + b[0]) / 2, abs(b[1] - a[1]) / dt))
    moving = sorted(s for _, s in speeds if s > 0.2)
    if moving:
        med = moving[len(moving) // 2]
        print(f"moved {samples[-1][1] - z0:+.3f} mm in {sum(1 for _, s in speeds if s > 0.2) * (samples[-1][0] / len(samples)):.2f} s of motion")
        print(f"cruise speed: median {med:.2f} mm/s, peak {moving[-1]:.2f} mm/s  (asked {args.mmps} mm/s; percent field {args.percent} %)")
    else:
        print("no motion detected")
    last = -1
    print("   t(s)  speed(mm/s)")
    for t, s in speeds:
        if t - last >= 0.5:
            print(f"{t:7.2f} {s:10.2f}")
            last = t


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
