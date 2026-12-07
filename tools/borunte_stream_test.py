"""Streaming test: feed a short straight path to the robot in pieces WHILE it moves.

THIS SCRIPT MOVES THE ARM. Someone must be at the emergency stop.

Moves straight up in world Z by --total mm, split into equal pieces. Piece 1 and
piece 2 are queued at once; each later piece is appended (emptyList 0) as soon
as the queue drops to one, so the controller always has exactly one piece of
look-ahead. Each piece carries its own `smooth` level so one run shows how the
junctions behave at different settings.

Afterwards it prints the speed profile and the slowest speed seen around each
junction: near zero means the controller stops between pieces, near cruise
speed means it blends.

Hard limits: total <= 20 mm, speed <= 10 %.

Usage:
    python borunte_stream_test.py <robot-ip> --total 20 --pieces 4 --speed 1 --smooth 0,5,9,0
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
    ap.add_argument("--total", type=float, default=20.0, help="mm, straight up in world Z")
    ap.add_argument("--pieces", type=int, default=4)
    ap.add_argument("--speed", type=float, default=1.0, help="percent")
    ap.add_argument("--smooth", default="0,5,9,0", help="smooth level per piece, comma separated")
    ap.add_argument("--timeout", type=float, default=90.0)
    args = ap.parse_args()

    if not (0 < args.total <= 20) or not (0 < args.speed <= 10) or not (2 <= args.pieces <= 8):
        sys.exit("refused: limits are 0 < total <= 20 mm, 0 < speed <= 10 %, 2..8 pieces")
    smooth = [s.strip() for s in args.smooth.split(",")]
    if len(smooth) != args.pieces or any(s not in list("0123456789") for s in smooth):
        sys.exit("refused: --smooth needs one digit 0-9 per piece")

    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + WORLD + JOINTS, 0)
        print("BEFORE", {k: st[k] for k in STATE}, "W=", [round(float(st[a]), 3) for a in WORLD])
        if st["curMode"] != "7":
            sys.exit(f"refused: controller is in mode {st['curMode']}, need 7 (auto-running)")
        if st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: alarm present, arm moving, or queue not empty")

        pose = [float(st[a]) for a in WORLD]
        z0 = pose[2]
        step = args.total / args.pieces

        def piece(i):
            tgt = pose[:]
            tgt[2] = z0 + step * (i + 1)
            inst = {"oneshot": "1", "action": "10"}
            for k, val in enumerate(tgt):
                inst[f"m{k}"] = f"{val:.3f}"
            inst.update({"m6": "0", "m7": "0", "ckStatus": "0x3F", "speed": f"{args.speed:.1f}",
                         "delay": "0.0", "coord": "0", "tool": "0", "smooth": smooth[i]})
            return inst

        samples = []  # (t, z, queue, moving)
        events = []
        t0 = time.time()
        add_rcc(sock, [piece(0)], 1, empty_list=True)
        add_rcc(sock, [piece(1)], 2, empty_list=False)
        events.append((time.time() - t0, "queued pieces 1 and 2"))
        sent = 2
        pack = 100
        while time.time() - t0 < args.timeout:
            v = query(sock, ["isMoving", "RemoteCmdLen", "curAlarm", "world-2", "world-0", "world-1"], pack)
            pack += 1
            t = time.time() - t0
            samples.append((t, float(v["world-2"]), int(v["RemoteCmdLen"]), v["isMoving"],
                            float(v["world-0"]), float(v["world-1"])))
            if v["curAlarm"] != "0":
                print("ALARM", v["curAlarm"])
                break
            if sent < args.pieces and int(v["RemoteCmdLen"]) <= 1 and v["isMoving"] == "1":
                add_rcc(sock, [piece(sent)], 10 + sent, empty_list=False)
                sent += 1
                events.append((time.time() - t0, f"appended piece {sent} while moving at Z={float(v['world-2']) - z0:+.2f}"))
            if sent == args.pieces and v["isMoving"] == "0" and int(v["RemoteCmdLen"]) == 0:
                break
            time.sleep(0.01)

        end = query(sock, STATE + WORLD, 999)
        print("AFTER ", {k: end[k] for k in STATE}, "W=", [round(float(end[a]), 3) for a in WORLD])

    for t, e in events:
        print(f"EVENT t={t:6.2f}s {e}")

    # speed profile
    print(f"\n{len(samples)} samples, {samples[-1][0] / max(len(samples), 1) * 1000:.0f} ms apart on average")
    prof = []
    for a, b in zip(samples, samples[1:]):
        dt = b[0] - a[0]
        if dt > 0:
            prof.append(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2 - z0, (b[1] - a[1]) / dt, b[2]))
    moving = [p for p in prof if abs(p[2]) > 0.05]
    cruise = sorted(p[2] for p in moving)[len(moving) // 2] if moving else 0.0
    print(f"median speed while moving: {cruise:.2f} mm/s, peak {max((p[2] for p in prof), default=0):.2f} mm/s")
    print("\n   t(s)  dZ(mm)  speed(mm/s) queue")
    last_t = -1
    for t, dz, sp, q in prof:
        if t - last_t >= 0.25:
            print(f"{t:7.2f} {dz:7.2f} {sp:10.2f} {q:5d}")
            last_t = t
    print()
    for i in range(1, args.pieces):
        zj = step * i
        near = [p[2] for p in prof if abs(p[1] - zj) <= 0.4]
        if near:
            print(f"junction {i} at dZ={zj:.1f} mm (after piece {i}, smooth={smooth[i - 1]}): "
                  f"slowest {min(near):.2f} mm/s over {len(near)} samples")
        else:
            print(f"junction {i} at dZ={zj:.1f} mm: no samples within 0.4 mm")
    dx = max(s[4] for s in samples) - min(s[4] for s in samples)
    dy = max(s[5] for s in samples) - min(s[5] for s in samples)
    print(f"sideways wander during the move: X {dx:.3f} mm, Y {dy:.3f} mm")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
