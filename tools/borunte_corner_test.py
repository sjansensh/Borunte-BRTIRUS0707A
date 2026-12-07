"""Corner test: trace a small square in the world Y-Z plane and measure the corners.

THIS SCRIPT MOVES THE ARM. Someone must be at the emergency stop.

Path from the current pose: +Z, +Y, -Z, -Y, back to the start. X and the tool
orientation are held. Travel speed is set with action 51 (mm/s). Each side
carries its own `smooth` level, so one square shows three corner behaviours.

For each corner it reports how close the sampled path came to the ideal vertex
(0 = sharp corner, larger = rounded off) and the slowest speed nearby.

Hard limits: side <= 10 mm, mmps <= 10.

Usage:
    python borunte_corner_test.py <robot-ip> --side 10 --mmps 5 --smooth 9,5,0,0
"""
import argparse
import math
import socket
import sys
import time

from borunte_query import WORLD, query
from borunte_move_test import STATE, add_rcc


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host")
    ap.add_argument("--port", type=int, default=9760)
    ap.add_argument("--side", type=float, default=10.0)
    ap.add_argument("--mmps", type=float, default=5.0)
    ap.add_argument("--smooth", default="9,5,0,0", help="smooth level for sides 1-4")
    ap.add_argument("--timeout", type=float, default=60.0)
    args = ap.parse_args()
    smooth = [s.strip() for s in args.smooth.split(",")]
    if not (0 < args.side <= 10) or not (0 < args.mmps <= 10):
        sys.exit("refused: limits are 0 < side <= 10 mm, 0 < mmps <= 10")
    if len(smooth) != 4 or any(s not in list("0123456789") for s in smooth):
        sys.exit("refused: --smooth needs four digits 0-9")

    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + WORLD, 0)
        print("BEFORE", {k: st[k] for k in STATE}, "W=", [round(float(st[a]), 3) for a in WORLD])
        if st["curMode"] != "7":
            sys.exit(f"refused: controller is in mode {st['curMode']}, need 7 (auto-running)")
        if st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: alarm present, arm moving, or queue not empty")

        pose = [float(st[a]) for a in WORLD]
        x0, y0, z0 = pose[0], pose[1], pose[2]
        s = args.side
        verts = [(0, s), (s, s), (s, 0), (0, 0)]  # (dY, dZ) at the end of each side

        def line(dy, dz, sm):
            tgt = pose[:]
            tgt[1], tgt[2] = y0 + dy, z0 + dz
            inst = {"oneshot": "1", "action": "10"}
            for k, val in enumerate(tgt):
                inst[f"m{k}"] = f"{val:.3f}"
            inst.update({"m6": "0", "m7": "0", "ckStatus": "0x3F", "speed": "1.0",
                         "delay": "0.0", "coord": "0", "tool": "0", "smooth": sm})
            return inst

        spd = str(int(round(args.mmps * 1000)))
        insts = [{"oneshot": "1", "action": "51", "isUse": "1", "speed": spd}]
        insts += [line(dy, dz, sm) for (dy, dz), sm in zip(verts, smooth)]
        insts += [{"oneshot": "1", "action": "51", "isUse": "0", "speed": spd}]

        t0 = time.time()
        reply = add_rcc(sock, insts, 1, empty_list=True)
        samples = []
        pack = 100
        started = False
        while time.time() - t0 < args.timeout:
            v = query(sock, ["isMoving", "RemoteCmdLen", "curAlarm", "world-0", "world-1", "world-2"], pack)
            pack += 1
            samples.append((time.time() - t0, float(v["world-0"]) - x0, float(v["world-1"]) - y0,
                            float(v["world-2"]) - z0))
            if v["curAlarm"] != "0":
                print("ALARM", v["curAlarm"])
                break
            started = started or v["isMoving"] == "1"
            if started and v["isMoving"] == "0" and v["RemoteCmdLen"] == "0":
                break
            time.sleep(0.005)
        end = query(sock, STATE + WORLD, 999)
        print("AFTER ", {k: end[k] for k in STATE}, "W=", [round(float(end[a]), 3) for a in WORLD])

    print(f"{len(samples)} samples over {samples[-1][0]:.2f} s")
    # path speed over ~5-sample windows
    speeds = []
    for a, b in zip(samples, samples[5:]):
        dt = b[0] - a[0]
        if dt > 0:
            speeds.append(((a[0] + b[0]) / 2, (a[2] + b[2]) / 2, (a[3] + b[3]) / 2,
                           math.hypot(b[2] - a[2], b[3] - a[3]) / dt))
    moving = sorted(v for *_, v in speeds if v > 0.2)
    if moving:
        print(f"path speed: median {moving[len(moving) // 2]:.2f} mm/s, peak {moving[-1]:.2f} mm/s (asked {args.mmps})")

    for i, (vy, vz) in enumerate(verts[:3], start=1):
        d = min(math.hypot(p[2] - vy, p[3] - vz) for p in samples)
        near = [v for _, y, z, v in speeds if math.hypot(y - vy, z - vz) <= 1.0]
        slow = min(near) if near else float("nan")
        print(f"corner {i} at dY={vy:.0f}, dZ={vz:.0f} (smooth={smooth[i - 1]}): "
              f"closest approach to the vertex {d:.3f} mm, slowest speed within 1 mm {slow:.2f} mm/s")

    # deviation from the ideal square outline, away from corners
    def seg_dist(y, z, a, b):
        (ay, az), (by, bz) = a, b
        t = max(0.0, min(1.0, ((y - ay) * (by - ay) + (z - az) * (bz - az)) / (s * s)))
        return math.hypot(y - (ay + t * (by - ay)), z - (az + t * (bz - az)))

    outline = [(0, 0)] + verts

    def off_square(y, z):
        return min(seg_dist(y, z, a, b) for a, b in zip(outline, outline[1:]))
    dev = max(off_square(p[2], p[3]) for p in samples)
    print(f"largest distance from the ideal square outline: {dev:.3f} mm")
    print(f"X wander: {max(p[1] for p in samples) - min(p[1] for p in samples):.3f} mm")
    print(f"return error: dY={samples[-1][2]:+.3f} mm, dZ={samples[-1][3]:+.3f} mm")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
