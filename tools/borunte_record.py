"""Record where the arm is while someone jogs it by hand with the pendant. Read-only.

    python borunte_record.py <robot-ip> [--minutes 30]

Polls the world pose and joint angles about ten times a second and never sends
a command. Every sample goes to teach_log.csv. Whenever the arm has moved and
then sits still for --dwell seconds, that pose is saved as a numbered point in
teach_points.json and printed. So to teach a point: jog there, let go, wait
three seconds.
"""
import argparse
import csv
import json
import math
import pathlib
import socket
import time

from borunte_query import JOINTS, WORLD, query

HERE = pathlib.Path(__file__).resolve().parent
LOG = HERE / "teach_log.csv"
POINTS = HERE / "teach_points.json"


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host"); ap.add_argument("--port", type=int, default=9760)
    ap.add_argument("--minutes", type=float, default=30.0)
    ap.add_argument("--dwell", type=float, default=2.5, help="seconds of stillness that mark a point")
    ap.add_argument("--moved", type=float, default=3.0, help="mm the arm must have moved since the last point")
    args = ap.parse_args()
    points = []
    POINTS.write_text("[]")
    t_end = time.time() + args.minutes * 60
    print(f"recording started; points -> {POINTS.name}, every sample -> {LOG.name}", flush=True)
    with LOG.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time", "mode"] + ["X", "Y", "Z", "U", "V", "W"] + [f"J{i}" for i in range(1, 7)])
        while time.time() < t_end:
            try:
                with socket.create_connection((args.host, args.port), timeout=2.0) as sock:
                    still_since, still_pose, last_point = None, None, None
                    while time.time() < t_end:
                        v = query(sock, WORLD + JOINTS + ["curMode"], 1)
                        now = time.time()
                        pose = [float(v[a]) for a in WORLD]
                        joints = [float(v[a]) for a in JOINTS]
                        w.writerow([f"{now:.2f}", v["curMode"]] + [f"{p:.3f}" for p in pose] + [f"{j:.3f}" for j in joints])
                        f.flush()
                        if still_pose is None or math.dist(pose[:3], still_pose[:3]) > 0.15 or \
                                max(abs((a - b + 180) % 360 - 180) for a, b in zip(pose[3:], still_pose[3:])) > 0.15:
                            still_pose, still_since = pose, now       # it moved: restart the stillness clock
                        elif now - still_since >= args.dwell:
                            if last_point is None or math.dist(pose[:3], last_point[:3]) > args.moved:
                                points.append({"n": len(points) + 1, "time": time.strftime("%H:%M:%S"),
                                               "x": pose[0], "y": pose[1], "z": pose[2],
                                               "u": pose[3], "v": pose[4], "w": pose[5],
                                               "joints": joints, "mode": v["curMode"]})
                                POINTS.write_text(json.dumps(points, indent=2))
                                print(f"POINT {len(points)} at {points[-1]['time']}: X {pose[0]:.2f} Y {pose[1]:.2f} Z {pose[2]:.2f} "
                                      f"U {pose[3]:.2f} V {pose[4]:.2f} W {pose[5]:.2f}  mode {v['curMode']}", flush=True)
                                last_point = pose
                            still_since = now + 1e9                   # one point per stop
                        time.sleep(0.1)
            except (OSError, ValueError) as e:
                print(time.strftime("%H:%M:%S"), f"connection problem ({type(e).__name__}); reconnecting", flush=True)
                time.sleep(0.5)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
