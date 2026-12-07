"""Always-on torque watch. Run it in the background for the whole session.

    python borunte_watch.py <robot-ip> [--mode on|monitor] [--rest N] [--steady N] [--transient N]

It keeps its own connection to the controller, polls torque and joint angles
continuously, and on a trip sends actionStop and empties the remote queue
(mode "on"). It writes a heartbeat to watch_status.json twice a second; the
motion scripts refuse to move unless that heartbeat is fresh and the mode is on.
A line is printed every --report seconds with the worst deviation seen in each
regime since the last line, which is the data for setting the limits.

Not a safety function: see borunte_guard.py.
"""
import argparse
import json
import socket
import time

from borunte_guard import STATUS, TorqueGuard, DEFAULT_LIMITS


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("host"); ap.add_argument("--port", type=int, default=9760)
    ap.add_argument("--mode", choices=["on", "monitor"], default="on")
    for r in ("rest", "steady", "transient"):
        ap.add_argument(f"--{r}", type=float, default=DEFAULT_LIMITS[r])
    ap.add_argument("--report", type=float, default=5.0)
    ap.add_argument("--hours", type=float, default=8.0)
    args = ap.parse_args()
    limits = {r: getattr(args, r) for r in ("rest", "steady", "transient")}
    t_end = time.time() + args.hours * 3600
    trips = 0
    drops = 0
    print(f"watch started, mode {args.mode}, limits {limits}", flush=True)
    while time.time() < t_end:
        # Reconnect loop: a lost reply must not kill the watch. While it is disconnected the
        # heartbeat goes stale, so the motion scripts refuse to start anything.
        try:
            with socket.create_connection((args.host, args.port), timeout=2.0) as sock:
                g = TorqueGuard(sock, mode=args.mode, limits=limits, label="(background watch)")
                last_beat = last_rep = 0.0
                while time.time() < t_end:
                    st = g.poll()
                    now = time.time()
                    if st["tripped"]:
                        trips += 1
                        time.sleep(1.5)                       # let the arm settle, then re-arm
                        g.tripped, g.hits, g.rest_run = None, 0, 0
                        g.T.clear(); g.Q.clear(); g.J.clear(); g.regime_hist.clear()
                    if now - last_beat > 0.5:
                        try:                       # a motion script may announce intended contact
                            g.expect = json.loads((STATUS.parent / "watch_expect.json").read_text())
                        except Exception:
                            g.expect = None
                        STATUS.write_text(json.dumps({"time": now, "mode": args.mode, "limits": limits,
                                                      "trips": trips, "drops": drops,
                                                      "moving": st["isMoving"], "alarm": st["curAlarm"]}))
                        last_beat = now
                    if now - last_rep > args.report:
                        if any(g.counts[r] for r in ("steady", "transient")) or g.worst["rest"] > 0.5 * limits["rest"]:
                            print(time.strftime("%H:%M:%S"), g.summary(), flush=True)
                        g.worst = {k: 0.0 for k in g.worst}; g.counts = {k: 0 for k in g.counts}
                        last_rep = now
                    time.sleep(0.003)
        except (OSError, ValueError) as e:
            drops += 1
            print(time.strftime("%H:%M:%S"), f"connection problem ({type(e).__name__}: {e}); reconnecting (drop {drops})", flush=True)
            time.sleep(0.5)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
