"""Rigid touch series: bring the bare flange down onto the steel table at increasing speeds,
stopping on a torque jump, and measure how hard each contact loads the joints.

THIS SCRIPT MOVES THE ARM INTO CONTACT WITH THE TABLE. Someone must be at the emergency stop.

    python borunte_impact.py <ip> --start-z 60 --speeds 0.5,0.5,1,1.5,2,3

Each touch: straight down from the start height at the given speed (pieces of about 0.15 s,
one queued ahead); contact = joint torque leaving its free-air trend by more than
max(floor, margin x the wander seen in free air); then `actionStop` and queue clear at once.
The torque for 1.5 s after the trip gives the peak load on each joint. After the first touch
the start height becomes 10 mm above the contact. Between touches the program is restarted
from the PC with `startButton` (only with no alarm and an empty queue) and the flange lifted.

The series stops early on any alarm, if a peak joint load exceeds --max-load counts
(2580 = rated torque), or if the arm travelled more than --max-over mm past the contact.
Every sample is logged to impact_log_<time>.json.
"""
import argparse
import json
import socket
import statistics
import sys
import time

from borunte_guard import require_watch
from borunte_query import DSID, JOINTS, WORLD, query, read_json_object
from borunte_move_test import STATE
from borunte_touch import fit_predict, line_inst, quiet_rcc, speed_inst

WATCH = [1, 2, 4]           # J2, J3, J5 carry a vertical push on this pose
NAMES = ["isMoving", "RemoteCmdLen", "curAlarm", "curMode", "world-2"] + [f"curTorque-{j}" for j in range(6)]


def command(sock, name, pack):
    sock.sendall(json.dumps({"dsID": DSID, "reqType": "command", "packID": str(pack),
                             "cmdData": [name]}).encode("ascii"))
    return read_json_object(sock, 3.0)


def wait_still(sock, timeout=30.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        v = query(sock, STATE, 7)
        if v["isMoving"] == "0" and v["RemoteCmdLen"] == "0":
            return v
        time.sleep(0.05)
    sys.exit("arm did not come to rest")


def restart(sock):
    """Bring the program back to auto-running from the PC, only when it is safe to."""
    v = query(sock, STATE, 8)
    if v["curMode"] == "7":
        return True
    if v["curAlarm"] != "0":
        print(f"  not restarting: alarm {v['curAlarm']} is active")
        return False
    if v["RemoteCmdLen"] != "0":
        quiet_rcc(sock, [], 9, True)
    if query(sock, STATE, 10)["RemoteCmdLen"] != "0":
        print("  not restarting: the remote queue would not empty")
        return False
    rep = command(sock, "startButton", 11)
    t0 = time.time()
    while time.time() - t0 < 4:
        if query(sock, STATE, 12)["curMode"] == "7":
            print(f"  program restarted from the PC ({rep.get('cmdReply')})")
            return True
        time.sleep(0.1)
    print(f"  startButton did not bring the program back (reply {rep.get('cmdReply')}); press START on the pendant")
    return False


def move_to(sock, pose, mmps):
    quiet_rcc(sock, [speed_inst(mmps), line_inst(pose), speed_inst(mmps, False)], 20, True)
    t0, started = time.time(), False
    while time.time() - t0 < 120:
        v = query(sock, STATE, 21)
        if v["curAlarm"] != "0":
            sys.exit(f"ALARM {v['curAlarm']} while repositioning")
        started = started or v["isMoving"] == "1"
        if (started or time.time() - t0 > 1.5) and v["isMoving"] == "0" and v["RemoteCmdLen"] == "0":
            return
        time.sleep(0.03)
    sys.exit("repositioning move did not finish")


EXPECT = __import__("pathlib").Path(__file__).resolve().parent / "watch_expect.json"
CONTACT_LIMITS = {"rest": 400.0, "steady": 600.0, "transient": 1400.0}


def expect_contact(seconds, limits=CONTACT_LIMITS):
    """Tell the background watch that contact is intended for a while, with these limits."""
    EXPECT.write_text(json.dumps({"until": time.time() + seconds, "limits": limits}))


def touch(sock, pose, mmps, args):
    """Descend until a joint torque leaves its FREE-AIR level by more than the trip level.
    The free-air level is learned from the steady part of this descent before contact; the
    comparison is absolute, so a steady ramp of contact force cannot hide in a trend."""
    piece = max(0.1, round(mmps * 0.15, 3))
    z0 = pose[2]
    n_pieces = int(args.max / piece)

    def piece_inst(i):
        p = pose[:]
        p[2] = z0 - piece * (i + 1)
        return line_inst(p, "9")

    quiet_rcc(sock, [speed_inst(mmps), piece_inst(0), piece_inst(1)], 30, True)
    sent, pack = 2, 40
    T, Z, Q = [], [], []
    base, level, onset, trip = None, None, None, None
    hits = 0
    t0 = time.time()
    alarm = "0"
    while True:
        v = query(sock, NAMES, 5000 + len(T))
        t = time.time() - t0
        T.append(t); Z.append(float(v["world-2"])); Q.append([float(v[f"curTorque-{j}"]) for j in range(6)])
        alarm = v["curAlarm"] if v["curAlarm"] != "0" else alarm
        if trip is None:
            if alarm != "0":
                print(f"  ALARM {alarm} before contact was detected"); break
            if v["curMode"] != "7":
                print("  the program stopped (watch or pendant) before contact was detected"); break
            if sent < n_pieces and int(v["RemoteCmdLen"]) <= 1 and v["isMoving"] == "1":
                quiet_rcc(sock, [piece_inst(sent)], pack, False); sent += 1; pack += 1
            if base is None and t >= args.skip + args.learn_s:
                free = [q for tt, q in zip(T, Q) if tt >= args.skip]
                base = [statistics.mean(q[j] for q in free) for j in range(6)]
                sd = [statistics.pstdev(q[j] for q in free) for j in range(6)]
                level = {j: max(args.floor, args.k * sd[j]) for j in WATCH}
                txt = "  ".join("J%d %.0f+-%.0f (trip %.0f)" % (j + 1, base[j], sd[j], level[j]) for j in WATCH)
                print("  free air: " + txt + "  learned over %.1f mm" % (z0 - Z[-1]), flush=True)
            if base is not None:
                now = [sum(q[j] for q in Q[-3:]) / 3 for j in range(6)]
                dev = {j: now[j] - base[j] for j in WATCH}
                if onset is None and max(abs(d) for d in dev.values()) > args.onset:
                    onset = Z[-1]
                worst = max(WATCH, key=lambda j: abs(dev[j]) / level[j])
                hits = hits + 1 if abs(dev[worst]) > level[worst] else 0
                if hits >= 2:
                    trip = {"t": t, "z": Z[-1], "joint": worst + 1, "dev": dev[worst], "level": level[worst]}
                    command(sock, "actionStop", 900)
                    quiet_rcc(sock, [], 901, True)
            if sent >= n_pieces and v["isMoving"] == "0":
                print("  reached %.1f mm without contact" % args.max); break
        else:
            if t - trip["t"] > 1.5:
                break
        time.sleep(0.003)
    res = {"speed": mmps, "piece": piece, "z_start": z0, "base": base, "levels": level, "trip": trip,
           "onset": onset, "alarm": alarm, "samples": {"t": T, "z": Z, "tq": Q}}
    if trip:
        post = [q for tt, q in zip(T, Q) if tt >= trip["t"] - 0.3]
        res["peak"] = [max(abs(q[j] - base[j]) for q in post) for j in range(6)]
        res["z_end"] = Z[-1]
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host"); ap.add_argument("--port", type=int, default=9760)
    ap.add_argument("--start-z", dest="start_z", type=float, default=60.0, help="flange Z to start the first touch from")
    ap.add_argument("--speeds", default="0.5,0.5,1,1.5,2,3")
    ap.add_argument("--max", type=float, default=12.0, help="give up after this many mm of descent")
    ap.add_argument("--skip", type=float, default=1.5, help="seconds of descent ignored (start-up)")
    ap.add_argument("--learn-s", dest="learn_s", type=float, default=1.5, help="seconds of free air to learn from")
    ap.add_argument("--k", type=float, default=5.0, help="trip level = k x free-air spread ...")
    ap.add_argument("--floor", type=float, default=150.0, help="... but never below this many counts")
    ap.add_argument("--onset", type=float, default=100.0, help="counts off free air marking first contact")
    ap.add_argument("--max-load", dest="max_load", type=float, default=600.0)
    ap.add_argument("--max-over", dest="max_over", type=float, default=99.0)
    args = ap.parse_args()
    speeds = [float(s) for s in args.speeds.split(",")]
    if max(speeds) > 3.0 or min(speeds) <= 0:
        sys.exit("refused: speeds must be 0 to 3 mm/s")
    if not (-50 <= args.start_z <= 200):
        sys.exit("refused: start-z must be -50 to 200")
    require_watch()
    results = []
    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        st = query(sock, STATE + WORLD + JOINTS, 0)
        pose = [float(st[a]) for a in WORLD]
        print("BEFORE", {k: st[k] for k in STATE}, "W=", [round(p, 2) for p in pose],
              "J5", round(float(st["axis-4"]), 1))
        if st["curMode"] != "7" and st["curAlarm"] == "0" and st["isMoving"] == "0":
            restart(sock)
            st = query(sock, STATE + WORLD + JOINTS, 0)
        if st["curMode"] != "7" or st["curAlarm"] != "0" or st["isMoving"] != "0" or st["RemoteCmdLen"] != "0":
            sys.exit("refused: need mode 7, no alarm, not moving, empty queue")
        if abs(float(st["axis-4"])) < 15:
            sys.exit("refused: J5 too close to the wrist singularity")
        start = pose[:]
        start[2] = args.start_z
        print(f"moving to the start height Z {args.start_z:.1f} at 5 mm/s")
        expect_contact(60)
        move_to(sock, start, 5)
        for n, mmps in enumerate(speeds, start=1):
            print(f"touch {n}: {mmps} mm/s from Z {start[2]:.2f}", flush=True)
            expect_contact(60 + args.max / mmps)
            r = touch(sock, start[:], mmps, args)
            results.append(r)
            if not r["trip"]:
                print("  no contact detected; stopping the series")
                break
            tr = r["trip"]
            onset = r["onset"] if r["onset"] is not None else tr["z"]
            over = onset - r["z_end"]
            print("  first sign of contact at Z %.2f; tripped on J%d at Z %.2f (%+.0f vs free air, trip %.0f); "
                  "ended at Z %.2f, %.2f mm past first contact; alarm %s"
                  % (onset, tr["joint"], tr["z"], tr["dev"], tr["level"], r["z_end"], over, r["alarm"]))
            print("  peak load vs free air: " + "  ".join("J%d %.0f" % (j + 1, r["peak"][j]) for j in range(6))
                  + "   (2580 = rated; worst %.0f%% of rated)" % (100 * max(r["peak"]) / 2580), flush=True)
            contact_z = tr["z"] + 2.0      # stay clear of a soft start to the contact
            if r["alarm"] != "0":
                print("  alarm: stopping the series"); break
            if max(r["peak"]) > args.max_load:
                print(f"  peak load over {args.max_load:.0f}: not going faster"); break
            if over > args.max_over:
                print(f"  travelled more than {args.max_over} mm past contact: not going faster"); break
            wait_still(sock)
            if not restart(sock):
                break
            if n < len(speeds):          # next start: room to learn free air at the next speed
                nxt = speeds[n]
                start[2] = contact_z + 1.0 + nxt * (args.skip + args.learn_s)
                expect_contact(60)
                move_to(sock, start, 5)
        else:
            print("series complete")
        if query(sock, STATE, 99)["curMode"] == "7":
            expect_contact(15)
            move_to(sock, [*start[:2], start[2] + 20, *start[3:]], 5)
        EXPECT.unlink(missing_ok=True)
        end = query(sock, STATE + WORLD, 100)
        print("AFTER ", {k: end[k] for k in STATE}, "W=", [round(float(end[a]), 2) for a in WORLD])
    log = f"impact_log_{time.strftime('%Y%m%d-%H%M%S')}.json"
    with open(log, "w") as f:
        json.dump(results, f)
    print(f"logged to {log}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
