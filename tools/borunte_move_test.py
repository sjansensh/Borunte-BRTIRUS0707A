"""First-motion test: nudge ONE joint by a few degrees through the remote queue.

THIS SCRIPT CAN MOVE THE ARM. Someone must be at the emergency stop.

It reads the current joint angles, queues a single one-shot joint move
(AddRCC, action 4) whose target equals the current pose except for the chosen
joint, then watches the controller and prints every state change.

Hard limits built in: |delta| <= 10 degrees, speed <= 10 %.

Usage:
    python borunte_move_test.py <robot-ip> --joint 6 --delta 5 --speed 5
    python borunte_move_test.py <robot-ip> --clear        # empty the remote queue, send nothing else
    python borunte_move_test.py <robot-ip> --monitor-only # just watch
"""
import argparse
import json
import sys
import time

from borunte_query import DSID, JOINTS, WORLD, read_json_object, query
import socket

CMD_DSID = "www.hc-system.com.HCRemoteCommand"
STATE = ["curMode", "curAlarm", "isMoving", "RemoteCmdLen"]


def send(sock, frame, timeout=3.0):
    sock.sendall(json.dumps(frame, separators=(",", ":")).encode("ascii"))
    return read_json_object(sock, timeout)


def add_rcc(sock, instructions, pack_id, empty_list=True):
    frame = {"dsID": CMD_DSID, "reqType": "AddRCC", "emptyList": "1" if empty_list else "0",
             "packID": str(pack_id), "instructions": instructions}
    print("SEND", json.dumps(frame))
    reply = send(sock, frame)
    print("RECV", json.dumps(reply))
    return reply


def monitor(sock, seconds, target=None, joint_idx=None, world_idx=None):
    last = None
    t0 = time.time()
    pack = 1000
    while time.time() - t0 < seconds:
        v = query(sock, STATE + JOINTS + WORLD, pack)
        pack += 1
        key = (tuple(v[a] for a in STATE) + tuple(round(float(v[a]), 2) for a in JOINTS)
               + tuple(round(float(v[a]), 1) for a in WORLD))
        if key != last:
            print(f"t={time.time() - t0:6.2f}s mode={v['curMode']} alarm={v['curAlarm']} "
                  f"moving={v['isMoving']} queue={v['RemoteCmdLen']} "
                  f"J=" + " ".join(f"{float(v[a]):8.3f}" for a in JOINTS)
                  + " | W=" + " ".join(f"{float(v[a]):8.2f}" for a in WORLD), flush=True)
            last = key
        if target is not None and v["isMoving"] == "0":
            name = WORLD[world_idx] if world_idx is not None else JOINTS[joint_idx]
            if abs(float(v[name]) - target) < 0.05:
                print(f"REACHED target {target:.3f} on {name}", flush=True)
                return True
        time.sleep(0.2)
    print("monitor window ended", flush=True)
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host")
    ap.add_argument("--port", type=int, default=9760)
    ap.add_argument("--joint", type=int, default=6, choices=range(1, 7))
    ap.add_argument("--delta", type=float, default=5.0)
    ap.add_argument("--speed", type=float, default=5.0)
    ap.add_argument("--linear", choices=["x", "y", "z"],
                    help="straight-line move (action 10) along this world axis instead of a joint move")
    ap.add_argument("--dist", type=float, default=10.0, help="mm for --linear")
    ap.add_argument("--monitor", type=float, default=20.0, help="seconds to watch afterwards")
    ap.add_argument("--clear", action="store_true", help="only empty the remote queue")
    ap.add_argument("--monitor-only", action="store_true")
    args = ap.parse_args()

    if abs(args.delta) > 10 or not (0 < args.speed <= 10):
        sys.exit("refused: this test allows |delta| <= 10 degrees and 0 < speed <= 10 %")
    if abs(args.dist) > 20:
        sys.exit("refused: this test allows |dist| <= 20 mm")

    with socket.create_connection((args.host, args.port), timeout=3.0) as sock:
        if args.monitor_only:
            monitor(sock, args.monitor)
            return
        if args.clear:
            add_rcc(sock, [], 1, empty_list=True)
            monitor(sock, 2)
            return

        now = query(sock, STATE + JOINTS, 0)
        joints = [float(now[a]) for a in JOINTS]
        print("BEFORE", {k: now[k] for k in STATE}, "J=", [round(j, 3) for j in joints])
        if now["curAlarm"] != "0":
            sys.exit(f"refused: controller has alarm {now['curAlarm']}")
        if now["isMoving"] != "0":
            sys.exit("refused: arm is already moving")

        if args.linear:
            w = query(sock, WORLD, 1)
            pose = [float(w[a]) for a in WORLD]
            print("BEFORE world XYZUVW", [round(p, 3) for p in pose])
            widx = "xyz".index(args.linear)
            tgt = pose[:]
            tgt[widx] += args.dist
            inst = {"oneshot": "1", "action": "10"}
            for i, val in enumerate(tgt):
                inst[f"m{i}"] = f"{val:.3f}"
            inst.update({"m6": "0", "m7": "0", "ckStatus": "0x3F", "speed": f"{args.speed:.1f}",
                         "delay": "0.0", "coord": "0", "tool": "0", "smooth": "0"})
            add_rcc(sock, [inst], 2, empty_list=True)
            monitor(sock, args.monitor, target=tgt[widx], world_idx=widx)
            return

        idx = args.joint - 1
        target = joints[:]
        target[idx] += args.delta
        inst = {"oneshot": "1", "action": "4"}
        for i, val in enumerate(target):
            inst[f"m{i}"] = f"{val:.3f}"
        inst.update({"m6": "0", "m7": "0", "ckStatus": "0x3F", "speed": f"{args.speed:.1f}",
                     "delay": "0.0", "coord": "0", "tool": "0", "smooth": "0"})
        reply = add_rcc(sock, [inst], 1, empty_list=True)
        if reply.get("cmdReply", [None, None])[-1] != "ok":
            print("controller did not answer ok; watching anyway")
        monitor(sock, args.monitor, target=target[idx], joint_idx=idx)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
