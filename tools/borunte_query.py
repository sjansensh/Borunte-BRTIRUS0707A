"""Read-only status query for a Borunte / Huacheng HC robot controller.

Sends only `reqType: query` frames on the JSON remote protocol (Monitor
Ethernet port, default TCP 9760). It never sends a command or a motion
instruction, so it cannot move the arm or change any setting.

Usage:
    python borunte_query.py <robot-ip> [--port 9760] [--watch SECONDS]

Protocol reference: ../manuals/borunte_remote_communication_protocol_manual_v1_0_2023_8_1_en.txt
"""
import argparse
import json
import socket
import sys
import time

DSID = "www.hc-system.com.RemoteMonitor"

IDENTITY = ["version", "machineName", "curMode", "origin", "curAlarm", "isMoving",
            "axisNum", "boardIONum", "RemoteCmdLen"]
JOINTS = [f"axis-{i}" for i in range(6)]
WORLD = [f"world-{i}" for i in range(6)]
IO = ["input-0", "output-0"]

MODES = {"0": "none", "1": "manual", "2": "automatic", "3": "stop",
         "7": "auto-running", "8": "step-by-step", "9": "single loop"}


def read_json_object(sock, timeout):
    """Read one JSON object; the protocol has no length prefix or terminator."""
    sock.settimeout(timeout)
    buf = b""
    while True:
        chunk = sock.recv(4096)
        if not chunk:
            raise ConnectionError(f"connection closed, partial reply: {buf!r}")
        buf += chunk
        try:
            return json.loads(buf.decode("utf-8", errors="replace"))
        except json.JSONDecodeError:
            continue  # reply not complete yet


def query_raw(sock, addrs, pack_id, timeout=3.0):
    frame = {"dsID": DSID, "reqType": "query", "packID": str(pack_id), "queryAddr": addrs}
    sock.sendall(json.dumps(frame, separators=(",", ":")).encode("ascii"))
    reply = read_json_object(sock, timeout)
    data = reply.get("queryData")
    if data is None:
        raise ValueError(f"unexpected reply: {reply}")
    return data


def query(sock, addrs, pack_id, timeout=3.0):
    data = query_raw(sock, addrs, pack_id, timeout)
    if len(data) != len(addrs):
        raise ValueError(f"asked for {len(addrs)} values {addrs}, got {len(data)}: {data}")
    return dict(zip(addrs, data))


def snapshot(sock, pack_id):
    out = {}
    for group in (IDENTITY, JOINTS, WORLD, IO):
        out.update(query(sock, group, pack_id))
        pack_id += 1
    # toolCoord answers with three values (tool, workbench, collaborative desk),
    # so it has to be asked on its own.
    out["toolCoord"] = query_raw(sock, ["toolCoord"], pack_id)
    return out


def show(values):
    mode = values.get("curMode", "?")
    print(f"version      {values.get('version')}")
    print(f"machine      {values.get('machineName')}")
    print(f"mode         {mode} ({MODES.get(str(mode), 'unknown')})")
    print(f"origin       {values.get('origin')}")
    print(f"alarm        {values.get('curAlarm')}")
    print(f"moving       {values.get('isMoving')}")
    print(f"axes         {values.get('axisNum')}   IO boards {values.get('boardIONum')}")
    print(f"tool/coord   {values.get('toolCoord')}")
    print(f"remote queue {values.get('RemoteCmdLen')}")
    print("joints  J1..J6  " + "  ".join(str(values.get(a)) for a in JOINTS))
    print("world   XYZUVW  " + "  ".join(str(values.get(a)) for a in WORLD))
    print(f"inputs  1-32    {values.get('input-0')}")
    print(f"outputs 1-32    {values.get('output-0')}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host")
    ap.add_argument("--port", type=int, default=9760)
    ap.add_argument("--watch", type=float, default=0,
                    help="repeat the position read every SECONDS until Ctrl+C")
    ap.add_argument("--raw", action="store_true", help="print the raw value dictionary")
    args = ap.parse_args()

    try:
        sock = socket.create_connection((args.host, args.port), timeout=3.0)
    except OSError as e:
        sys.exit(f"could not connect to {args.host}:{args.port}: {e}")
    with sock:
        values = snapshot(sock, 0)
        print(json.dumps(values, indent=2) if args.raw else "", end="")
        if not args.raw:
            show(values)
        pack_id = 100
        while args.watch > 0:
            time.sleep(args.watch)
            v = query(sock, JOINTS + WORLD + ["isMoving"], pack_id)
            pack_id += 1
            print("J " + " ".join(f"{v[a]:>9}" for a in JOINTS)
                  + " | W " + " ".join(f"{v[a]:>9}" for a in WORLD)
                  + f" | moving {v['isMoving']}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
