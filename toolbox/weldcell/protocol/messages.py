"""Frame and instruction builders for the Huacheng remote protocol. Pure functions, no I/O.

Each builder says whether it has been VERIFIED on this robot (software
HC-QC-RX-7.8.07-master-F2.4.1) or is only FROM THE MANUAL. The manual has already
been wrong once (action 51 units), so treat manual-only builders as untested.

Every value goes on the wire as a string, as in the working scripts.
"""

DSID_MONITOR = "www.hc-system.com.RemoteMonitor"
DSID_COMMAND = "www.hc-system.com.HCRemoteCommand"
DSID_CAMERA = "www.hc-system.com.cam"

MODE_NAMES = {"0": "none", "1": "manual", "2": "automatic", "3": "stop",
              "7": "auto-running", "8": "step-by-step", "9": "single loop"}
MODE_RUNNING = "7"

JOINTS = [f"axis-{i}" for i in range(6)]
WORLD = [f"world-{i}" for i in range(6)]
TORQUES = [f"curTorque-{i}" for i in range(6)]
STATE = ["curMode", "curAlarm", "isMoving", "RemoteCmdLen"]

TORQUE_RATED = 2580          # counts = 1x rated torque (protocol manual; the main manual says 2508)
MOTION_ACTIONS = ("4", "10", "17")


def alarm_text(code):
    code = int(code)
    if code == 0:
        return "no alarm"
    if code == 7:
        return "emergency stop"
    if 120 <= code <= 127:
        return f"J{code - 119} motion overspeed (track acceleration too high)"
    if code == 221:
        return "route re-plan error (alarm 221)"
    return f"alarm {code}"


# ------------------------------------------------------------------- frames


def query_frame(addrs, pack_id):
    """VERIFIED. Ask for `toolCoord` on its own: it answers with three values."""
    return {"dsID": DSID_MONITOR, "reqType": "query", "packID": str(pack_id), "queryAddr": list(addrs)}


def command_frame(name, *args, pack_id):
    """VERIFIED for actionStop. Others are from the manual."""
    return {"dsID": DSID_MONITOR, "reqType": "command", "packID": str(pack_id),
            "cmdData": [name] + [str(a) for a in args]}


def add_rcc_frame(instructions, pack_id, clear=False):
    """VERIFIED. clear=True empties the queue first (it does NOT stop a move already running)."""
    return {"dsID": DSID_COMMAND, "reqType": "AddRCC", "emptyList": "1" if clear else "0",
            "packID": str(pack_id), "instructions": list(instructions)}


def heartbeat_frame():
    """FROM THE MANUAL, never sent to this robot. Once started it must repeat within 10 s
    or the controller alarms, so the client does not use it by default."""
    return {"dsID": DSID_MONITOR, "reqType": "heartbreak"}


# ------------------------------------------------------------- instructions


def _check_smooth(smooth):
    s = int(smooth)
    if not 0 <= s <= 9:
        raise ValueError(f"smooth must be 0..9, got {smooth}")
    return str(s)


def _check_percent(speed_percent):
    v = float(speed_percent)
    if not 0.0 < v <= 100.0:
        raise ValueError(f"percent speed must be in (0, 100], got {speed_percent}")
    return f"{v:.1f}"                      # controller resolution is 0.1 %


def _motion(action, values, speed_percent, smooth, delay, tool, coord, ext):
    inst = {"oneshot": "1", "action": action}
    for k, val in enumerate(values):
        inst[f"m{k}"] = f"{float(val):.3f}"
    inst["m6"], inst["m7"] = (f"{float(ext[0]):.3f}", f"{float(ext[1]):.3f}") if ext else ("0", "0")
    inst.update({"ckStatus": "0xFF" if ext else "0x3F", "speed": _check_percent(speed_percent),
                 "delay": f"{float(delay):.1f}", "coord": str(int(coord)), "tool": str(int(tool)),
                 "smooth": _check_smooth(smooth)})
    return inst


def joint_move(joints_deg, speed_percent, smooth=0, delay=0.0, ext=None):
    """VERIFIED (action 4). Six joint angles in degrees. `ext` = (J7, J8) is from the manual."""
    if len(joints_deg) != 6:
        raise ValueError("need six joint angles")
    return _motion("4", joints_deg, speed_percent, smooth, delay, 0, 0, ext)


def linear_move(pose, speed_percent=1.0, smooth=0, delay=0.0, tool=0, coord=0, ext=None):
    """VERIFIED (action 10) with tool 0, coord 0. Pose = X, Y, Z mm and U, V, W degrees.
    The percent speed is ignored while physical speed (action 51) is on.
    `smooth` belongs to the junction at the END of this piece: 0 = exact stop, 9 = pass through."""
    if len(pose) != 6:
        raise ValueError("need X, Y, Z, U, V, W")
    return _motion("10", pose, speed_percent, smooth, delay, tool, coord, ext)


def arc_move(via_pose, end_pose, speed_percent=1.0, smooth=0, delay=0.0, tool=0, coord=0):
    """VERIFIED 2026-11-13 (action 17). Circular arc from where the arm is, through `via_pose`
    (m0..m5), to `end_pose` (m0_p..m5_p). With action 51 on it runs at real mm/s and is NOT held
    back by the instruction-rate cap: a 100 mm circle as four arcs ran at 120 mm/s within 0.24 mm,
    where 72 straight pieces topped out at 33 mm/s. Three quirks, all handled by the post-processor:
      * the first arc of a batch often goes the LONG way round unless a straight line (action 10)
        comes before it in the same AddRCC frame;
      * arcs of 180 degrees or more went either way at random: keep each arc under 180 (use 90);
      * the tool yaw W ends at 0 whatever is sent, so arc work has to be planned with W = 0."""
    inst = _motion("17", via_pose, speed_percent, smooth, delay, tool, coord, None)
    for k, val in enumerate(end_pose):
        inst[f"m{k}_p"] = f"{float(val):.3f}"
    inst["m6_p"], inst["m7_p"] = "0", "0"
    return inst


def physical_speed(mm_per_s=0.0, on=True):
    """VERIFIED (action 51). The wire value is mm/s x 1000 ("5000" = 5 mm/s); the manual's
    "1234 = 1.234 m/s" is wrong by 1000. Stays in force until switched off, and survives a
    queue clear and an alarm, so always send it explicitly before a move that depends on it."""
    v = float(mm_per_s)
    if on and not 0.0 < v <= 2000.0:
        raise ValueError(f"physical speed must be in (0, 2000] mm/s, got {v}")
    return {"oneshot": "1", "action": "51", "isUse": "1" if on else "0", "speed": str(int(round(v * 1000)))}


def set_output(point, on, kind=0, delay=0.0):
    """FROM THE MANUAL (action 200), never tried. kind 0 = Y output, 5 = M, 7 = EUY.
    The manual's point numbering ("0~32 corresponding to 010-047") must be confirmed
    with a lamp or meter before it is trusted with a contactor."""
    return {"oneshot": "1", "action": "200", "type": str(int(kind)), "io_status": "1" if on else "0",
            "point": str(int(point)), "delay": f"{float(delay):g}"}


def wait_input(point, state=1, limit_s=0.0, kind=0):
    """FROM THE MANUAL (action 100). state 0 off, 1 on, 2 rising, 3 falling. limit_s 0 = wait forever."""
    return {"oneshot": "1", "action": "100", "type": str(int(kind)), "point": str(int(point)),
            "io_status": str(int(state)), "limit": f"{float(limit_s):.1f}",
            "isUnlimit": "1" if limit_s <= 0 else "0"}


def dwell(seconds):
    """FROM THE MANUAL (action 100, type 100 = pure delay), 0.1 s resolution."""
    return {"oneshot": "1", "action": "100", "type": "100", "point": "0", "io_status": "0",
            "limit": f"{float(seconds):.1f}", "isUnlimit": "0"}


def stop_on_input(point, state=1, on=True):
    """FROM THE MANUAL (action 52): stop the running move when input `point` reaches `state`.
    This is the hook for wire touch sensing and a collision clutch handled in the controller."""
    return {"oneshot": "1", "action": "52", "isUse": "1" if on else "0",
            "ioNumber": str(int(point)), "io_status": str(int(state))}


def is_motion(instruction):
    return str(instruction.get("action")) in MOTION_ACTIONS
