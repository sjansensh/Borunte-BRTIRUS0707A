"""A fake Borunte / Huacheng controller that speaks the same JSON protocol.

Purpose: develop and test everything above the wire with no robot connected. It
copies the behaviour OBSERVED on the real controller on 2026-11-13, quirks included:

  * bare JSON objects, no terminator; no reply to a frame without packID
  * every value is a string; positions have six decimals
  * `toolCoord` answers with three values, so a mixed query comes back too long
  * the remote queue only runs in mode 7 (a program waiting on "Long DIS CMD")
  * RemoteCmdLen counts the piece being executed
  * AddRCC with an empty list and emptyList 1 clears the queue, answers WITHOUT a
    cmdReply, and does not stop the move that is already running
  * actionStop halts the arm and drops the mode from 7 to 2; it does not clear the
    queue; with an alarm active it answers "ok" and changes nothing
  * action 51 speed is mm/s x 1000, overrides the percent speed, and stays on across
    a queue clear and an alarm
  * `smooth` 0 = exact stop with a short dwell, 5 = slows by about a third,
    9 = passes through; a 90 degree corner slows further
  * a straight line that needs a joint to turn faster than it can raises alarm
    120 + joint index (123 = J4), which is what a line through J5 = 0 does
  * joint torque readback is unsigned, depends on the direction of travel, swings
    during acceleration and relaxes for a second or two after a stop
  * the controller gets through only about 7 motion instructions a second, so a path
    fed as short pieces tops out near piece length / 0.14 s whatever speed is asked
  * startButton from the PC restarts the program (mode 2 -> 7) and the queue, which
    actionStop did NOT empty, then runs: clear it before any restart
  * the arc instruction (action 17) goes through a middle point to an end point at
    real mm/s without the instruction-rate cap; the first arc of a frame goes the
    long way round unless a straight line precedes it in the same frame; the tool
    yaw W ends at 0 whatever was sent
  * when an alarm clears, whatever is still queued runs by itself
  * clearAlarm with no arguments answers ["clearAlarm", "err", "Wrong cmdData size!"]

What it does NOT know: anything not yet tried on the real controller. With
`verified_only=True` (the default) those paths raise `UnverifiedBehaviour` instead of
guessing, so code tested here cannot quietly depend on a guess. Pass
`verified_only=False` to get the manual's description of outputs, waits, stop-on-input,
data addresses and the start/clear commands.

Numbers such as speeds per percent and acceleration are fitted to a handful of
measurements. They are good enough to exercise logic, not to predict cycle times.
"""
import json
import math
import random
import socket
import threading

import numpy as np

from . import messages as m
from .transport import JsonStream, encode
from ..frames.arcs import Arc3
from ..frames.transforms import pose_to_matrix, matrix_to_pose, interpolate, rotation_angle_deg
from ..kinematics.model import ArmModel, DATASHEET_LIMITS

HOME = [0.001, -0.021, -34.821, 0.001, 0.002, 0.001]         # as delivered: on the wrist singularity
WORK = [0.0, -20.0, -30.0, 0.0, -40.0, 0.0]                  # a sensible non-singular pose for tests
ALARM_UNREACHABLE = 9001                                     # invented code: real one unknown

MM_S_PER_PERCENT = 7.9                                       # line speed per percent (measured at 1.0 %)
DEG_S_PER_PERCENT = (2.13, 3.2, 3.2, 1.28, 1.28, 1.4)        # joint moves, from five timed moves
LINE_ACCEL = 40.0                                            # mm/s^2, from one 10 mm move
JOINT_ACCEL = 15.0                                           # deg/s^2 of the leading joint
STOP_DWELL = 0.3                                             # s, observed at a smooth-0 junction
MIN_PIECE_S = 0.14                                           # s per motion instruction (about 7 per second,
                                                             # measured on 72- and 24-piece circles)
CONTACT_STIFFNESS = 370.0                                    # counts per mm pressed into a rigid surface
                                                             # (9 mm into the steel table read about 3,300)
REST_TORQUE = (4.0, 245.0, 452.0, 51.0, 128.0, 133.0)        # counts at rest, home pose
FRICTION = (20.0, 240.0, 235.0, 40.0, 60.0, 50.0)            # direction-dependent part
INERTIA = (6.0, 22.0, 22.0, 5.0, 5.0, 4.0)                   # counts per deg/s^2
NOISE = (5.0, 16.0, 17.0, 8.0, 8.0, 7.0)                     # std dev at rest


class UnverifiedBehaviour(Exception):
    """Code under test relied on something that has never been tried on the real controller."""


def junction_factor(smooth, angle_deg):
    """Fraction of cruise speed carried through a junction (fitted to the stream and corner tests)."""
    s = int(smooth)
    if s <= 0:
        return 0.0
    straight = 0.64 * s / 5.0 if s <= 5 else 0.64 + (s - 5) * 0.09
    corner = max(0.1, 1.0 - 0.31 * min(angle_deg, 180.0) / 90.0)
    return min(1.0, straight) * corner


class FakeController:
    def __init__(self, clock, joints=WORK, mode="7", model=None, verified_only=True, seed=1):
        self.clock = clock
        # the controller's own limits are wider than the working limits the toolbox enforces
        self.model = model or ArmModel(limits=DATASHEET_LIMITS)
        self.verified_only = verified_only
        self.rng = random.Random(seed)
        self.lock = threading.RLock()
        self.q = [float(a) for a in joints]
        self.mode = str(mode)
        self.alarm = 0
        self.queue = []
        self.active = None
        self.settle_until = -1.0
        self.phys_on, self.phys_mm_s = False, 0.0
        self.outputs, self.inputs = 2, 0            # output-0 read 2 on the real robot at rest
        self.addr = {}
        self.stop_input = None                      # (point, state) armed by action 52
        self.t = clock.now()
        self.speed_deg_s = [0.0] * 6
        self._prev_speed = [0.0] * 6
        self._fric = [0.0] * 6                      # relaxing friction state, -1..1
        self._push = [0.0] * 6
        self._push_until = [math.inf] * 6
        self._tq = list(REST_TORQUE)
        self._tq_f = list(REST_TORQUE)
        self._orphan = False                        # the running piece was cleared out of the queue
        self._carry = 0.0                           # speed carried through a blended junction
        self._world_hint = matrix_to_pose(self.model.fk(self.q), hint=[0, 0, 0, 180, 0, 180])
        self.drop_replies = 0                       # test hook: swallow this many replies
        self.trace = None                           # set to [] to record (t, x, y, z, speed)
        self._p_prev = None
        self.output_log = []                        # (t, point, on) for every output change
        self.surface_z = None                       # test hook: a rigid horizontal surface under the flange
        self.frames_seen = 0

    # ----------------------------------------------------- pendant / test hooks

    def pendant_start(self):
        """START pressed with the key at AUTO and the pcremote program loaded."""
        with self.lock:
            self._advance()
            if self.alarm == 0 and self.mode in ("2", "7"):
                self.mode = "7"

    def pendant_stop(self):
        """STOP on the pendant: clears an alarm and ends the program (mode 2)."""
        with self.lock:
            self._advance()
            self.alarm, self.active = 0, None
            self.mode = "2" if self.mode in ("2", "7") else self.mode

    def alarm_goes_away(self):
        """An alarm clears without STOP being pressed (seen on the arm after alarm 221): the mode
        stays 7, so whatever is still queued starts moving by itself."""
        with self.lock:
            self._advance()
            self.alarm = 0

    def push(self, joint, counts, duration=None):
        """Something leans on the arm: adds `counts` of torque to a joint (0-based)."""
        with self.lock:
            self._advance()
            self._push[joint] = float(counts)
            self._push_until[joint] = math.inf if duration is None else self.t + duration

    def set_input(self, point, on):
        with self.lock:
            self._advance()
            self.inputs = (self.inputs | (1 << point)) if on else (self.inputs & ~(1 << point))

    def world(self):
        with self.lock:
            self._advance()
            return self._world()

    # ---------------------------------------------------------------- protocol

    def handle(self, frame):
        """One received frame -> reply dict, or None when the controller would stay silent."""
        with self.lock:
            self._advance()
            self.frames_seen += 1
            kind = frame.get("reqType", frame.get("cmdType"))
            if kind == "query":
                reply = self._query(frame)
            elif kind == "command":
                reply = self._command(frame)
            elif kind == "AddRCC":
                reply = self._add_rcc(frame)
            elif kind == "heartbreak":
                raise UnverifiedBehaviour("heartbeat has never been sent to the real controller")
            else:
                raise UnverifiedBehaviour(f"reqType {kind!r}")
            if "packID" not in frame:
                return None
            if self.drop_replies > 0:
                self.drop_replies -= 1
                return None
            reply["packID"] = frame["packID"]
            return reply

    def _query(self, frame):
        data = []
        for a in frame.get("queryAddr", []):
            data.extend(self._value(a))
        return {"dsID": frame.get("dsID"), "reqType": "query", "queryData": data}

    def _value(self, a):
        if a == "toolCoord":
            return ["0", "0", "0"]
        simple = {"version": "HC-QC-RX-7.8.07-master-F2.4.1", "machineName": "fake-0707A",
                  "curMode": self.mode, "origin": "1", "curAlarm": str(self.alarm),
                  "isMoving": "1" if self._is_moving() else "0", "axisNum": "6", "boardIONum": "1",
                  "RemoteCmdLen": str(len(self.queue)), "input-0": str(self.inputs),
                  "output-0": str(self.outputs)}
        if a in simple:
            return [simple[a]]
        name, _, idx = a.partition("-")
        if idx.isdigit():
            i = int(idx)
            if name == "axis":
                return [f"{self.q[i]:.6f}" if i < 6 else "0.000000"]
            if name == "world":
                return [f"{self._world()[i]:.6f}" if i < 6 else "0.000000"]
            if name == "curTorque":
                return [str(int(round(self._tq[i]))) if i < 6 else "0"]
            if name == "Addr" and not self.verified_only:
                return [str(self.addr.get(i, 0))]
        raise UnverifiedBehaviour(f"query address {a!r} has not been read from the real controller")

    def _command(self, frame):
        data = frame.get("cmdData", [])
        name = data[0] if data else ""
        reply = {"dsID": frame.get("dsID"), "reqType": "command", "cmdReply": [name, "ok"]}
        if name == "actionStop":
            if self.alarm == 0:                       # with an alarm: "ok", but nothing changes
                self.active = None
                self.speed_deg_s = [0.0] * 6
                if self.mode == "7":
                    self.mode = "2"
            return reply
        if name == "clearAlarm" and len(data) == 1:    # observed: the no-argument form is refused
            reply["cmdReply"] = [name, "err", "Wrong cmdData size!"]
            return reply
        if name == "startButton":                  # verified 2026-11-13: mode 2 -> 7, queue then runs
            if self.alarm == 0 and self.mode == "2":
                self.mode = "7"
            return reply
        if self.verified_only:
            raise UnverifiedBehaviour(f"command {name!r} has not been tried on the real controller")
        if name == "stopButton":
            self.alarm, self.active = 0, None
            self.mode = "2" if self.mode in ("2", "7") else self.mode
        elif name == "clearAlarm":
            self.alarm = 0
        elif name == "modifyOutput":
            self._set_output(int(data[2]), data[3] == "1")
        elif name == "rewriteData":
            self.addr[int(data[1])] = int(data[2])
        elif name == "rewriteDataList":
            for k in range(int(data[2])):
                self.addr[int(data[1]) + k] = int(data[4 + k])
        else:
            reply["cmdReply"] = [name, "err", "unknown command"]
        return reply

    def _add_rcc(self, frame):
        insts = frame.get("instructions", [])
        if str(frame.get("emptyList", "0")) == "1":
            self.queue = []                            # the running piece carries on (see `active`)
            self._orphan = self.active is not None
        reply = {"dsID": frame.get("dsID"), "reqType": "AddRCC"}
        if not insts:
            return reply                               # observed: no cmdReply for an empty list
        for inst in insts:
            self._validate(inst)
        prev = None                                # the motion before each one, within THIS frame
        for inst in insts:
            inst = dict(inst)
            if m.is_motion(inst):
                inst["_after"] = prev
                prev = str(inst["action"])
            self.queue.append(inst)
        reply["cmdReply"] = ["AddRCC", "ok"]
        return reply

    def _validate(self, inst):
        act = str(inst.get("action"))
        if str(inst.get("oneshot")) != "1":
            raise UnverifiedBehaviour("only oneshot 1 instructions have been tried")
        if act in ("4", "10", "17"):
            for k in range(6):
                float(inst[f"m{k}"])
                if act == "17":
                    float(inst[f"m{k}_p"])
            if str(inst.get("ckStatus")) != "0x3F":
                raise UnverifiedBehaviour(f"ckStatus {inst.get('ckStatus')!r}: only \"0x3F\" has been tried")
            if act in ("10", "17") and (inst.get("tool") != "0" or inst.get("coord") != "0"):
                raise UnverifiedBehaviour("lines and arcs have only been tried with tool 0, coord 0")
            if not 0 <= int(inst.get("smooth", "0")) <= 9:
                raise ValueError("smooth out of range")
        elif act == "51":
            int(inst["speed"])
        elif act in ("200", "100", "52") and not self.verified_only:
            pass
        else:
            raise UnverifiedBehaviour(f"action {act} has not been tried on the real controller")

    # -------------------------------------------------------------- simulation

    def _world(self):
        self._world_hint = matrix_to_pose(self.model.fk(self.q), hint=self._world_hint)
        return self._world_hint

    def _is_moving(self):
        return self.active is not None or (self.t < self.settle_until and bool(self.queue))

    def _set_output(self, point, on):
        self.output_log.append((self.t, point, on))
        self.outputs = (self.outputs | (1 << point)) if on else (self.outputs & ~(1 << point))

    def _advance(self):
        now = self.clock.now()
        while self.t < now - 1e-12:
            dt = min(0.004, now - self.t)
            self._step(dt)
            self.t += dt
        self.t = max(self.t, now)

    def _step(self, dt):
        before = list(self.q)
        if self.alarm == 0 and self.mode == "7":
            self._execute(dt)
        elif self.mode != "7":
            self.active = None
        self.speed_deg_s = [(b - a) / dt for a, b in zip(before, self.q)]
        self._torque(dt)
        if self.trace is not None:
            p = self.model.fk(self.q)[:3, 3]
            v = float(np.linalg.norm(p - self._p_prev)) / dt if self._p_prev is not None else 0.0
            self._p_prev = p
            self.trace.append((self.t + dt, float(p[0]), float(p[1]), float(p[2]), v))

    def _execute(self, dt):
        if self.active is None:
            if self.t < self.settle_until:
                return
            carry, self._carry = self._carry, 0.0
            while self.queue and self.active is None:
                inst = self.queue[0]
                if m.is_motion(inst):
                    self._begin(inst, carry)
                else:
                    if not self._instant(inst):
                        return                         # a wait that has not been satisfied yet
                    self.queue.pop(0)
            if self.active is None:
                return
        a = self.active
        if a["delay"] > 0:
            a["delay"] -= dt
            return
        if self.stop_input is not None and bool(self.inputs >> self.stop_input[0] & 1) == self.stop_input[1]:
            self._finish(reached=False)                # action 52: stop this move where it is
            return
        v_end = self._junction_speed(a)
        remaining = max(a["L"] - a["s"], 0.0)
        allowed = math.sqrt(v_end ** 2 + 2.0 * a["acc"] * remaining)
        a["v"] = min(a["v"] + a["acc"] * dt, a["cruise"], allowed)
        v = max(a["v"], 1e-6)
        used = min(dt, remaining / v)                  # the piece may end part-way through this step
        s_new = min(a["s"] + v * used, a["L"])
        q_new = self._joints_at(a, s_new)
        if q_new is None:
            self._alarm(ALARM_UNREACHABLE)
            return
        for k in range(6):
            if abs(q_new[k] - self.q[k]) / max(used, 1e-4) > self.model.max_speed[k] * 1.001:
                self._alarm(120 + k)                       # Err120..127: axis overspeed
                return
        self.q, a["s"] = q_new, s_new
        if a["s"] >= a["L"] - 1e-9:
            self._finish(reached=True, v_end=v_end)
            if self._carry > 0 and dt - used > 1e-9:
                self._execute(dt - used)               # blended junction: carry on into the next piece

    def _alarm(self, code):
        """The move in hand is abandoned; whatever was queued behind it STAYS queued."""
        a = self.active
        if a is not None and self.queue and self.queue[0] is a["inst"]:
            self.queue.pop(0)
        self.alarm, self.active, self._orphan = code, None, False

    def _begin(self, inst, carry):
        act = str(inst["action"])
        target = [float(inst[f"m{k}"]) for k in range(6)]
        pct = float(inst["speed"])
        if act == "4":
            d = [b - a for a, b in zip(self.q, target)]
            L = max(abs(x) for x in d)
            cruise = min((pct * DEG_S_PER_PERCENT[k] * L / abs(d[k]) for k in range(6) if abs(d[k]) > 1e-9),
                         default=1.0)
            self.active = {"kind": "joint", "q0": list(self.q), "q1": target, "L": L, "acc": JOINT_ACCEL,
                           "cruise": cruise, "dir": None}
        elif act == "17":
            end = [float(inst[f"m{k}_p"]) for k in range(6)]
            end[5] = 0.0                               # observed: W ends at 0 whatever is sent
            Ta, Tb = self.model.fk(self.q), pose_to_matrix(end)
            arc = Arc3(Ta[:3, 3], target[:3], end[:3])
            if abs(arc.sweep_deg) >= 179.0:
                raise UnverifiedBehaviour("arcs of 180 degrees or more went either way at random on the arm")
            if inst.get("_after") not in ("10", "17"):   # no straight lead-in in this frame: long way round
                arc = Arc3(Ta[:3, 3], target[:3], end[:3], long_way=True)
            cruise = self.phys_mm_s if self.phys_on else pct * MM_S_PER_PERCENT
            self.active = {"kind": "arc", "Ta": Ta, "Tb": Tb, "arc": arc, "L": arc.length, "acc": LINE_ACCEL,
                           "cruise": cruise, "dir": arc.tangent(1.0)}
        else:
            Ta, Tb = self.model.fk(self.q), pose_to_matrix(target)
            L = float(np.linalg.norm(Tb[:3, 3] - Ta[:3, 3]))
            cruise = self.phys_mm_s if self.phys_on else pct * MM_S_PER_PERCENT
            if L > 1e-6:
                cruise = min(cruise, L / MIN_PIECE_S)    # instruction throughput cap
            direction = (Tb[:3, 3] - Ta[:3, 3]) / L if L > 1e-9 else None
            if L < 1e-6:                               # pure re-orientation: measure it in degrees
                L, cruise = rotation_angle_deg(Ta[:3, :3], Tb[:3, :3]), 30.0
            self.active = {"kind": "line", "Ta": Ta, "Tb": Tb, "L": L, "acc": LINE_ACCEL,
                           "cruise": cruise, "dir": direction}
        self.active.update({"s": 0.0, "v": min(carry, self.active["cruise"]), "delay": float(inst.get("delay", 0)),
                            "smooth": int(inst.get("smooth", "0")), "inst": inst})
        self._orphan = False
        if self.active["L"] < 1e-9:
            self._finish(reached=True, v_end=0.0)

    def _joints_at(self, a, s):
        f = s / a["L"] if a["L"] > 0 else 1.0
        if a["kind"] == "joint":
            return [x + (y - x) * f for x, y in zip(a["q0"], a["q1"])]
        T = interpolate(a["Ta"], a["Tb"], f)
        if a["kind"] == "arc":
            T[:3, 3] = a["arc"].point(f)
        return self.model.ik(T, self.q)

    def _next_motion(self):
        start = 0 if self._orphan else 1
        for inst in self.queue[start:]:
            if m.is_motion(inst):
                return inst
            if str(inst.get("action")) != "51":
                return None                            # an output or wait forces a stop first
        return None

    def _junction_speed(self, a):
        if a["smooth"] == 0 or a["kind"] == "joint":
            return 0.0
        nxt = self._next_motion()
        if nxt is None or str(nxt["action"]) not in ("10", "17") or a["dir"] is None:
            return 0.0
        end = a["Tb"][:3, 3]
        nxt_p = np.array([float(nxt[f"m{k}"]) for k in range(3)])
        if str(nxt["action"]) == "17":                 # leaves along the next arc's starting tangent
            try:
                d = Arc3(end, nxt_p, [float(nxt[f"m{k}_p"]) for k in range(3)]).tangent(0.0)
            except ValueError:
                return 0.0
        else:
            d = nxt_p - end
        if np.linalg.norm(d) < 1e-9:
            return 0.0
        cosang = float(np.clip(np.dot(a["dir"], d / np.linalg.norm(d)), -1.0, 1.0))
        return a["cruise"] * junction_factor(a["smooth"], math.degrees(math.acos(cosang)))

    def _finish(self, reached, v_end=0.0):
        a = self.active
        if self.queue and self.queue[0] is a["inst"]:
            self.queue.pop(0)
        self._orphan = False
        self.active = None
        self._carry = v_end if reached else 0.0
        if v_end <= 1e-9:
            self.settle_until = self.t + STOP_DWELL

    def _instant(self, inst):
        act = str(inst["action"])
        if act == "51":
            self.phys_on = inst.get("isUse") == "1"
            if self.phys_on:
                self.phys_mm_s = int(inst["speed"]) / 1000.0
            return True
        if act == "200":                               # manual: general output
            self._set_output(int(inst["point"]), inst["io_status"] == "1")
            return True
        if act == "52":                                # manual: stop the move on an input
            self.stop_input = (int(inst["ioNumber"]), inst["io_status"] == "1") if inst["isUse"] == "1" else None
            return True
        if act == "100":                               # manual: wait for an input, or a pure delay
            if "_due" not in inst:
                inst["_due"] = self.t + float(inst["limit"])
            if inst["type"] == "100":
                return self.t >= inst["_due"]
            ok = bool(self.inputs >> int(inst["point"]) & 1) == (inst["io_status"] == "1")
            return ok or (inst.get("isUnlimit") != "1" and self.t >= inst["_due"])
        return True

    def _torque(self, dt):
        press = 0.0
        if self.surface_z is not None:
            press = max(0.0, self.surface_z - float(self.model.fk(self.q)[2, 3]))
        for k in range(6):
            if self.t > self._push_until[k]:
                self._push[k] = 0.0
            v = self.speed_deg_s[k]
            acc = (v - self._prev_speed[k]) / dt
            if abs(v) > 0.002:                     # even a slow touch descent (0.05 deg/s) is "moving"
                self._fric[k] += (math.copysign(1.0, v) - self._fric[k]) * min(1.0, dt / 0.05)
            else:
                self._fric[k] *= math.exp(-dt / 1.2)      # holding torque relaxes after a stop
            signed = REST_TORQUE[k] + FRICTION[k] * self._fric[k] + INERTIA[k] * acc + self._push[k]
            if press > 0 and k in (1, 2, 4):       # the surface pushes back through J2, J3 and J5
                signed -= CONTACT_STIFFNESS * press * (1.0, 1.0, 0.7, 0, 0.5, 0)[k]
            noise = self.rng.gauss(0.0, NOISE[k] * (1.5 if abs(v) > 0.002 else 1.0))
            self._tq_f[k] += (abs(signed) - self._tq_f[k]) * min(1.0, dt / 0.012)   # drive filter
            self._tq[k] = max(0.0, self._tq_f[k] + noise)
            self._prev_speed[k] = v


# ------------------------------------------------------------------ TCP server


class FakeServer:
    """Serves a FakeController on 127.0.0.1 so the real TcpTransport can be tested.
    Accepts several clients at once, like the real controller (the watch uses its own)."""

    def __init__(self, fake, port=0):
        self.fake = fake
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind(("127.0.0.1", port))             # loopback only, never a real interface
        self._srv.listen(4)
        self.port = self._srv.getsockname()[1]
        self._stop = threading.Event()
        self._threads = []
        self._conns = []
        t = threading.Thread(target=self._accept, daemon=True)
        t.start()
        self._threads.append(t)

    def _accept(self):
        self._srv.settimeout(0.1)
        while not self._stop.is_set():
            try:
                conn, _ = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            self._conns.append(conn)
            t = threading.Thread(target=self._serve, args=(conn,), daemon=True)
            t.start()
            self._threads.append(t)

    def _serve(self, conn):
        stream = JsonStream()
        conn.settimeout(0.1)
        try:
            while not self._stop.is_set():
                try:
                    chunk = conn.recv(65536)
                except socket.timeout:
                    continue
                if not chunk:
                    return
                for frame in stream.feed(chunk):
                    try:
                        reply = self.fake.handle(frame)
                    except UnverifiedBehaviour as e:
                        reply = {"packID": frame.get("packID"), "cmdReply": ["fake", "err", str(e)]}
                    if reply is not None:
                        conn.sendall(encode(reply))
        except OSError:
            pass
        finally:
            conn.close()

    def close(self):
        self._stop.set()
        for c in self._conns:
            try:
                c.close()
            except OSError:
                pass
        self._srv.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
