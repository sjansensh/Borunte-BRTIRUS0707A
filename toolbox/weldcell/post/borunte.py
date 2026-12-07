"""Post-processor: turn a controller-neutral ToolPath into Borunte remote-queue pieces.

What it decides:
  * the flange pose for every tool-tip position (from the tool calibration), including
    the one free choice a torch leaves open, the turn about its own axis;
  * where speed changes go (action 51, always in real mm/s, never the percent field).
    The controller's speed is the speed of ITS tool point, and with tool 0 that is the
    flange. Where the torch tilts along the path (round a pipe) the flange travels
    further or less far than the tip, so the commanded speed is scaled piece by piece
    to keep the TIP at the planned speed. Defining the torch as a controller tool would
    make that unnecessary; queued moves with a tool other than 0 are untested;
  * which controller output or input each logical signal maps to. A signal with no
    point assigned is an ERROR, not a silent skip: nobody should discover at arc-on
    that the contactor output was never configured.

What it does NOT do: touch the controller. Its output is data, which is then checked
by the pre-flight (`preflight`) and streamed by protocol.streaming.

Arcs. A move with a `via` point becomes the controller's arc instruction, with three rules
learned on the arm (2026-11-13):
  * the first arc of a frame often goes the LONG way round unless a straight line comes
    before it in the same AddRCC frame, so the lead-in line and every arc and line of the
    cut are emitted as ONE piece (one frame). An arc with no line before it is an error;
  * the controller drives the tool yaw W to 0 at the end of an arc whatever is sent, so a
    job that uses arcs is planned with W = 0 throughout. For a straight torch that only
    fixes how the torch is rolled about its own axis, which the process does not care
    about but the hoses and the J6 travel do: the pre-flight shows the J6 angle it needs;
  * arcs of 180 degrees or more are refused.

Unverified parts are named in `Program.unverified` so the caller can see which
controller behaviours a job leans on before it runs (outputs, waits, 7th axis).
"""
import math
from dataclasses import dataclass, field

import numpy as np

from ..frames.transforms import (make, invert, frame_from_axis, matrix_to_pose, rotx, roty, unit, wrap180,
                                 from_rotvec)
from ..kinematics.preflight import check_linear_path
from ..paths.toolpath import Move, Signal, Wait, Check
from ..protocol import messages as m
from ..protocol.streaming import Piece


class ConfigError(Exception):
    pass


@dataclass
class CellConfig:
    flange_T_tool: np.ndarray = field(default_factory=lambda: np.eye(4))   # tool Z = out of the nozzle
    outputs: dict = field(default_factory=dict)        # logical name -> controller output point
    inputs: dict = field(default_factory=dict)         # logical name -> controller input point
    rotator: str = "pc"                                # "pc": PC drives it from Program.rotary; "axis7": controller
    tool_x_toward: object = "base"                     # "base", or a world vector the tool X axis leans toward
    max_speed: float = 250.0                           # mm/s, refuse anything faster
    min_hold: float = 0.1                              # s: the controller's delay resolution
    arc_w_zero: bool = True                            # plan any job that uses arcs with tool yaw W = 0
    tool_roll_deg: float = 0.0                         # turn of the whole tool about its own wire axis, from the
                                                       # reference set by tool_x_toward. Free for the process;
                                                       # with a bent-neck torch it decides where the flange sits


@dataclass
class Program:
    pieces: list = field(default_factory=list)         # protocol.streaming.Piece
    poses: list = field(default_factory=list)          # flange [X, Y, Z, U, V, W] of every motion, in order
    speeds: list = field(default_factory=list)         # mm/s of every motion
    checks: list = field(default_factory=list)         # (index of the piece it must precede, Check)
    rotary: list = field(default_factory=list)         # (t seconds, rotator angle deg) for a PC-driven rotator
    unverified: list = field(default_factory=list)     # controller features used that are manual-only so far
    notes: list = field(default_factory=list)          # things the operator should know about this job
    duration: float = 0.0                              # rough: motion time plus waits

    def instructions(self):
        return [i for p in self.pieces for i in p.instructions]


def flange_pose(cell, p, axis, hint=None):
    """Flange pose that puts the tool tip at `p` with the nozzle pointing along `axis`."""
    if isinstance(cell.tool_x_toward, str):
        if cell.tool_x_toward != "base":
            raise ConfigError("tool_x_toward must be 'base' or a vector")
        x_hint = np.array([-p[0], -p[1], 0.0])         # keeps J4 and J6 near zero for a straight torch
        if np.linalg.norm(x_hint) < 1.0:
            x_hint = np.array([-1.0, 0.0, 0.0])
    else:
        x_hint = np.asarray(cell.tool_x_toward, float)
    try:
        R = frame_from_axis(axis, x_hint)
    except ValueError:                                 # torch pointing straight at/away from the base
        R = frame_from_axis(axis, [0.0, 0.0, -1.0])
    if cell.tool_roll_deg:
        R = from_rotvec(math.radians(cell.tool_roll_deg) * unit(axis)) @ R
    world_T_flange = make(R, p) @ invert(np.asarray(cell.flange_T_tool, float))
    return matrix_to_pose(world_T_flange, hint=hint)


def flange_pose_w_zero(cell, p, axis, hint=None):
    """Flange pose with the tool tip at `p`, the nozzle along `axis`, and the controller's W = 0.
    With W = 0 the orientation is R = Ry(V) Rx(U); U and V follow from the torch direction, and
    the roll about the torch is whatever that leaves."""
    Tft = np.asarray(cell.flange_T_tool, float)
    a_f, d = unit(Tft[:3, 2]), unit(axis)
    A = math.hypot(a_f[1], a_f[2])
    cands = []
    if A < 1e-9:                                   # torch along the flange X axis: U is free
        u_list = [hint[3] if hint is not None else 180.0]
    else:
        if abs(d[1]) > A + 1e-9:
            raise ConfigError("this torch direction cannot be held with W = 0 (needed for arc moves)")
        phi = math.degrees(math.atan2(a_f[2], a_f[1]))
        spread = math.degrees(math.acos(max(-1.0, min(1.0, d[1] / A))))
        u_list = [-phi + spread, -phi - spread]
    for u in u_list:
        c = rotx(u) @ a_f
        if math.hypot(c[0], c[2]) < 1e-9:
            v = hint[4] if hint is not None else 0.0
        else:
            v = wrap180(math.degrees(math.atan2(d[0], d[2]) - math.atan2(c[0], c[2])))
        if abs(v) <= 90.0 + 1e-6:                  # outside this the controller would call it W = 180
            cands.append((wrap180(u), v))
    if not cands:
        raise ConfigError("no W = 0 orientation for this torch direction")
    if hint is not None:
        cands.sort(key=lambda uv: abs(wrap180(uv[0] - hint[3])) + abs(uv[1] - hint[4]))
    u, v = cands[0]
    R = roty(v) @ rotx(u)
    xyz = np.asarray(p, float) - R @ Tft[:3, 3]
    return [float(xyz[0]), float(xyz[1]), float(xyz[2]), u, v, 0.0]


def post(toolpath, cell=None):
    cell = cell or CellConfig()
    prog = Program()
    uses_arcs = any(isinstance(s, Move) and s.via is not None for s in toolpath.steps)
    w_zero = uses_arcs and cell.arc_w_zero
    if w_zero:
        prog.notes.append("planned with tool yaw W = 0 throughout, because the controller drives W to 0 on arcs; "
                          "check the J6 angle this needs in the pre-flight")
    pose_of = (lambda p, a, h: flange_pose_w_zero(cell, p, a, h)) if w_zero else \
        (lambda p, a, h: flange_pose(cell, p, a, hint=h))
    pending, speed_now, last_pose, last_t, hold, last_tip, last_axis = [], None, None, 0.0, 0.0, None, None
    batch_open = False                 # inside one AddRCC frame that holds a line followed by arcs

    def note(what):
        if what not in prog.unverified:
            prog.unverified.append(what)

    def flush_hold():
        nonlocal hold
        if hold >= cell.min_hold:
            pending.append(m.dwell(hold))
            note("action 100 delay")
            prog.duration += hold
        hold = 0.0

    for step in toolpath.steps:
        if isinstance(step, Check):
            prog.checks.append((len(prog.pieces), step))
        elif isinstance(step, Signal):
            point = cell.outputs.get(step.name)
            if point is None:
                raise ConfigError(f"no controller output is assigned to '{step.name}' in the cell config")
            flush_hold()
            pending.append(m.set_output(point, step.on))
            note("action 200 output")
            if batch_open:
                note("an output between two moves of one arc frame")
        elif isinstance(step, Wait):
            flush_hold()
            if batch_open and pending:             # close the frame: trailing outputs go with it
                prog.pieces[-1].instructions.extend(pending)
                pending = []
            batch_open = False
            if step.signal is None:
                if step.seconds >= cell.min_hold:
                    pending.append(m.dwell(step.seconds))
                    note("action 100 delay")
                    prog.duration += step.seconds
            else:
                point = cell.inputs.get(step.signal)
                if point is None:
                    raise ConfigError(f"no controller input is assigned to '{step.signal}' in the cell config")
                pending.append(m.wait_input(point, 1, step.seconds))
                note("action 100 wait for input")
        elif isinstance(step, Move):
            pose = pose_of(step.p, step.axis, last_pose)
            if step.ext is not None:
                prog.rotary.append((step.t if step.t is not None else prog.duration, float(step.ext)))
                if cell.rotator == "axis7":
                    note("7th axis in a queued move")
            moved = last_pose is None or math.dist(pose[:3], last_pose[:3]) > 1e-4 or \
                max(abs(a - b) for a, b in zip(pose[3:], last_pose[3:])) > 1e-3
            if not moved:                              # the arm holds still while the rotator turns
                if step.t is not None:
                    hold += step.t - last_t
                    last_t = step.t
                continue
            if not 0.0 < step.speed <= cell.max_speed:
                raise ConfigError(f"move '{step.tag}' asks for {step.speed:.2f} mm/s; allowed 0 to {cell.max_speed:.0f}")
            flush_hold()
            speed_cmd = step.speed                     # flange speed that gives the planned tip speed
            if last_pose is not None and last_tip is not None:
                tip_d = float(np.linalg.norm(step.p - last_tip))
                flange_d = math.dist(pose[:3], last_pose[:3])
                if tip_d > 1e-4 and flange_d > 1e-4:
                    speed_cmd = min(cell.max_speed, step.speed * flange_d / tip_d)
            if speed_now is None or abs(speed_cmd - speed_now) > 0.01 * speed_now:
                pending.append(m.physical_speed(speed_cmd))
                speed_now = speed_cmd
            if step.via is not None:
                if not batch_open:
                    lead_ok = (prog.pieces and prog.pieces[-1].instructions[-1].get("action") == "10"
                               and all(i.get("action") == "51" for i in pending))
                    if not lead_ok:
                        raise ConfigError(f"arc '{step.tag}' has no straight line directly before it: without one in "
                                          "the same frame the controller often takes the arc the long way round")
                mid_axis = step.axis if last_axis is None else unit(np.asarray(last_axis) + np.asarray(step.axis))
                via_pose = pose_of(step.via, mid_axis, last_pose)
                pending.append(m.arc_move(via_pose, pose, 1.0, smooth=step.smooth))
                prog.pieces[-1].instructions.extend(pending)      # same frame as the line before it
                batch_open = True
                prog.poses += [via_pose, pose]                    # the pre-flight walks the arc as two chords
                prog.speeds += [speed_now, speed_now]
            else:
                ext = (step.ext, 0.0) if (cell.rotator == "axis7" and step.ext is not None) else None
                pending.append(m.linear_move(pose, 1.0, smooth=step.smooth, ext=ext))
                if batch_open:
                    prog.pieces[-1].instructions.extend(pending)  # a straight side between arcs: same frame
                else:
                    prog.pieces.append(Piece(pending, step.tag))
                prog.poses.append(pose)
                prog.speeds.append(speed_now)
            if last_pose is not None:
                prog.duration += math.dist(pose[:3], last_pose[:3]) / speed_now
            pending, last_pose, last_tip, last_axis = [], pose, np.asarray(step.p, float), step.axis
            if step.t is not None:
                last_t = step.t
        else:
            raise TypeError(f"unknown tool path step {step!r}")
    flush_hold()
    pending.append(m.physical_speed(on=False))          # never leave physical speed on for the next job
    prog.pieces.append(Piece(pending, "end"))
    return prog


def preflight(model, start_joints, program, limits=None):
    """Kinematic check of a posted program, from the arm's current joints."""
    return check_linear_path(model, start_joints, program.poses, program.speeds, limits)
