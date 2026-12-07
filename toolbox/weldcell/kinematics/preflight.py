"""Pre-flight check: predict the joint angles along a planned path BEFORE sending it.

This exists because of two things that happened on 2026-11-13:
  - a straight line that ended on the wrist singularity (J5 = 0) tripped alarm 123
    (J4 overspeed), and nothing had predicted the joint angles beforehand;
  - a move was planned from a guessed frame and went 90 degrees the wrong way.
The second is a calibration problem; the first is caught here.

A path is a start joint vector plus a list of straight-line segments in the
controller's world pose (X, Y, Z, U, V, W), each with a speed in mm/s. Every segment
is walked in small steps; at each step the model solves for the joints, staying on
the same branch as the step before, and checks:

    unreachable        no joint solution inside the limits
    joint_limit        within `limit_margin_deg` of a joint limit
    wrist_singularity  |J5| below `wrist_margin_deg`
    elbow_singularity  arm nearly straight
    shoulder_singularity  wrist centre close to the J1 axis
    joint_speed        a joint would have to exceed `speed_fraction` of its maximum
    branch_jump        consecutive steps differ by more than `jump_deg` in some joint
    workspace          flange outside the allowed box
    euler_lock         a commanded pose has V within 3 degrees of +/-90 (U and W ambiguous)

Assumption to keep in mind: the controller is taken to turn the tool at a constant
rate along a line (shortest rotation). That has not been measured on this controller;
for paths that hold orientation it does not matter.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from ..frames.transforms import pose_to_matrix, interpolate, rotation_angle_deg


@dataclass
class PreflightLimits:
    wrist_margin_deg: float = 15.0        # the earlier scripts' rule: refuse with |J5| < 15
    elbow_margin_deg: float = 8.0
    shoulder_margin_mm: float = 60.0
    limit_margin_deg: float = 2.0
    speed_fraction: float = 0.5           # of the datasheet joint speed
    jump_deg: float = 20.0                # per step: more than this means a branch change
    step_mm: float = 1.0
    step_deg: float = 1.0
    box_min: tuple = (-900.0, -900.0, -200.0)     # flange position limits, world mm
    box_max: tuple = (900.0, 900.0, 1400.0)


@dataclass
class Issue:
    kind: str
    segment: int          # index of the path segment (0 = from the start pose to the first target)
    fraction: float       # 0..1 along that segment
    detail: str
    fatal: bool = True

    def __str__(self):
        return f"[{'STOP' if self.fatal else 'warn'}] segment {self.segment} at {self.fraction:.0%}: {self.kind}: {self.detail}"


@dataclass
class PreflightReport:
    issues: list = field(default_factory=list)
    joints: list = field(default_factory=list)      # joint vector at every step
    segment_of: list = field(default_factory=list)  # segment index of every step
    min_wrist_deg: float = 180.0
    max_speed_fraction: float = 0.0
    duration_s: float = 0.0

    @property
    def ok(self):
        return not any(i.fatal for i in self.issues)

    def summary(self):
        head = (f"{'PASS' if self.ok else 'FAIL'}: {len(self.joints)} steps, {self.duration_s:.1f} s, "
                f"smallest |J5| {self.min_wrist_deg:.1f} deg, "
                f"peak joint speed {self.max_speed_fraction:.0%} of maximum")
        return "\n".join([head] + [str(i) for i in self.issues])


def check_linear_path(model, start_joints, poses, speeds_mm_s, limits=None):
    """`poses` is a list of [X, Y, Z, U, V, W]; `speeds_mm_s` one number or one per pose."""
    lim = limits or PreflightLimits()
    rep = PreflightReport()
    if not hasattr(speeds_mm_s, "__len__"):
        speeds_mm_s = [speeds_mm_s] * len(poses)
    seen = set()

    def add(kind, seg, frac, detail, fatal=True):
        if (kind, seg) not in seen:           # one issue of each kind per segment is enough
            seen.add((kind, seg))
            rep.issues.append(Issue(kind, seg, frac, detail, fatal))

    q = [float(a) for a in start_joints[:6]]
    Ta = model.fk(q)
    _check_point(model, q, lim, rep, add, 0, 0.0)
    for seg, (pose, speed) in enumerate(zip(poses, speeds_mm_s)):
        if abs(abs(float(pose[4])) - 90.0) < 3.0:
            add("euler_lock", seg, 1.0, f"target V = {float(pose[4]):.1f}: U and W are ambiguous near +/-90; "
                "the readback of this pose cannot be compared angle by angle", fatal=False)
        Tb = pose_to_matrix(pose)
        dist = float(np.linalg.norm(Tb[:3, 3] - Ta[:3, 3]))
        turn = rotation_angle_deg(Ta[:3, :3], Tb[:3, :3])
        n = max(1, int(math.ceil(max(dist / lim.step_mm, turn / lim.step_deg))))
        seg_time = dist / speed if dist > 1e-6 else turn / 30.0     # pure turns: assume 30 deg/s
        dt = seg_time / n
        rep.duration_s += seg_time
        for i in range(1, n + 1):
            T = interpolate(Ta, Tb, i / n)
            nxt = model.ik(T, q)
            if nxt is None:
                reach = model.ik_all(T)
                why = "outside the joint limits on every branch" if reach else "out of reach"
                add("unreachable", seg, i / n, f"no joint solution ({why}) at X {T[0,3]:.1f} Y {T[1,3]:.1f} Z {T[2,3]:.1f}")
                break
            step = [b - a for a, b in zip(q, nxt)]
            if max(abs(s) for s in step) > lim.jump_deg:
                k = max(range(6), key=lambda j: abs(step[j]))
                add("branch_jump", seg, i / n, f"J{k + 1} would jump {step[k]:+.0f} deg in one {dist / n:.1f} mm step")
            if dt > 0:
                for k in range(6):
                    frac = abs(step[k]) / dt / model.max_speed[k]
                    rep.max_speed_fraction = max(rep.max_speed_fraction, frac)
                    if frac > lim.speed_fraction:
                        add("joint_speed", seg, i / n,
                            f"J{k + 1} needs {abs(step[k]) / dt:.0f} deg/s at {speed:.1f} mm/s "
                            f"({frac:.0%} of its {model.max_speed[k]:.0f} deg/s maximum)")
            q = nxt
            _check_point(model, q, lim, rep, add, seg, i / n)
            rep.joints.append(q)
            rep.segment_of.append(seg)
        else:
            Ta = Tb
            continue
        break          # unreachable: nothing after this can be predicted
    return rep


def _check_point(model, q, lim, rep, add, seg, frac):
    s = model.singularity(q)
    rep.min_wrist_deg = min(rep.min_wrist_deg, s.wrist_deg)
    if s.wrist_deg < lim.wrist_margin_deg:
        add("wrist_singularity", seg, frac, f"J5 = {q[4]:+.1f} deg (limit {lim.wrist_margin_deg:.0f}); "
            "J4 and J6 can spin against each other here, as in alarm 123")
    if s.elbow_deg < lim.elbow_margin_deg:
        add("elbow_singularity", seg, frac, f"arm within {s.elbow_deg:.1f} deg of straight")
    if s.shoulder_mm < lim.shoulder_margin_mm:
        add("shoulder_singularity", seg, frac, f"wrist centre {s.shoulder_mm:.0f} mm from the J1 axis")
    for k, (a, (lo, hi)) in enumerate(zip(q, model.limits)):
        if a < lo + lim.limit_margin_deg or a > hi - lim.limit_margin_deg:
            add("joint_limit", seg, frac, f"J{k + 1} = {a:.1f} deg, limits {lo:.0f}..{hi:.0f}")
    p = model.fk(q)[:3, 3]
    for k, name in enumerate("XYZ"):
        if not (lim.box_min[k] <= p[k] <= lim.box_max[k]):
            add("workspace", seg, frac, f"flange {name} = {p[k]:.0f} mm is outside {lim.box_min[k]:.0f}..{lim.box_max[k]:.0f}")


def check_joint_move(model, start_joints, target_joints, limits=None):
    """A joint move sweeps each joint monotonically, so checking the ends and the J5 sweep is enough."""
    lim = limits or PreflightLimits()
    rep = PreflightReport()
    seen = set()

    def add(kind, seg, frac, detail, fatal=True):
        if (kind, seg) not in seen:
            seen.add((kind, seg))
            rep.issues.append(Issue(kind, seg, frac, detail, fatal))

    n = max(2, int(max(abs(b - a) for a, b in zip(start_joints, target_joints)) / lim.step_deg))
    for i in range(n + 1):
        q = [a + (b - a) * i / n for a, b in zip(start_joints[:6], target_joints[:6])]
        s = model.singularity(q)
        rep.min_wrist_deg = min(rep.min_wrist_deg, s.wrist_deg)
        for k, (a, (lo, hi)) in enumerate(zip(q, model.limits)):
            if a < lo or a > hi:
                add("joint_limit", 0, i / n, f"J{k + 1} = {a:.1f} deg, limits {lo:.0f}..{hi:.0f}")
        p = model.fk(q)[:3, 3]
        for k, name in enumerate("XYZ"):
            if not (lim.box_min[k] <= p[k] <= lim.box_max[k]):
                add("workspace", 0, i / n, f"flange {name} = {p[k]:.0f} mm is outside the allowed box")
        rep.joints.append(q)
        rep.segment_of.append(0)
    # a joint move may pass THROUGH J5 = 0 safely, but must not END near it if a line follows
    if model.singularity(target_joints).wrist_deg < lim.wrist_margin_deg:
        add("wrist_singularity", 0, 1.0, f"ends at J5 = {target_joints[4]:+.1f} deg: fine for a joint move, "
            "but do not start a straight line from here", fatal=False)
    return rep
