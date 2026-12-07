"""Calibration by touching things: tool centre point, a plane, a pipe.

All inputs are FLANGE poses as the controller reports them (tool 0), 4x4 or
[X, Y, Z, U, V, W]. Every solver returns its residual so a bad set of touches is
visible instead of silently producing a wrong frame.

    solve_tcp           touch one fixed sharp point from several directions
    solve_tool_axis     which way the torch points, from two touches along the wire
    fit_plane           table or plate surface from three or more touched points
    fit_cylinder        pipe axis and radius from touched or scanned surface points
"""
import math
from dataclasses import dataclass

import numpy as np

from .transforms import pose_to_matrix, unit, frame_from_axis, make


def _T(pose):
    a = np.asarray(pose, dtype=float)
    return a if a.shape == (4, 4) else pose_to_matrix(a)


@dataclass
class TcpResult:
    offset: np.ndarray        # tool tip in the flange frame, mm
    point: np.ndarray         # the fixed point that was touched, in world, mm
    rms_mm: float             # scatter of the touches around that point
    worst_mm: float
    spread_deg: float         # largest angle between any two approach directions
    ok: bool
    note: str = ""


def solve_tcp(flange_poses, min_spread_deg=30.0):
    """Tool tip position from four or more flange poses whose tip touches the same fixed point.

    For each pose R_i @ t + p_i = c, which is linear in the unknown tip offset t and the
    unknown point c. The poses must differ in ORIENTATION: touching from one direction
    only tells you nothing along that direction, so the spread is reported and enforced.
    """
    Ts = [_T(p) for p in flange_poses]
    if len(Ts) < 4:
        raise ValueError("need at least four poses (the pendant routines use six)")
    A = np.zeros((3 * len(Ts), 6))
    b = np.zeros(3 * len(Ts))
    for i, T in enumerate(Ts):
        A[3 * i:3 * i + 3, :3] = T[:3, :3]
        A[3 * i:3 * i + 3, 3:] = -np.eye(3)
        b[3 * i:3 * i + 3] = -T[:3, 3]
    x, *_ = np.linalg.lstsq(A, b, rcond=None)
    t, c = x[:3], x[3:]
    errs = [float(np.linalg.norm(T[:3, :3] @ t + T[:3, 3] - c)) for T in Ts]
    axes = [T[:3, 2] for T in Ts]
    spread = max(math.degrees(math.acos(float(np.clip(np.dot(a, b_), -1, 1)))) for a in axes for b_ in axes)
    sv = np.linalg.svd(A, compute_uv=False)
    ok = spread >= min_spread_deg and sv[-1] / sv[0] > 1e-3
    note = "" if ok else (f"approach directions only {spread:.0f} deg apart; need {min_spread_deg:.0f} or more, "
                          "about more than one axis")
    return TcpResult(t, c, float(np.sqrt(np.mean(np.square(errs)))), max(errs), spread, ok, note)


def solve_tool_axis(tcp_offset, flange_pose_tip, flange_pose_back):
    """Torch direction in the flange frame. Touch the fixed point with the wire tip, then,
    WITHOUT turning the tool, slide back along the wire until a mark further up the torch
    axis touches the same point. Returns the unit vector pointing out of the nozzle."""
    Ta, Tb = _T(flange_pose_tip), _T(flange_pose_back)
    travel_world = Tb[:3, 3] - Ta[:3, 3]            # flange moved "forward along the wire"
    if np.linalg.norm(travel_world) < 5.0:
        raise ValueError("the two touches are less than 5 mm apart; slide further along the wire")
    return unit(Ta[:3, :3].T @ travel_world)


def tool_frame(tcp_offset, axis_in_flange, x_hint=(1.0, 0.0, 0.0)):
    """flange_T_tool: origin at the wire tip, Z out of the nozzle along the wire."""
    return make(frame_from_axis(axis_in_flange, x_hint), tcp_offset)


@dataclass
class PlaneResult:
    point: np.ndarray
    normal: np.ndarray        # unit, pointing toward `up_hint`
    rms_mm: float
    worst_mm: float

    def height(self, p):
        return float(np.dot(np.asarray(p, float) - self.point, self.normal))


def fit_plane(points, up_hint=(0.0, 0.0, 1.0)):
    P = np.asarray(points, dtype=float)
    if len(P) < 3:
        raise ValueError("need at least three points")
    c = P.mean(axis=0)
    _, sv, vt = np.linalg.svd(P - c)
    if sv[1] < 1e-6 * max(sv[0], 1e-9) or sv[1] < 1.0:
        raise ValueError("the points are (nearly) in a line; spread them out")
    n = vt[2]
    if np.dot(n, up_hint) < 0:
        n = -n
    d = (P - c) @ n
    return PlaneResult(c, n, float(np.sqrt(np.mean(d ** 2))), float(np.max(np.abs(d))))


@dataclass
class CylinderResult:
    point: np.ndarray         # a point on the axis (closest to the centroid of the data)
    axis: np.ndarray          # unit direction
    radius: float
    rms_mm: float
    worst_mm: float
    arc_deg: float            # how much of the circumference the points cover

    def frame(self, top_hint=(0.0, 0.0, 1.0)):
        """world_T_pipe with X along the axis and Z toward `top_hint` (the 12 o'clock line)."""
        return make(frame_from_axis_x(self.axis, top_hint), self.point)


def frame_from_axis_x(x_axis, z_hint):
    x = unit(x_axis)
    z = np.asarray(z_hint, float) - np.dot(z_hint, x) * x
    z = unit(z)
    return np.column_stack([x, np.cross(z, x), z])


def fit_cylinder(points, axis_guess, radius=None, iterations=40):
    """Pipe axis from surface points (wire touches or laser-line points), given a rough axis
    direction (e.g. the chuck axis). If `radius` is given it is held fixed, which is far
    better conditioned when the points cover only the top of the pipe; a robot touching
    from above typically sees less than 120 degrees of arc, where an unknown radius and
    the axis height are almost interchangeable."""
    P = np.asarray(points, dtype=float)
    if len(P) < (5 if radius is None else 4):
        raise ValueError("too few points for a cylinder")
    a0 = unit(axis_guess)
    c0 = P.mean(axis=0)
    # two directions square to the guess, to parameterise small axis tilts and offsets
    e1 = unit(np.cross(a0, [0.0, 0.0, 1.0] if abs(a0[2]) < 0.9 else [1.0, 0.0, 0.0]))
    e2 = np.cross(a0, e1)
    fixed_r = radius is not None

    def unpack(x):
        axis = unit(a0 + x[0] * e1 + x[1] * e2)
        point = c0 + x[2] * e1 + x[3] * e2
        return axis, point, (radius if fixed_r else x[4])

    def res(x):
        axis, point, r = unpack(x)
        d = P - point
        radial = d - np.outer(d @ axis, axis)
        return np.linalg.norm(radial, axis=1) - r

    # start below the data: the points are on the surface, the axis is one radius inside
    r0 = radius if fixed_r else max(float(np.max(np.linalg.norm((P - c0) - np.outer((P - c0) @ a0, a0), axis=1))), 10.0)
    best = None
    for sgn1, sgn2 in ((0, -1), (0, 1), (-1, 0), (1, 0)):      # try the axis on each side of the data
        x = np.array([0.0, 0.0, sgn1 * r0, sgn2 * r0] + ([] if fixed_r else [r0]))
        lam = 1e-3
        cost = float(np.sum(res(x) ** 2))
        for _ in range(iterations):
            r = res(x)
            J = np.zeros((len(r), len(x)))
            for k in range(len(x)):
                d = np.zeros(len(x))
                d[k] = 1e-5 if k < 2 else 1e-3
                J[:, k] = (res(x + d) - res(x - d)) / (2 * d[k])
            step = np.linalg.solve(J.T @ J + lam * np.eye(len(x)), -J.T @ r)
            new_cost = float(np.sum(res(x + step) ** 2))
            if new_cost < cost:
                x, cost, lam = x + step, new_cost, lam * 0.3
                if np.max(np.abs(step)) < 1e-9:
                    break
            else:
                lam *= 10.0
        if best is None or cost < best[0]:
            best = (cost, x)
    axis, point, r = unpack(best[1])
    if np.dot(axis, a0) < 0:
        axis = -axis
    point = point + np.dot(c0 - point, axis) * axis
    resid = res(best[1])
    d = P - point
    radial = d - np.outer(d @ axis, axis)
    u = unit(radial[0])
    v = np.cross(axis, u)
    ang = np.degrees(np.arctan2(radial @ v, radial @ u))
    ang = np.sort(ang)
    gaps = np.diff(np.concatenate([ang, [ang[0] + 360.0]]))
    return CylinderResult(point, axis, float(r), float(np.sqrt(np.mean(resid ** 2))),
                          float(np.max(np.abs(resid))), float(360.0 - gaps.max()))
