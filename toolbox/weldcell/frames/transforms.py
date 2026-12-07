"""Rigid transforms and the controller's pose convention.

A pose on this controller is X, Y, Z in mm and U, V, W in degrees. Worked out from
readbacks on 2026-11-13 (see fit notes in DESIGN.md):

    R = Rz(W) @ Ry(V) @ Rx(U)

i.e. U about X, then V about the fixed Y, then W about the fixed Z. With the wrist
straight (J4 = J6 = 0) the readback is U = 180, V = 90 + J2 + J3 + J5, W = J1 + 180.
V = +/-90 is the gimbal lock of this convention: there U and W are not separately
defined, so `matrix_to_pose` takes a hint to pick a stable answer.

All transforms are 4x4 numpy arrays, "a_T_b" meaning the pose of frame b expressed
in frame a (so p_a = a_T_b @ p_b).
"""
import math

import numpy as np


def rotx(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def roty(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def rotz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def make(R=None, p=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if p is not None:
        T[:3, 3] = p
    return T


def invert(T):
    R, p = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ p
    return out


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def uvw_to_matrix(u, v, w):
    return rotz(w) @ roty(v) @ rotx(u)


def matrix_to_uvw(R, hint=None):
    """Controller angles for a rotation matrix. `hint` (u, v, w) picks between the two
    equivalent triples (u, v, w) and (u+180, 180-v, w+180), and fixes U at gimbal lock."""
    sv = -R[2, 0]
    cv = math.hypot(R[0, 0], R[1, 0])
    if cv < 1e-9:  # gimbal lock: only W - U (v=+90) or W + U (v=-90) is defined
        u = hint[0] if hint is not None else 180.0
        v = 90.0 if sv > 0 else -90.0
        if sv > 0:
            w = u + math.degrees(math.atan2(-R[0, 1], R[1, 1]))
        else:
            w = -u + math.degrees(math.atan2(-R[0, 1], R[1, 1]))
        return wrap180(u), v, wrap180(w)
    cands = []
    for sign in (1.0, -1.0):
        v = math.degrees(math.atan2(sv, sign * cv))
        u = math.degrees(math.atan2(sign * R[2, 1], sign * R[2, 2]))
        w = math.degrees(math.atan2(sign * R[1, 0], sign * R[0, 0]))
        cands.append((wrap180(u), v, wrap180(w)))
    if hint is None:
        return cands[0]
    return min(cands, key=lambda c: sum(abs(wrap180(a - b)) for a, b in zip(c, hint)))


def pose_to_matrix(pose):
    """[X, Y, Z, U, V, W] -> 4x4."""
    x, y, z, u, v, w = (float(a) for a in pose[:6])
    return make(uvw_to_matrix(u, v, w), [x, y, z])


def matrix_to_pose(T, hint=None):
    u, v, w = matrix_to_uvw(T[:3, :3], hint[3:6] if hint is not None else None)
    return [float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), u, v, w]


# ---------------------------------------------------------------- rotation maths


def rotvec(R):
    """Rotation vector (axis * angle, radians) of a rotation matrix."""
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    ang = math.acos(c)
    if ang < 1e-9:
        return np.zeros(3)
    if math.pi - ang < 1e-6:  # near 180 degrees: take the axis from the symmetric part
        A = (R + np.eye(3)) / 2.0
        axis = np.sqrt(np.clip(np.diag(A), 0.0, None))
        k = int(np.argmax(axis))
        for j in range(3):
            if j != k and A[k, j] < 0:
                axis[j] = -axis[j]
        return axis / np.linalg.norm(axis) * ang
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * math.sin(ang))
    return w * ang


def from_rotvec(rv):
    rv = np.asarray(rv, dtype=float)
    ang = float(np.linalg.norm(rv))
    if ang < 1e-12:
        return np.eye(3)
    k = rv / ang
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * (K @ K)


def rotation_angle_deg(Ra, Rb):
    """Angle of the rotation taking Ra to Rb."""
    return math.degrees(np.linalg.norm(rotvec(Ra.T @ Rb)))


def interpolate(Ta, Tb, s):
    """Straight line in position, constant-rate turn in orientation. s in [0, 1]."""
    out = np.eye(4)
    out[:3, 3] = (1 - s) * Ta[:3, 3] + s * Tb[:3, 3]
    out[:3, :3] = Ta[:3, :3] @ from_rotvec(s * rotvec(Ta[:3, :3].T @ Tb[:3, :3]))
    return out


def unit(v):
    v = np.asarray(v, dtype=float)
    n = np.linalg.norm(v)
    if n < 1e-12:
        raise ValueError("zero-length vector")
    return v / n


def frame_from_axis(z_axis, x_hint):
    """Rotation whose Z is `z_axis` and whose X is `x_hint` made perpendicular to it.
    Used to turn "torch points along this direction" into a full orientation."""
    z = unit(z_axis)
    x = np.asarray(x_hint, dtype=float)
    x = x - np.dot(x, z) * z
    if np.linalg.norm(x) < 1e-6:
        raise ValueError("x_hint is parallel to the axis; give another hint")
    x = unit(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def frame_from_three_points(origin, x_point, xy_point):
    """The pendant-style three-point user frame: origin, a point on +X, a point on the +Y side."""
    o = np.asarray(origin, dtype=float)
    x = unit(np.asarray(x_point, dtype=float) - o)
    z = unit(np.cross(x, np.asarray(xy_point, dtype=float) - o))
    y = np.cross(z, x)
    return make(np.column_stack([x, y, z]), o)
