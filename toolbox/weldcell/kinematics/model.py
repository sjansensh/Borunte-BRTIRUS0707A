"""Kinematic model of the Borunte BRTIRUS0707A in the controller's own conventions.

Joint conventions (all confirmed on the arm 2026-11-13, see the notes file):
    J1  positive is counter-clockwise seen from above; J1 = 0 points the arm along world +X
    J2  0 = upper arm vertical; NEGATIVE leans the arm forward
    J3  0 = forearm horizontal (with J2 = 0); positive raises the forearm
    J4  forearm roll                       (direction confirmed from the sweep logs)
    J5  positive tilts the flange up; J5 = 0 is the wrist singularity
    J6  flange roll                        (direction confirmed from the sweep logs)

Geometry, in the vertical plane through the J1 axis (r = distance out from the J1 axis):
    J2 axis at        (r, z) = (a1, d1)
    J3 axis           a2 along the upper arm from J2
    wrist centre      d4 along the forearm from J3, plus a3 square to it (the elbow offset)
    flange            d6 along the flange axis from the wrist centre

The flange frame matches the controller's U/V/W readback: tool Z is the flange axis
(pointing out of the flange), and with a straight wrist U = 180, V = 90 + J2 + J3 + J5,
W = J1 + 180.

The inverse kinematics is the textbook closed form for an arm whose last three axes
meet at a point (position from the wrist centre, then orientation from the wrist).
"""
import math
from dataclasses import dataclass, field, replace

import numpy as np

from ..frames.transforms import rotx, roty, rotz, make, rotvec, wrap180


@dataclass(frozen=True)
class ArmGeometry:
    # mm. Defaults: fitted to controller readbacks (kinematics/fit.py) and cross-checked
    # against a community CAD export of the same arm. `d1` is the height of the J2 axis
    # in the controller's WORLD frame, not above the mounting face.
    d1: float = 444.50
    a1: float = 49.94
    a2: float = 349.99
    a3: float = 42.51
    d4: float = 364.06
    d6: float = 117.00
    y_off: float = -0.29     # sideways offset of the arm plane from the J1 axis (seen in the readbacks)
    j4_sign: float = 1.0     # confirmed 2026-11-13 from the free-air sweep logs (about 2,400 rows)
    j6_sign: float = 1.0     # confirmed the same way, against the orientation held during the sweeps
    zero_offsets: tuple = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)   # model angle = controller angle + offset

    def with_(self, **kw):
        return replace(self, **kw)


# Datasheet travel (Borunte product page) and the tighter limits the earlier scripts used.
DATASHEET_LIMITS = ((-174, 174), (-125, 85), (-60, 175), (-180, 180), (-120, 120), (-360, 360))
WORKING_LIMITS = ((-172, 172), (-60, 60), (-60, 80), (-180, 180), (-100, 100), (-180, 180))
DATASHEET_MAX_SPEED = (220.8, 270.0, 375.0, 308.0, 300.0, 342.0)   # deg/s


@dataclass
class Singularity:
    """How close a joint configuration is to each singular set. Larger is safer."""
    wrist_deg: float       # |J5| folded to 0..90: 0 means J4 and J6 axes in line
    elbow_deg: float       # angle between upper arm and forearm line, folded: 0 means stretched or folded flat
    shoulder_mm: float     # wrist centre distance from the J1 axis
    sigma_min: float       # smallest singular value of the Jacobian (mm and mm/rad mixed; relative use only)

    def worst(self):
        return min(("wrist", self.wrist_deg), ("elbow", self.elbow_deg),
                   ("shoulder", self.shoulder_mm / 10.0), key=lambda kv: kv[1])


class ArmModel:
    def __init__(self, geometry=None, limits=WORKING_LIMITS, max_speed=DATASHEET_MAX_SPEED):
        self.g = geometry or ArmGeometry()
        self.limits = tuple((float(lo), float(hi)) for lo, hi in limits)
        self.max_speed = tuple(float(s) for s in max_speed)
        self._L = math.hypot(self.g.d4, self.g.a3)
        self._gamma = math.degrees(math.atan2(self.g.a3, self.g.d4))

    # ------------------------------------------------------------------ forward

    def fk(self, joints):
        """Flange pose (4x4, world) for controller joint angles in degrees."""
        g = self.g
        q = [float(a) + o for a, o in zip(joints[:6], g.zero_offsets)]
        q1, q2, q3, q4, q5, q6 = q
        phi = q2 + q3
        s2, c2 = math.sin(math.radians(q2)), math.cos(math.radians(q2))
        sp, cp = math.sin(math.radians(phi)), math.cos(math.radians(phi))
        # wrist centre in the arm plane
        r = g.a1 - g.a2 * s2 + g.d4 * cp - g.a3 * sp
        z = g.d1 + g.a2 * c2 + g.d4 * sp + g.a3 * cp
        Rw = roty(-phi) @ rotx(g.j4_sign * q4) @ roty(-q5) @ rotx(g.j6_sign * q6)   # x = flange axis
        p_local = np.array([r, g.y_off, z]) + g.d6 * Rw[:, 0]
        R1 = rotz(q1)
        return make(R1 @ Rw @ roty(90.0), R1 @ p_local)

    def wrist_centre(self, joints):
        T = self.fk(joints)
        return T[:3, 3] - self.g.d6 * T[:3, 2]

    # ------------------------------------------------------------------ inverse

    def ik_all(self, T, j4_hint=0.0):
        """Every joint solution for a flange pose, ignoring limits. Up to 8 branches
        (front/back x elbow up/down x wrist flip). Returns a list of 6-lists in degrees."""
        g = self.g
        R, p = T[:3, :3], T[:3, 3]
        pw = p - g.d6 * R[:, 2]
        out = []
        rho = math.hypot(pw[0], pw[1])
        if rho <= abs(g.y_off) + 1e-9:
            return []                          # wrist centre on the J1 axis: J1 is undefined
        base = math.degrees(math.atan2(pw[1], pw[0]))
        lat = math.degrees(math.asin(g.y_off / rho))
        for q1 in (wrap180(base - lat), wrap180(base + 180.0 + lat)):
            c1, s1 = math.cos(math.radians(q1)), math.sin(math.radians(q1))
            dx = c1 * pw[0] + s1 * pw[1] - g.a1
            dz = pw[2] - g.d1
            D2 = dx * dx + dz * dz
            cosd = (D2 - g.a2 ** 2 - self._L ** 2) / (2.0 * g.a2 * self._L)
            if abs(cosd) > 1.0 + 1e-9:
                continue                       # out of reach on this side
            cosd = max(-1.0, min(1.0, cosd))
            for sign in (1.0, -1.0):
                delta = sign * math.acos(cosd)             # forearm-line angle minus upper-arm angle
                alpha = math.atan2(dz, dx) - math.atan2(self._L * math.sin(delta),
                                                        g.a2 + self._L * math.cos(delta))
                q2 = wrap180(math.degrees(alpha) - 90.0)
                phi = math.degrees(alpha + delta) - self._gamma
                q3 = wrap180(phi - q2)
                phi = q2 + q3
                M = roty(phi) @ rotz(-q1) @ R @ roty(-90.0)   # = Rx(s4 q4) Ry(-q5) Rx(s6 q6)
                sb = math.hypot(M[0, 1], M[0, 2])
                if sb < 1e-7:                  # wrist singular: only q4 + q6 is defined
                    total = math.degrees(math.atan2(M[2, 1], M[1, 1]))
                    if M[0, 0] < 0:            # J5 = 180: not reachable, skip
                        continue
                    a = g.j4_sign * j4_hint
                    out.append([q1, q2, q3, j4_hint, 0.0, wrap180(g.j6_sign * (total - a))])
                    continue
                for wsign in (1.0, -1.0):
                    b = math.degrees(math.atan2(wsign * sb, M[0, 0]))
                    a = math.degrees(math.atan2(wsign * M[1, 0], -wsign * M[2, 0]))
                    c = math.degrees(math.atan2(wsign * M[0, 1], wsign * M[0, 2]))
                    out.append([q1, q2, q3, wrap180(g.j4_sign * a), -b, wrap180(g.j6_sign * c)])
        return [[a - o for a, o in zip(sol, g.zero_offsets)] for sol in out]

    def within_limits(self, joints, margin=0.0):
        return all(lo + margin <= j <= hi - margin for j, (lo, hi) in zip(joints, self.limits))

    def ik(self, T, seed, margin=0.0):
        """The solution closest to `seed` (degrees) that respects the joint limits, or None.
        J4 and J6 are unwrapped toward the seed so a path does not jump by 360 degrees."""
        best, best_cost = None, None
        for sol in self.ik_all(T, j4_hint=seed[3]):
            for k in (3, 5):
                sol[k] = seed[k] + wrap180(sol[k] - seed[k])
                lo, hi = self.limits[k]
                while sol[k] > hi and sol[k] - 360.0 >= lo:
                    sol[k] -= 360.0
                while sol[k] < lo and sol[k] + 360.0 <= hi:
                    sol[k] += 360.0
            if not self.within_limits(sol, margin):
                continue
            cost = max(abs(a - b) for a, b in zip(sol, seed))
            if best is None or cost < best_cost:
                best, best_cost = sol, cost
        return best

    # ------------------------------------------------------------------ differential

    def jacobian(self, joints, h=1e-4):
        """6x6: rows = [vx, vy, vz (mm/rad), wx, wy, wz (rad/rad)] in world axes, columns = joints."""
        J = np.zeros((6, 6))
        for k in range(6):
            qp, qm = list(joints), list(joints)
            qp[k] += math.degrees(h)
            qm[k] -= math.degrees(h)
            Tp, Tm = self.fk(qp), self.fk(qm)
            J[:3, k] = (Tp[:3, 3] - Tm[:3, 3]) / (2 * h)
            J[3:, k] = rotvec(Tp[:3, :3] @ Tm[:3, :3].T) / (2 * h)
        return J

    def singularity(self, joints):
        g = self.g
        q = [float(a) + o for a, o in zip(joints[:6], g.zero_offsets)]
        j5 = abs(wrap180(q[4]))
        wrist = min(j5, 180.0 - j5)
        # angle between the upper arm and the J3-to-wrist-centre line
        delta = abs(wrap180((q[1] + q[2] + self._gamma) - (q[1] + 90.0)))
        elbow = min(delta, 180.0 - delta)
        pw = self.wrist_centre(joints)
        sig = float(np.linalg.svd(self.jacobian(joints), compute_uv=False)[-1])
        return Singularity(wrist, elbow, float(math.hypot(pw[0], pw[1])), sig)

    def joint_rates(self, joints, tcp_velocity_mm_s, angular_velocity_deg_s=(0, 0, 0)):
        """Joint speeds (deg/s) needed for a flange velocity at this configuration.
        Uses a least-squares solve, so the answer stays finite at a singularity (but huge)."""
        tw = np.concatenate([np.asarray(tcp_velocity_mm_s, float),
                             np.radians(np.asarray(angular_velocity_deg_s, float))])
        qd, *_ = np.linalg.lstsq(self.jacobian(joints), tw, rcond=1e-9)
        return np.degrees(qd)
