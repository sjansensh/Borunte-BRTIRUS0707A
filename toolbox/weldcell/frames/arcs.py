"""Circular arc through three points in space: the geometry behind the controller's
arc instruction (start = where the arm is, a middle point, an end point)."""
import math

import numpy as np


class Arc3:
    def __init__(self, start, middle, end, long_way=False):
        p0, pm, p1 = (np.asarray(p, dtype=float)[:3] for p in (start, middle, end))
        a, b = pm - p0, p1 - p0
        n = np.cross(a, b)
        nn = float(np.linalg.norm(n))
        if nn < 1e-9 * max(1.0, float(np.linalg.norm(a)) * float(np.linalg.norm(b))):
            raise ValueError("the three points are in a line (or two coincide): no arc through them")
        n = n / nn
        # centre: equidistant from the three points, in their plane
        A = np.array([a, b, n])
        rhs = np.array([np.dot(a, a) / 2.0, np.dot(b, b) / 2.0, 0.0])
        c = p0 + np.linalg.solve(A, rhs)
        self.centre, self.radius = c, float(np.linalg.norm(p0 - c))
        e1 = (p0 - c) / self.radius
        e2 = np.cross(n, e1)
        ang = lambda p: math.atan2(float(np.dot(p - c, e2)), float(np.dot(p - c, e1))) % (2.0 * math.pi)
        if ang(pm) > ang(p1):                    # the middle point lies the other way round: flip the turning sense
            n, e2 = -n, -e2
        sweep = ang(p1)
        if long_way:                             # the controller's "wrong way round" quirk
            sweep -= 2.0 * math.pi
        self.normal, self._e1, self._e2 = n, e1, e2
        self.sweep = sweep                       # radians, signed about `normal`
        self.length = abs(sweep) * self.radius

    @property
    def sweep_deg(self):
        return math.degrees(self.sweep)

    def point(self, f):
        t = self.sweep * f
        return self.centre + self.radius * (math.cos(t) * self._e1 + math.sin(t) * self._e2)

    def tangent(self, f):
        t = self.sweep * f
        d = -math.sin(t) * self._e1 + math.cos(t) * self._e2
        return d if self.sweep >= 0 else -d

    def distance(self, p):
        """How far a point is from the arc's circle (in space, not just in its plane)."""
        v = np.asarray(p, dtype=float)[:3] - self.centre
        h = float(np.dot(v, self.normal))
        r = float(np.linalg.norm(v - h * self.normal))
        return math.hypot(r - self.radius, h)
