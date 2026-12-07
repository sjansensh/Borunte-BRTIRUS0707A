"""Fit the link dimensions from joint-angle / world-pose pairs read off the controller.

    python -m weldcell.kinematics.fit [observations.json]

Why fit instead of trusting a drawing: the controller is the thing we send targets
to, so what matters is the geometry the CONTROLLER believes. Any pose it reports is
its own forward kinematics evaluated at its own joint angles, so a handful of
readbacks pins the model down exactly, with no measuring tape involved.

What the fit can and cannot see:
  - d1, a1, a2, a3, d4, d6 are each observable, but only if the poses vary J2, J3 and J5
    independently. Poses that share the same J2 + J3 cannot separate a1 from d4.
  - J4 and J6 directions need at least one pose with J5 well away from 0 and J4 (or J6)
    away from 0. Until then `j4_sign` / `j6_sign` stay at their defaults, flagged.
  - It says nothing about how accurate the ARM is in the real world (link flex, zero
    offsets, backlash). That needs an external measurement, e.g. the camera target.
"""
import json
import math
import pathlib
import sys

import numpy as np

from .model import ArmGeometry, ArmModel
from ..frames.transforms import matrix_to_uvw, wrap180

DATA = pathlib.Path(__file__).resolve().parent.parent / "data" / "observations.json"
PARAMS = ("d1", "a1", "a2", "a3", "d4", "d6", "y_off")


def load(path=DATA):
    return json.loads(pathlib.Path(path).read_text())["observations"]


def residuals(geometry, observations, angle_weight_mm_per_deg=5.0):
    """Weighted residual vector. Position rows are in units of sigma; missing values are skipped.
    X and Y are compared as radius-and-azimuth-free quantities when Y was not recorded."""
    model = ArmModel(geometry, limits=((-1e9, 1e9),) * 6)
    out, labels = [], []
    for ob in observations:
        T = model.fk(ob["joints"])
        sig = ob.get("sigma_mm", 0.01)
        x, y, z = ob["xyz"]
        if x is not None and y is not None:
            out += [(T[0, 3] - x) / sig, (T[1, 3] - y) / sig]
            labels += [f"{ob['name']}: X", f"{ob['name']}: Y"]
        elif x is not None:                       # only the radius was written down
            out.append((math.hypot(T[0, 3], T[1, 3]) - abs(x)) / sig)
            labels.append(f"{ob['name']}: radius")
        if z is not None:
            out.append((T[2, 3] - z) / sig)
            labels.append(f"{ob['name']}: Z")
        if ob.get("uvw"):
            got = matrix_to_uvw(T[:3, :3], hint=ob["uvw"])
            for name, a, b in zip("UVW", got, ob["uvw"]):
                out.append(wrap180(a - b) * angle_weight_mm_per_deg / max(sig, 0.01) * 0.01)
                labels.append(f"{ob['name']}: {name}")
    return np.array(out), labels


def fit(observations, start=None, free=PARAMS, iterations=30):
    """Gauss-Newton with a small damping term. Returns (geometry, report dict)."""
    g = start or ArmGeometry()
    x = np.array([getattr(g, k) for k in free], dtype=float)

    def res(vec):
        return residuals(g.with_(**dict(zip(free, vec))), observations)[0]

    lam = 1e-6
    for _ in range(iterations):
        r = res(x)
        J = np.zeros((len(r), len(x)))
        for k in range(len(x)):
            d = np.zeros(len(x))
            d[k] = 1e-4
            J[:, k] = (res(x + d) - res(x - d)) / 2e-4
        step = np.linalg.solve(J.T @ J + lam * np.eye(len(x)), -J.T @ r)
        x = x + step
        if np.max(np.abs(step)) < 1e-7:
            break
    best = g.with_(**dict(zip(free, (float(v) for v in x))))
    r, labels = residuals(best, observations)
    # how well each parameter is pinned down: singular values of the scaled Jacobian
    sv = np.linalg.svd(J, compute_uv=False)
    cov = np.linalg.pinv(J.T @ J)
    return best, {
        "rows": len(r), "free": list(free),
        "std_mm": {k: float(math.sqrt(max(cov[i, i], 0.0))) for i, k in enumerate(free)},
        "condition": float(sv[0] / max(sv[-1], 1e-12)),
        "labels": labels, "weighted_residuals": [float(v) for v in r],
    }


def position_errors(geometry, observations):
    """Plain mm errors per recorded coordinate, for the report."""
    model = ArmModel(geometry, limits=((-1e9, 1e9),) * 6)
    rows = []
    for ob in observations:
        T = model.fk(ob["joints"])
        x, y, z = ob["xyz"]
        err = {}
        if x is not None and y is not None:
            err["X"], err["Y"] = T[0, 3] - x, T[1, 3] - y
        elif x is not None:
            err["radius"] = math.hypot(T[0, 3], T[1, 3]) - abs(x)
        if z is not None:
            err["Z"] = T[2, 3] - z
        if ob.get("uvw"):
            got = matrix_to_uvw(T[:3, :3], hint=ob["uvw"])
            for name, a, b in zip("UVW", got, ob["uvw"]):
                err[name] = wrap180(a - b)
        rows.append((ob["name"], ob.get("sigma_mm", 0.01), err))
    return rows


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    obs = load(argv[0]) if argv else load()
    g, rep = fit(obs)
    print(f"{len(obs)} observations, {rep['rows']} equations, {len(rep['free'])} unknowns")
    for k in rep["free"]:
        print(f"  {k:3s} = {getattr(g, k):8.2f} mm   (+/- {rep['std_mm'][k]:.2f} from the recording precision)")
    print(f"  conditioning of the fit: {rep['condition']:.0f}  (large = some dimensions only weakly separated)")
    print("errors of the fitted model against each readback (mm or degrees):")
    for name, sig, err in position_errors(g, obs):
        print(f"  {name}  [recorded to {sig} mm]")
        print("     " + "  ".join(f"{k} {v:+.3f}" for k, v in err.items()))
    print("NOT determined by these poses: J4 and J6 rotation directions (all poses have J4 = J6 = 0).")


if __name__ == "__main__":
    main()
