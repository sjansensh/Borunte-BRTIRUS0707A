"""Camera-to-robot calibration ("hand-eye") from a printed marker target.

Two mountings:

    eye in hand   camera bolted to the wrist, target lying still on the table.
                  Unknown: flange_T_camera.
    eye to hand   camera bolted to the cell, target bolted to the wrist.
                  Unknown: base_T_camera.

Procedure for both: move the arm to 10 to 20 poses that TILT the wrist in different
directions (rotations about at least two axes, 20 degrees or more apart), and at
each one record the flange pose from the controller and the target pose seen by the
camera. Pure sideways moves carry no information about the rotation part.

The maths is the classic AX = XB problem solved in two stages: rotation first, from
the rotation vectors of the relative motions (they are related by the unknown
rotation), then translation by linear least squares. Written from the published
method (Park and Martin, 1994); no library code was consulted. `check_with_opencv`
cross-checks against OpenCV's implementation when cv2 is installed.

This removes the mistake of 2026-11-13, when geometry was guessed from a perspective
photo and the arm went 90 degrees the wrong way: with a calibrated camera a marker on
the part gives its position in robot coordinates directly, with a residual attached.
"""
import math
from dataclasses import dataclass

import numpy as np

from .transforms import invert, rotvec, make


@dataclass
class HandEyeResult:
    X: np.ndarray                 # flange_T_camera (eye in hand) or base_T_camera (eye to hand)
    rms_mm: float                 # scatter of the fixed target as predicted from every pose
    worst_mm: float
    rms_deg: float
    rotation_spread_deg: float    # second-largest spread of the motion axes: small = badly conditioned
    ok: bool
    note: str = ""


def solve_ax_xb(A_list, B_list):
    """Solve A_i X = X B_i for X, given paired relative motions (4x4 each)."""
    alphas = np.array([rotvec(A[:3, :3]) for A in A_list])
    betas = np.array([rotvec(B[:3, :3]) for B in B_list])
    M = betas.T @ alphas                       # sum of beta_i alpha_i^T
    U, S, Vt = np.linalg.svd(M)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    Rx = Vt.T @ D @ U.T                        # best rotation with alpha_i = Rx beta_i
    C = np.vstack([A[:3, :3] - np.eye(3) for A in A_list])
    d = np.concatenate([Rx @ B[:3, 3] - A[:3, 3] for A, B in zip(A_list, B_list)])
    tx, *_ = np.linalg.lstsq(C, d, rcond=None)
    return make(Rx, tx), S


def _pairs(n):
    return [(i, j) for i in range(n) for j in range(i + 1, n)]


def _finish(X, predicted_targets, S, min_spread_deg):
    P = np.array([T[:3, 3] for T in predicted_targets])
    mean = P.mean(axis=0)
    errs = np.linalg.norm(P - mean, axis=1)
    R0 = predicted_targets[0][:3, :3]
    angs = [math.degrees(np.linalg.norm(rotvec(R0.T @ T[:3, :3]))) for T in predicted_targets]
    # S holds the spread of the rotation axes; the middle value says whether a second axis was used
    spread = math.degrees(math.sqrt(max(S[1], 0.0) / max(len(predicted_targets), 1)))
    ok = spread >= min_spread_deg
    note = "" if ok else ("the poses turn about (nearly) one axis only; add poses tilted about a second axis")
    return HandEyeResult(X, float(np.sqrt(np.mean(errs ** 2))), float(errs.max()),
                         float(np.sqrt(np.mean(np.square(angs)))), spread, ok, note)


def calibrate_eye_in_hand(base_T_flange, camera_T_target, min_spread_deg=5.0):
    """Camera on the wrist. Returns flange_T_camera in `.X`."""
    if len(base_T_flange) != len(camera_T_target) or len(base_T_flange) < 3:
        raise ValueError("need at least three pose pairs (ten or more in practice)")
    A, B = [], []
    for i, j in _pairs(len(base_T_flange)):
        A.append(invert(base_T_flange[j]) @ base_T_flange[i])
        B.append(camera_T_target[j] @ invert(camera_T_target[i]))
    X, S = solve_ax_xb(A, B)
    seen = [F @ X @ C for F, C in zip(base_T_flange, camera_T_target)]     # base_T_target, should all agree
    return _finish(X, seen, S / max(len(A), 1) * len(base_T_flange), min_spread_deg)


def calibrate_eye_to_hand(base_T_flange, camera_T_target, min_spread_deg=5.0):
    """Camera fixed in the cell, target on the wrist. Returns base_T_camera in `.X`."""
    if len(base_T_flange) != len(camera_T_target) or len(base_T_flange) < 3:
        raise ValueError("need at least three pose pairs (ten or more in practice)")
    A, B = [], []
    for i, j in _pairs(len(base_T_flange)):
        A.append(base_T_flange[j] @ invert(base_T_flange[i]))
        B.append(camera_T_target[j] @ invert(camera_T_target[i]))
    X, S = solve_ax_xb(A, B)
    seen = [invert(F) @ X @ C for F, C in zip(base_T_flange, camera_T_target)]   # flange_T_target
    return _finish(X, seen, S / max(len(A), 1) * len(base_T_flange), min_spread_deg)


def check_with_opencv(base_T_flange, camera_T_target):
    """Eye-in-hand answer from OpenCV, for comparison. Returns None if cv2 is missing."""
    try:
        import cv2
    except ImportError:
        return None
    R, t = cv2.calibrateHandEye([T[:3, :3] for T in base_T_flange], [T[:3, 3] for T in base_T_flange],
                                [T[:3, :3] for T in camera_T_target], [T[:3, 3] for T in camera_T_target],
                                method=cv2.CALIB_HAND_EYE_PARK)
    return make(np.asarray(R), np.asarray(t).ravel())
