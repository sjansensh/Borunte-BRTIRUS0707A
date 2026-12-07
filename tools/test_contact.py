"""Offline checks for borunte_contact.py (no robot). Run: python -X utf8 test_contact.py"""
import math
import random

from borunte_contact import Baseline, ContactEstimator, PathTracker, build_baseline, fit_probe


def test_tracker():
    pts = [(0, 0), (10, 0), (10, 10), (0, 10)]
    tr = PathTracker(pts)
    assert abs(tr.length - 30) < 1e-9
    assert abs(tr.update(5, 0.2)[0] - 5) < 1e-6
    assert abs(tr.update(10.1, 4)[0] - 14) < 1e-6
    s, _ = tr.update(3, 10)                       # third segment, going back in X
    assert abs(s - 27) < 1e-6, s
    s, d = tr.update(50, 50)                      # far away: no match
    assert s is None
    # revisiting an earlier spot does not jump backwards once past it
    tr2 = PathTracker([(0, 0), (10, 0), (10, 1), (0, 1)])
    tr2.update(9, 0); tr2.update(10, 0.5); s, _ = tr2.update(5, 0.9)
    assert abs(s - 16) < 0.2, s


def test_baseline_and_estimator():
    random.seed(1)
    # free-air run: torque depends on position along the path, plus noise
    def free(s):
        return [10, 400 + 3 * s, 300 - 2 * s, 50, 120 + math.sin(s), 130]
    samples, t = [], 0.0
    for i in range(600):
        s = i * 0.05                      # 30 mm at 5 mm/s sampled at 100 Hz
        t += 0.01
        samples.append({"t": t, "s": s, "x": s, "y": 0.0, "tq": [v + random.gauss(0, 5) for v in free(s)]})
    bl = build_baseline(samples)
    base = Baseline(bl)
    assert base.at(-1) is None and base.at(100) is None
    assert abs(base.at(12.0)[1] - free(12.0)[1]) < 5
    # probe: J2 drops 40 counts per mm of press, J3 rises 25, others flat; noise 8
    offs = [1.0, 0.75, 0.5, 0.25, 0.0, -0.25, -0.5, -0.75, -1.0]
    contact = 0.2
    means, stds = [], []
    for o in offs:
        p = max(contact - o, 0.0)
        means.append([10, 500 - 40 * p + random.gauss(0, 2), 300 + 25 * p + random.gauss(0, 2), 50, 120, 130])
        stds.append([8] * 6)
    fit = fit_probe(offs, means, stds)
    assert abs(fit["contact_offset"] - 0.25) < 0.26, fit["contact_offset"]
    j2, j3 = fit["joints"][1], fit["joints"][2]
    assert j2["usable"] and j3["usable"], fit["joints"]
    assert abs(j2["slope"] + 40) < 8 and abs(j3["slope"] - 25) < 8, (j2["slope"], j3["slope"])
    assert not fit["joints"][0]["usable"]
    est = ContactEstimator(fit)
    for press in (0.0, 0.3, 0.8):
        b = base.at(15.0)
        tq = list(free(15.0))
        tq[1] += -40 * press
        tq[2] += 25 * press
        e = est.press(tq, b)
        assert abs(e - press) < 0.25, (press, e)


def test_adjust_loop_converges():
    """The writer's update rule against a simple plant: actual press = commanded - surface error."""
    target, gain, rate, press, max_press = 0.3, 0.3, 0.1, 0.0, 1.0
    surface_error = 0.4            # table actually 0.4 mm lower than taught: pen would not touch
    adj, est_f = 0.0, None
    random.seed(2)
    for _ in range(60):            # 60 pieces of 2 mm
        actual = max(press + adj - surface_error, 0.0)
        e = actual + random.gauss(0, 0.1)
        est_f = e if est_f is None else est_f + 0.25 * (e - est_f)
        step = max(-rate, min(rate, gain * (target - est_f)))
        adj = max(-0.5 - press, min(max_press - press, adj + step))
    actual = max(press + adj - surface_error, 0.0)
    assert abs(actual - target) < 0.15, (adj, actual)


def test_touchoff_detection_and_plane():
    from borunte_contact import first_contact, fit_plane
    # the probe run's actual J6 readings: contact between +0.50 and +0.25
    offs = [1.0, 0.75, 0.5, 0.25, 0.0, -0.25]
    j6 = [378.0, 373.2, 381.3, 417.6, 420.1, 425.5]
    idx, ref, level = first_contact(offs, j6, threshold=25.0)
    assert idx == 3, (idx, ref, level)
    # no contact: noise only
    idx2, _, _ = first_contact(offs, [378, 373, 381, 384, 376, 380], threshold=25.0)
    assert idx2 is None
    pl = fit_plane([(6, 6, 108.4), (68, 6, 108.1), (68, 68, 107.9), (6, 68, 108.2)])
    assert max(abs(r) for r in pl["residuals"]) < 0.1, pl
    assert abs((pl["a"] + pl["b"] * 6 + pl["c"] * 6) - 108.35) < 0.1


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
