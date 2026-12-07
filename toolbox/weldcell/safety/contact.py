"""Finding a rigid surface on purpose by joint torque: slow descent, stop on contact.

Method proven on the arm on 2026-11-13 (bare steel flange on the steel table; ten
touches round a 60 mm circle fitted a plane within +/-0.10 mm):

  1. Travel fast to a few millimetres above where the surface is expected.
  2. Descend slowly in a straight line, fed as short pieces.
  3. During the first part of that SAME descent, learn each joint's free-air torque
     (skip the start-up transient, then average for about a second).
  4. Trip when J2, J3 or J5 is more than max(150 counts, 5 x free-air spread) away
     from its learned level for two polls in a row. Stop at once (actionStop, then
     empty the queue).

Why not the torque watch's trend comparison: contact force ramps up steadily, and a
trend fitted to the recent past simply follows the ramp. The first attempt on the
arm used a trend and pushed about 9 mm into the table (130 % of rated torque on J2)
before it tripped. Contact needs an ABSOLUTE comparison with free air.

What was measured, and what follows from it:
  * Repeatability about 0.25 mm at one spot across 0.3 to 1.7 mm/s real speed; peak
    load 9 to 12 % of rated. The trip point creeps lower as speed rises (fixed
    detection delay), so always touch at the same speed and direction; then the
    overtravel is a constant that cancels out of relative heights.
  * Keep the slow descent SHORT (a few mm). Over a 30 mm, 55 s descent the free-air
    torque drifted more than 150 counts and gave a false contact 9 mm high.
  * Short streamed pieces run at about 55 % of the speed asked (the controller's
    instruction-rate cap), so "3 mm/s" was really 1.7 mm/s. Speeds here are REAL
    speeds; `plan_descent` sizes the pieces so the controller can deliver them.
  * Stepping down and reading torque AT REST does not work: holding torque settles
    20 to 240 counts differently after every small move.
  * All of this was with a bare flange. The detector learns free air in every move,
    so it adapts to a torch by itself; the peak-load figures will differ.
  * It finds distance to a surface. It tells you nothing about where a seam is
    sideways; that is the camera's job.
"""
import math
from dataclasses import dataclass, field

from ..protocol import messages as m
from ..protocol.client import NotReady
from ..protocol.transport import ProtocolError

TOUCH_JOINTS = (1, 2, 4)                # J2, J3, J5 (0-based): the joints that carry a push along the tool
PIECE_TIME_S = 0.15                     # the controller's time per motion instruction


@dataclass
class ContactConfig:
    skip_s: float = 1.5                 # ignore this long at the start (0.6 after a fast approach)
    learn_s: float = 1.0                # then learn free air for this long
    floor: float = 150.0                # counts: smallest trip level
    spread_factor: float = 5.0          # trip level = max(floor, factor x free-air spread)
    polls: int = 2                      # consecutive polls over the level
    average: int = 3                    # samples averaged for the newest reading
    joints: tuple = TOUCH_JOINTS


@dataclass
class Contact:
    t: float
    joint: int                          # 1-based
    deviation: float
    level: float


class ContactDetector:
    """Pure detector: feed (t, six torques) each poll during the descent."""

    def __init__(self, config=None):
        self.cfg = config or ContactConfig()
        self.t0 = None
        self.learn = {j: [] for j in self.cfg.joints}
        self.free = None                # learned free-air level per joint
        self.level = None               # trip level per joint
        self.recent = {j: [] for j in self.cfg.joints}
        self.hits = 0
        self.peak = 0.0                 # largest deviation from free air seen so far
        self.contact = None

    @property
    def ready(self):
        return self.free is not None

    def update(self, t, torques):
        cfg = self.cfg
        if self.t0 is None:
            self.t0 = t
        el = t - self.t0
        if el < cfg.skip_s:
            return None
        if self.free is None:
            for j in cfg.joints:
                self.learn[j].append(float(torques[j]))
            if el < cfg.skip_s + cfg.learn_s or len(self.learn[cfg.joints[0]]) < 8:
                return None
            self.free, self.level = {}, {}
            for j, xs in self.learn.items():
                mean = sum(xs) / len(xs)
                spread = math.sqrt(sum((x - mean) ** 2 for x in xs) / len(xs))
                self.free[j], self.level[j] = mean, max(cfg.floor, cfg.spread_factor * spread)
            return None
        worst = None
        for j in cfg.joints:
            r = self.recent[j]
            r.append(float(torques[j]))
            del r[:-cfg.average]
            dev = abs(sum(r) / len(r) - self.free[j])
            self.peak = max(self.peak, dev)
            if dev > self.level[j] and (worst is None or dev / self.level[j] > worst[1] / worst[2]):
                worst = (j, dev, self.level[j])
        self.hits = self.hits + 1 if worst else 0
        if worst and self.hits >= cfg.polls and self.contact is None:
            self.contact = Contact(t, worst[0] + 1, worst[1], worst[2])
            return self.contact
        return None


def plan_descent(start_pose, distance_mm, speed_mm_s, direction=(0.0, 0.0, -1.0), piece_time_s=PIECE_TIME_S):
    """Instructions for a straight slow move, cut into pieces long enough that the controller
    really delivers `speed_mm_s` (piece length = speed x 0.15 s, at least 0.1 mm)."""
    piece = max(0.1, speed_mm_s * piece_time_s)
    n = max(1, int(math.ceil(distance_mm / piece)))
    out = [m.physical_speed(speed_mm_s)]
    for i in range(1, n + 1):
        p = list(start_pose)
        for k in range(3):
            p[k] = start_pose[k] + direction[k] * distance_mm * i / n
        out.append(m.linear_move(p, 1.0, smooth=9 if i < n else 0))
    return out


@dataclass
class TouchResult:
    found: bool
    reason: str
    pose: list = None                   # flange pose where the arm came to rest
    trip_pose: list = None              # flange pose at the poll that tripped
    travelled_mm: float = 0.0
    peak_counts: float = 0.0            # largest deviation from free air, counts
    peak_percent: float = 0.0           # same, as a percentage of rated torque
    contact: Contact = None
    samples: list = field(default_factory=list)


MAX_DESCENT_MM = 10.0
MAX_SPEED_MM_S = 2.0


def touch(client, clock, max_mm=6.0, speed_mm_s=0.55, direction=(0.0, 0.0, -1.0), config=None,
          watch=None, poll_s=0.004, keep_samples=False):
    """Descend until contact. The arm must already be a few mm above the surface.

    On contact: actionStop + queue clear, so the program is stopped; call client.restart()
    before the next move. Without contact the arm stops at the end of the descent with the
    program still running. `watch` (a TorqueWatch) gets its limits raised for the duration.
    """
    if not 0 < max_mm <= MAX_DESCENT_MM:
        raise ValueError(f"descent must be 0 to {MAX_DESCENT_MM:.0f} mm: longer slow descents drift into "
                         "false contacts. Travel fast to just above the surface first.")
    if not 0 < speed_mm_s <= MAX_SPEED_MM_S:
        raise ValueError(f"touch speed must be 0 to {MAX_SPEED_MM_S:.0f} mm/s (highest tested: 1.7)")
    cfg = config or ContactConfig()
    free_run = speed_mm_s * (cfg.skip_s + cfg.learn_s)
    if free_run > 0.75 * max_mm:
        raise ValueError(f"at {speed_mm_s} mm/s the arm travels {free_run:.1f} mm before the detector has "
                         f"learned free air; slow down or start higher (descent is {max_mm} mm)")
    st = client.require_ready()
    start = st.world
    det = ContactDetector(cfg)
    if watch is not None:
        watch.expect_contact(clock.now() + max_mm / speed_mm_s + 5.0)
    client.add(plan_descent(start, max_mm, speed_mm_s, direction), clear=True)
    names = m.TORQUES + ["isMoving", "RemoteCmdLen", "curAlarm"] + m.WORLD
    res = TouchResult(False, "")
    t_begin = clock.now()
    moved = False
    try:
        while True:
            v = client.query(names)
            t = clock.now()
            tq = [float(v[a]) for a in m.TORQUES]
            pose = [float(v[a]) for a in m.WORLD]
            if keep_samples:
                res.samples.append((t - t_begin, pose[2], tq))
            if v["curAlarm"] != "0":
                client.clear_queue()           # or the rest runs by itself when the alarm clears
                res.reason = m.alarm_text(v["curAlarm"]) + "; queue emptied"
                break
            moved = moved or v["isMoving"] == "1"
            hit = det.update(t, tq) if v["isMoving"] == "1" else None
            if hit:
                client.stop()
                res.found, res.contact, res.trip_pose = True, hit, pose
                res.reason = f"contact on J{hit.joint}: {hit.deviation:.0f} counts from free air (level {hit.level:.0f})"
                break
            if moved and v["isMoving"] == "0" and v["RemoteCmdLen"] == "0":
                res.reason = f"no contact within {max_mm} mm"
                break
            if t - t_begin > max_mm / speed_mm_s * 3.0 + 10.0:
                client.stop()
                res.reason = "timeout"
                break
            clock.sleep(poll_s)
    except (ProtocolError, NotReady) as e:
        res.reason = f"link or controller problem during the touch: {e}"
        return res
    clock.sleep(0.3)
    end = client.status()
    res.pose = end.world
    res.travelled_mm = math.dist(start[:3], end.world[:3])
    res.peak_counts = det.peak
    res.peak_percent = 100.0 * det.peak / m.TORQUE_RATED
    if not res.found:
        client.add([m.physical_speed(on=False)])
    return res
