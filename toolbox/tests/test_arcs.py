"""The controller's arc instruction, as measured on the arm on 2026-11-13, and its use for holes
and slots. Offline, against the fake controller."""
import math
import unittest

import numpy as np

from weldcell.clock import ManualClock
from weldcell.frames.arcs import Arc3
from weldcell.frames.transforms import make, rotz
from weldcell.kinematics.model import ArmModel, WORKING_LIMITS
from weldcell.paths.toolpath import ToolPath, Move, Signal
from weldcell.post.borunte import CellConfig, ConfigError, post, preflight
from weldcell.protocol import messages as m
from weldcell.protocol.client import RobotClient, NotReady
from weldcell.protocol.fake import FakeController, UnverifiedBehaviour
from weldcell.protocol.streaming import PathStreamer
from weldcell.protocol.transport import DirectTransport
from weldcell.safety.torque_watch import WatchRunner

# A torch pointing straight down in front of the arm has W = J1 + 180 with a straight wrist. Arcs force
# W = 0, which there means J6 near 180: inside the datasheet travel (+/-360) but outside the cautious
# +/-180 the first scripts used. So arc work is checked against a wider J6 range, starting from J6 = 180.
ARC_LIMITS = WORKING_LIMITS[:5] + ((-270.0, 270.0),)
START = [0.0, -20.0, -30.0, 0.0, -40.0, 180.0]
TOOL = make(None, [0.0, 0.0, 150.0])
CELL = CellConfig(flange_T_tool=TOOL, outputs={"plasma": 5}, inputs={"plasma_ok": 3})


def rig(joints=START, **kw):
    clock = ManualClock()
    fake = FakeController(clock, joints=joints, **kw)
    return clock, fake, RobotClient(DirectTransport(fake, clock), clock)


def path_length(trace):
    pts = [np.array(row[1:4]) for row in trace]
    return sum(float(np.linalg.norm(b - a)) for a, b in zip(pts, pts[1:]))


def circle(p, r, lead_in=True, n=4, w=None):
    """Instructions for a circle of radius r centred r to the -X side of pose p... built as n arcs."""
    c = (p[0] - r, p[1])
    at = lambda deg: [c[0] + r * math.cos(math.radians(deg)), c[1] + r * math.sin(math.radians(deg)),
                      p[2], p[3], p[4], p[5] if w is None else w]
    out = []
    if lead_in:
        out.append(m.linear_move(at(0), smooth=9))
    step = 360.0 / n
    for i in range(n):
        out.append(m.arc_move(at(step * (i + 0.5)), at(step * (i + 1)), smooth=9 if i < n - 1 else 0))
    return out, c


class ArcInstruction(unittest.TestCase):
    def test_circle_at_120_mm_s_is_round_and_not_rate_capped(self):
        clock, fake, c = rig()
        p = c.status().world
        self.assertAlmostEqual(p[5], 0.0, delta=0.01)                 # this start pose has W = 0
        start = p[:]
        start[0] -= 5.0                                               # 5 mm lead-in from inside the circle
        c.add([m.physical_speed(30), m.linear_move(start)], clear=True)
        c.wait_idle(20)
        arcs, centre = circle(p, 50.0)
        fake.trace = []
        c.add([m.physical_speed(120)] + arcs, clear=True)
        c.wait_idle(30)
        radius = lambda row: math.hypot(row[1] - centre[0], row[2] - centre[1])
        first = next(i for i, row in enumerate(fake.trace) if radius(row) > 49.999)   # end of the lead-in
        on_circle = fake.trace[first:]
        self.assertLess(max(abs(radius(row) - 50.0) for row in on_circle), 0.02)
        self.assertAlmostEqual(max(row[4] for row in on_circle), 120.0, delta=1.0)    # 72 chords: 33 mm/s
        self.assertAlmostEqual(path_length(on_circle), 2 * math.pi * 50.0, delta=2.0)  # once round, short way

    def test_first_arc_without_a_lead_in_line_goes_the_long_way(self):
        clock, fake, c = rig()
        p = c.status().world
        arcs, centre = circle(p, 50.0, lead_in=False)
        fake.trace = []
        c.add([m.physical_speed(120)] + arcs[:1], clear=True)        # one quarter arc, nothing before it
        c.wait_idle(30)
        self.assertAlmostEqual(path_length(fake.trace), 1.5 * math.pi * 50.0, delta=2.0)   # 270 degrees, not 90

    def test_yaw_ends_at_zero_whatever_is_sent(self):
        clock, fake, c = rig(joints=[0.0, -20.0, -30.0, 0.0, -40.0, 110.0])
        p = c.status().world
        self.assertGreater(abs(p[5]), 60.0)
        arcs, _ = circle(p, 30.0, n=4, w=p[5])                        # ask to keep the starting yaw
        c.add([m.physical_speed(40)] + arcs, clear=True)
        c.wait_idle(60)
        self.assertAlmostEqual(c.status().world[5], 0.0, delta=0.01)

    def test_half_circle_arcs_are_refused(self):
        clock, fake, c = rig()
        p = c.status().world
        arcs, _ = circle(p, 30.0, n=2)
        c.add([m.physical_speed(40)] + arcs, clear=True)
        with self.assertRaises(UnverifiedBehaviour):
            c.wait_idle(30)


class AlarmsAndTheQueue(unittest.TestCase):
    def queue_two_lines_first_impossible(self):
        clock, fake, c = rig(joints=[0.0, -20.0, -30.0, 0.0, -40.0, 0.0])
        p = c.status().world
        far, near = p[:], p[:]
        far[0] += 600.0                                               # out of reach: alarm part-way
        near[2] -= 20.0
        c.add([m.physical_speed(100), m.linear_move(far), m.linear_move(near)], clear=True)
        return clock, fake, c

    def test_queued_moves_run_by_themselves_when_an_alarm_clears(self):
        """Seen on the arm after alarm 221: the hazard the queue-clearing rule exists for."""
        clock, fake, c = self.queue_two_lines_first_impossible()
        clock.sleep(8.0)
        st = c.status()
        self.assertTrue(st.alarm)
        self.assertEqual((st.queue, st.moving), (1, False))
        fake.alarm_goes_away()
        clock.sleep(1.0)
        self.assertTrue(c.status().moving)                            # nobody commanded this

    def test_waiting_code_empties_the_queue_on_an_alarm(self):
        clock, fake, c = self.queue_two_lines_first_impossible()
        self.assertRaises(NotReady, c.wait_idle, 30)
        self.assertEqual(c.status().queue, 0)
        fake.alarm_goes_away()
        clock.sleep(1.0)
        self.assertFalse(c.status().moving)

    def test_the_watch_empties_the_queue_on_an_alarm(self):
        clock, fake, c = self.queue_two_lines_first_impossible()
        runner = WatchRunner(lambda: RobotClient(DirectTransport(fake, clock), clock), clock, mode="monitor")
        runner.run(8.0)
        self.assertEqual(runner.queue_clears, 1)
        self.assertEqual(c.status().queue, 0)


if __name__ == "__main__":
    unittest.main()
