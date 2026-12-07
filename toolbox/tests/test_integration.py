"""End-to-end and component tests that need several layers at once. Offline only."""
import math
import pathlib
import tempfile
import unittest

import numpy as np

from weldcell.clock import ManualClock
from weldcell.frames.transforms import make, rotz
from weldcell.kinematics.model import ArmModel
from weldcell.post.borunte import CellConfig, ConfigError, post, preflight
from weldcell.protocol import messages as m
from weldcell.protocol.client import RobotClient
from weldcell.protocol.fake import FakeController, WORK
from weldcell.protocol.streaming import PathStreamer
from weldcell.protocol.transport import DirectTransport
from weldcell.safety.torque_watch import WatchRunner, WatchNotRunning, require_watch, BLIND_SPOTS

TOOL = make(None, [0.0, 0.0, 150.0])                     # a straight 150 mm torch for the tests
PIPE = make(rotz(90.0), [450.0, 0.0, 150.0])             # 7 in pipe lying along world Y in front of the arm
R = 88.9


def rig(**kw):
    clock = ManualClock()
    fake = FakeController(clock, **kw)
    return clock, fake, RobotClient(DirectTransport(fake, clock), clock)


class WatchRunnerTests(unittest.TestCase):
    def setUp(self):
        self.clock = ManualClock()
        self.fake = FakeController(self.clock)
        self.client = RobotClient(DirectTransport(self.fake, self.clock), self.clock)
        self.dir = tempfile.TemporaryDirectory()
        self.path = pathlib.Path(self.dir.name) / "watch_status.json"
        self.wall = lambda: 1000.0 + self.clock.now()
        self.runner = WatchRunner(lambda: RobotClient(DirectTransport(self.fake, self.clock), self.clock),
                                  self.clock, status_path=self.path, wall_clock=self.wall)

    def tearDown(self):
        self.dir.cleanup()

    def spin(self, seconds):
        end = self.clock.now() + seconds
        trip = None
        while self.clock.now() < end:
            trip = self.runner.step() or trip
        return trip

    def start_descent(self, mm=60.0, speed=4.0):
        tgt = self.client.status().world
        tgt[2] -= mm
        self.client.add([m.physical_speed(speed), m.linear_move(tgt)], clear=True)

    def test_trip_stops_the_arm_and_heartbeat_reports_it(self):
        self.spin(1.0)
        self.assertEqual(require_watch(self.path, wall_clock=self.wall)["trips"], 0)
        self.start_descent()
        self.assertIsNone(self.spin(4.0))
        self.fake.push(1, 500)
        trip = self.spin(1.0)
        self.assertIsNotNone(trip)
        st = self.client.status()
        self.assertEqual((st.mode, st.moving, st.queue), ("2", False, 0))
        self.spin(1.0)
        self.assertEqual(require_watch(self.path, wall_clock=self.wall)["trips"], 1)

    def test_push_at_rest_trips_once_settled(self):
        self.assertIsNone(self.spin(5.0))
        self.fake.push(2, 400)
        trip = self.spin(1.0)
        self.assertIsNotNone(trip)
        self.assertEqual(trip.regime, "rest")

    def test_stale_or_monitor_heartbeat_refuses(self):
        self.assertRaises(WatchNotRunning, require_watch, self.path, wall_clock=self.wall)
        self.spin(1.0)
        require_watch(self.path, wall_clock=self.wall)
        self.clock.sleep(5.0)                             # the watch process died
        self.assertRaises(WatchNotRunning, require_watch, self.path, wall_clock=self.wall)
        mon = WatchRunner(self.runner.connect, self.clock, mode="monitor", status_path=self.path, wall_clock=self.wall)
        mon.step()
        self.assertRaises(WatchNotRunning, require_watch, self.path, wall_clock=self.wall)

    def test_lost_reply_is_survived_and_counted(self):
        self.spin(1.0)
        self.fake.drop_replies = 1
        self.spin(3.0)
        self.assertEqual(self.runner.drops, 1)
        self.assertGreaterEqual(self.runner.watch.gaps, 1)
        require_watch(self.path, wall_clock=self.wall)

    def test_limits_follow_the_sweep_data(self):
        cfg = self.runner.watch.cfg
        self.assertEqual((cfg.rest, cfg.steady, cfg.transient), (130.0, 170.0, 1000.0))
        self.assertAlmostEqual(cfg.steady_factor(2.5), 1.0)
        self.assertAlmostEqual(cfg.steady_factor(40.0), 1.0)
        self.assertAlmostEqual(cfg.steady_factor(0.5), 2.12)
        self.assertAlmostEqual(cfg.steady_factor(1.5), 1.56)

    def test_expected_contact_window_raises_the_limits_then_expires(self):
        self.spin(5.0)
        self.runner.watch.expect_contact(self.clock.now() + 3.0)
        self.fake.push(2, 300)                            # would trip the 130 rest limit
        self.assertIsNone(self.spin(2.0))
        self.fake.push(2, 0)
        self.spin(6.0)                                    # window over, torque settled again
        self.fake.push(2, 300)
        self.assertIsNotNone(self.spin(1.0))

    # ---- the documented blind spots, demonstrated rather than hidden -------------------------

    def test_blind_spot_just_after_a_stop(self):
        self.assertEqual(len(BLIND_SPOTS), 10)
        self.start_descent(mm=8.0)
        self.spin(3.2)                                    # the 8 mm move has just finished
        self.assertFalse(self.client.status().moving)
        self.fake.push(1, 300)                            # a push that would trip at rest
        self.assertIsNone(self.spin(1.0))
        self.assertFalse(self.runner.watch.armed)

    def test_blind_spot_slow_lean(self):
        self.spin(5.0)
        for i in range(120):                              # 400 counts applied gradually over 12 s
            self.fake.push(2, 400 * (i + 1) / 120)
            self.assertIsNone(self.spin(0.1))


class TouchByTorque(unittest.TestCase):
    def setUp(self):
        self.clock = ManualClock()
        self.fake = FakeController(self.clock)
        self.c = RobotClient(DirectTransport(self.fake, self.clock), self.clock)
        self.z0 = self.c.status().world[2]

    def test_finds_a_rigid_surface_and_stops(self):
        from weldcell.safety.contact import touch
        heights = []
        for speed in (0.55, 1.1, 1.65):
            self.fake.surface_z = self.z0 - 4.0
            res = touch(self.c, self.clock, max_mm=7.0, speed_mm_s=speed,
                        config=None if speed < 1.0 else __import__("weldcell.safety.contact", fromlist=["x"]).ContactConfig(skip_s=0.6))
            self.assertTrue(res.found, res.reason)
            heights.append(res.trip_pose[2])
            self.assertLess(self.fake.surface_z - res.pose[2], 1.0)       # under 1 mm past the surface
            self.assertLess(res.peak_percent, 20.0)                        # arm measured 9 to 12 %
            self.assertEqual(self.c.status().mode, "2")                   # stopped: needs a restart
            self.fake.surface_z = None
            self.c.restart()
            back = self.c.status().world
            back[2] = self.z0
            self.c.add([m.physical_speed(20), m.linear_move(back), m.physical_speed(on=False)], clear=True)
            self.c.wait_idle(30)
        self.assertLess(max(heights) - min(heights), 0.5)                 # arm measured 0.25 mm

    def test_no_surface_means_no_contact_and_no_stop(self):
        from weldcell.safety.contact import touch
        res = touch(self.c, self.clock, max_mm=6.0, speed_mm_s=0.55)
        self.assertFalse(res.found)
        self.assertAlmostEqual(res.travelled_mm, 6.0, delta=0.01)
        self.assertEqual(self.c.status().mode, "7")

    def test_long_or_fast_descents_are_refused(self):
        from weldcell.safety.contact import touch
        self.assertRaises(ValueError, touch, self.c, self.clock, max_mm=30.0)     # drift gave a false trip
        self.assertRaises(ValueError, touch, self.c, self.clock, speed_mm_s=5.0)
        self.assertRaises(ValueError, touch, self.c, self.clock, max_mm=3.0, speed_mm_s=1.5)

    def test_a_trend_detector_misses_what_the_contact_detector_catches(self):
        """The 9 mm overshoot of 2026-11-13: the watch's trend check follows a steady force ramp."""
        from weldcell.safety.contact import ContactDetector, plan_descent
        from weldcell.safety.torque_watch import TorqueWatch
        self.fake.surface_z = self.z0 - 4.0
        self.c.add(plan_descent(self.c.status().world, 8.0, 0.55), clear=True)
        watch, det, names = TorqueWatch(), ContactDetector(), m.TORQUES + m.JOINTS + ["world-2"]
        z_contact = z_watch = None
        for _ in range(1200):
            v = self.c.query(names)
            tq = [float(v[a]) for a in m.TORQUES]
            if z_contact is None and det.update(self.clock.now(), tq):
                z_contact = float(v["world-2"])
            if z_watch is None and watch.update(self.clock.now(), tq, [float(v[a]) for a in m.JOINTS], moving=True):
                z_watch = float(v["world-2"])
        self.c.stop()
        self.assertIsNotNone(z_contact)
        self.assertLess(self.fake.surface_z - z_contact, 0.8)
        self.assertTrue(z_watch is None or z_watch < z_contact - 1.0)     # the watch is far later, or never


class MarkerTarget(unittest.TestCase):
    def test_board_is_found_at_the_right_place(self):
        try:
            import cv2
            from weldcell.frames.camera import MarkerBoard, pixel_to_plane
            cv2.aruco.ArucoDetector
        except (ImportError, AttributeError):
            self.skipTest("OpenCV with ArUco not installed")
        board = MarkerBoard()
        img, margin = board.image(px_per_mm=4.0)
        # a picture taken square-on from 500 mm with a lens of f = 2000 px shows 4 px per mm
        K = np.array([[2000.0, 0, img.shape[1] / 2], [0, 2000.0, img.shape[0] / 2], [0, 0, 1]])
        T = board.locate(img, K)
        self.assertIsNotNone(T)
        self.assertAlmostEqual(T[2, 3], 500.0, delta=2.0)
        self.assertAlmostEqual(abs(T[2, 2]), 1.0, delta=1e-3)             # board square to the camera
        on_board = pixel_to_plane((img.shape[1] / 2, img.shape[0] / 2), K, T)
        self.assertAlmostEqual(abs(on_board[0]), board.size_mm[0] / 2, delta=1.0)
        self.assertAlmostEqual(abs(on_board[1]), board.size_mm[1] / 2, delta=1.0)


if __name__ == "__main__":
    unittest.main()
