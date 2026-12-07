"""Offline tests. Run from the toolbox folder:  python -m unittest discover -s tests -v
Nothing here opens a connection to anything but this machine."""
import math
import random
import unittest

import numpy as np

from weldcell.clock import ManualClock
from weldcell.frames import calibration as cal, handeye
from weldcell.frames.transforms import make, pose_to_matrix, matrix_to_pose, rotx, roty, rotz, invert
from weldcell.kinematics import fit
from weldcell.kinematics.model import ArmModel
from weldcell.kinematics.preflight import check_linear_path
from weldcell.paths.toolpath import Move, Signal
from weldcell.protocol import messages as m
from weldcell.protocol.client import RobotClient, NotReady
from weldcell.protocol.fake import FakeController, FakeServer, HOME, UnverifiedBehaviour
from weldcell.protocol.streaming import PathStreamer, group_pieces
from weldcell.protocol.transport import DirectTransport, TcpTransport
from weldcell.safety.torque_watch import TorqueWatch


def rig(**kw):
    clock = ManualClock()
    fake = FakeController(clock, **kw)
    return clock, fake, RobotClient(DirectTransport(fake, clock), clock)


class Kinematics(unittest.TestCase):
    def test_model_matches_controller_readbacks(self):
        for name, sigma, err in fit.position_errors(ArmModel().g, fit.load()):
            for k, v in err.items():
                self.assertLess(abs(v), 0.02 if sigma < 0.1 else 0.5, f"{name} {k}")

    def test_inverse_recovers_joints(self):
        model, rnd = ArmModel(), random.Random(3)
        for _ in range(300):
            q = [rnd.uniform(lo, hi) for lo, hi in model.limits]
            sols = model.ik_all(model.fk(q))
            self.assertLess(min(max(abs((a - b + 180) % 360 - 180) for a, b in zip(s, q)) for s in sols), 1e-6)

    def test_recorded_partial_pose(self):
        q = ArmModel().ik(pose_to_matrix([-472.40, 100.71, 341.0, 180, -30.02, -12]), [168, -40, -20, 0, -60, 0])
        self.assertAlmostEqual(q[1], -42.0, delta=0.5)      # the notes say J2 went to about -42

    def test_preflight_flags_line_from_singular_home(self):
        model = ArmModel()
        pose = matrix_to_pose(model.fk(HOME), hint=[0, 0, 0, 180, 55, 180])
        pose[1] += 10
        rep = check_linear_path(model, HOME, [pose], 5.0)
        self.assertFalse(rep.ok)
        self.assertIn("wrist_singularity", [i.kind for i in rep.issues])

    def test_preflight_passes_ordinary_line(self):
        model = ArmModel()
        q = [0, -20, -30, 0, -40, 0]
        pose = matrix_to_pose(model.fk(q), hint=[0, 0, 0, 180, 0, 180])
        pose[2] -= 30
        self.assertTrue(check_linear_path(model, q, [pose], 5.0).ok)


class Protocol(unittest.TestCase):
    def test_queue_ignored_outside_mode_7(self):
        clock, fake, c = rig(mode="3")
        j = c.status().joints
        j[5] += 5
        c.add([m.joint_move(j, 5)], clear=True)
        clock.sleep(5)
        st = c.status()
        self.assertEqual((st.queue, st.moving), (1, False))
        self.assertRaises(NotReady, c.require_ready)

    def test_physical_speed_and_exact_landing(self):
        clock, fake, c = rig()
        p = c.status().world
        tgt = p[:]
        tgt[2] -= 10
        c.add([m.physical_speed(5), m.linear_move(tgt), m.physical_speed(on=False)], clear=True)
        seen = []
        end = c.wait_idle(30, on_status=lambda s: seen.append((s.t, s.world[2])))
        sp = sorted(abs(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(seen, seen[5:]))
        self.assertAlmostEqual(sp[len(sp) // 2], 5.0, delta=0.1)
        self.assertAlmostEqual(end.world[2] - p[2], -10.0, delta=0.01)
        self.assertEqual(m.physical_speed(5)["speed"], "5000")

    def test_clear_does_not_stop_but_action_stop_does(self):
        clock, fake, c = rig()
        tgt = c.status().world
        tgt[2] -= 50
        c.add([m.physical_speed(5), m.linear_move(tgt)], clear=True)
        clock.sleep(1)
        c.clear_queue()
        st = c.status()
        self.assertEqual((st.queue, st.moving), (0, True))
        c.stop()
        st = c.status()
        self.assertEqual((st.mode, st.moving), ("2", False))

    def test_stream_blends_and_singular_line_alarms(self):
        clock, fake, c = rig()
        st = c.status()
        z0 = st.world[2]
        insts = []
        for i, sm in enumerate([0, 5, 9, 0]):
            t = st.world[:]
            t[2] = z0 + 5 * (i + 1)
            insts.append(m.linear_move(t, 1.0, smooth=sm))
        fake.trace = []
        res = PathStreamer(c, clock, lookahead=1).run(group_pieces(insts))
        self.assertTrue(res.ok, res.reason)
        low = [min(v for (_, _, _, z, v) in fake.trace if abs(z - z0 - j) < 0.4) for j in (5, 10, 15)]
        self.assertEqual(low[0], 0.0)
        self.assertAlmostEqual(low[1], 5.05, delta=0.5)
        self.assertGreater(low[2], 7.0)
        clock, fake, c = rig(joints=HOME)
        t = c.status().world
        t[1] += 10
        res = PathStreamer(c, clock).run(group_pieces([m.physical_speed(5), m.linear_move(t)]))
        self.assertFalse(res.ok)
        self.assertEqual(c.status().alarm, 123)

    def test_unverified_behaviour_is_refused(self):
        clock, fake, c = rig()
        self.assertRaises(UnverifiedBehaviour, c.add, [m.set_output(5, True)])
        self.assertRaises(UnverifiedBehaviour, c.command, "modifyGSPD", 20)
        from weldcell.protocol.client import ControllerRefused
        self.assertRaises(ControllerRefused, c.command, "clearAlarm")      # observed: wrong cmdData size
        self.assertRaises(ValueError, c.query, ["toolCoord", "curMode"])
        self.assertEqual(c.tool_coord(), (0, 0, 0))

    def test_tcp_transport_loopback_only(self):
        import os
        from unittest import mock
        # Force the guard on even if someone left the override set, so this test can never dial the arm.
        with mock.patch.dict(os.environ, {"WELDCELL_ALLOW_ROBOT": "0"}):
            self.assertRaises(PermissionError, TcpTransport, "10.0.0.2")
        from weldcell.clock import SystemClock
        clock = SystemClock()
        with FakeServer(FakeController(clock)) as srv, TcpTransport("127.0.0.1", srv.port) as tr:
            self.assertEqual(RobotClient(tr, clock).status().mode, "7")


class RestartAndThroughput(unittest.TestCase):
    def test_start_after_stop_runs_what_was_left_in_the_queue(self):
        """The hazard found on 2026-11-13: actionStop keeps the queue, and START runs it."""
        clock, fake, c = rig()
        p = c.status().world
        a, b = p[:], p[:]
        a[2] -= 20
        b[2] -= 40
        c.add([m.physical_speed(5), m.linear_move(a), m.linear_move(b)], clear=True)
        clock.sleep(1.0)
        c.command("actionStop")                          # stop WITHOUT clearing
        self.assertGreater(c.status().queue, 0)
        c.command("startButton")
        clock.sleep(1.0)
        self.assertTrue(c.status().moving)               # the old path resumed by itself
        c.stop()
        z = c.status().world[2]
        st = c.restart()                                 # the safe way: clear, check, then start
        clock.sleep(2.0)
        st = c.status()
        self.assertEqual((st.mode, st.moving, st.queue), ("7", False, 0))
        self.assertAlmostEqual(st.world[2], z, delta=1e-6)

    def test_restart_refused_with_an_alarm(self):
        clock, fake, c = rig(joints=HOME)
        t = c.status().world
        t[1] += 10
        c.add([m.physical_speed(5), m.linear_move(t)], clear=True)
        clock.sleep(2.0)
        self.assertEqual(c.status().alarm, 123)
        self.assertRaises(NotReady, c.restart)

    def test_short_pieces_cap_the_speed(self):
        """A 100 mm circle asked for 250 mm/s: 72 pieces top out near 33, 24 pieces go faster."""
        top = {}
        for n in (72, 24):
            clock, fake, c = rig()
            p = c.status().world
            insts = [m.physical_speed(250)]
            for i in range(1, n + 1):
                q = p[:]
                q[1] = p[1] + 50 * math.sin(2 * math.pi * i / n)
                q[2] = p[2] - 50 + 50 * math.cos(2 * math.pi * i / n)
                insts.append(m.linear_move(q, smooth=9 if i < n else 0))
            fake.trace = []
            c.add(insts, clear=True)
            c.wait_idle(60)
            top[n] = max(v for *_, v in fake.trace)
        self.assertAlmostEqual(top[72], 32.9, delta=4.0)      # measured on the arm: 32.9 mm/s
        self.assertGreater(top[24], 1.8 * top[72])            # measured: 69 mm/s


class Watch(unittest.TestCase):
    def run_watch(self, push_at=None, seconds=12.0):
        clock, fake, c = rig()
        w, names, trip = TorqueWatch(), m.TORQUES + m.JOINTS + ["isMoving"], None
        clock.sleep(5)
        tgt = c.status().world
        tgt[2] -= 40
        c.add([m.physical_speed(4), m.linear_move(tgt), m.physical_speed(on=False)], clear=True)
        t0 = clock.now()
        while clock.now() - t0 < seconds and trip is None:
            if push_at is not None and clock.now() - t0 >= push_at:
                fake.push(1, 500)
                push_at = None
            v = c.query(names)
            trip = w.update(clock.now(), [float(v[a]) for a in m.TORQUES],
                            [float(v[a]) for a in m.JOINTS], moving=v["isMoving"] == "1")
        return trip

    def test_free_motion_does_not_trip(self):
        self.assertIsNone(self.run_watch(seconds=18.0))

    def test_push_during_steady_motion_trips(self):
        trip = self.run_watch(push_at=5.0)
        self.assertIsNotNone(trip)
        self.assertEqual(trip.joint, 2)


class Calibration(unittest.TestCase):
    def test_tcp_from_touches(self):
        rnd, tip, point = random.Random(1), np.array([12.0, -3.0, 310.0]), np.array([400.0, 50.0, 120.0])
        poses = []
        for _ in range(6):
            R = rotz(rnd.uniform(-60, 60)) @ roty(rnd.uniform(140, 220)) @ rotx(rnd.uniform(-40, 40))
            poses.append(make(R, point - R @ tip + np.array([rnd.gauss(0, 0.05) for _ in range(3)])))
        r = cal.solve_tcp(poses)
        self.assertTrue(r.ok, r.note)
        self.assertLess(np.linalg.norm(r.offset - tip), 0.3)

    def test_pipe_axis_from_top_points(self):
        pts = [np.array([x, 88.9 * math.sin(math.radians(a)) + 5.0, 88.9 * math.cos(math.radians(a)) + 300.0])
               for x in (0, 40, 80) for a in (-40, -20, 0, 20, 40)]
        r = cal.fit_cylinder(pts, axis_guess=[1, 0.02, 0], radius=88.9)
        self.assertLess(r.rms_mm, 0.01)
        self.assertAlmostEqual(r.point[2], 300.0, delta=0.05)

    def test_hand_eye(self):
        rnd = random.Random(2)
        X = make(rotz(20) @ rotx(170), [30, -10, 80])
        base_T_target = make(rotz(15), [450, 20, 0])
        F = [make(rotz(rnd.uniform(-30, 30)) @ roty(rnd.uniform(150, 210)) @ rotx(rnd.uniform(-30, 30)),
                  [rnd.uniform(350, 500), rnd.uniform(-80, 80), rnd.uniform(250, 400)]) for _ in range(12)]
        C = [invert(f @ X) @ base_T_target for f in F]
        r = handeye.calibrate_eye_in_hand(F, C)
        self.assertTrue(r.ok, r.note)
        self.assertLess(np.linalg.norm(r.X[:3, 3] - X[:3, 3]), 0.01)
        self.assertLess(r.rms_mm, 0.01)


if __name__ == "__main__":
    unittest.main()
