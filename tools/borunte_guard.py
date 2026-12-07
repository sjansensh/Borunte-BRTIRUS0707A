"""Torque watch shared by every motion script.

Polls all six joint torques together with the joint angles and decides, sample
by sample, whether something is pushing on the arm. On a trip it sends
`actionStop` (which halts the move and ends the running program) and empties
the remote queue.

THIS IS A SOFTWARE WATCH ON A PC, NOT A SAFETY FUNCTION. It samples at tens of
hertz over Ethernet, the controller reports unsigned motor torque, and it has
no model of the arm. It will not protect a person from a fast move. The
emergency stop stays the safety device.

Three regimes, chosen from the measured joint speeds:
    rest      arm stationary for a moment: compare with the torque at rest
    steady    joints moving at near-constant speed: compare with the recent trend
    transient speeding up, slowing down or changing direction: torque swings on its
              own, so only a coarse limit applies here

mode="monitor" never stops the arm; it records how close each regime came to
tripping so the limits can be set from real data.
"""
import json
import statistics
import time

from borunte_query import DSID, JOINTS, read_json_object, query_raw

TORQ = [f"curTorque-{i}" for i in range(6)]
EXTRA = ["isMoving", "RemoteCmdLen", "curAlarm"]
NAMES = TORQ + JOINTS + EXTRA

# trip levels in torque counts (2580 = rated). Set from logged free-motion data: the three free-air
# sweeps of 2026-11-13 (mid, near, far reach; circle and square; 10 to 250 mm/s).
#   steady: the limit for a joint turning at 2.5 deg/s or faster. Slower joints get more room, up to
#           2.1x at a crawl (see steady_factor): stick-slip friction made them read up to 289 below
#           1 deg/s, against at most 130 above 2 deg/s.
#   transient: worst seen 813 (far reach, square at 200 mm/s).
DEFAULT_LIMITS = {"rest": 130.0, "steady": 170.0, "transient": 1000.0}


def steady_factor(joint_speed):
    """How much more room a slowly turning joint gets: 1.0 at >= 2.5 deg/s, 2.12 at 0.5 deg/s."""
    return 1.0 + 1.12 * max(0.0, min(1.0, (2.5 - joint_speed) / 2.0))


def _fit(ts, ys, t_new):
    n = len(ts)
    mt, my = sum(ts) / n, sum(ys) / n
    sxx = sum((t - mt) ** 2 for t in ts) or 1e-9
    b = sum((t - mt) * (y - my) for t, y in zip(ts, ys)) / sxx
    return my + b * (t_new - mt)


class TorqueGuard:
    def __init__(self, sock, mode="on", limits=None, label=""):
        assert mode in ("on", "monitor", "off")
        self.sock, self.mode, self.label = sock, mode, label
        self.limits = dict(DEFAULT_LIMITS, **(limits or {}))
        self.t0 = time.time()
        self.T, self.Q, self.J = [], [], []
        self.regime_hist = []
        self.rest_base = None
        self.hits = 0
        self.tripped = None
        self.worst = {"rest": 0.0, "steady": 0.0, "transient": 0.0}
        self.counts = {"rest": 0, "steady": 0, "transient": 0}
        self.pack = 70000

    # -- one poll: returns the controller state dict (isMoving, RemoteCmdLen, curAlarm, joints)
    def poll(self):
        vals = query_raw(self.sock, NAMES, self.pack)
        self.pack += 1
        if len(vals) != len(NAMES):
            raise ValueError(f"guard poll returned {len(vals)} values")
        t = time.time() - self.t0
        tq = [float(x) for x in vals[:6]]
        jt = [float(x) for x in vals[6:12]]
        state = dict(zip(EXTRA, vals[12:]))
        state["joints"] = jt
        if self.mode != "off":
            # The controller's own flags: a move commanded or queued is never "rest", even in the
            # first few samples when the joints have barely started turning but torque is ramping.
            self.commanded = state["isMoving"] == "1" or state["RemoteCmdLen"] not in ("0", "")
            self._judge(t, tq, jt)
        if state.get("curAlarm", "0") not in ("0", "") and state.get("RemoteCmdLen", "0") not in ("0", ""):
            # An alarm leaves queued moves in place, and they run as soon as the alarm clears.
            self.sock.sendall(json.dumps({"dsID": "www.hc-system.com.HCRemoteCommand", "reqType": "AddRCC",
                                          "emptyList": "1", "packID": "9903", "instructions": []},
                                         separators=(",", ":")).encode("ascii"))
            read_json_object(self.sock, 3.0)
            print(f"alarm {state['curAlarm']} with {state['RemoteCmdLen']} queued: queue emptied", flush=True)
        state["tripped"] = self.tripped
        return state

    def _judge(self, t, tq, jt):
        self.T.append(t); self.Q.append(tq); self.J.append(jt)
        if len(self.T) > 400:
            del self.T[:200], self.Q[:200], self.J[:200], self.regime_hist[:-40]
        self.n_total = getattr(self, "n_total", 0) + 1
        n = len(self.T)
        if n < 14:
            return
        # joint speeds over the newest and the previous ~0.15 s
        def speed(i0, i1):
            dt = self.T[i1] - self.T[i0] or 1e-6
            return [(self.J[i1][k] - self.J[i0][k]) / dt for k in range(6)]
        v_new, v_old = speed(-7, -1), speed(-13, -7)
        vmax = max(abs(v) for v in v_new)
        dv = max(abs(a - b) for a, b in zip(v_new, v_old))
        if vmax < 0.05 and max(abs(v) for v in v_old) < 0.05 and not getattr(self, "commanded", False):
            regime = "rest"
        elif dv < 0.15 * max(vmax, 1.0) + 0.2:
            regime = "steady"
        else:
            regime = "transient"
        self.regime_hist.append(regime)
        recent = self.regime_hist[-20:]
        settled = len(recent) == 20 and all(r == regime for r in recent)   # ~0.4 s in this regime

        dev = 0.0
        if regime == "rest":
            # Holding torque relaxes for a while after a stop, so compare the newest samples with
            # the average from roughly 0.5 to 1.5 s earlier instead of a fixed baseline. Needs
            # ~3 s of continuous rest first, so the watch is blind for that long after each stop.
            self.rest_run = getattr(self, "rest_run", 0) + 1
            if self.rest_run >= 190 and n >= 95:
                now = [statistics.mean(q[k] for q in self.Q[-4:]) for k in range(6)]
                ref = [statistics.mean(q[k] for q in self.Q[-90:-30]) for k in range(6)]
                dev = max(abs(a - b) for a, b in zip(now, ref))
        else:
            self.rest_run = 0
        if regime == "steady" and settled and n >= 40:
            # Only judge joints that kept turning the same way, clearly faster than a crawl, over the
            # whole window. A joint that is nearly still or reversing (constant on slow, curvy paths
            # such as lettering) has its friction flip direction, and because the controller reports
            # unsigned torque that shows up as a large jump that is not an external force.
            ts = self.T[-36:-6]
            for k in range(6):
                vs = [(self.J[i + 6][k] - self.J[i][k]) / ((self.T[i + 6] - self.T[i]) or 1e-6)
                      for i in range(-36, -6, 3)]
                vs.append(v_new[k])          # include the newest motion: a joint already slowing is not steady
                if min(vs) * max(vs) <= 0 or min(abs(v) for v in vs) < 0.5:
                    continue
                pred = _fit(ts, [q[k] for q in self.Q[-36:-6]], statistics.mean(self.T[-4:]))
                d = abs(statistics.mean(q[k] for q in self.Q[-4:]) - pred)
                d_eff = d / steady_factor(min(abs(v) for v in vs))   # compared with the 2.5 deg/s limit
                if d_eff > dev:
                    dev, self.dev_joint, self.dev_raw = d_eff, k + 1, d
        if regime == "transient" or not settled:
            regime_for_limit = "transient"
            base = [statistics.mean(q[k] for q in self.Q[-30:-10]) for k in range(6)] if n >= 30 else tq
            dev = max(abs(a - b) for a, b in zip(tq, base))
        else:
            regime_for_limit = regime

        self.counts[regime_for_limit] += 1
        self.worst[regime_for_limit] = max(self.worst[regime_for_limit], dev)
        limits = self.limits
        exp = getattr(self, "expect", None)
        if exp and time.time() < exp.get("until", 0):
            limits = dict(self.limits, **exp.get("limits", {}))
        if dev > limits[regime_for_limit]:
            self.hits += 1
        else:
            self.hits = 0
        if self.hits >= 2 and self.tripped is None and self.mode == "on":
            self.tripped = {"t": round(t, 2), "regime": regime_for_limit, "deviation": round(dev),
                            "limit": limits[regime_for_limit],
                            "joint": getattr(self, "dev_joint", None) if regime_for_limit == "steady" else None,
                            "raw": round(getattr(self, "dev_raw", dev)) if regime_for_limit == "steady" else None,
                            "joints_deg": [round(a, 2) for a in jt]}
            self.stop()

    def stop(self):
        for frame in ({"dsID": DSID, "reqType": "command", "packID": "9901", "cmdData": ["actionStop"]},
                      {"dsID": "www.hc-system.com.HCRemoteCommand", "reqType": "AddRCC", "emptyList": "1",
                       "packID": "9902", "instructions": []}):
            self.sock.sendall(json.dumps(frame, separators=(",", ":")).encode("ascii"))
            read_json_object(self.sock, 3.0)
        print(f"TORQUE WATCH TRIPPED {self.label}: {self.tripped} -> stop sent, queue emptied", flush=True)

    def summary(self):
        rate = getattr(self, "n_total", 0) / max(time.time() - self.t0, 1e-6)
        parts = [f"{r}: worst {self.worst[r]:.0f} of limit {self.limits[r]:.0f} ({self.counts[r]} samples)"
                 for r in ("rest", "steady", "transient")]
        return f"torque watch [{self.mode}] {rate:.0f} Hz | " + " | ".join(parts)


def guarded_wait(sock, timeout, mode="on", limits=None, label="", on_sample=None, quiet_period=3.0):
    """Wait for the queued motion to finish while watching torque. Returns (ok, guard)."""
    g = TorqueGuard(sock, mode=mode, limits=limits, label=label)
    started = False
    while True:
        st = g.poll()
        t = time.time() - g.t0
        if st["tripped"]:
            return False, g
        if st["curAlarm"] != "0":
            print("ALARM", st["curAlarm"], flush=True)
            return False, g
        if on_sample:
            on_sample(t, st)
        started = started or st["isMoving"] == "1"
        if started and st["isMoving"] == "0" and st["RemoteCmdLen"] == "0":
            return True, g
        if not started and t > quiet_period:
            print("the move never started", flush=True)
            return False, g
        if t > timeout:
            print("timeout", flush=True)
            return False, g
        time.sleep(0.004)


STATUS = __import__("pathlib").Path(__file__).resolve().parent / "watch_status.json"


def require_watch(max_age=2.0):
    """Motion scripts call this first: refuse to move unless the background watch is alive and armed."""
    import sys
    st = None
    for _ in range(10):                      # the watch rewrites the file twice a second; a read can
        try:                                 # land mid-write, so retry briefly before giving up
            st = json.loads(STATUS.read_text())
            break
        except Exception:
            time.sleep(0.05)
    if st is None:
        sys.exit("refused: the torque watch is not running (start borunte_watch.py first)")
    age = time.time() - st.get("time", 0)
    if age > max_age:
        sys.exit(f"refused: the torque watch last reported {age:.0f} s ago; restart borunte_watch.py")
    if st.get("mode") != "on":
        sys.exit(f"refused: the torque watch is in '{st.get('mode')}' mode, not armed")
    return st
