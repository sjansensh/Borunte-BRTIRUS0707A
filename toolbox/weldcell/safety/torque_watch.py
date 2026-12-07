"""PC-side torque watch: notices when something pushes on the arm and stops it.

    THIS IS NOT A SAFETY FUNCTION.

It is a convenience that catches a hand on the arm or a torch dragging on a part
during slow work. The emergency stop, the pendant key and keeping people out of
reach are the safety devices.

What it is: the controller reports each joint's motor torque (unsigned counts,
2580 = rated). With no model of the arm's weight or friction, the only thing that
can be judged is CHANGE, and what counts as normal change depends on what the arm
is doing. Three regimes, picked from the measured joint speeds:

    rest       not moving: newest torque against the average 0.5 to 1.5 s earlier
    steady     moving at near-constant speed: newest torque against a straight-line
               trend fitted to the last half second
    transient  speeding up, slowing down, reversing, or newly in a regime: torque
               swings on its own, so only a coarse limit applies

KNOWN BLIND SPOTS (each one has a test that demonstrates it):
  1. For `rest_blind_s` (3 s) after every stop the rest check is off, because holding
     torque is still relaxing. Only the coarse transient limit applies.
  2. During acceleration, deceleration and direction changes only the coarse limit
     applies. A weave reverses constantly, so the watch is nearly blind while weaving.
     A joint turning slower than 0.5 deg/s, or reversing, is not judged at all in the
     steady check.
  3. A slow, steady lean never trips the rest check: the reference slides with it.
  4. Torque is unsigned and there is no dynamic model, so a push that happens to
     REDUCE a joint's load can look like nothing, or like a push the other way.
  5. Detection takes several polls: at 60 Hz and two consecutive samples the arm has
     moved on for 50 to 100 ms plus the controller's own stopping distance (measured:
     1.66 mm at 4 mm/s). It cannot protect against a fast move.
  6. If a reply is lost the watch is blind until it reconnects and refills its
     history (up to about 2.5 s). The heartbeat goes stale meanwhile, which stops NEW
     moves from starting but does not stop one already running.
  7. It runs on a PC over Ethernet. If the PC hangs, it does nothing at all.
  8. A trip sends actionStop, which ends the running program. It can be restarted from
     the PC (RobotClient.restart), but after a watch trip a person should decide that.
  9. Every limit was measured with a BARE FLANGE. With a torch fitted they are wrong
     until the free-air sweeps are rerun.
 10. It is the wrong tool for finding a surface on purpose. A steady force ramp hides in
     the trend it compares against: the first rigid touch pushed 9 mm into the table
     (130 % of rated on J2) before a trend detector noticed. Use safety/contact.py.

The detector (`TorqueWatch`) is pure: feed it samples, read its verdict. `WatchRunner`
wraps it with polling, the stop action, reconnection and a heartbeat file that motion
code checks with `require_watch` before it starts anything.
"""
import json
import pathlib
import time
from collections import deque
from dataclasses import dataclass, field

from ..protocol import messages as m
from ..protocol.transport import ProtocolError

BLIND_SPOTS = (
    "rest check off for 3 s after every stop",
    "only a coarse limit while accelerating, decelerating or reversing (so: while weaving)",
    "a slow steady lean does not trip the rest check",
    "unsigned torque, no dynamic model: some pushes cancel instead of adding",
    "reaction takes several polls plus the controller's stopping distance",
    "blind while reconnecting after a lost reply",
    "does nothing if the PC or the link is down",
    "a trip ends the running program; it has to be restarted",
    "limits measured with a bare flange: re-measure with the torch fitted",
    "not a contact detector: a steady force ramp hides in the trend",
)


@dataclass
class WatchConfig:
    # Trip levels in torque counts (2580 = rated), from the free-air sweeps of 2026-11-13 at three
    # reaches, circle and square, 10 to 250 mm/s. MEASURED WITH A BARE FLANGE: a torch, clutch and
    # bracket change every one of them, so rerun the sweeps with the real tool fitted.
    rest: float = 130.0
    steady: float = 170.0          # for a joint turning at `steady_full_speed` or faster
    transient: float = 1000.0      # worst seen in free air: 813
    steady_full_speed: float = 2.5 # deg/s; slower joints get more room (stick-slip friction)
    steady_slow_speed: float = 0.5 # deg/s; below this a joint is not judged in the steady check
    steady_slow_factor: float = 2.12   # limit multiplier at `steady_slow_speed`
    rest_speed: float = 0.05       # deg/s: below this on every joint the arm is "at rest"
    speed_window_s: float = 0.10   # joint speed is measured over this long, twice
    settle_s: float = 0.4          # a regime must last this long before its fine check applies
    rest_blind_s: float = 3.0      # continuous rest needed before the rest check arms
    newest_s: float = 0.07         # "newest torque" = average over this long
    max_gap_s: float = 0.25        # a longer gap between samples empties the history
    consecutive: int = 2           # samples over the limit before tripping
    history_s: float = 4.0

    def limit(self, regime):
        return getattr(self, regime)

    def steady_factor(self, joint_speed):
        """How much more room a slowly turning joint gets: 1.0 at full speed, 2.12 at a crawl."""
        span = self.steady_full_speed - self.steady_slow_speed
        x = max(0.0, min(1.0, (self.steady_full_speed - abs(joint_speed)) / span))
        return 1.0 + (self.steady_slow_factor - 1.0) * x


@dataclass
class Trip:
    t: float
    regime: str
    joint: int                     # 1-based
    deviation: float
    limit: float

    def __str__(self):
        return (f"torque watch tripped at t={self.t:.2f}s in the {self.regime} regime: "
                f"J{self.joint} off by {self.deviation:.0f} counts (limit {self.limit:.0f})")


def _fit_predict(ts, ys, t_new):
    n = len(ts)
    mt, my = sum(ts) / n, sum(ys) / n
    sxx = sum((t - mt) ** 2 for t in ts) or 1e-9
    slope = sum((t - mt) * (y - my) for t, y in zip(ts, ys)) / sxx
    return my + slope * (t_new - mt)


class TorqueWatch:
    """Feed one sample per poll with update(); it returns a Trip the first time it trips."""

    def __init__(self, config=None):
        self.cfg = config or WatchConfig()
        self.reset()
        self.worst = {"rest": 0.0, "steady": 0.0, "transient": 0.0}
        self.counts = {"rest": 0, "steady": 0, "transient": 0}
        self.gaps = 0
        self._expect = None            # (until, {regime: limit}) while contact is expected

    def expect_contact(self, until, rest=400.0, steady=600.0, transient=1400.0):
        """Raise the limits until time `until` (same clock as update()). Used by a touch move, which
        has its own detector and must not be stopped by the watch for doing its job. The watch stays
        armed at the raised limits."""
        self._expect = (until, {"rest": rest, "steady": steady, "transient": transient})

    def limit_now(self, regime, t):
        if self._expect and t < self._expect[0]:
            return self._expect[1][regime]
        return self.cfg.limit(regime)

    def reset(self):
        self.hist = deque()            # (t, torques[6], joints[6])
        self.regime = None             # raw regime of the newest sample
        self.regime_since = None
        self.rest_since = None
        self.applied = "transient"     # which limit judged the newest sample
        self.armed = False             # True when a fine (rest or steady) check ran on the newest sample
        self.blind_reason = "no data yet"
        self.deviation = 0.0
        self.hits = 0
        self.trip = None

    # ------------------------------------------------------------- helpers

    def _window(self, t_from, t_to):
        return [s for s in self.hist if t_from <= s[0] <= t_to]

    def _mean(self, samples):
        n = len(samples)
        return [sum(s[1][k] for s in samples) / n for k in range(6)]

    def _speeds(self, t_from, t_to):
        w = self._window(t_from, t_to)
        if len(w) < 2 or w[-1][0] - w[0][0] < 1e-6:
            return None
        dt = w[-1][0] - w[0][0]
        return [(w[-1][2][k] - w[0][2][k]) / dt for k in range(6)]

    # -------------------------------------------------------------- update

    def update(self, t, torques, joints, moving=None):
        """`moving` is the controller's isMoving flag when known. It rises the instant a
        move is accepted, before the joints have visibly started, so it keeps the torque
        swing at the start of a commanded move from being judged as a push at rest."""
        cfg = self.cfg
        if self.hist and t - self.hist[-1][0] > cfg.max_gap_s:
            self.gaps += 1
            keep_trip = self.trip
            self.reset()
            self.trip = keep_trip
            self.blind_reason = "refilling history after a gap in the data"
        self.hist.append((t, list(torques), list(joints)))
        while self.hist and t - self.hist[0][0] > cfg.history_s:
            self.hist.popleft()

        w = cfg.speed_window_s
        v_new, v_old = self._speeds(t - w, t), self._speeds(t - 2 * w, t - w)
        if v_new is None or v_old is None or t - self.hist[0][0] < 2 * w:
            self.armed, self.deviation = False, 0.0
            return None
        vmax = max(abs(v) for v in v_new)
        dv = max(abs(a - b) for a, b in zip(v_new, v_old))
        if vmax < cfg.rest_speed and max(abs(v) for v in v_old) < cfg.rest_speed:
            regime = "rest"
        elif dv < 0.15 * max(vmax, 1.0) + 0.2:
            regime = "steady"
        else:
            regime = "transient"
        if moving and regime == "rest":
            regime = "transient"
        if regime != self.regime:
            self.regime, self.regime_since = regime, t
        if regime == "rest":
            self.rest_since = t if self.rest_since is None else self.rest_since
        else:
            self.rest_since = None
        settled = t - self.regime_since >= cfg.settle_s

        newest = self._window(t - cfg.newest_s, t)
        now = self._mean(newest)
        dev, joint, applied, armed, why = 0.0, 1, "transient", False, ""
        if regime == "rest" and t - self.rest_since >= cfg.rest_blind_s:
            ref = self._window(t - 1.5, t - 0.5)
            if len(ref) >= 5:
                base = self._mean(ref)
                devs = [abs(a - b) for a, b in zip(now, base)]
                dev, joint, applied, armed = max(devs), devs.index(max(devs)) + 1, "rest", True
        elif regime == "rest":
            why = f"settling after a stop ({cfg.rest_blind_s - (t - self.rest_since):.1f} s left)"
        if regime == "steady" and settled:
            fit = self._window(t - 0.6, t - 0.1)
            if len(fit) >= 8:
                ts = [s[0] for s in fit]
                tn = sum(s[0] for s in newest) / len(newest)
                # Judge only joints that kept turning one way, faster than a crawl, through the whole
                # window. A joint that is nearly still or reversing has its friction flip, and with
                # unsigned torque that looks like a force (seven false trips on lettering, 2026-11-13).
                dev, joint, applied, armed = 0.0, 1, "steady", True
                step = max(1, len(fit) // 10)
                for k in range(6):
                    vs = [(b[2][k] - a[2][k]) / max(b[0] - a[0], 1e-6) for a, b in zip(fit[::step], fit[step::step])]
                    vs.append(v_new[k])
                    slowest = min(abs(v) for v in vs)
                    if min(vs) * max(vs) <= 0 or slowest < cfg.steady_slow_speed:
                        continue
                    raw = abs(now[k] - _fit_predict(ts, [s[1][k] for s in fit], tn))
                    scaled = raw / cfg.steady_factor(slowest)       # compared with the full-speed limit
                    if scaled > dev:
                        dev, joint = scaled, k + 1
        if not armed:
            # coarse check only: newest raw sample against the average a little earlier
            ref = self._window(t - 0.5, t - 0.17)
            base = self._mean(ref) if len(ref) >= 3 else list(torques)
            devs = [abs(a - b) for a, b in zip(torques, base)]
            dev, joint, applied = max(devs), devs.index(max(devs)) + 1, "transient"
            why = why or ("speed is changing" if regime == "transient" else f"newly {regime}")
        self.applied, self.armed, self.deviation, self.blind_reason = applied, armed, dev, why
        self.counts[applied] += 1
        self.worst[applied] = max(self.worst[applied], dev)
        limit = self.limit_now(applied, t)
        self.hits = self.hits + 1 if dev > limit else 0
        if self.hits >= cfg.consecutive and self.trip is None:
            self.trip = Trip(t, applied, joint, dev, limit)
            return self.trip
        return None

    def summary(self):
        return " | ".join(f"{r}: worst {self.worst[r]:.0f} of {self.cfg.limit(r):.0f} ({self.counts[r]} samples)"
                          for r in ("rest", "steady", "transient"))


# ------------------------------------------------------------------- runner


class WatchNotRunning(Exception):
    pass


def require_watch(status_path, max_age_s=2.0, wall_clock=time.time):
    """Call before starting any motion. Raises unless the watch is alive, armed ("on")
    and connected. Returns the heartbeat dict (check `trips` against what you expect)."""
    try:
        st = json.loads(pathlib.Path(status_path).read_text())
    except (OSError, ValueError):
        raise WatchNotRunning("the torque watch has not written a heartbeat; start it first") from None
    age = wall_clock() - st.get("time", 0)
    if age > max_age_s:
        raise WatchNotRunning(f"the torque watch last reported {age:.1f} s ago (it may be reconnecting)")
    if st.get("mode") != "on":
        raise WatchNotRunning(f"the torque watch is in '{st.get('mode')}' mode, not armed")
    return st


class WatchRunner:
    """Polls the controller on ITS OWN connection and acts on trips.

    `connect` is a zero-argument function returning a fresh RobotClient; it is called
    again after any link error. mode "on" stops the arm on a trip; "monitor" only
    records how close each regime came, which is how the limits get set from real data.
    """
    NAMES = m.TORQUES + m.JOINTS + ["isMoving", "curAlarm", "curMode", "RemoteCmdLen"]

    def __init__(self, connect, clock, config=None, mode="on", status_path=None,
                 heartbeat_s=0.5, rearm_s=1.5, wall_clock=time.time):
        if mode not in ("on", "monitor"):
            raise ValueError("mode must be 'on' or 'monitor'")
        self.connect, self.clock, self.mode = connect, clock, mode
        self.watch = TorqueWatch(config)
        self.status_path = pathlib.Path(status_path) if status_path else None
        self.heartbeat_s, self.rearm_s, self.wall_clock = heartbeat_s, rearm_s, wall_clock
        self.client = None
        self.trips, self.drops, self.queue_clears = [], 0, 0
        self._last_beat = -1e9
        self._rearm_at = None
        self.on_trip = None            # optional callback(trip)

    def step(self):
        """One poll. Returns the Trip if this poll tripped, else None. Never raises on link errors."""
        try:
            if self.client is None:
                self.client = self.connect()
            v = self.client.query(self.NAMES, timeout=1.0)
        except (ProtocolError, OSError):
            self.drops += 1
            self._close()
            self.clock.sleep(0.5)       # heartbeat goes stale meanwhile: new moves are refused
            return None
        if v["curAlarm"] != "0" and v["RemoteCmdLen"] not in ("0", ""):
            # An alarm with moves still queued: they would run by themselves when it clears.
            try:
                self.client.clear_queue()
                self.queue_clears += 1
            except (ProtocolError, OSError):
                self.drops += 1
                self._close()
                return None
        t = self.clock.now()
        if self._rearm_at is not None:
            if t >= self._rearm_at:
                self.watch.reset()
                self._rearm_at = None
        torques = [float(v[a]) for a in m.TORQUES]
        joints = [float(v[a]) for a in m.JOINTS]
        # a move commanded OR still queued is never "rest"
        commanded = v["isMoving"] == "1" or v["RemoteCmdLen"] not in ("0", "")
        trip = self.watch.update(t, torques, joints, moving=commanded) if self._rearm_at is None else None
        if trip is not None:
            self.trips.append(trip)
            self._rearm_at = t + self.rearm_s
            if self.mode == "on":
                try:
                    self.client.stop()
                except (ProtocolError, OSError):
                    self.drops += 1
                    self._close()
            if self.on_trip:
                self.on_trip(trip)
        if self.status_path and t - self._last_beat >= self.heartbeat_s:
            self._last_beat = t
            self._beat(v)
        return trip

    def run(self, duration_s, period_s=0.003):
        end = self.clock.now() + duration_s
        while self.clock.now() < end:
            self.step()
            self.clock.sleep(period_s)

    def _beat(self, v):
        w = self.watch
        tmp = self.status_path.with_suffix(".tmp")
        tmp.write_text(json.dumps({
            "time": self.wall_clock(), "mode": self.mode, "trips": len(self.trips), "drops": self.drops,
            "limits": {"rest": w.cfg.rest, "steady": w.cfg.steady, "transient": w.cfg.transient},
            "regime": w.regime, "armed": w.armed, "blind": w.blind_reason, "gaps": w.gaps,
            "moving": v["isMoving"], "alarm": v["curAlarm"], "controller_mode": v["curMode"],
            "last_trip": str(self.trips[-1]) if self.trips else None}))
        tmp.replace(self.status_path)   # atomic: a reader never sees a half-written file

    def _close(self):
        if self.client is not None:
            try:
                self.client.transport.close()
            except OSError:
                pass
        self.client = None
