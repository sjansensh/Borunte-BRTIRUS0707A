"""RobotClient: the one place that knows how to talk to the controller.

Distilled from tools/borunte_*.py. It owns no policy about WHAT to move; it only
makes each protocol exchange correct and turns the controller's string values into
numbers. Higher layers (streaming, torque watch, pre-flight) build on it.
"""
from dataclasses import dataclass

from . import messages as m
from .transport import ProtocolError


class ControllerRefused(ProtocolError):
    """The controller answered, and the answer was not "ok"."""


class NotReady(Exception):
    """The controller is not in a state where queued instructions would run safely."""


@dataclass
class Status:
    mode: str
    alarm: int
    moving: bool
    queue: int
    joints: list
    world: list
    t: float = 0.0

    @property
    def running(self):
        return self.mode == m.MODE_RUNNING

    def describe(self):
        return (f"mode {self.mode} ({m.MODE_NAMES.get(self.mode, '?')}), {m.alarm_text(self.alarm)}, "
                f"{'moving' if self.moving else 'still'}, queue {self.queue}")


class RobotClient:
    def __init__(self, transport, clock):
        self.transport, self.clock = transport, clock
        self._pack = 0
        self.physical_speed_may_be_on = True     # unknown until we switch it ourselves

    def _next(self):
        self._pack = (self._pack + 1) % 1_000_000
        return self._pack

    # ------------------------------------------------------------------ queries

    def query(self, addrs, timeout=None):
        """Dict of address -> string value. `toolCoord` cannot be mixed with other addresses."""
        addrs = list(addrs)
        if "toolCoord" in addrs and len(addrs) > 1:
            raise ValueError("toolCoord answers with three values; query it on its own (tool_coord())")
        reply = self.transport.request(m.query_frame(addrs, self._next()), timeout)
        data = reply.get("queryData")
        if data is None or len(data) != len(addrs):
            raise ProtocolError(f"asked for {len(addrs)} values, got {data!r}")
        return dict(zip(addrs, data))

    def tool_coord(self):
        """(tool number, workbench number, collaborative desk number)."""
        reply = self.transport.request(m.query_frame(["toolCoord"], self._next()))
        data = reply.get("queryData")
        if data is None or len(data) != 3:
            raise ProtocolError(f"unexpected toolCoord reply {data!r}")
        return tuple(int(float(x)) for x in data)

    def status(self):
        v = self.query(m.STATE + m.JOINTS + m.WORLD)
        return Status(mode=str(v["curMode"]), alarm=int(float(v["curAlarm"])), moving=v["isMoving"] == "1",
                      queue=int(float(v["RemoteCmdLen"])), joints=[float(v[a]) for a in m.JOINTS],
                      world=[float(v[a]) for a in m.WORLD], t=self.clock.now())

    def version(self):
        return self.query(["version"])["version"]

    # ----------------------------------------------------------------- commands

    def command(self, name, *args):
        reply = self.transport.request(m.command_frame(name, *args, pack_id=self._next()))
        rep = reply.get("cmdReply") or []
        if "ok" not in rep[:2]:
            raise ControllerRefused(f"{name}: controller replied {rep!r}")
        return rep

    def add(self, instructions, clear=False):
        """Append instructions to the remote queue (they run only in mode 7)."""
        if not instructions:
            raise ValueError("nothing to add; use clear_queue() to empty the queue")
        reply = self.transport.request(m.add_rcc_frame(instructions, self._next(), clear))
        rep = reply.get("cmdReply") or []
        if not rep or rep[-1] != "ok":
            raise ControllerRefused(f"AddRCC: controller replied {rep!r}")
        for inst in instructions:
            if inst.get("action") == "51":
                self.physical_speed_may_be_on = inst.get("isUse") == "1"

    def clear_queue(self):
        """Empty the remote queue. The piece already executing keeps going, and queued
        "physical speed off" instructions are lost with everything else. The controller
        answers this frame without a cmdReply; that is normal."""
        self.transport.request(m.add_rcc_frame([], self._next(), clear=True))

    def stop(self):
        """Stop the arm now: actionStop, then empty the queue. (clearAlarm from the PC is refused
        in its no-argument form, so alarms are still cleared with STOP on the pendant.)

        Details: Afterwards the program is
        stopped (mode 2) and somebody has to press START. If an alarm is active the
        controller answers "ok" but stays in mode 7 with the alarm set; only the pendant's
        STOP clears that."""
        try:
            self.command("actionStop")
        finally:
            self.clear_queue()

    def restart(self):
        """Start the program again after a stop (startButton, verified 2026-11-13).

        The controller KEEPS whatever was queued when it stopped, and START runs it. So this
        empties the queue first and checks it is empty; a half-finished path must be re-planned
        from where the arm is, never resumed blind. Refuses while an alarm is active: only STOP
        on the pendant clears one (clearAlarm from the PC is untested)."""
        st = self.status()
        if st.alarm:
            raise NotReady(f"{m.alarm_text(st.alarm)} is active; clear it with STOP on the pendant")
        if st.running:
            return st
        self.clear_queue()
        st = self.status()
        if st.queue or st.moving:
            raise NotReady(f"queue still holds {st.queue} instructions after a clear; not restarting")
        self.command("startButton")
        st = self.status()
        if not st.running:
            raise NotReady(f"startButton was accepted but the controller is in mode {st.mode}, not 7 "
                           "(key not at AUTO, or the pcremote program is not loaded)")
        return st

    # -------------------------------------------------------------------- waits

    def require_ready(self):
        st = self.status()
        if not st.running:
            raise NotReady(f"controller is in mode {st.mode} ({m.MODE_NAMES.get(st.mode, '?')}); the "
                           "remote queue only runs in mode 7: load the pcremote program, key to AUTO, press START")
        if st.alarm:
            raise NotReady(f"{m.alarm_text(st.alarm)} is active; clear it with STOP on the pendant")
        if st.moving or st.queue:
            raise NotReady(f"arm is {'moving' if st.moving else 'still'} with {st.queue} instructions queued")
        return st

    def wait_idle(self, timeout, on_status=None, start_timeout=3.0, poll=0.01):
        """Wait until queued motion has started and finished. Returns the final Status.
        Raises NotReady on an alarm, a mode change, or if nothing started moving."""
        t0 = self.clock.now()
        started = False
        while True:
            st = self.status()
            if on_status:
                on_status(st)
            if st.alarm:
                # When an alarm clears, the controller runs whatever is still queued, by itself
                # (seen after alarm 221). So the queue is emptied the moment an alarm appears.
                self.clear_queue()
                raise NotReady(f"{m.alarm_text(st.alarm)} during the move; queue emptied")
            if not st.running:
                raise NotReady(f"controller left mode 7 (now {st.mode}) during the move")
            started = started or st.moving
            if started and not st.moving and st.queue == 0:
                return st
            el = self.clock.now() - t0
            if not started and st.queue == 0 and el > 0.2:
                return st                               # the move was too short to be seen moving
            if not started and el > start_timeout:
                raise NotReady("instructions were queued but the arm never started moving")
            if el > timeout:
                raise NotReady(f"move not finished after {timeout:.0f} s")
            self.clock.sleep(poll)
