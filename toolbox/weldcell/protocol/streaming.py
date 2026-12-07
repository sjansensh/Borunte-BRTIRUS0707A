"""Feed a path to the controller a few pieces ahead of the arm.

The controller blends into pieces that are appended while it is moving (measured
2026-11-13), so a long path does not have to be queued whole. Keeping only a short
look-ahead is what makes mid-path correction possible: the piece being executed
cannot be changed, anything not yet sent can.

A "piece" is one motion instruction plus any set-up instructions that must run just
before it (a speed change, an output). Pieces are sent whole, never split.

Trade-off set by `lookahead` (pieces queued beyond the one executing):
    1   fastest correction (one piece of delay); the arm stops if the PC is late once
    3+  tolerant of a slow poll; corrections arrive that many pieces later
With 1.5 mm pieces at 5 mm/s a piece lasts 0.3 s and a status poll takes about 20 ms,
so 1 is workable; weaving at several pieces per second wants 2 or 3.

THROUGHPUT CAP (measured 2026-11-13): the controller gets through only about 7 motion
instructions a second (about 0.15 s each) however fast it is asked to go. A path cut
into pieces shorter than speed x 0.15 s runs slower than asked: a 100 mm circle in 72
pieces topped out at 33 mm/s. Size pieces to the speed (paths do this), or use the
controller's arc instruction once it has been tried.

If the PC stalls or the link dies, the arm runs out of queued pieces and stops at the
end of the last one. That is the fail-safe direction for motion, but NOT for the arc:
a welding output left on would keep burning in one spot. Arc outputs therefore must
not depend on the PC staying alive (see DESIGN.md, safety).
"""
from dataclasses import dataclass, field

from . import messages as m
from .client import NotReady
from .transport import ProtocolError


@dataclass
class Piece:
    instructions: list
    label: str = ""

    @property
    def motion(self):
        return next((i for i in self.instructions if m.is_motion(i)), None)


def group_pieces(instructions, labels=None):
    """Split a flat instruction list into pieces, each ending with a motion.
    Trailing non-motion instructions (e.g. "physical speed off") form a last piece."""
    pieces, cur = [], []
    for inst in instructions:
        cur.append(inst)
        if m.is_motion(inst):
            pieces.append(Piece(cur))
            cur = []
    if cur:
        pieces.append(Piece(cur))
    if labels:
        for p, lab in zip(pieces, labels):
            p.label = lab
    return pieces


@dataclass
class StreamResult:
    ok: bool
    reason: str
    pieces_sent: int
    pieces_total: int
    starved: int = 0              # times the arm ran dry and stopped while pieces were still unsent
    elapsed: float = 0.0
    physical_speed_left_on: bool = False
    final: object = None
    samples: list = field(default_factory=list)


class PathStreamer:
    def __init__(self, client, clock, lookahead=1, poll=0.01, keep_samples=False):
        if lookahead < 1:
            raise ValueError("lookahead must be at least 1 piece")
        self.client, self.clock = client, clock
        self.lookahead, self.poll, self.keep_samples = lookahead, poll, keep_samples
        self._abort = None

    def abort(self, reason="aborted by caller"):
        """May be called from another thread or from a callback."""
        self._abort = reason

    def run(self, pieces, corrector=None, on_status=None, timeout=600.0, check_ready=True):
        """Stream `pieces`. `corrector(index, piece, status)` may return a replacement
        Piece for one that has not been sent yet (seam-tracking offsets go here).
        `on_status(status, executing_index)` is called on every poll."""
        self._abort = None
        c = self.client
        if check_ready:
            c.require_ready()
        n = len(pieces)
        res = StreamResult(False, "", 0, n)
        ends = []                      # cumulative instruction count after each sent piece
        sent_instructions = 0
        t0 = self.clock.now()
        started = False
        st = None

        def send(i, first):
            nonlocal sent_instructions
            piece = pieces[i]
            if corrector is not None:
                piece = corrector(i, piece, st) or piece
            c.add(piece.instructions, clear=first)
            sent_instructions += len(piece.instructions)
            ends.append(sent_instructions)
            res.pieces_sent = i + 1

        def fail(reason, stop_arm):
            res.reason = reason
            res.elapsed = self.clock.now() - t0
            try:
                c.stop() if stop_arm else c.clear_queue()
            except ProtocolError:
                res.reason += " (and the stop could not be confirmed: link down)"
            res.physical_speed_left_on = c.physical_speed_may_be_on
            return res

        try:
            for i in range(min(self.lookahead + 1, n)):
                send(i, first=(i == 0))
            while True:
                st = c.status()
                if self.keep_samples:
                    res.samples.append(st)
                done = sent_instructions - st.queue                 # instructions finished so far
                executing = next((k for k, e in enumerate(ends) if e > done), len(ends))
                if on_status:
                    on_status(st, executing)
                if self._abort:
                    return fail(self._abort, stop_arm=True)
                if st.alarm:
                    return fail(f"{m.alarm_text(st.alarm)}; press STOP on the pendant to clear it", stop_arm=False)
                if not st.running:
                    return fail(f"controller left mode 7 (now mode {st.mode})", stop_arm=False)
                started = started or st.moving
                queued_pieces = len(ends) - executing               # includes the one executing
                if res.pieces_sent < n:
                    if started and not st.moving and st.queue == 0:
                        res.starved += 1                            # ran dry: the arm stopped mid-path
                    while res.pieces_sent < n and queued_pieces <= self.lookahead:
                        send(res.pieces_sent, first=False)
                        queued_pieces += 1
                elif not st.moving and st.queue == 0:
                    res.ok, res.reason, res.final = True, "finished", st
                    res.elapsed = self.clock.now() - t0
                    res.physical_speed_left_on = c.physical_speed_may_be_on
                    return res
                if self.clock.now() - t0 > timeout:
                    return fail(f"timeout after {timeout:.0f} s", stop_arm=True)
                self.clock.sleep(self.poll)
        except NotReady as e:
            return fail(str(e), stop_arm=False)
        except ProtocolError as e:
            # Link trouble: nothing more can be sent, so the arm will run out of pieces and stop.
            res.reason = f"link lost: {e}; the arm stops at the end of the last piece it was given"
            res.elapsed = self.clock.now() - t0
            res.physical_speed_left_on = True
            return res
