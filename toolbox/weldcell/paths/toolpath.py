"""Controller-neutral description of a job: where the tool tip goes and what the
process does on the way. Path generators produce a ToolPath; the post-processor
(post/borunte.py) turns it into controller instructions; the pre-flight checks it.

Keeping this layer free of anything Borunte-specific is what lets the same hole or
weld be previewed, checked against the kinematic model, run on the fake controller,
and later re-posted for a different controller or for the controller's own program
file format.
"""
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Move:
    p: np.ndarray               # tool tip (wire tip / plasma arc point), world mm
    axis: np.ndarray            # unit vector out of the nozzle, toward the work
    speed: float                # mm/s of the tool tip through the world
    smooth: int = 9             # junction at the END of this move: 0 exact stop .. 9 pass through
    rapid: bool = False         # air move, process off
    ext: float = None           # part rotator angle (degrees) at the end of this move, if any
    t: float = None             # seconds since the process started, at the end of this move
    tag: str = ""
    via: np.ndarray = None      # if set, this move is a circular ARC from the previous point through
                                # `via` to `p` (the controller's arc instruction); keep each under 180 deg


@dataclass
class Signal:
    name: str                   # logical name ("arc", "plasma", "gas"); the cell config maps it to an output
    on: bool


@dataclass
class Wait:
    seconds: float = 0.0        # pure delay, or the time limit when waiting for an input
    signal: str = None          # logical input name ("arc_ok", "plasma_ok"); None = just a delay


@dataclass
class Check:
    """Something the PC must confirm before going on (not sent to the controller):
    preheat reached, interpass temperature below the limit, consumable life left."""
    name: str
    low: float = None
    high: float = None
    unit: str = ""


@dataclass
class ToolPath:
    steps: list = field(default_factory=list)
    meta: dict = field(default_factory=dict)

    def moves(self):
        return [s for s in self.steps if isinstance(s, Move)]

    def points(self):
        return np.array([m.p for m in self.moves()])

    def process_length(self):
        """Length travelled with the process on (between Signal on and Signal off)."""
        on, last, total = False, None, 0.0
        for s in self.steps:
            if isinstance(s, Signal):
                on = s.on
            elif isinstance(s, Move):
                if on and last is not None:
                    total += float(np.linalg.norm(s.p - last))
                last = s.p
        return total

    def extend(self, other):
        self.steps.extend(other.steps)
        return self
