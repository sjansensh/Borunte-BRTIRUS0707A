"""Clocks. Everything that waits or timestamps takes a clock, so the whole stack can
run against the fake controller in simulated time (fast, repeatable tests)."""
import time


class SystemClock:
    def now(self):
        return time.monotonic()

    def sleep(self, seconds):
        if seconds > 0:
            time.sleep(seconds)


class ManualClock:
    """Simulated time: sleep() advances it instantly."""

    def __init__(self, start=0.0):
        self._t = float(start)

    def now(self):
        return self._t

    def sleep(self, seconds):
        if seconds > 0:
            self._t += seconds

    advance = sleep
