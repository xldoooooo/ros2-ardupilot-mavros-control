"""Clock bridge from native SITL ticks to acquisition times in ROS system time."""

from collections import deque
from statistics import median


class SampleClock:
    """Track phase over bursts of FDM arrivals, preserving actual source intervals."""

    def __init__(self):
        self.pairs = deque()
        self.phase = None
        self.last_sim = None
        self.last_update = 0.0
        self.speed = 1.0

    def observe(self, sim_time, arrival_ns):
        """Return Unix ns or None during initial fit and on duplicate/out-of-order data."""
        if self.last_sim is not None and sim_time <= self.last_sim:
            return None
        dt = sim_time - self.last_sim if self.last_sim is not None else 0.0
        self.last_sim = sim_time
        ticks_ns = round(sim_time * 1e9)
        self.pairs.append((sim_time, arrival_ns - ticks_ns))
        # SITL deliberately batches physics ticks between wall-clock sleeps.
        while self.pairs[0][0] < sim_time - 0.5:
            self.pairs.popleft()
        if self.phase is None and sim_time - self.pairs[0][0] < 0.15:
            return None
        if self.phase is None or sim_time - self.last_update >= 0.05:
            self.target = int(median(offset for _, offset in self.pairs))
            if self.phase is None:
                self.phase = self.target
            span = sim_time - self.pairs[0][0]
            if span > 0:
                elapsed = span + (self.pairs[-1][1] - self.pairs[0][1]) * 1e-9
                if elapsed > 0:
                    self.speed = span / elapsed
            self.last_update = sim_time
        # Slew the phase rather than step the sample clock when the fit is updated.
        bound = round(dt * 1e9 / 10)
        self.phase += max(-bound, min(bound, self.target - self.phase))
        return ticks_ns + self.phase
