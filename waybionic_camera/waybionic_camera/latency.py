"""Frame rate and delay over a sliding window (pure logic, no ROS)."""

from collections import deque
import math

# Frames received at most this far in the future are just the order two clock reads came in.
CLOCK_STEP_S = 1.0


class FrameStats:
    """Keep the frames of the last few seconds: when each was captured and received."""

    def __init__(self, window_s=5.0):
        self.window = window_s
        self.frames = deque()
        self.total = 0

    def restart_after_clock_step(self, now_s):
        """Forget frames received in the future: the clock was set back since."""
        if self.frames and now_s < self.frames[-1][1] - CLOCK_STEP_S:
            self.frames.clear()

    def add(self, captured_s, received_s):
        self.restart_after_clock_step(received_s)
        self.frames.append((captured_s, received_s))
        self.total += 1
        while self.frames and received_s - self.frames[0][1] > self.window:
            self.frames.popleft()

    def summary(self, now_s):
        """
        Return fps, delay in ms (mean, min, max and jitter) and ms since the last frame.

        Return None without frames.
        """
        self.restart_after_clock_step(now_s)
        while self.frames and now_s - self.frames[0][1] > self.window:
            self.frames.popleft()
        if not self.frames:
            return None
        delays = [1000.0 * (received - captured) for captured, received in self.frames]
        mean = sum(delays) / len(delays)
        # The span runs to now, so the rate falls as soon as the frames stop.
        span = now_s - self.frames[0][1]
        return {
            'fps': (len(self.frames) - 1) / span if span > 0 else 0.0,
            'mean_ms': mean,
            'min_ms': min(delays),
            'max_ms': max(delays),
            # Jitter is how much the delay varies from frame to frame.
            'jitter_ms': math.sqrt(sum((delay - mean) ** 2 for delay in delays) / len(delays)),
            'since_last_ms': 1000.0 * (now_s - self.frames[-1][1]),
        }
