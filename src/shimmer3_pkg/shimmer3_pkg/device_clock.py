"""Map the Shimmer3's own sample clock onto the ROS clock (no ROS dependencies)."""
from collections import deque

TICKS_PER_SECOND = 32768  # the Shimmer3's timestamp clock
WRAP = 1 << 24            # its timestamps are 3 bytes: they wrap every 512 s


class DeviceClock:
    """
    Turns each sample's 3-byte Shimmer timestamp into
      * device time: seconds on the sensor's own clock, unwrapped, so the
        spacing between samples is exact and lost samples show as gaps, and
      * capture time: when the sample was taken, on the ROS clock.

    Bluetooth delivers samples late by a varying amount (they travel in
    batches), so the arrival time alone is jittery. Here capture time is
    device time + offset, where offset is the smallest (arrival - device
    time) of the last `window` seconds: the samples that got through
    fastest. That removes the jitter and follows any drift between the two
    clocks (about 1 ms per 20 s for a 50 ppm crystal). What it cannot remove
    is the fixed part of the delay that even the fastest samples have, so
    capture times are late by that constant (a few ms; the same for the
    whole session). During the first `window` seconds the estimate is still
    settling: stamps of the first samples can be a little later than the
    true capture time.

    A sample whose timestamp doesn't follow the previous one by a whole
    number of sample periods (at most `max_steps`) is held as unconfirmed: if
    the next sample follows the last good one, it was a damaged packet and
    the timeline is unaffected (its own times are then meaningless); if the
    next sample follows it, the stream really jumped (a long dropout), and
    the time elapsed on the ROS clock decides how many 512 s wraps passed.
    """

    def __init__(self, ticks_per_sample, window=10.0, max_steps=500, tolerance=2):
        self.ticks_per_sample = ticks_per_sample
        self.window_ns = int(window * 1e9)
        self.max_steps = max_steps
        self.tolerance = tolerance
        self.reset()

    def reset(self):
        """Forget everything (e.g. after a reconnect)."""
        self._raw = None         # last good sample: raw timestamp, unwrapped ticks, arrival
        self._ticks = 0
        self._arrival = 0
        self._pending = None     # unconfirmed sample: (raw, ticks, arrival)
        self._mins = deque()     # (device_ns, arrival_ns - device_ns), offsets increasing front to back
        self.jumps = 0           # confirmed jumps of the device clock
        self.outliers = 0        # samples whose timestamp fit neither neighbour

    def _follows(self, prev_raw, raw):
        ticks = (raw - prev_raw) % WRAP
        n = round(ticks / self.ticks_per_sample)
        return 1 <= n <= self.max_steps and abs(ticks - n * self.ticks_per_sample) <= self.tolerance

    def update(self, raw, arrival_ns):
        """
        Register one sample: its 3-byte device timestamp and the ROS time
        (ns) its bytes arrived. Returns (device_time_s, capture_ns).
        """
        good = True
        if self._raw is None:
            ticks = raw
        elif self._follows(self._raw, raw):
            ticks = self._ticks + (raw - self._raw) % WRAP
            if self._pending is not None:
                self.outliers += 1
                self._pending = None
        elif self._pending is not None and self._follows(self._pending[0], raw):
            # the unconfirmed sample was a real jump: continue from it
            p_raw, p_ticks = self._pending
            ticks = p_ticks + (raw - p_raw) % WRAP
            self._pending = None
            self.jumps += 1
            # offset still valid unless the device clock itself was reset
            if self._mins and abs((arrival_ns - ticks * 1_000_000_000 // TICKS_PER_SECOND)
                                  - self._mins[0][1]) > 500_000_000:
                self._mins.clear()
        else:
            # doesn't follow: hold it until the next sample says what it was
            if self._pending is not None:
                self.outliers += 1
            # if it is a real jump, the ROS time elapsed since the last good
            # sample says how many 512 s wraps it spans
            step = (raw - self._raw) % WRAP
            elapsed = (arrival_ns - self._arrival) * TICKS_PER_SECOND / 1e9
            ticks = self._ticks + step + max(0, round((elapsed - step) / WRAP)) * WRAP
            self._pending = (raw, ticks)
            good = False
        device_ns = ticks * 1_000_000_000 // TICKS_PER_SECOND
        if good:
            self._raw, self._ticks, self._arrival = raw, ticks, arrival_ns
            # sliding-window minimum of the offset (monotonic deque)
            offset = arrival_ns - device_ns
            while self._mins and self._mins[-1][1] >= offset:
                self._mins.pop()
            self._mins.append((device_ns, offset))
            while self._mins[0][0] < device_ns - self.window_ns:
                self._mins.popleft()
        offset = self._mins[0][1] if self._mins else arrival_ns - device_ns
        return ticks / TICKS_PER_SECOND, device_ns + offset
