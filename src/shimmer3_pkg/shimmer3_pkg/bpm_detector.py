import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float32, Float32MultiArray
import collections
import time
import warnings
# heartpy's import-time "pkg_resources is deprecated" warning
warnings.filterwarnings('ignore', message='pkg_resources is deprecated')
import heartpy as hp
import numpy as np

# Attributes
SAMPLERATE = 50.032613 # Hz. This is determined from this Shimmer3 beforehand using hp.get_samplerate_mstimer(mstimer_data)
BPM_PUB_RATE = 10 # Hz. Doesn't need to be the full SAMPLERATE as BPM is only computed every peak.
UPPERLIMIT = 180  # Maximum plausible heart rate
LOWERLIMIT = 40   # below this the status line warns, it isn't filtered
# Share of the PPG's power (0.5-12 Hz) at heart-rate frequencies (0.7-3.5 Hz).
# Measured on this Shimmer, 10 s windows: earlobe clip worn 0.77-0.98, clip
# off 0.27-0.61, white noise 0.24. heartpy alone "finds" beats in noise.
PULSE_QUALITY_MIN = 0.7
# The clip reads ~0 mV for the first seconds after the stream starts (1-3 s
# measured), so the signal checks skip that long after a (re)start
PPG_WARMUP = 5.0 # s
STREAM_GAP = 2.0 # s without samples after which the stream counts as restarted

class BPMDetectorNode(Node):
    def __init__(self):
        super().__init__('bpm_detector_node')
        # Parameters
        self.declare_parameter('ppg_buffer_length', 500)
        self.declare_parameter('hrv_limit', 1)
        self.declare_parameter('status_period', 10.0) # s between PPG status lines in the log

        self.ppg_buffer_length = int(self.get_parameter('ppg_buffer_length').value)
        self.hrv_limit = int(self.get_parameter('hrv_limit').value)
        self.status_period = float(self.get_parameter('status_period').value)

        self.last_bpm = 0.0

        # Subscriptions``
        self.subscription = self.create_subscription(
            Float32,
            'biosensors/shimmer3_gsr/ppg',
            self.ppg_callback,
            10)

        # Publishers
        self.publisher_single = self.create_publisher(
            Float32,
            '/live_bpm',
            10)
        self.publisher_buffer = self.create_publisher(
            Float32MultiArray,
            '/bpm_buffer',
            10)

        # Buffers
        self.ppg_buffer = collections.deque(maxlen=500) # rolling buffer, deque is an optimized list with O(1) appending and popping
        self.bpm_buffer = collections.deque(maxlen=50) 

        # Timers
        timer_period = 1.0 / BPM_PUB_RATE
        self.timer = self.create_timer(timer_period, self.publish_bpm)
        self.status_timer = self.create_timer(self.status_period, self.log_status)

        # PPG status: counts over the current status window
        self.window_samples = [] # past the clip's warm-up, for the signal checks
        self.window_n = 0        # all samples, for the rate
        self.window_times = []  # arrival times of the first and latest sample
        self.stream_start = None # arrival time of the first sample after a (re)start
        self.last_arrival = None
        self.window_ok = 0      # heart rate computations that worked
        self.window_failed = 0  # ... and that didn't (no clear beats in the buffer)

    def ppg_callback(self, msg):
        self.ppg_buffer.append(msg.data)
        now = time.monotonic()
        if self.last_arrival is None or now - self.last_arrival > STREAM_GAP:
            self.stream_start = now
        self.last_arrival = now
        self.window_n += 1
        if now - self.stream_start >= PPG_WARMUP:
            self.window_samples.append(msg.data)
        self.window_times = [self.window_times[0], now] if self.window_times else [now]
        if len(self.ppg_buffer) >= self.ppg_buffer_length: self.compute_bpm() # wait until enough samples are collected

    def compute_bpm(self):
        ppg_data = np.array(self.ppg_buffer, dtype=float)
        try:
            # heartpy warns on every noisy buffer (numpy empty-slice, spline
            # fit); the status line reports signal quality instead
            with warnings.catch_warnings():
                warnings.simplefilter('ignore')
                wd, m = hp.process(ppg_data, SAMPLERATE) # wd: working data, m: measures
            bpm_list = self.get_hr(wd['peaklist']) # peak positions in samples
            bpm = bpm_list[-1] if bpm_list else 0.0
            self.bpm_buffer.append(bpm)
            self.window_ok += 1
            return bpm

        except Exception:
            # Runs on every sample, so failures are counted for the status
            # line, not logged one by one (that was 50 warnings a second)
            self.window_failed += 1

    def log_status(self):
        samples, n, times, ok, failed = (self.window_samples, self.window_n, self.window_times,
                                         self.window_ok, self.window_failed)
        self.window_samples, self.window_n, self.window_times, self.window_ok, self.window_failed = [], 0, [], 0, 0
        log = self.get_logger()
        if n < 2:
            if self.last_arrival is None: # shimmer3_node is still connecting
                log.info('PPG: waiting for shimmer3_node to start streaming')
            else:
                log.error(f'PPG: no samples in the last {self.status_period:.0f} s - is shimmer3_node streaming?')
            return
        # over the time samples actually arrived, not the whole window - the
        # stream starting or stopping mid-window isn't a low rate
        rate = (n - 1) / max(times[-1] - times[0], 1e-3)
        zeros = sum(1 for v in samples if v == 0.0) / len(samples) if samples else 0.0
        if zeros > 0.5:
            log.warning(f'PPG: {rate:.1f} Hz but reads 0 mV - clip unplugged, or not powered?')
        elif len(samples) >= 5 * SAMPLERATE and self.pulse_quality(samples) < PULSE_QUALITY_MIN:
            log.warning(f'PPG: {rate:.1f} Hz but no clear pulse in the signal - clip off, loose, or moving?')
        elif ok + failed == 0:
            log.info(f'PPG: {rate:.1f} Hz, collecting {self.ppg_buffer_length / SAMPLERATE:.0f} s '
                     f'of signal before the first heart rate')
        elif ok == 0 or self.last_bpm == 0:
            log.warning(f'PPG: {rate:.1f} Hz but no heartbeat found in the last {self.status_period:.0f} s '
                        f'- clip off, loose, or moving?')
        elif not LOWERLIMIT <= self.last_bpm <= UPPERLIMIT:
            log.warning(f'PPG: {rate:.1f} Hz, implausible heart rate {self.last_bpm:.0f} bpm - check the clip')
        elif failed > ok:
            log.warning(f'PPG: {rate:.1f} Hz, heart rate {self.last_bpm:.0f} bpm but the signal is noisy '
                        f'(no clear beats {failed / (ok + failed):.0%} of the time) - clip loose, or moving?')
        else:
            log.info(f'PPG OK: {rate:.1f} Hz, heart rate {self.last_bpm:.0f} bpm')

    def pulse_quality(self, samples):
        x = np.asarray(samples, dtype=float)
        x = (x - x.mean()) * np.hanning(len(x))
        f = np.fft.rfftfreq(len(x), 1 / SAMPLERATE)
        power = np.abs(np.fft.rfft(x)) ** 2
        total = power[(f >= 0.5) & (f <= 12)].sum()
        return power[(f >= 0.7) & (f <= 3.5)].sum() / total if total > 0 else 0.0

    def publish_bpm(self):
        msg = Float32()
        msg.data = self.last_bpm
        self.publisher_single.publish(msg)

        if len(self.bpm_buffer) >= 10:
            buffer_msg = Float32MultiArray()
            buffer_msg.data = list(self.bpm_buffer)
            self.publisher_buffer.publish(buffer_msg)
            # self.get_logger().info(f"Published BPM buffer: {len(msg.data)} samples")

    def get_hr(self, peaklist):
        rr_dist = [peaklist[idx] - peaklist[idx-1] for idx in range(1, len(peaklist))] # in samples
        rr_time = [rd / SAMPLERATE for rd in rr_dist]  # in seconds
        bpm_list = []
        for rd in rr_time:
            # FIXED 2026-11-25: was 1.0 / rd with peak times already in
            # seconds divided by SAMPLERATE again, i.e. SAMPLERATE/RR instead
            # of 60/RR - every /live_bpm read 50.03/60 = 0.834x the true rate.
            candidate = 60.0 / rd # beats per minute
            bpm_diff = candidate - self.last_bpm
            if self.last_bpm != 0 and abs(bpm_diff) > self.hrv_limit:
                # self.get_logger().info(f"bpm_diff: {bpm_diff}")
                candidate = self.last_bpm + self.sign(bpm_diff) * self.hrv_limit
            if candidate > UPPERLIMIT: 
                # self.get_logger().info(f"bpm value of '{candidate}' exceeds {UPPERLIMIT}")
                candidate = self.last_bpm
            
            self.last_bpm = candidate
            bpm_list.append(candidate)
        return bpm_list

    def sign(self, x):
        x = float(x)
        return (x > 0) - (x < 0)

def main(args=None):
    rclpy.init(args=args)
    node = BPMDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass # Ctrl+C: stop without a traceback
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()