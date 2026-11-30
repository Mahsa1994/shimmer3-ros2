import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float32
import collections
import math
import time
import numpy as np
from scipy import signal

# Attributes
SAMPLERATE = 50.032613 # Hz. Same Shimmer3 rate as bpm_detector.py
GSR_PUB_RATE = 10 # Hz. Skin conductance changes far slower than this; publishes every Nth raw sample
DECIMATE = round(SAMPLERATE / GSR_PUB_RATE)
ONSET_SLOPE_FRACTION = 0.2 # an SCR's rise starts where the slope first exceeds this fraction of its steepest slope
CONTACT_GLITCH = 0.5 # s: less time without valid contact per status window is not reported

class GSRDetectorNode(Node):
    """Turns shimmer3_node's raw GSR (skin resistance, kOhm) into skin
    conductance (uS), split into its slow tonic level (SCL) and fast phasic
    part, and detects skin conductance responses (SCRs).

    Publishes at GSR_PUB_RATE only while raw samples arrive, so a sensor
    dropout shows up as a gap here too instead of a repeated stale value.
    Outside the valid range (no skin contact, or shorted electrodes) it
    publishes 0. Logs one status line per status_period.
    The raw kOhm topic stays the ground truth: everything here can be
    recomputed offline from the bag.
    """
    def __init__(self):
        super().__init__('gsr_detector_node')
        # Parameters
        self.declare_parameter('lowpass_hz', 1.0)           # smoothing of the conductance signal
        self.declare_parameter('tonic_hz', 0.05)            # tonic = this low-pass of the smoothed signal
        self.declare_parameter('scr_min_amplitude', 0.02)   # uS, onset-to-peak rise that counts as an SCR
        self.declare_parameter('scr_max_rise_time', 5.0)    # s, the onset is searched this far back from a peak
        # The GSR+ measures 8 kOhm-4.7 MOhm = 125-0.2 uS (Shimmer GSR+ user guide, Table 3-1).
        # Skin is typically 1-21 uS (guide, 2.4); Shimmer's own sample data sits at 0.7-1.4 uS.
        self.declare_parameter('contact_min_us', 0.1)       # below this (above 10 MOhm) the electrodes aren't on skin
        self.declare_parameter('contact_max_us', 125.0)     # above this (below 8 kOhm, outside the GSR+'s range) they're shorted
        self.declare_parameter('status_period', 10.0)       # s between GSR status lines in the log

        self.lowpass_hz = float(self.get_parameter('lowpass_hz').value)
        self.tonic_hz = float(self.get_parameter('tonic_hz').value)
        self.scr_min_amplitude = float(self.get_parameter('scr_min_amplitude').value)
        self.scr_max_rise_time = float(self.get_parameter('scr_max_rise_time').value)
        self.contact_min_us = float(self.get_parameter('contact_min_us').value)
        self.contact_max_us = float(self.get_parameter('contact_max_us').value)
        self.status_period = float(self.get_parameter('status_period').value)

        # Subscriptions
        self.subscription = self.create_subscription(
            Float32,
            'biosensors/shimmer3_gsr/gsr',
            self.gsr_callback,
            10)

        # Publishers
        self.publisher_single = self.create_publisher(Float32, '/live_gsr', 10)     # skin conductance, uS
        self.publisher_tonic = self.create_publisher(Float32, '/gsr_tonic', 10)     # skin conductance level, uS
        self.publisher_phasic = self.create_publisher(Float32, '/gsr_phasic', 10)   # live_gsr - tonic, uS
        self.publisher_scr = self.create_publisher(Float32, '/gsr_scr', 10)         # one message per SCR: its amplitude, uS

        # Causal filters (second-order sections), state kept between samples
        self.sos_lowpass = signal.butter(2, self.lowpass_hz, fs=SAMPLERATE, output='sos')
        self.sos_tonic = signal.butter(2, self.tonic_hz, fs=SAMPLERATE, output='sos')
        self.zi_lowpass = None # None = (re)start the filters from the next sample
        self.zi_tonic = None

        # SCR detection: peaks of the smoothed signal. A peak only counts once
        # the signal has dropped back by more than the hysteresis, so noise
        # wiggles smaller than that are ignored.
        self.hysteresis = self.scr_min_amplitude / 4
        self.recent = collections.deque(maxlen=int(self.scr_max_rise_time * SAMPLERATE)) # onset candidates
        self.peak = None      # running max since the signal last turned upwards

        self.contact = None
        self.sample_index = 0

        # GSR status: counts over the current status window, logged as one
        # line - a loose electrode flips contact many times a second
        self.status_timer = self.create_timer(self.status_period, self.log_status)
        self.window_n = self.window_open = self.window_shorted = self.window_scrs = 0
        self.window_max_us = 0.0
        self.window_times = [] # arrival times of the first and latest sample
        self.streaming = False # any sample received yet
        self.last_smooth = 0.0

    def gsr_callback(self, msg):
        # shimmer3_node publishes resistance in kOhm. An open circuit (no skin
        # between the electrodes) comes out huge or even negative, i.e. ~0 uS;
        # touching electrodes read far below the sensor's 10 kOhm minimum.
        kohm = msg.data
        conductance = 1000.0 / kohm if kohm > 0 and math.isfinite(kohm) else 0.0

        self.window_n += 1
        self.streaming = True
        now = time.monotonic()
        self.window_times = [self.window_times[0], now] if self.window_times else [now]
        if conductance < self.contact_min_us:
            self.window_open += 1
        elif conductance > self.contact_max_us:
            self.window_shorted += 1
            self.window_max_us = max(self.window_max_us, conductance)

        # Not skin: publish 0 until it is again, and restart the filters then
        contact = self.contact_min_us <= conductance <= self.contact_max_us
        if contact != self.contact:
            self.contact = contact
            self.reset()

        if contact:
            smooth, tonic = self.filter(conductance)
            phasic = smooth - tonic
            self.detect_scr(smooth)
        else:
            smooth, tonic, phasic = 0.0, 0.0, 0.0
        self.last_smooth = smooth

        self.sample_index += 1
        if self.sample_index % DECIMATE == 0:
            self.publisher_single.publish(Float32(data=float(smooth)))
            self.publisher_tonic.publish(Float32(data=float(tonic)))
            self.publisher_phasic.publish(Float32(data=float(phasic)))

    def filter(self, conductance):
        if self.zi_lowpass is None: # start in steady state at the current value - no start-up transient
            self.zi_lowpass = signal.sosfilt_zi(self.sos_lowpass) * conductance
        smooth, self.zi_lowpass = signal.sosfilt(self.sos_lowpass, [conductance], zi=self.zi_lowpass)
        if self.zi_tonic is None:
            self.zi_tonic = signal.sosfilt_zi(self.sos_tonic) * smooth[0]
        tonic, self.zi_tonic = signal.sosfilt(self.sos_tonic, smooth, zi=self.zi_tonic)
        return smooth[0], tonic[0]

    def detect_scr(self, smooth):
        # An SCR is a peak of the smoothed signal that rose at least
        # scr_min_amplitude above its onset: where its steep rise began,
        # searched within scr_max_rise_time before the peak (and after the
        # previous SCR).
        # Tried and rejected, on a synthetic signal with known SCRs:
        # - detecting on the phasic signal: its high-pass reacts to every
        #   change in the drift of the level -> false SCRs;
        # - onset = the last turning point: on an upward-drifting level there
        #   is none shortly before the SCR -> real SCRs missed.
        # - onset = the lowest point in the window: on an upward drift that is
        #   the window's start, overestimating the SCR by the drift over it.
        # A drift alone has no peak, so it can't trigger this.
        if self.peak is None or smooth > self.peak:
            self.peak = smooth
            self.peak_onset = self.onset(smooth)
        elif smooth < self.peak - self.hysteresis: # the running max was a peak
            amplitude = self.peak - self.peak_onset
            if amplitude >= self.scr_min_amplitude:
                self.publisher_scr.publish(Float32(data=float(amplitude)))
                self.window_scrs += 1
                self.get_logger().debug(f'SCR {amplitude:.3f} uS')
                self.recent.clear()
            self.peak = None
        self.recent.append(smooth)

    def onset(self, peak):
        x = np.append(np.fromiter(self.recent, float), peak)
        slope = np.diff(x)
        if len(slope) == 0 or slope.max() <= 0:
            return x.min()
        steepest = np.argmax(slope)
        calm = np.nonzero(slope[:steepest] < ONSET_SLOPE_FRACTION * slope[steepest])[0]
        start = calm[-1] + 1 if len(calm) else 0
        return x[start:steepest + 1].min()

    def log_status(self):
        n, n_open, n_shorted = self.window_n, self.window_open, self.window_shorted
        scrs, max_us, period, times = self.window_scrs, self.window_max_us, self.status_period, self.window_times
        self.window_n = self.window_open = self.window_shorted = self.window_scrs = 0
        self.window_max_us = 0.0
        self.window_times = []
        log = self.get_logger()
        if n < 2:
            if not self.streaming: # shimmer3_node is still connecting
                log.info('GSR: waiting for shimmer3_node to start streaming')
            else:
                log.error(f'GSR: no samples in the last {period:.0f} s - is shimmer3_node streaming?')
            return
        # over the time samples actually arrived, not the whole window - the
        # stream starting or stopping mid-window isn't a low rate
        rate = (n - 1) / max(times[-1] - times[0], 1e-3)
        if n_open == n:
            log.warning(f'GSR: {rate:.1f} Hz but no skin contact (open circuit) - '
                        f'electrodes off, or their plug not fully in?')
        elif n_shorted == n:
            log.warning(f'GSR: {rate:.1f} Hz but the electrodes read as shorted ({max_us:.0f} uS) - '
                        f'pads touching each other, or wet?')
        elif (n_open + n_shorted) / SAMPLERATE >= CONTACT_GLITCH: # shorter is a glitch, not worth a warning
            problems = []
            if n_open:
                problems.append(f'no skin contact for {n_open / SAMPLERATE:.1f} s')
            if n_shorted:
                problems.append(f'shorted for {n_shorted / SAMPLERATE:.1f} s')
            log.warning(f'GSR: {rate:.1f} Hz, contact unstable: ' + ', '.join(problems) +
                        f' of the last {period:.0f} s - check the electrodes\' fit and plug')
        else:
            log.info(f'GSR OK: {rate:.1f} Hz, {self.last_smooth:.2f} uS, '
                     f'{scrs} SCR{"" if scrs == 1 else "s"} in the last {period:.0f} s')

    def reset(self):
        self.zi_lowpass = None
        self.zi_tonic = None
        self.recent.clear()
        self.peak = None

def main(args=None):
    rclpy.init(args=args)
    node = GSRDetectorNode()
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
