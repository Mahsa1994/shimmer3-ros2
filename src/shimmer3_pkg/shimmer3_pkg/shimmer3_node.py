import struct, serial
import rclpy
import rclpy.logging
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
import subprocess
from collections import deque
from std_msgs.msg import Float32, Float32MultiArray
from sensor_msgs.msg import JointState
import time
from shimmer3_pkg.device_clock import DeviceClock

FRAMESIZE = 8 # 1byte packet type + 3byte timestamp + 2 byte PPG(Int A13) + 2 byte GSR
TICKS_PER_SAMPLE = int(32768 / 50) # the Shimmer's 32768 Hz clock at the 50 Hz sampling rate set below: exactly 655 per packet
ACK_TIMEOUT = 3.0 # s
TICK_TOLERANCE = 2 # device clock ticks a real packet's timestamp step may be off a whole number of samples
MAX_STEP = 10 * 50 # samples: a longer jump in the device clock isn't counted as lost samples (the gap is reported instead)
# ADDED 2026-12-22: biosensors/shimmer3_gsr/stamped carries every sample with
# its time. sensor_msgs/JointState is used only as a standard "header + named
# values" container, so recording needs no custom message package:
#   header.stamp  capture time of the sample on the ROS clock (from the
#                 sensor's own clock, see device_clock.py)
#   name          STAMPED_NAMES, position the matching values
STAMPED_NAMES = ['gsr_kohm', 'ppg_mv', 'device_time_s']
STAMPED_FRAME = 'shimmer3_gsr'

class ros2_shimmer3(Node):
    def __init__(self):
        super().__init__('shimmer3_node')
        # Enable parameters
        self.declare_parameter('Sensor_Enable', True) # Enable to publish sensor data (true)
        self.declare_parameter('Chunk_Enable', True) # Enable to publish chunk data (true)
        self.declare_parameter('Chunk_Length', 128) # Define the length of the chunk data
        self.declare_parameter('MAC_Addr', "74:D5:C6:52:65:C2") # Should be changed into your device name
        self.declare_parameter('Channel_Number', "6")
        self.declare_parameter('Device_Name', "/dev/rfcomm0")
        self.declare_parameter('status_period', 10.0) # s between stream status lines in the log

        self.Parm_Sensor_Enable = self.get_parameter('Sensor_Enable').value
        self.Parm_Chunk_Enable = self.get_parameter('Chunk_Enable').value
        self.Parm_Chunk_Length = self.get_parameter('Chunk_Length').value
        self.Parm_MAC_Addr = self.get_parameter('MAC_Addr').value
        self.Parm_Channel_Number = self.get_parameter('Channel_Number').value
        self.Parm_Device_Name = self.get_parameter('Device_Name').value
        self.status_period = float(self.get_parameter('status_period').value)

        # Publishers
        if self.Parm_Sensor_Enable:
            self.pub_shimmer3_gsr_data = self.create_publisher(Float32, "biosensors/shimmer3_gsr/gsr", 10)
            self.pub_shimmer3_ppg_data = self.create_publisher(Float32, "biosensors/shimmer3_gsr/ppg", 10)
            self.pub_shimmer3_stamped = self.create_publisher(JointState, "biosensors/shimmer3_gsr/stamped", 10)

        if self.Parm_Chunk_Enable:
            self.pub_shimmer3_gsr_chunk_data = self.create_publisher(Float32MultiArray, "biosensors/shimmer3_gsr/gsr_chunk", 10)
            self.pub_shimmer3_ppg_chunk_data = self.create_publisher(Float32MultiArray, "biosensors/shimmer3_gsr/ppg_chunk", 10)

        # Attribute Initializations
        self.ser = None
        self.buffer = bytearray() # received bytes not yet consumed as packets
        self.last_timestamp = None
        self.sync_errors = 0
        self.data_index = 0
        self.gsr_chunk_data = []
        self.ppg_chunk_data = []
        self.clock = DeviceClock(TICKS_PER_SAMPLE, max_steps=MAX_STEP, tolerance=TICK_TOLERANCE) # sensor clock -> ROS clock
        self.read_times = deque() # (bytes read in total after a read, ROS time of that read, ns)
        self.bytes_read = 0
        self.bytes_consumed = 0 # bytes removed from the front of self.buffer in total

    def connect(self):
        """Bind rfcomm, open the port and configure the Shimmer, retrying
        until it works. Returns False only if ROS shuts down first."""
        self.get_logger().info(f"Connecting to Shimmer {self.Parm_MAC_Addr} "
                               f"(channel {self.Parm_Channel_Number}, {self.Parm_Device_Name})...")
        attempt, last_reason = 0, None
        while rclpy.ok():
            attempt += 1
            rfcomm_errors = self.bind_rfcomm()
            try:
                self.ser = serial.Serial(self.Parm_Device_Name, 115200, timeout=1) # open port
                self.configure()
                self.reset_stream()
                self.get_logger().info("Connected. Streaming GSR + PPG at 50 Hz.")
                return True
            except (serial.SerialException, OSError, TimeoutError) as e:
                # rfcomm's own complaint (e.g. "Device or resource busy": another
                # program holds the connection) is usually the real reason
                reason = f"{e}" + (f" (rfcomm: {rfcomm_errors})" if rfcomm_errors else "")
                # Retries run every ~1 s: log a reason once, then a reminder
                # every 10 attempts while it stays the same
                if reason != last_reason:
                    self.get_logger().warning(f"Connection attempt {attempt} failed: {reason} - retrying")
                elif attempt % 10 == 0:
                    self.get_logger().warning(f"Still not connected after {attempt} attempts (same reason) - retrying")
                last_reason = reason
                # FIXED 2026-11-30: the port was only closed when opening it
                # raised; a port that opened but sent no data stayed open, so
                # this node itself kept the link busy for every later retry.
                self.close_port()
                time.sleep(1)
        return False

    def reset_stream(self):
        """Start packet parsing and the clock mapping afresh (new connection)."""
        self.buffer = bytearray()
        self.last_timestamp = None
        self.read_times.clear()
        self.bytes_read = self.bytes_consumed = 0
        self.clock.reset()

    def bind_rfcomm(self):
        """(Re)bind /dev/rfcomm0 to the Shimmer. Returns rfcomm's error output,
        if any - only reported when the connection attempt then fails, since
        e.g. "Address already in use" is harmless when the host bound it."""
        errors = []
        for cmd in (["rfcomm", "release", "0"],
                    ["rfcomm", "bind", "0", self.Parm_MAC_Addr, str(self.Parm_Channel_Number)],
                    ["chmod", "a+rw", self.Parm_Device_Name]): # let (a)ll users (r)ead or (w)rite to device
            # -n: fail instead of waiting for a password nobody will type
            result = subprocess.run(["sudo", "-n"] + cmd, capture_output=True, text=True)
            if result.returncode != 0 and result.stderr.strip():
                error = result.stderr.strip().splitlines()[-1]
                if error not in errors:
                    errors.append(error)
        return "; ".join(errors)

    def configure(self):
        # Is the sensor there at all? Starting a stream must produce data.
        self.ser.write(b'\x07')
        time.sleep(2)
        if not self.ser.read(100):
            raise TimeoutError("no data from the sensor (switched off, out of range, or connected elsewhere?)")
        # Stop that stream before configuring, so the acks below can't be
        # confused with 0xFF bytes inside data packets. Over a slow link its
        # packets keep arriving for a while: wait until the port is quiet.
        self.ser.write(b'\x20')
        deadline = time.monotonic() + 5
        while self.ser.read(4096) and time.monotonic() < deadline: # each read waits up to 1 s
            pass
        self.ser.reset_input_buffer()

        # send the set sensors command
        self.ser.write(struct.pack('BBBB', 0x08 , 0x04, 0x01, 0x00))  #GSR and PPG
        self.wait_for_ack("set sensors")

        # Enable the internal expansion board power (powers the PPG clip)
        self.ser.write(struct.pack('BB', 0x5E, 0x01))
        self.wait_for_ack("expansion board power")

        # send the set sampling rate command
        # self.sample_freq = 32768 / clock_wait = X Hz
        self.sample_freq = 50
        clock_wait = (2 << 14) / self.sample_freq
        self.ser.write(struct.pack('<BH', 0x05, int(clock_wait)))
        self.wait_for_ack("sampling rate")

        # send start streaming command
        self.ser.write(struct.pack('B', 0x07))
        self.wait_for_ack("start streaming")

    def stream(self):
        """Read packets and publish them until ROS shuts down, logging one
        stream status line every status_period."""
        window_start = last_packet = time.monotonic()
        n_samples = n_lost = 0
        max_gap = 0.0
        n_sync_errors_start = self.sync_errors

        while rclpy.ok() and self.Parm_Sensor_Enable:
            packet = self.read_packet()
            if packet is not None:
                n_steps, shimmer_raw_GSR, Shimmer_raw_PPG, timestamp, arrival_ns = packet
                n_lost += n_steps - 1 # device clock: a step of 2+ samples = lost samples
                device_time, capture_ns = self.clock.update(timestamp, arrival_ns)
                n_samples += 1
                now = time.monotonic()
                max_gap, last_packet = max(max_gap, now - last_packet), now
                if not rclpy.ok():
                    break
                self.publish(shimmer_raw_GSR, Shimmer_raw_PPG, device_time, capture_ns)

            now = time.monotonic()
            if now - window_start >= self.status_period:
                max_gap = max(max_gap, now - last_packet) # a pause still going on
                self.log_status(n_samples, n_lost, self.sync_errors - n_sync_errors_start, max_gap, now - window_start)
                window_start, n_samples, n_lost, n_sync_errors_start = now, 0, 0, self.sync_errors
                max_gap, last_packet = 0.0, now # the next window counts only its own share of a pause

    def log_status(self, n_samples, n_lost, n_sync_errors, max_gap, period):
        if n_samples == 0:
            self.get_logger().error(f"Stream: no data from the sensor for {period:.0f} s - "
                                    f"switched off, out of range, or battery empty?")
            return
        rate = n_samples / period
        problems = []
        if max_gap > 1.0: # packets normally arrive every 20 ms, in small Bluetooth bursts
            problems.append(f"no data for {max_gap:.1f} s")
        if n_lost:
            problems.append(f"{n_lost} sample{'s' if n_lost > 1 else ''} lost (weak Bluetooth link?)")
        if n_sync_errors:
            problems.append(f"{n_sync_errors} byte{'s' if n_sync_errors > 1 else ''} skipped to resynchronise the stream")
        if problems:
            self.get_logger().warning(f"Stream: {rate:.1f} Hz, " + ", ".join(problems) + f" in the last {period:.0f} s")
        else:
            self.get_logger().info(f"Stream OK: {rate:.1f} Hz, no samples lost")

    def publish(self, shimmer_raw_GSR, Shimmer_raw_PPG, device_time, capture_ns):
        self.pub_shimmer3_gsr_data.publish(Float32(data = shimmer_raw_GSR))
        self.pub_shimmer3_ppg_data.publish(Float32(data = Shimmer_raw_PPG))

        stamped = JointState()
        stamped.header.stamp = Time(nanoseconds = capture_ns).to_msg()
        stamped.header.frame_id = STAMPED_FRAME
        stamped.name = STAMPED_NAMES
        stamped.position = [shimmer_raw_GSR, Shimmer_raw_PPG, device_time]
        self.pub_shimmer3_stamped.publish(stamped)

        # Collect samples into a chunk list
        if self.Parm_Chunk_Enable:
            self.gsr_chunk_data.append(shimmer_raw_GSR)
            self.ppg_chunk_data.append(Shimmer_raw_PPG)

            if self.data_index  == self.Parm_Chunk_Length - 1:
                # Publish chunk
                self.pub_shimmer3_gsr_chunk_data.publish(Float32MultiArray(data = self.gsr_chunk_data))
                self.pub_shimmer3_ppg_chunk_data.publish(Float32MultiArray(data = self.ppg_chunk_data))

                # Reset index and ref_array
                self.gsr_chunk_data = []
                self.ppg_chunk_data = []
                self.data_index = 0

            else: self.data_index += 1

    def read_packet(self):
        """Return (device clock steps since the previous packet, GSR kOhm,
        PPG mV, raw 3-byte device timestamp, ROS time its bytes arrived (ns))
        of the next data packet, or None if nothing valid arrived within the
        port's 1 s timeout."""
        # FIXED 2026-11-30: used to read whole 8-byte frames and discard a
        # short read, which shifts every later packet; bytes now accumulate.
        # A packet is only trusted if it starts with 0x00 (data packet) and the
        # next packet starts at least FRAMESIZE bytes later, a whole number of
        # samples later on the device clock. 0x00 alone is not enough: it is
        # common inside packets, and misaligned "packets" were published as
        # garbage and counted as thousands of lost samples. A next packet
        # starting early means this one was cut short by bytes lost on a weak
        # link; stray bytes after it are skipped on the next call.
        while len(self.buffer) < 3 * FRAMESIZE:
            data = self.ser.read(3 * FRAMESIZE - len(self.buffer))
            if not data:
                return None
            self.buffer += data
            # A packet is parsed only once the next two have arrived, so the
            # time it is published is ~40 ms late. Its arrival is the time of
            # the read that delivered its last byte.
            self.bytes_read += len(data)
            self.read_times.append((self.bytes_read, self.get_clock().now().nanoseconds))
        timestamp = int.from_bytes(self.buffer[1:4], 'little')
        next_start = next((k for k in range(1, 2 * FRAMESIZE + 1) if self.buffer[k] == 0x00 and
                           self.clock_steps(timestamp, int.from_bytes(self.buffer[k + 1:k + 4], 'little'),
                                            max_steps=1 << 24) is not None), None)
        if self.buffer[0] != 0x00 or next_start is None or next_start < FRAMESIZE:
            self.consume(1) # not the start of a whole data packet: drop a byte until one is
            self.sync_errors += 1
            return None
        # samples since the previous packet; a jump too long to believe (or
        # the first packet) counts as none lost
        n_steps = self.clock_steps(self.last_timestamp, timestamp) if self.last_timestamp is not None else None
        n_steps = n_steps or 1
        self.last_timestamp = timestamp
        last_byte = self.bytes_consumed + FRAMESIZE - 1
        arrival_ns = next(t for end, t in self.read_times if end > last_byte)
        data = bytes(self.buffer[:FRAMESIZE])
        self.consume(FRAMESIZE)

        # read packet payload
        (PPG_raw, GSR_raw) = struct.unpack('HH', data[4:FRAMESIZE])

        # get current GSR range resistor value
        Range = ((GSR_raw >> 14) & 0xff)  # isolate the upper two bits
        if(Range == 0):
            Rf = 40.2   # kohm
        elif(Range == 1):
            Rf = 287.0  # kohm
        elif(Range == 2):
            Rf = 1000.0 # kohm
        elif(Range == 3):
            Rf = 3300.0 # kohm

        # convert GSR to kohm value
        gsr_to_volts = (GSR_raw & 0x3fff) * (3.0/4095.0)
        GSR_ohm = Rf/( (gsr_to_volts /0.5) - 1.0)

        # convert PPG to milliVolt value
        PPG_mv = PPG_raw * (3000.0/4095.0)
        return (n_steps, float(GSR_ohm), float(PPG_mv), timestamp, arrival_ns)

    def consume(self, n):
        """Remove n bytes from the front of the buffer."""
        del self.buffer[:n]
        self.bytes_consumed += n
        while self.read_times and self.read_times[0][0] <= self.bytes_consumed:
            self.read_times.popleft() # every byte of that read is used up

    def clock_steps(self, previous, timestamp, max_steps=MAX_STEP):
        """Samples between two device timestamps (3 bytes, 32768 Hz, wraps
        every 512 s), or None if the step isn't a whole number of samples
        or is more than max_steps."""
        ticks = (timestamp - previous) % (1 << 24)
        n = round(ticks / TICKS_PER_SAMPLE)
        if not 1 <= n <= max_steps or abs(ticks - n * TICKS_PER_SAMPLE) > TICK_TOLERANCE:
            return None
        return n

    def wait_for_ack(self, command):
        deadline = time.monotonic() + ACK_TIMEOUT
        while time.monotonic() < deadline:
            if self.ser.read(1) == b'\xff':
                return
        raise TimeoutError(f"the sensor did not acknowledge the {command} command")

    def close_port(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def cleanup(self):
        """Stop the sensor and release rfcomm0. Returns the line to log - by
        the caller once the node is destroyed: after Ctrl+C, logging while the
        node exists fails to publish to /rosout and prints an error."""
        try:
            if self.ser and self.ser.is_open:
                self.ser.write(b'\x20') # stop streaming (also turns the PPG clip's light off)
            self.close_port()
            result = subprocess.run(["sudo", "-n", "rfcomm", "release", "0"], capture_output=True, text=True)
            if result.returncode == 0:
                return "Stopped, rfcomm0 released."
            reason = (result.stderr.strip().splitlines() or ["unknown error"])[-1]
            return f"Stopped (rfcomm0 not released: {reason})."
        except Exception as e:
            return f"Stopped, but cleanup failed: {e}"

def main(args=None):
    rclpy.init(args=args)
    node = ros2_shimmer3()
    try:
        if node.connect():
            node.stream()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stopped = node.cleanup()
        node.destroy_node()
        rclpy.logging.get_logger('shimmer3_node').info(stopped)
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
