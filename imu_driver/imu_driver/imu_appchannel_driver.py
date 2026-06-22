#!/usr/bin/env python3

'''
Self-contained ROS 2 (rclpy) driver that turns a Crazyflie into an IMU sensor:
it receives accelerometer + gyroscope data over USB via the cflib appchannel and
republishes them as `sensor_msgs/Imu` messages.

This is the IMU counterpart of the TDOA appchannel driver. The matching firmware
emits the packet directly from the Crazyflie sensor task (see the custom edit in
crazyflie-firmware src/hal/src/sensors_bmi088_bmp3xx.c), so each sample carries
the exact data-ready interrupt timestamp and is sent at the sensor-task priority.

Packet layout (little-endian, packed, 30 bytes == APPCHANNEL_MTU):
    struct.unpack("<IBB6f", packet) ->
        t_us    uint32   CF data-ready interrupt timestamp [us] (wraps ~71.6 min)
        stamp   uint8    marker byte, must equal IMU_STAMP  (0xA9)
        header  uint8    marker byte, must equal IMU_HEADER (0x0D)
        acc_x, acc_y, acc_z     float   accelerometer [Gs]
        gyro_x, gyro_y, gyro_z  float   gyroscope     [deg/s]

Timestamping (`clock_sync` parameter):
  - "servo"   (default): map the CF microsecond clock onto ROS time with an online
        2-state Kalman filter that estimates the clock offset AND skew (drift).
        This keeps the jitter-free inter-sample dt of the CF crystal while staying
        locked to the host/ROS clock over long runs -- the right choice when fusing
        with another host-clocked sensor (e.g. a lidar).
  - "onboard": map with a single offset estimated from the first packet. Jitter-free
        dt, but drifts away from the host clock over minutes (CF crystal vs host).
  - "host":    stamp with host arrival time. Same clock domain as other host sensors,
        but re-introduces USB/scheduling jitter (~ms) into the IMU timing.

When clock_sync == "servo" the driver reports the estimated clock offset/skew
periodically (log + diagnostic topics <node>/diag/clock_drift_ms and
<node>/diag/clock_skew_ppm) and prints a final summary on shutdown.
'''

import math
import struct
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time

import cflib.crtp  # noqa
from cflib.crazyflie import Crazyflie
from cflib.utils import uri_helper

from sensor_msgs.msg import Imu
from std_msgs.msg import Float64

# Marker bytes identifying an IMU appchannel packet (must match the firmware app)
IMU_STAMP = 0xA9   # 169
IMU_HEADER = 0x0D  # 13

# Unit conversions: firmware reports acc in Gs and gyro in deg/s
GRAVITY = 9.80665          # m/s^2 per G
DEG2RAD = math.pi / 180.0  # rad per deg

# struct format for the 30-byte IMU appchannel packet
_PACKET_FMT = "<IBB6f"
_PACKET_SIZE = struct.calcsize(_PACKET_FMT)  # == 30

# The firmware microsecond timestamp is a uint32 and wraps at 2^32 us (~71.6 min)
_US_WRAP = 1 << 32

# A CF-vs-host step larger than this is treated as a clock discontinuity (CF
# reboot, or the stale-buffer -> live-stream jump seen right after connect),
# triggering a re-anchor. Normal packet drops keep cf_dt ~= host_dt, so they do
# not trip this.
_RESYNC_THRESH_NS = 500_000_000  # 0.5 s


class ClockServo:
    """Online estimator of the linear map  host_time = offset + skew * cf_time.

    A 2-state Kalman filter (state = [offset, skew]) is driven by per-packet
    (cf_time, host_arrival_time) pairs. It outputs smooth, monotonic host-time
    predictions that follow the jitter-free CF crystal while tracking the slow
    drift (skew) between the CF and host clocks.

    Robustness/precision notes:
      - Transport latency is one-sided (>= 0): packets can only arrive late. A
        one-sided innovation gate rejects unusually-late packets so they do not
        pull the fit.
      - ROS-epoch nanoseconds (~1.7e18) exceed float64's exact-integer range, so
        all float math runs on small quantities relative to integer references
        (t_cf_ref / t_ros_ref), and the references are periodically rebased to
        keep those quantities small.
    """

    _REBASE_NS = 5_000_000_000  # rebase references every ~5 s of CF time

    def __init__(self, meas_noise_ns, q_offset_ns2_per_s, q_skew_per_s,
                 gate_sigma):
        self._R = meas_noise_ns * meas_noise_ns
        self._q_offset = q_offset_ns2_per_s   # offset random-walk variance [ns^2/s]
        self._q_skew = q_skew_per_s           # skew random-walk variance   [1/s]
        self._gate2 = gate_sigma * gate_sigma
        self._lock = threading.Lock()
        self._init = False

    def reset(self):
        """Force re-initialisation on the next update (after a clock
        discontinuity such as a CF reboot or a stale-buffer/live transition)."""
        with self._lock:
            self._init = False

    def _initialize(self, cf_ns, host_ns):
        # Integer references (exact, arbitrary-precision)
        self._t_cf0 = cf_ns       # immutable origin (for drift-vs-anchor report)
        self._t_ros0 = host_ns
        self._t_cf_ref = cf_ns    # rebased references
        self._t_ros_ref = host_ns
        # State (small floats relative to the references)
        self._offset = 0.0        # ns
        self._skew = 1.0          # dimensionless
        # Covariance 2x2 (symmetric): initial offset ~0.5 ms, skew ~200 ppm
        self._p00 = (5.0e5) ** 2
        self._p01 = 0.0
        self._p11 = (2.0e-4) ** 2
        self._t_cf_prev = cf_ns
        self._last_cf_ns = cf_ns
        self._last_pub_ns = None
        self._n = 1
        self._n_gated = 0
        self._init = True

    def update(self, cf_ns, host_ns):
        """Incorporate one (cf_time, host_arrival_time) measurement [ns]."""
        with self._lock:
            if not self._init:
                self._initialize(cf_ns, host_ns)
                return
            # CF reboot / backward jump -> start a fresh session
            if cf_ns < self._t_cf_prev:
                self._initialize(cf_ns, host_ns)
                return

            dt = (cf_ns - self._t_cf_prev) * 1e-9  # seconds since last update
            self._t_cf_prev = cf_ns
            self._last_cf_ns = cf_ns
            self._n += 1

            delta = cf_ns - self._t_cf_ref         # small int (rebased)

            # Predict step: grow covariance by the random-walk process noise
            self._p00 += self._q_offset * dt
            self._p11 += self._q_skew * dt

            # Innovation in small relative coordinates (avoids float64 epoch loss)
            pred_rel = self._offset + self._skew * delta
            z_rel = float(host_ns - self._t_ros_ref)
            y = z_rel - pred_rel

            # H = [1, delta];  S = H P H^T + R
            s = (self._p00 + 2.0 * delta * self._p01
                 + delta * delta * self._p11 + self._R)

            # One-sided outlier gate: reject packets that arrived unusually late
            if y > 0.0 and y * y > self._gate2 * s:
                self._n_gated += 1
                return

            # Kalman gain K = P H^T / S
            k0 = (self._p00 + delta * self._p01) / s
            k1 = (self._p01 + delta * self._p11) / s
            self._offset += k0 * y
            self._skew += k1 * y

            # Covariance update  P = (I - K H) P  (then symmetrize)
            p00, p01, p11 = self._p00, self._p01, self._p11
            n00 = (1.0 - k0) * p00 - k0 * delta * p01
            n01 = (1.0 - k0) * p01 - k0 * delta * p11
            n10 = -k1 * p00 + (1.0 - k1 * delta) * p01
            n11 = -k1 * p01 + (1.0 - k1 * delta) * p11
            self._p00 = n00
            self._p01 = 0.5 * (n01 + n10)
            self._p11 = n11

            # Rebase references to keep delta (and thus the floats) small
            if delta >= self._REBASE_NS:
                total = self._skew * delta + self._offset
                inc = int(round(total))
                self._t_ros_ref += inc
                self._offset = total - inc
                self._t_cf_ref = cf_ns

    def predict(self, cf_ns):
        """Map a CF time [ns] to ROS time [ns int]; guaranteed non-decreasing."""
        with self._lock:
            if not self._init:
                return None
            delta = cf_ns - self._t_cf_ref
            ros_ns = self._t_ros_ref + int(round(self._skew * delta + self._offset))
            if self._last_pub_ns is not None and ros_ns <= self._last_pub_ns:
                ros_ns = self._last_pub_ns + 1
            self._last_pub_ns = ros_ns
            return ros_ns

    def snapshot(self):
        """Return current estimate, or None if not yet initialised.

        drift_ms : how far the servo time differs from a pure first-packet anchor
                   (skew == 1) at the latest sample -- i.e. the accumulated clock
                   offset the servo has corrected (what a one-shot anchor would be
                   wrong by right now).
        skew_ppm : estimated CF-vs-host clock drift rate.
        """
        with self._lock:
            if not self._init:
                return None
            delta = self._last_cf_ns - self._t_cf_ref
            # drift = servo_time - anchor_time, computed via integer differences
            # first to preserve precision at ROS-epoch magnitudes.
            int_part = ((self._t_ros_ref - self._t_ros0)
                        - (self._last_cf_ns - self._t_cf0))
            drift_ns = int_part + (self._skew * delta + self._offset)
            return {
                'drift_ms': drift_ns * 1e-6,
                'skew_ppm': (self._skew - 1.0) * 1e6,
                'skew_std_ppm': math.sqrt(max(self._p11, 0.0)) * 1e6,
                'n': self._n,
                'n_gated': self._n_gated,
            }


class IMUDriver(Node):
    """Connects to a Crazyflie over USB and publishes its IMU appchannel data."""

    def __init__(self):
        super().__init__('imu_appchannel_driver')

        # --- Parameters ---
        self.declare_parameter('uri', uri_helper.uri_from_env(default='usb://0'))
        self.declare_parameter('topic', 'imu/data_raw')
        self.declare_parameter('frame_id', 'crazyflie_imu')
        # Diagonal covariance values reported in the Imu message (0.0 = "unknown
        # but present"). Tune to your sensor characterisation as needed.
        self.declare_parameter('linear_acceleration_covariance', 0.0)
        self.declare_parameter('angular_velocity_covariance', 0.0)
        # Timestamp source: "servo" | "onboard" | "host" (see module docstring)
        self.declare_parameter('clock_sync', 'servo')
        # Clock-servo reporting: log/publish interval [s] (0 disables logging)
        self.declare_parameter('clock_report_interval', 2.0)
        # Drop packets for this long after connect, to flush the stale USB/CRTP
        # buffer burst before timestamping starts (0 disables)
        self.declare_parameter('clock_warmup', 0.5)
        # Clock-servo tuning (advanced; defaults are sensible)
        self.declare_parameter('clock_meas_noise_ms', 0.5)
        self.declare_parameter('clock_offset_walk_ms', 0.1)
        self.declare_parameter('clock_skew_walk_ppm', 0.05)
        self.declare_parameter('clock_outlier_gate_sigma', 4.0)

        link_uri = self.get_parameter('uri').get_parameter_value().string_value
        topic = self.get_parameter('topic').get_parameter_value().string_value
        self._frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        self._la_cov = self.get_parameter(
            'linear_acceleration_covariance').get_parameter_value().double_value
        self._av_cov = self.get_parameter(
            'angular_velocity_covariance').get_parameter_value().double_value
        self._clock_mode = self.get_parameter(
            'clock_sync').get_parameter_value().string_value
        self._report_interval = self.get_parameter(
            'clock_report_interval').get_parameter_value().double_value
        self._warmup_s = self.get_parameter(
            'clock_warmup').get_parameter_value().double_value

        if self._clock_mode not in ('servo', 'onboard', 'host'):
            self.get_logger().warning(
                "clock_sync='%s' invalid; falling back to 'servo'" % self._clock_mode)
            self._clock_mode = 'servo'

        # CF-clock unwrap state (shared by all timestamp modes)
        self._ts_last_raw = 0       # previous raw uint32 us, for wrap detection
        self._ts_wraps = 0          # number of 2^32 us wraps seen so far
        self._onboard_offset_ns = None   # one-shot anchor for clock_sync='onboard'

        # Startup-buffer flush + clock-discontinuity (re-anchor) handling
        self._first_host_ns = None
        self._warmup_done = (self._warmup_s <= 0.0)
        self._last_cf_ns = None
        self._last_host_ns = None

        # Clock servo (built lazily so its defaults are read from parameters)
        meas_noise_ns = self.get_parameter(
            'clock_meas_noise_ms').get_parameter_value().double_value * 1e6
        offset_walk_ns = self.get_parameter(
            'clock_offset_walk_ms').get_parameter_value().double_value * 1e6
        skew_walk = self.get_parameter(
            'clock_skew_walk_ppm').get_parameter_value().double_value * 1e-6
        gate_sigma = self.get_parameter(
            'clock_outlier_gate_sigma').get_parameter_value().double_value
        self._servo = ClockServo(
            meas_noise_ns=meas_noise_ns,
            q_offset_ns2_per_s=offset_walk_ns * offset_walk_ns,
            q_skew_per_s=skew_walk * skew_walk,
            gate_sigma=gate_sigma)
        self._last_report_t = time.monotonic()

        # --- ROS interface ---
        self.imu_pub_ = self.create_publisher(Imu, topic, 10)
        self._drift_pub = None
        self._skew_pub = None
        if self._clock_mode == 'servo':
            self._drift_pub = self.create_publisher(Float64, '~/diag/clock_drift_ms', 10)
            self._skew_pub = self.create_publisher(Float64, '~/diag/clock_skew_ppm', 10)

        self.get_logger().info("clock_sync mode: '%s'" % self._clock_mode)

        # --- Crazyflie link ---
        self.is_connected = False
        self._cf = Crazyflie(rw_cache='./cache')
        self._cf.connected.add_callback(self._connected)
        self._cf.disconnected.add_callback(self._disconnected)
        self._cf.connection_failed.add_callback(self._connection_failed)
        self._cf.connection_lost.add_callback(self._connection_lost)
        # appchannel packets carry the IMU payload
        self._cf.appchannel.packet_received.add_callback(self._app_packet_received)

        self.get_logger().info('Connecting to %s' % link_uri)
        self._cf.open_link(link_uri)
        self.is_connected = True

    # ------------------------------------------------------------------ #
    # cflib link callbacks (run in the cflib worker thread)
    # ------------------------------------------------------------------ #

    def _connected(self, link_uri):
        self.get_logger().info('Connected to CF via USB (%s)' % link_uri)

    def _app_packet_received(self, packet):
        # Ignore packets that are not the expected size (e.g. other app packets)
        if len(packet) != _PACKET_SIZE:
            return
        t_us, stamp, header, ax, ay, az, gx, gy, gz = struct.unpack(_PACKET_FMT, packet)
        # `struct.unpack` returns the marker bytes as ints, so compare as ints
        if stamp == IMU_STAMP and header == IMU_HEADER:
            self._publish_imu(t_us, ax, ay, az, gx, gy, gz)

    def _connection_failed(self, link_uri, msg):
        """Initial connection failed (e.g. no Crazyflie at the given URI)."""
        self.get_logger().error('Connection to %s failed: %s' % (link_uri, msg))
        self.is_connected = False

    def _connection_lost(self, link_uri, msg):
        """Disconnected after a connection had been established."""
        self.get_logger().warning('Connection to %s lost: %s' % (link_uri, msg))

    def _disconnected(self, link_uri):
        """Disconnected from the Crazyflie (called in all cases)."""
        self.get_logger().info('Disconnected from %s' % link_uri)
        self.is_connected = False

    # ------------------------------------------------------------------ #
    # Timestamping
    # ------------------------------------------------------------------ #

    def _unwrap_cf_ns(self, t_us):
        """Unwrap the firmware's wrapping uint32 microsecond clock to int ns."""
        if t_us < self._ts_last_raw:
            self._ts_wraps += 1
        self._ts_last_raw = t_us
        return (t_us + self._ts_wraps * _US_WRAP) * 1000

    def _stamp_ns(self, cf_ns, host_ns):
        """Return the ROS-time nanoseconds to stamp for this sample."""
        if self._clock_mode == 'host':
            return host_ns
        if self._clock_mode == 'onboard':
            if self._onboard_offset_ns is None:
                self._onboard_offset_ns = host_ns - cf_ns
            return cf_ns + self._onboard_offset_ns
        # 'servo'
        self._servo.update(cf_ns, host_ns)
        return self._servo.predict(cf_ns)

    def _maybe_report(self):
        """Periodically log and publish the clock-servo estimate."""
        if self._clock_mode != 'servo' or self._report_interval <= 0.0:
            return
        now = time.monotonic()
        if now - self._last_report_t < self._report_interval:
            return
        self._last_report_t = now
        snap = self._servo.snapshot()
        if snap is None:
            return
        if self._drift_pub is not None:
            self._drift_pub.publish(Float64(data=snap['drift_ms']))
            self._skew_pub.publish(Float64(data=snap['skew_ppm']))
        self.get_logger().info(
            'clock servo: drift=%+.3f ms, skew=%+.2f ppm (+/-%.2f), '
            'samples=%d, gated=%d'
            % (snap['drift_ms'], snap['skew_ppm'], snap['skew_std_ppm'],
               snap['n'], snap['n_gated']))

    def log_clock_summary(self):
        """Print a final clock-servo summary (called on shutdown)."""
        if self._clock_mode != 'servo':
            return
        snap = self._servo.snapshot()
        if snap is None:
            return
        self.get_logger().info(
            '=== clock servo summary === drift=%+.3f ms, skew=%+.2f ppm '
            '(+/-%.2f), samples=%d, gated=%d (%.2f%%)'
            % (snap['drift_ms'], snap['skew_ppm'], snap['skew_std_ppm'],
               snap['n'], snap['n_gated'],
               100.0 * snap['n_gated'] / max(snap['n'], 1)))

    # ------------------------------------------------------------------ #
    # Publishing
    # ------------------------------------------------------------------ #

    def _publish_imu(self, t_us, ax, ay, az, gx, gy, gz):
        host_ns = self.get_clock().now().nanoseconds
        cf_ns = self._unwrap_cf_ns(t_us)

        # Flush the stale buffer burst the USB/CRTP stack delivers on connect
        # (old CF timestamps, then a multi-second jump to the live stream).
        if not self._warmup_done:
            if self._first_host_ns is None:
                self._first_host_ns = host_ns
            if (host_ns - self._first_host_ns) < self._warmup_s * 1e9:
                return
            self._warmup_done = True

        # Re-anchor on a clock discontinuity (CF reboot, or any stale->live jump
        # that survives warmup). Normal drops keep cf_dt ~= host_dt, so they do
        # not trip this.
        if self._last_cf_ns is not None:
            cf_dt = cf_ns - self._last_cf_ns
            host_dt = host_ns - self._last_host_ns
            if cf_dt < 0 or abs(cf_dt - host_dt) > _RESYNC_THRESH_NS:
                self.get_logger().warning(
                    'clock discontinuity (cf_dt=%.3fs host_dt=%.3fs); re-anchoring'
                    % (cf_dt * 1e-9, host_dt * 1e-9))
                self._onboard_offset_ns = None
                self._servo.reset()
        self._last_cf_ns = cf_ns
        self._last_host_ns = host_ns

        msg = Imu()
        msg.header.stamp = Time(nanoseconds=self._stamp_ns(cf_ns, host_ns)).to_msg()
        msg.header.frame_id = self._frame_id

        # Accelerometer: Gs -> m/s^2
        msg.linear_acceleration.x = ax * GRAVITY
        msg.linear_acceleration.y = ay * GRAVITY
        msg.linear_acceleration.z = az * GRAVITY

        # Gyroscope: deg/s -> rad/s
        msg.angular_velocity.x = gx * DEG2RAD
        msg.angular_velocity.y = gy * DEG2RAD
        msg.angular_velocity.z = gz * DEG2RAD

        # This driver provides no orientation estimate. Per REP 145 / sensor_msgs,
        # set element 0 of orientation_covariance to -1 to signal "no orientation".
        msg.orientation_covariance[0] = -1.0

        # Diagonal covariances for the measured quantities
        msg.linear_acceleration_covariance[0] = self._la_cov
        msg.linear_acceleration_covariance[4] = self._la_cov
        msg.linear_acceleration_covariance[8] = self._la_cov
        msg.angular_velocity_covariance[0] = self._av_cov
        msg.angular_velocity_covariance[4] = self._av_cov
        msg.angular_velocity_covariance[8] = self._av_cov

        self.imu_pub_.publish(msg)
        self._maybe_report()


def main(args=None):
    rclpy.init(args=args)

    # Initialize the cflib low-level drivers
    cflib.crtp.init_drivers()

    node = IMUDriver()
    try:
        # Spin to keep the node (and the cflib link) alive
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log_clock_summary()
        node.is_connected = False
        node._cf.close_link()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
