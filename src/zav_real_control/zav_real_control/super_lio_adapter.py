"""Convert Super-LIO world velocity to the existing IMU-child EV contract."""
from copy import deepcopy
import math
import time

from .clock import raw_clock_ns
from .geometry import conj, rotate
from .motion import unit_quaternion


def adapt(msg):
    if msg.header.frame_id != 'world' or msg.child_frame_id not in ('', 'imu'):
        raise ValueError('unexpected Super-LIO frames')
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    v, w = msg.twist.twist.linear, msg.twist.twist.angular
    if not all(math.isfinite(x) for x in (p.x, p.y, p.z, v.x, v.y, v.z, w.x, w.y, w.z)):
        raise ValueError('nonfinite Super-LIO sample')
    quat = unit_quaternion((q.w, q.x, q.y, q.z))
    velocity = rotate(conj(quat), (v.x, v.y, v.z))
    out = deepcopy(msg)
    out.header.frame_id = 'camera_init'
    out.child_frame_id = 'mid360_imu'
    out.pose.pose.orientation.w, out.pose.pose.orientation.x, out.pose.pose.orientation.y, out.pose.pose.orientation.z = quat
    out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = velocity
    return out


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class CorrectionGate:
    def __init__(self, max_age):
        if not math.isfinite(max_age) or max_age <= 0:
            raise ValueError('max correction age must be positive')
        self.max_age = max_age
        self.correction = None
        self.received = None
        self.last_output = None

    def correct(self, measured, now):
        if self.correction is not None and measured <= self.correction:
            return
        self.correction, self.received = measured, now

    def ready(self, measured, now):
        return (self.correction is not None and measured > 0
                and 0 <= measured - self.correction <= self.max_age
                and 0 <= now - self.received <= self.max_age
                and (self.last_output is None or measured > self.last_output))


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from nav_msgs.msg import Odometry

    class Adapter(Node):
        def __init__(self):
            super().__init__('super_lio_ev_adapter')
            self.gate = CorrectionGate(self.declare_parameter('max_correction_age_s', 0.25).value)
            self.reason = None
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.raw_timestamps = self.declare_parameter('raw_timestamps', False).value
            self.clock = (lambda: raw_clock_ns() * 1e-9) if self.raw_timestamps else time.monotonic
            self.odom_topic = '/super_lio/imu/odom_raw_time' if self.raw_timestamps else '/super_lio/imu/odom'
            self.correction_topic = '/super_lio/odom_raw_time' if self.raw_timestamps else '/super_lio/odom'
            self.pub = self.create_publisher(Odometry, '/zav/lio/odometry', qos)
            self.raw_pub = (
                self.create_publisher(Odometry, '/zav/lio/odometry_raw_time', qos)
                if self.raw_timestamps else None
            )
            self.create_subscription(Odometry, self.correction_topic, self.correction, qos)
            self.create_subscription(Odometry, self.odom_topic, self.odometry, qos)
            self.get_logger().info('Super-LIO -> /zav/lio/odometry; measurement stamps preserved; no FC commands')

        def report(self, reason):
            if reason != self.reason:
                self.get_logger().info(reason)
                self.reason = reason

        def correction(self, msg):
            try:
                adapt(msg)
            except ValueError:
                return
            measured, now = stamp(msg), self.clock()
            if self.raw_timestamps and not 0 <= now - measured <= self.gate.max_age:
                return
            self.gate.correct(measured, now)

        def odometry(self, msg):
            if (self.count_publishers('/zav/lio/odometry') != 1
                    or self.count_publishers(self.odom_topic) != 1
                    or self.count_publishers(self.correction_topic) != 1):
                self.report('BLOCKED: duplicate or undiscovered odometry publisher; run only one estimator')
                return
            measured, now = stamp(msg), self.clock()
            if self.raw_timestamps and not 0 <= now - measured <= self.gate.max_age:
                self.report('BLOCKED: invalid raw measurement time')
                return
            if not self.gate.ready(measured, now):
                self.report('BLOCKED: waiting for recent LiDAR correction or monotonic IMU sample')
                return
            try:
                out = adapt(msg)
            except ValueError as error:
                self.report('BLOCKED: ' + str(error))
                return
            self.gate.last_output = measured
            if self.raw_pub is not None:
                self.raw_pub.publish(out)
                raw_stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
                wall_stamp = self.get_clock().now().nanoseconds - (raw_clock_ns() - raw_stamp)
                out.header.stamp.sec, out.header.stamp.nanosec = divmod(wall_stamp, 1_000_000_000)
            self.pub.publish(out)
            self.report('READY: forwarding Super-LIO IMU odometry with recent LiDAR correction')

    rclpy.init(args=args)
    node = Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
