"""D4: localize and deliver to three offices using odometry-guided turns."""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, UInt32

from .logic import (PID, Route, calibration_warnings, classify, confirmed_line, load_colors,
                    sensors_fresh, valid_rgb, BayesFilter, PatchMeasurements, Delivery, validate_targets)

# ---- Tunable constants (Remote PC) ----
SPEED = 0.05           # forward speed on straight tape [m/s]
KP = 0.003             # [rad/s per pixel]; was 0.002, too weak in the corners
KI = 0.0
KD = 0.0
MAX_TURN = 0.8         # [rad/s]; was 0.5
TURN_SLOWDOWN = 0.6    # in the sharpest turn, speed drops to (1 - 0.6) = 40% of SPEED
STEER_ON_PATCH = True  # keep following the tape while a patch is in view (the colour reading
                       # looks far ahead, so "on patch" starts well before the robot is on it)
CENTER = 320
DEBOUNCE = 4           # consecutive frames needed to switch between patch and line
PATCH_CONFIRM_SECONDS = 0.5  # sustained patch readings before counting an arrival
LINE_CONFIRM_SECONDS = 1.0   # sustained real tape/floor before allowing another arrival
LINE_MAX_DIST = 25.0         # RGB distance to calibrated line; unknown is not a line gap
PATCH_MAX_DIST = 25.0  # RGB distance to a calibrated patch colour to count as that patch
VOTE_FRAMES = 8
VOTE_SHARE = 0.6
CONFIDENT_P = 0.8
DELIVER_P = 0.7
PATCH_CENTER_DIST = 0.10  # metres forward after a confident patch observation
ANGULAR_SPEED = 0.4     # rad/s during delivery turns
YAW_TOLERANCE = 0.04    # radians
DELIVERY_PAUSE = 2.0    # seconds facing the office
MAP = ['yellow', 'green', 'blue', 'orange', 'orange', 'green', 'blue', 'orange', 'yellow', 'green', 'blue']
CONTROL_HZ = 20.0
STALE_SECONDS = 1.0
WARNING_INTERVAL = 2.0
# MAP is editable on demo day; indices correspond to offices 2..12.


class Localizer(Node):
    def __init__(self, stop_after=None, node_name="localizer"):
        super().__init__(node_name)
        self.route = Route(float('inf'), DEBOUNCE, PATCH_CONFIRM_SECONDS, LINE_CONFIRM_SECONDS)
        self.observer = PatchMeasurements(self.route, VOTE_FRAMES, VOTE_SHARE)
        self.bayes = BayesFilter(MAP)
        self.stop_after = stop_after
        self.finished = False
        self.pid = PID(KP, KI, KD, MAX_TURN)
        self.means, warning = load_colors()
        if warning:
            self.get_logger().warning(warning)
        for warning in calibration_warnings(self.means):
            self.get_logger().warning(warning)
        self.line_time = self.rgb_time = None
        self.line_idx = CENTER
        self.last_tick = time.monotonic()
        self.last_warning = float('-inf')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.belief_pub = self.create_publisher(Float64MultiArray, '/belief', 10)
        self.create_timer(0.5, self.publish_belief)
        self.create_subscription(UInt32, '/line_idx', self.on_line, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/mean_img_rgb', self.on_rgb, qos_profile_sensor_data)
        self.create_timer(1/CONTROL_HZ, self.control)
        self.get_logger().info('Uniform belief; start on a patch. Waiting for both camera topics.')

    def on_line(self, msg):
        if 0 <= msg.data <= 639:
            self.line_idx = msg.data
            self.line_time = time.monotonic()

    def on_rgb(self, msg):
        if not valid_rgb(msg.data):
            return
        now = time.monotonic()
        if not sensors_fresh(now, self.line_time, self.rgb_time, STALE_SECONDS):
            self.observer.reset_pending()
        self.rgb_time = now
        if not sensors_fresh(now, self.line_time, self.rgb_time, STALE_SECONDS):
            return
        if self.finished:
            return
        old_state = self.route.state
        measurement = self.observer.observe(
            classify(msg.data, self.means, PATCH_MAX_DIST), now,
            confirmed_line(msg.data, self.means, LINE_MAX_DIST))
        if old_state != self.route.state:
            self.pid.reset()
        if measurement is not None:
            self.on_measurement(measurement)

    def publish_belief(self):
        msg = Float64MultiArray()
        msg.data = list(self.bayes.belief)
        self.belief_pub.publish(msg)

    def on_measurement(self, measurement):
        self.bayes.observe(measurement)
        self.publish_belief()
        self.get_logger().info(f'Patch {self.bayes.patches}: measurement={measurement}')
        for office, probability in enumerate(self.bayes.belief, 2):
            self.get_logger().info(f'Office {office:2}: {probability:.3f} {"#" * round(40*probability)}')
        office, probability = self.bayes.best()
        confident = ' CONFIDENT' if probability > CONFIDENT_P else ''
        self.get_logger().info(f'Best guess: office {office} (p = {probability:.2f}){confident}')
        if self.stop_after is not None and self.bayes.patches >= self.stop_after:
            self.finished = True
            self.publish_velocity()
            self.get_logger().info('Requested patch count complete; staying stopped until Ctrl+C.')

    def publish_velocity(self, speed=0.0, turn=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(speed)
        msg.twist.angular.z = float(turn)
        self.pub.publish(msg)

    def control(self):
        now = time.monotonic()
        dt = max(now-self.last_tick, 1e-6)
        self.last_tick = now
        if self.finished:
            self.publish_velocity()
            return
        if not sensors_fresh(now, self.line_time, self.rgb_time, STALE_SECONDS):
            self.publish_velocity()
            self.pid.reset()
            self.observer.reset_pending()
            if now-self.last_warning >= WARNING_INTERVAL:
                self.get_logger().warning('STOPPED: waiting for fresh /line_idx AND /mean_img_rgb (<= 1 s).')
                self.last_warning = now
            return
        steer = self.route.state == 'FOLLOW_LINE' or STEER_ON_PATCH
        turn = self.pid.update(CENTER-self.line_idx, dt) if steer else 0.0
        # Slow down in turns so the robot can make the corners without losing the tape
        speed = SPEED * (1.0 - TURN_SLOWDOWN * abs(turn) / MAX_TURN)
        self.publish_velocity(speed, turn)

    def stop(self):
        for _ in range(5):
            self.publish_velocity()
            time.sleep(0.05)


class MailRobot(Localizer):
    def __init__(self, targets):
        super().__init__(node_name='mail_robot')
        self.delivery = Delivery(targets, DELIVER_P, PATCH_CENTER_DIST, SPEED,
                                 ANGULAR_SPEED, YAW_TOLERANCE, DELIVERY_PAUSE)
        self.pose = None
        self.odom_time = None
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.get_logger().info(f'Target offices: {self.delivery.remaining}; also waiting for /odom.')

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in values) or sum(v*v for v in values[2:]) < 1e-12:
            return
        # Same yaw extraction as labs/lab_0/lab_0/odometry.py.
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        self.pose = (p.x, p.y, yaw)
        self.odom_time = time.monotonic()

    def odom_fresh(self, now):
        return self.pose is not None and self.odom_time is not None and 0 <= now-self.odom_time <= STALE_SECONDS

    def on_rgb(self, msg):
        if not valid_rgb(msg.data):
            return
        now = time.monotonic()
        if not self.odom_fresh(now):
            self.rgb_time = now
            self.observer.reset_pending()
            return
        if self.delivery.phase == 'FOLLOW':
            super().on_rgb(msg)
            return
        if not sensors_fresh(now, self.line_time, self.rgb_time, STALE_SECONDS):
            self.observer.reset_pending()
        self.rgb_time = now
        if (self.delivery.phase == 'EXIT'
                and sensors_fresh(now, self.line_time, self.rgb_time, STALE_SECONDS)):
            # Ignore changing camera views during turns. Only EXIT can re-arm the
            # patch observer, using exactly D2's confirmed-line gap rule.
            self.observer.observe(classify(msg.data, self.means, PATCH_MAX_DIST), now,
                                  confirmed_line(msg.data, self.means, LINE_MAX_DIST))
            if self.route.state == 'FOLLOW_LINE':
                self.delivery.line_reacquired()
                self.pid.reset()

    def on_measurement(self, measurement):
        super().on_measurement(measurement)
        office, probability = self.bayes.best()
        if (self.route.state == 'ON_PATCH' and self.odom_fresh(time.monotonic())
                and self.delivery.consider(office, probability, self.pose)):
            self.observer.reset_pending()
            self.pid.reset()
            self.publish_velocity()
            self.get_logger().info(f'Delivery approach: office {office}, p={probability:.2f}')

    def control(self):
        now = time.monotonic()
        if self.finished:
            self.publish_velocity()
            return
        if (not self.odom_fresh(now)
                or not sensors_fresh(now, self.line_time, self.rgb_time, STALE_SECONDS)):
            self.publish_velocity()
            self.observer.reset_pending()
            self.pid.reset()
            self.last_tick = now
            if now-self.last_warning >= WARNING_INTERVAL:
                self.get_logger().warning('STOPPED: waiting for fresh /line_idx, /mean_img_rgb AND /odom.')
                self.last_warning = now
            return
        if self.delivery.phase == 'FOLLOW':
            super().control()
            return
        previous_count = len(self.delivery.delivered)
        speed, turn = self.delivery.step(self.pose, now)
        self.publish_velocity(speed, turn)
        self.last_tick = now
        if len(self.delivery.delivered) != previous_count:
            office = self.delivery.delivered[-1]
            self.get_logger().info(f'Delivered to office {office} ({len(self.delivery.delivered)} of 3)')
        if self.delivery.phase == 'DONE':
            self.finished = True
            self.get_logger().info(f'All deliveries complete: {self.delivery.delivered}. Staying stopped.')


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('targets', nargs=3, type=int, metavar='OFFICE')
    options = parser.parse_args(remove_ros_args(args=args)[1:])
    try:
        validate_targets(options.targets)
    except ValueError as exc:
        parser.error(str(exc))
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = MailRobot(options.targets)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.stop()
            finally:
                node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
