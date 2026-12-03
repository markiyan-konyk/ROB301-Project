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

from .logic import (PID, LineGuard, Route, calibration_warnings, classify, confirmed_line, load_colors,
                    sensors_fresh, valid_rgb, BayesFilter, PatchMeasurements, Delivery, validate_targets)

# ---- Tunable constants (Remote PC) ----
SPEED = 0.05           # forward speed on straight tape [m/s]
KP = 0.003             # [rad/s per pixel]; was 0.002, too weak in the corners
KI = 0.0
KD = 0.0
MAX_TURN = 0.8         # [rad/s]; was 0.5
TURN_SLOWDOWN = 0.6    # in the sharpest turn, speed drops to (1 - 0.6) = 40% of SPEED
LINE_MAX_JUMP = 60     # [px] a /line_idx jump bigger than this is the patch, not the tape:
                       # ignore it and keep the previous turn rate (fixes spinning at offices)
PATCH_LINE_MAX_JUMP = 20  # [px] same, while a patch is in view (stops creeping onto the patch)
LINE_REACQUIRE = 5     # accept a new tape position after 5 steady readings ...
PATCH_REACQUIRE_WINDOW = 120  # ... with a patch in view only within 120 px of the centre
HOLD_SMOOTHING = 0.2   # the held turn rate is a running average of the recent good turns
CENTER = 320
DEBOUNCE = 4           # consecutive frames needed to switch between patch and line
PATCH_CONFIRM_SECONDS = 0.5  # sustained patch readings before counting an arrival
LINE_CONFIRM_SECONDS = 1.0   # sustained real tape/floor before allowing another arrival
LINE_MAX_DIST = 25.0         # RGB distance to calibrated line; unknown is not a line gap
# RGB distance to a patch's calibrated colour to count as that patch. While driving, the camera
# sees the patch mixed with the floor. Orange is far from the floor colour, so with 25 it needed
# ~80 % of the view and was never detected; 40 = ~65 %, like the others. Keep blue/green/yellow
# at 25: half-visible patches land near yellow and would count as extra offices.
PATCH_MAX_DIST = {'blue': 25.0, 'green': 25.0, 'yellow': 25.0, 'orange': 40.0}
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
        self.guard = LineGuard(LINE_MAX_JUMP, LINE_REACQUIRE, CENTER, PATCH_LINE_MAX_JUMP,
                               PATCH_REACQUIRE_WINDOW)
        self.line_ok = True        # latest /line_idx is the tape
        self.was_holding = False   # the last control tick ignored /line_idx
        self.patch_in_view = True  # the robot starts on a patch
        self.held_turn = 0.0       # turn rate kept while /line_idx is not trusted
        self.ignored = 0           # ignored /line_idx readings since the last log line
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
            self.line_time = time.monotonic()
            self.line_ok = self.guard.check(msg.data, self.patch_in_view)
            if self.line_ok:
                self.line_idx = msg.data
            else:
                self.ignored += 1

    def on_rgb(self, msg):
        if not valid_rgb(msg.data):
            return
        now = time.monotonic()
        # Anything but plain tape/floor in the colour view: a patch is (partly) in view
        self.patch_in_view = not confirmed_line(msg.data, self.means, LINE_MAX_DIST)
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
            self.held_turn = 0.0
            self.observer.reset_pending()
            if now-self.last_warning >= WARNING_INTERVAL:
                self.get_logger().warning('STOPPED: waiting for fresh /line_idx AND /mean_img_rgb (<= 1 s).')
                self.last_warning = now
            return
        if self.line_ok:
            if self.was_holding:
                self.pid.previous = None   # no derivative kick from the readings we skipped
            self.was_holding = False
            turn = self.pid.update(CENTER-self.line_idx, dt)
            self.held_turn += HOLD_SMOOTHING * (turn - self.held_turn)
        else:
            turn = self.held_turn      # /line_idx jumped onto a patch: keep turning as before
            self.was_holding = True
        if self.ignored and now-self.last_warning >= WARNING_INTERVAL:
            self.get_logger().info(f'Ignored {self.ignored} /line_idx jumps (patch, not tape), '
                                   f'holding turn {self.held_turn:+.2f} rad/s')
            self.ignored = 0
            self.last_warning = now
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

    def on_line(self, msg):
        if self.delivery.phase == 'FOLLOW':
            super().on_line(msg)
        elif 0 <= msg.data <= 639:
            # Delivering: turning on the spot sweeps the tape across the image. Keep the topic
            # fresh but do not let these readings move the tape position or the held turn.
            self.line_time = time.monotonic()
            self.held_turn = 0.0       # back on the original heading afterwards: go straight
            self.was_holding = True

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
        elif office in self.delivery.remaining:
            if probability < DELIVER_P:
                why = f'not sure enough yet (p = {probability:.2f} < {DELIVER_P})'
            elif self.route.state != 'ON_PATCH':
                why = 'the colour was only read after leaving the patch'
            elif not self.odom_fresh(time.monotonic()):
                why = 'no fresh /odom (bringup?)'
            else:
                why = f'delivery busy ({self.delivery.phase})'
            self.get_logger().info(f'NOT delivering to target office {office}: {why}. '
                                   'It will deliver there on the next lap.')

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
            self.pid.reset()               # resume line following from a clean start
            self.held_turn = 0.0
            self.was_holding = True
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
