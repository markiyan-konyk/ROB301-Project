"""D4: localize with the Bayes filter and deliver mail to three offices.

Three driving modes, one at a time (every switch is logged):
  START  stopped; reads the colour under the camera once (the start office, if it is one)
  CROSS  the camera does not see the tape (a patch, recognised or not): drive straight, holding
         the /odom heading; /line_idx is ignored. Ends when the tape is seen again for 1 s.
  LINE   on the tape: PID line following on /line_idx.
Counting offices is separate (D2's Route, colour-based): a recognised patch -> one office ->
Bayes update -> maybe a delivery (stop on the office, 90 deg left, pause, back), then CROSS on.
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, UInt32

from .logic import (BLUE_GREEN_SAME_MODEL, FIRST_OFFICE, MEASUREMENT_MODEL, PID, BayesFilter, motion_with_skip, Delivery, LineGuard, Route, calibration_warnings, classify,
                    confirmed_line, heading_turn, load_colors, sensors_fresh, valid_rgb,
                    validate_targets)

# ---- Tunable constants (Remote PC) ----
# Course map: colours of offices 1..11 in driving order (numbers increase, offices on the left,
# 11 wraps to 1). Our course, not the PDF's sample map.
MAP = ['blue', 'blue', 'yellow', 'green', 'green', 'orange', 'yellow', 'orange', 'blue', 'orange', 'yellow']
#        1       2       3         4        5        6         7         8         9       10        11

# Line following: PID on the error 320 - /line_idx [px], updated once per /line_idx reading
SPEED = 0.05           # forward speed on straight tape [m/s]
KP = 0.003             # [rad/s per px]; D2 lab value (0.002 lost the tape in corners)
KI = 0.001             # [rad/s per px*s]; removes the lag in long corners (sim: half the drift)
KD = 0.0003            # [rad/s per px/s]; damping. Set KI = KD = 0 for D2's lab-tested P control
PID_MAX_DT = 0.2       # [s] longer gaps between readings count as this (no integral jump)
MAX_TURN = 0.8         # [rad/s]; was 0.5
TURN_SLOWDOWN = 0.6    # in the sharpest turn, speed drops to (1 - 0.6) = 40% of SPEED
LINE_MAX_JUMP = 60     # [px] a bigger /line_idx jump is not the tape: ignore it, keep the turn
PATCH_LINE_MAX_JUMP = 20  # [px] same, while a patch is coming into view
LINE_REACQUIRE = 5     # with no patch in view, accept a new tape position after 5 steady readings
HOLD_SMOOTHING = 0.2   # the held turn rate is a running average of the recent good turns
CENTER = 320

# Colour detection (D2)
DEBOUNCE = 4                 # consecutive frames needed to switch between patch and line
PATCH_CONFIRM_SECONDS = 0.5  # sustained patch readings before counting an office
LINE_CONFIRM_SECONDS = 1.0   # sustained tape readings before the patch is over (CROSS ends)
LINE_MAX_DIST = 25.0         # RGB distance to the calibrated line colour to count as tape/floor
# RGB distance to a patch's calibrated colour to count as that patch (orange is far from the
# floor colour and was never detected at 25; the others stay at 25, see AGENTS.md).
PATCH_MAX_DIST = {'blue': 25.0, 'green': 25.0, 'yellow': 25.0, 'orange': 40.0}

# Crossing a patch (CROSS): straight on, ignoring /line_idx
HEADING_GAIN = 1.0       # [rad/s per rad] steering back to the held heading
HEADING_MAX_TURN = 0.3   # [rad/s]
CROSS_MAX_DIST = 0.60    # [m] safety: if the tape colour is still not seen this far after a
                         # patch, go back to line following anyway (and warn: recalibrate 'line')
START_FRAMES = 10        # colour frames read while standing still at the start

# Localization and delivery
BLUE_GREEN_SAME = True   # blue/green readings count as "blue or green" (they read alike on our
                         # robot). False: use the course's Table 2 as it is
MISSED_PATCH_P = 0.10    # chance a patch was driven over without its colour being counted;
                         # lets the filter recover from a missed office. 0 = course Table 1
CONFIDENT_P = 0.8        # terminal label only
DELIVER_P = 0.6          # deliver when p(best office) >= this and it is a remaining target.
                         # Sim: 0.5 delivers to the wrong office noticeably more often
PATCH_CENTER_DIST = 0.10 # [m] driven on after the office is detected, to stop on it
ANGULAR_SPEED = 0.4      # [rad/s] delivery turns, far from the target angle
MIN_ANGULAR_SPEED = 0.15 # [rad/s] delivery turns, close to the target angle
TURN_GAIN = 1.0          # [rad/s per rad] delivery turns slow down near the target angle
YAW_TOLERANCE = 0.04     # [rad]
TURN_TIMEOUT = 10.0      # [s] a delivery turn that takes longer is ended (and logged)
DELIVERY_PAUSE = 2.0     # [s] facing the office

CMD_VEL_STAMPED = True   # /cmd_vel type the robot driver listens to: True = TwistStamped (D2,
                         # lab-tested). False = plain Twist. If /cmd_vel is nonzero but the robot
                         # does not move, check: ros2 topic info /cmd_vel -v
CONTROL_HZ = 20.0
STALE_SECONDS = 1.0
WARNING_INTERVAL = 2.0


class MailRobot(Node):
    def __init__(self, targets, deliver=True):
        super().__init__('mail_robot')
        self.deliver_mail = deliver   # False: drive_test, drive and localize only
        self.means, warning = load_colors()
        if warning:
            self.get_logger().warning(warning)
        for warning in calibration_warnings(self.means):
            self.get_logger().warning(warning)
        self.bayes = BayesFilter(MAP, BLUE_GREEN_SAME_MODEL if BLUE_GREEN_SAME else MEASUREMENT_MODEL,
                                 motion_with_skip(MISSED_PATCH_P))
        self.delivery = Delivery(targets, DELIVER_P, PATCH_CENTER_DIST, SPEED, ANGULAR_SPEED,
                                 YAW_TOLERANCE, DELIVERY_PAUSE, MIN_ANGULAR_SPEED, TURN_GAIN,
                                 TURN_TIMEOUT, HEADING_GAIN, HEADING_MAX_TURN)
        # D2's patch/line switching: ON_PATCH while crossing a patch, FOLLOW_LINE on the tape.
        # The robot starts on an office, so it starts ON_PATCH (the start colour is read in START).
        self.route = Route(float('inf'), DEBOUNCE, PATCH_CONFIRM_SECONDS, LINE_CONFIRM_SECONDS)
        self.mode = 'START'
        self.start_colors = []
        self.heading = None        # yaw held in CROSS
        self.cross_from = None     # (x, y) where the current CROSS started
        self.color = 'line'        # latest classified camera colour
        self.tape_frames = self.not_tape_frames = 0   # consecutive tape / not-tape colour frames
        self.tape_since = None     # time of the first of those tape frames
        self.no_tape_seen = False  # after the CROSS_MAX_DIST safety, until the tape is seen
        self.finished = False
        self.pid = PID(KP, KI, KD, MAX_TURN)
        self.guard = LineGuard(LINE_MAX_JUMP, LINE_REACQUIRE, CENTER, PATCH_LINE_MAX_JUMP)
        self.line_idx = CENTER
        self.line_ok = False       # latest /line_idx is the tape
        self.new_reading = False   # a /line_idx reading arrived that the PID has not used yet
        self.pid_time = None       # time of the PID's last update
        self.turn = 0.0            # last PID output
        self.was_holding = True    # the last control tick ignored /line_idx
        self.patch_in_view = True
        self.held_turn = 0.0       # turn rate kept while /line_idx is not trusted (LINE only)
        self.ignored = 0           # ignored /line_idx readings since the last log line
        self.pose = None
        self.line_time = self.rgb_time = self.odom_time = None
        self.last_warning = float('-inf')
        self.pub = self.create_publisher(TwistStamped if CMD_VEL_STAMPED else Twist, '/cmd_vel', 10)
        self.belief_pub = self.create_publisher(Float64MultiArray, '/belief', 10)
        self.create_timer(0.5, self.publish_belief)
        self.create_subscription(UInt32, '/line_idx', self.on_line, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/mean_img_rgb', self.on_rgb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(1/CONTROL_HZ, self.control)
        what = f'Targets: {self.delivery.remaining}' if deliver else 'DRIVE TEST: no deliveries'
        self.get_logger().info(f'{what}. Uniform belief. Waiting for /line_idx, /mean_img_rgb and /odom.')

    # ---- sensors ----
    def fresh(self, now):
        return (sensors_fresh(now, self.line_time, self.rgb_time, STALE_SECONDS)
                and self.odom_time is not None and 0 <= now-self.odom_time <= STALE_SECONDS)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in values) or sum(v*v for v in values[2:]) < 1e-12:
            return
        # Same yaw extraction as labs/lab_0/lab_0/odometry.py.
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        self.pose = (p.x, p.y, yaw)
        self.odom_time = time.monotonic()

    def on_line(self, msg):
        if not 0 <= msg.data <= 639:
            return
        self.line_time = time.monotonic()
        if self.mode != 'LINE' or self.delivery.phase != 'FOLLOW':
            return   # on a patch the brightest column is a bright spot on the patch, not the tape
        self.line_ok = self.guard.check(msg.data, self.patch_in_view)
        if self.line_ok:
            self.line_idx = msg.data
            self.new_reading = True
        else:
            self.ignored += 1

    def on_rgb(self, msg):
        if not valid_rgb(msg.data):
            return
        now = time.monotonic()
        if not self.fresh(now):
            self.reset_pending()         # frames across a sensor dropout are not consecutive
        self.rgb_time = now
        if self.finished or not self.fresh(now):
            return
        self.color = classify(msg.data, self.means, PATCH_MAX_DIST)
        line = confirmed_line(msg.data, self.means, LINE_MAX_DIST)
        self.patch_in_view = not line
        if self.mode == 'START':
            self.start_colors.append(self.color)
            if len(self.start_colors) >= START_FRAMES:
                self.start()
            return
        if self.delivery.phase != 'FOLLOW':
            self.reset_pending()         # turning on the spot: these views are not offices
            return
        # Steering: tape or not (any colour, recognised or not)
        if line:
            self.no_tape_seen = False
            self.not_tape_frames = 0
            self.tape_frames += 1
            self.tape_since = now if self.tape_since is None else self.tape_since
        else:
            self.tape_frames, self.tape_since = 0, None
            self.not_tape_frames += 1
        # Counting: D2's Route, one measurement per recognised patch
        measurement = self.route.observe(self.color, now, line)
        not_tape = self.not_tape_frames >= DEBOUNCE and not self.no_tape_seen
        if self.mode == 'LINE' and (not_tape or measurement is not None):
            self.start_cross('Not the tape' if measurement is None else f'Office seen ({measurement})')
        if measurement is not None:
            self.on_measurement(measurement)
        if (self.mode == 'CROSS' and self.tape_frames >= DEBOUNCE
                and now-self.tape_since >= LINE_CONFIRM_SECONDS):
            self.start_line('Tape seen again')

    def reset_pending(self):
        self.route.reset_pending()
        self.tape_frames = self.not_tape_frames = 0
        self.tape_since = None

    # ---- mode switches ----
    def start(self):
        patches = [c for c in self.start_colors if c != 'line']
        self.start_cross('Start')
        if 2*len(patches) > len(self.start_colors):
            self.on_measurement(max(patches, key=patches.count))
        else:
            self.get_logger().info(f'Start: no office colour under the camera ({self.start_colors}); '
                                   'the first measurement is the next office.')

    def start_cross(self, why):
        self.mode = 'CROSS'
        self.heading = self.pose[2]
        self.cross_from = self.pose[:2]
        self.get_logger().info(f'{why}: CROSS, straight on at heading '
                               f'{math.degrees(self.heading):.0f} deg until the tape is seen')

    def start_line(self, why):
        self.mode = 'LINE'
        self.pid.reset()
        self.pid_time = None
        self.turn = self.held_turn = 0.0
        self.was_holding = True
        self.line_ok = self.new_reading = False   # steer only on /line_idx readings from now on
        self.guard = LineGuard(LINE_MAX_JUMP, LINE_REACQUIRE, self.guard.good, PATCH_LINE_MAX_JUMP)
        self.get_logger().info(f'{why}: LINE, following the tape')

    # ---- localization and delivery ----
    def publish_belief(self):
        msg = Float64MultiArray()
        msg.data = list(self.bayes.belief)
        self.belief_pub.publish(msg)

    def on_measurement(self, measurement):
        self.bayes.observe(measurement)
        self.publish_belief()
        self.get_logger().info(f'Patch {self.bayes.patches}: measurement={measurement}')
        for office, probability in enumerate(self.bayes.belief, FIRST_OFFICE):
            self.get_logger().info(f'Office {office:2}: {probability:.3f} {"#" * round(40*probability)}')
        office, probability = self.bayes.best()
        confident = ' CONFIDENT' if probability > CONFIDENT_P else ''
        self.get_logger().info(f'Best guess: office {office} (p = {probability:.2f}){confident}')
        if not self.deliver_mail:
            return
        if self.delivery.consider(office, probability, self.pose):
            self.get_logger().info(f'DELIVERING to office {office}: {PATCH_CENTER_DIST:.2f} m on, then turn')
        elif office in self.delivery.remaining:
            self.get_logger().info(f'NOT delivering to target office {office}: not sure enough yet '
                                   f'(p = {probability:.2f} < {DELIVER_P}). Next lap.')

    # ---- control loop ----
    def publish_velocity(self, speed=0.0, turn=0.0):
        if CMD_VEL_STAMPED:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            twist = msg.twist
        else:
            msg = twist = Twist()
        twist.linear.x = float(speed)
        twist.angular.z = float(turn)
        self.pub.publish(msg)

    def control(self):
        now = time.monotonic()
        if self.finished:
            self.publish_velocity()
            return
        if not self.fresh(now):
            self.publish_velocity()
            self.pid.reset()
            self.pid_time = None
            self.turn = self.held_turn = 0.0
            self.reset_pending()
            if now-self.last_warning >= WARNING_INTERVAL:
                self.get_logger().warning('STOPPED: waiting for fresh /line_idx, /mean_img_rgb AND /odom (<= 1 s).')
                self.last_warning = now
            return
        if self.mode == 'START':
            self.publish_velocity()      # reading the start colour
            return
        if self.delivery.phase != 'FOLLOW':
            self.deliver(now)
            return
        if self.mode == 'CROSS':
            travelled = math.dist(self.pose[:2], self.cross_from)
            if travelled <= CROSS_MAX_DIST or self.color != 'line':
                self.publish_velocity(SPEED, heading_turn(self.heading, self.pose[2],
                                                          HEADING_GAIN, HEADING_MAX_TURN))
                return
            self.get_logger().warning(f'No tape colour {CROSS_MAX_DIST:.2f} m after the patch: '
                                      'following the line anyway. Recalibrate "line" if this repeats.')
            self.route.state = 'FOLLOW_LINE'   # count the next recognised patch
            self.no_tape_seen = True           # only a recognised patch starts CROSS until then
            self.start_line('Safety')
        self.follow_line(now)

    def deliver(self, now):
        speed, turn = self.delivery.step(self.pose, now)
        self.publish_velocity(speed, turn)
        if self.delivery.warning:
            self.get_logger().warning(self.delivery.warning)
            self.delivery.warning = None
        if self.delivery.phase in ('FOLLOW', 'DONE'):
            office, count = self.delivery.delivered[-1], len(self.delivery.delivered)
            self.get_logger().info(f'Delivered to office {office} ({count} of 3)')
            if self.delivery.phase == 'DONE':
                self.finished = True
                self.publish_velocity()
                self.get_logger().info(f'All deliveries complete: {self.delivery.delivered}. Staying stopped.')
            else:
                self.cross_from = self.pose[:2]   # still on the office: CROSS on at the same heading

    def follow_line(self, now):
        """D2's line following, with the PID updated once per new /line_idx reading."""
        if self.line_ok:
            if self.was_holding:
                self.pid.previous = None   # no derivative kick from the readings we skipped
            self.was_holding = False
            if self.new_reading:           # the camera is slower than this loop: a repeated
                # reading would make the derivative spike, so update only on new readings
                pid_dt = PID_MAX_DT if self.pid_time is None else min(now-self.pid_time, PID_MAX_DT)
                self.turn = self.pid.update(CENTER-self.line_idx, max(pid_dt, 1e-3))
                self.held_turn += HOLD_SMOOTHING * (self.turn - self.held_turn)
                self.pid_time, self.new_reading = now, False
            turn = self.turn
        else:
            turn = self.held_turn      # /line_idx jumped onto a patch: keep turning as before
            self.was_holding = True
        if self.ignored and now-self.last_warning >= WARNING_INTERVAL:
            self.get_logger().info(f'Ignored {self.ignored} /line_idx jumps (not the tape), '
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


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('targets', nargs=3, type=int, metavar='OFFICE')
    options = parser.parse_args(remove_ros_args(args=args)[1:])
    try:
        validate_targets(options.targets)
    except ValueError as exc:
        parser.error(str(exc))
    run(args, options.targets, deliver=True)


def drive_main(args=None):
    """ros2 run mail_robot drive_test: the same driving and localization, never delivers."""
    run(args, [FIRST_OFFICE, FIRST_OFFICE+1, FIRST_OFFICE+2], deliver=False)


def run(args, targets, deliver):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = MailRobot(targets, deliver)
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
