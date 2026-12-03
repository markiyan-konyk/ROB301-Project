"""D4: from a random start patch, deliver mail to 3 offices (Bayes localization + line following).

    ros2 run mail_robot mail_robot 3 7 10
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, UInt32

from .logic import (PID, BayesLocalizer, Delivery, LineGuard, PatchVotes, Route, belief_text, best_office,
                    calibration_warnings, classify, confirmed_line, load_colors, parse_targets,
                    sensors_fresh, valid_rgb, yaw_from_quaternion)

# ---- Map: offices 2..12 in driving order (EDIT on demo day) ----
MAP = ['yellow', 'green', 'blue', 'orange', 'orange', 'green', 'blue', 'orange', 'yellow', 'green', 'blue']
#        2         3        4       5         6         7        8       9         10        11       12

# ---- Measurement model p(z | true colour) (Table 2). Columns: TRUE blue, green, yellow, orange.
# Use the same numbers as in D3 once measured (d3_bayes_node/README.md).
MEASUREMENT_MODEL = {
    'blue':    (0.60, 0.20, 0.05, 0.05),
    'green':   (0.20, 0.60, 0.05, 0.05),
    'yellow':  (0.05, 0.05, 0.65, 0.20),
    'orange':  (0.05, 0.05, 0.15, 0.60),
    'nothing': (0.10, 0.10, 0.10, 0.10),
}

# ---- Delivery ----
DELIVER_P = 0.7          # deliver only if p(best office) >= this and it is a remaining target
PATCH_CENTER_DIST = 0.10 # [m] drive straight this far (odom) after deciding, to be on the office
ANGULAR_SPEED = 0.4      # [rad/s] for the 90 deg turns
YAW_TOL = 0.03           # [rad] (~2 deg) turn accuracy
PAUSE_SECONDS = 2.0
ODOM_STALE_SECONDS = 1.0

# ---- Tunable constants (Remote PC); driving values are D2's ----
SPEED = 0.05           # forward speed on straight tape [m/s]
KP = 0.003             # [rad/s per pixel]; was 0.002, too weak in the corners
KI = 0.0
KD = 0.0
MAX_TURN = 0.8         # [rad/s]; was 0.5
TURN_SLOWDOWN = 0.6    # in the sharpest turn, speed drops to (1 - 0.6) = 40% of SPEED
LINE_MAX_JUMP = 60     # [px] a /line_idx jump bigger than this is the patch, not the tape:
                       # ignore it and keep the previous turn rate (fixes spinning at offices)
LINE_REACQUIRE = 5     # with no patch in view, accept a new tape position after 5 steady readings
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
VOTE_FRAMES = 8        # measurement z = majority of a patch's first 8 patch frames
VOTE_MIN_SHARE = 0.6   # ... and 'nothing' if the majority is below 60 %
CONFIDENT_P = 0.8
CONTROL_HZ = 20.0
STALE_SECONDS = 1.0
WARNING_INTERVAL = 2.0


class MailRobot(Node):
    def __init__(self, targets):
        super().__init__('mail_robot')
        self.targets = list(targets)       # remaining
        self.delivered = []                # (office, offices passed, seconds)
        self.delivery = None               # running Delivery manoeuvre, or None
        self.finished = False
        self.route = Route(10**9, DEBOUNCE, PATCH_CONFIRM_SECONDS, LINE_CONFIRM_SECONDS)
        self.pid = PID(KP, KI, KD, MAX_TURN)
        self.bayes = BayesLocalizer(MAP, MEASUREMENT_MODEL)
        self.votes = PatchVotes(VOTE_FRAMES, VOTE_MIN_SHARE)
        self.means, warning = load_colors()
        if warning:
            self.get_logger().warning(warning)
        for warning in calibration_warnings(self.means):
            self.get_logger().warning(warning)
        self.line_time = self.rgb_time = self.odom_time = None
        self.line_idx = CENTER
        self.guard = LineGuard(LINE_MAX_JUMP, LINE_REACQUIRE, CENTER)
        self.line_ok = True        # latest /line_idx is the tape
        self.patch_in_view = True  # the robot starts on a patch
        self.held_turn = 0.0       # turn rate kept while /line_idx is not trusted
        self.ignored = 0           # ignored /line_idx readings since the last log line
        self.pose = (0.0, 0.0, 0.0)
        self.t0 = self.last_tick = time.monotonic()
        self.last_warning = float('-inf')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.belief_pub = self.create_publisher(Float64MultiArray, '/belief', 10)
        self.create_subscription(UInt32, '/line_idx', self.on_line, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/mean_img_rgb', self.on_rgb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(1/CONTROL_HZ, self.control)
        self.create_timer(1.0, self.publish_belief)
        self.get_logger().info(f'MAP (offices 2..12): {MAP}')
        self.get_logger().info(f'Targets: {self.targets}. Waiting for both camera topics.')

    # ---- sensors ----
    def on_line(self, msg):
        if 0 <= msg.data <= 639:
            self.line_time = time.monotonic()
            if self.delivery is not None:
                return      # turning on the spot: the tape sweeps across the image, ignore it
            self.line_ok = self.guard.check(msg.data, self.patch_in_view)
            if self.line_ok:
                self.line_idx = msg.data
            else:
                self.ignored += 1

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))
        self.odom_time = time.monotonic()

    def on_rgb(self, msg):
        if not valid_rgb(msg.data):
            return
        now = time.monotonic()
        if self.delivery is not None or self.finished:
            self.rgb_time = now        # the turn shows floor/patch: not route information
            return
        # Anything but plain tape/floor in the colour view: a patch is (partly) in view
        self.patch_in_view = not confirmed_line(msg.data, self.means, LINE_MAX_DIST)
        if not sensors_fresh(now, self.line_time, self.rgb_time, STALE_SECONDS):
            self.route.reset_pending()
        self.rgb_time = now
        if not sensors_fresh(now, self.line_time, self.rgb_time, STALE_SECONDS):
            return
        old_state = self.route.state
        color = classify(msg.data, self.means, PATCH_MAX_DIST)
        reached = self.route.observe(color, now,
                                     line_confirmed=confirmed_line(msg.data, self.means, LINE_MAX_DIST))
        if old_state != self.route.state:
            self.pid.reset()
        if reached:
            self.get_logger().info(f'Office #{self.route.count} reached (camera: {reached})')
            self.votes.start(self.route.votes)
            color = None
        z = self.votes.add(color, self.route.state == 'ON_PATCH')
        if z is not None:
            self.bayes_step(z)

    # ---- Bayes + delivery decision ----
    def bayes_step(self, z):
        first = self.bayes.patches == 0
        self.bayes.step(z)
        what = 'start patch: update only' if first else 'predict(u=+1) + update'
        print(f'\n=== Patch {self.bayes.patches}: z = {z}  ({what}) ===\n'
              + belief_text(self.bayes.belief, CONFIDENT_P), flush=True)
        self.publish_belief()
        office, p = best_office(self.bayes.belief)
        if office not in self.targets:
            return
        if p < DELIVER_P:
            self.get_logger().info(f'Maybe at target {office}, but p = {p:.2f} < {DELIVER_P}: '
                                   'keep going (it will come round again)')
            return
        self.get_logger().info(f'At target office {office} (p = {p:.2f}): delivering')
        self.delivery_office = office
        self.delivery = Delivery(PATCH_CENTER_DIST, SPEED, ANGULAR_SPEED, PAUSE_SECONDS, YAW_TOL)

    def finish_delivery(self):
        office = self.delivery_office
        self.targets.remove(office)
        self.delivered.append((office, self.route.count, time.monotonic() - self.t0))
        self.get_logger().info(f'Delivered to office {office} ({len(self.delivered)} of 3)')
        self.delivery = None
        self.route.reset_pending()      # ignore what the camera saw during the turns
        self.pid.reset()
        if not self.targets:
            self.finished = True
            self.publish_velocity()
            print('\n=== ALL 3 DELIVERIES DONE ===', flush=True)
            for k, (o, passed, t) in enumerate(self.delivered, 1):
                print(f'  {k}. office {o}  (after {passed} offices, {t:.0f} s)', flush=True)
            print('Robot stopped. Ctrl+C to exit.', flush=True)

    def publish_belief(self):
        self.belief_pub.publish(Float64MultiArray(data=[float(v) for v in self.bayes.belief]))

    # ---- motion ----
    def publish_velocity(self, speed=0.0, turn=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(speed)
        msg.twist.angular.z = float(turn)
        self.pub.publish(msg)

    def warn(self, now, text):
        if now-self.last_warning >= WARNING_INTERVAL:
            self.get_logger().warning(text)
            self.last_warning = now

    def control(self):
        now = time.monotonic()
        dt = max(now-self.last_tick, 1e-6)
        self.last_tick = now
        if self.finished:
            self.publish_velocity()
            return
        if self.delivery is not None:
            if self.odom_time is None or now - self.odom_time > ODOM_STALE_SECONDS:
                self.publish_velocity()
                self.warn(now, 'STOPPED: delivering but no fresh /odom (is bringup running?)')
                return
            speed, turn = self.delivery.update(now, *self.pose)
            self.publish_velocity(speed, turn)
            if self.delivery.done:
                self.finish_delivery()
            return
        if not sensors_fresh(now, self.line_time, self.rgb_time, STALE_SECONDS):
            self.publish_velocity()
            self.pid.reset()
            self.held_turn = 0.0
            self.route.reset_pending()
            self.warn(now, 'STOPPED: waiting for fresh /line_idx AND /mean_img_rgb (<= 1 s).')
            return
        if self.line_ok:
            turn = self.pid.update(CENTER-self.line_idx, dt)
            self.held_turn += HOLD_SMOOTHING * (turn - self.held_turn)
        else:
            turn = self.held_turn      # /line_idx jumped onto a patch: keep turning as before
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


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('targets', nargs='*', help='3 different target offices in 2..12')
    options = parser.parse_args(remove_ros_args(args=args)[1:])
    try:
        targets = parse_targets(options.targets)
    except ValueError as exc:
        parser.error(f'{exc} (got: {" ".join(options.targets) or "nothing"})')
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = MailRobot(targets)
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
