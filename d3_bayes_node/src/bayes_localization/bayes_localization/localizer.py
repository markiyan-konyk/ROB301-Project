"""D3: drive the loop like D2 and localize with a Bayes filter over offices 2..12."""
import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64MultiArray, UInt32

from .logic import (PID, BayesLocalizer, PatchVotes, Route, belief_text, calibration_warnings,
                    classify, confirmed_line, load_colors, sensors_fresh, valid_rgb)

# ---- Map: offices 2..12 in driving order (EDIT on demo day) ----
MAP = ['yellow', 'green', 'blue', 'orange', 'orange', 'green', 'blue', 'orange', 'yellow', 'green', 'blue']
#        2         3        4       5         6         7        8       9         10        11       12

# ---- Measurement model p(z | true colour) (Table 2). Columns: TRUE blue, green, yellow, orange.
# Replace the blue/green numbers with what color_monitor shows on our robot (README).
MEASUREMENT_MODEL = {
    'blue':    (0.60, 0.20, 0.05, 0.05),
    'green':   (0.20, 0.60, 0.05, 0.05),
    'yellow':  (0.05, 0.05, 0.65, 0.20),
    'orange':  (0.05, 0.05, 0.15, 0.60),
    'nothing': (0.10, 0.10, 0.10, 0.10),
}

# ---- Tunable constants (Remote PC); driving values are D2's ----
SPEED = 0.05           # forward speed on straight tape [m/s]
KP = 0.003             # [rad/s per pixel]; was 0.002, too weak in the corners
KI = 0.0
KD = 0.0
MAX_TURN = 0.8         # [rad/s]; was 0.5
TURN_SLOWDOWN = 0.6    # in the sharpest turn, speed drops to (1 - 0.6) = 40% of SPEED
STEER_ON_PATCH = True  # keep following the tape while a patch is in view
CENTER = 320
DEBOUNCE = 4           # consecutive frames needed to switch between patch and line
PATCH_CONFIRM_SECONDS = 0.5  # sustained patch readings before counting an arrival
LINE_CONFIRM_SECONDS = 1.0   # sustained real tape/floor before allowing another arrival
LINE_MAX_DIST = 25.0         # RGB distance to calibrated line; unknown is not a line gap
PATCH_MAX_DIST = 25.0  # RGB distance to a calibrated patch colour to count as that patch
VOTE_FRAMES = 8        # measurement z = majority of a patch's first 8 patch frames
VOTE_MIN_SHARE = 0.6   # ... and 'nothing' if the majority is below 60 %
CONFIDENT_P = 0.8
CONTROL_HZ = 20.0
STALE_SECONDS = 1.0
WARNING_INTERVAL = 2.0


class Localizer(Node):
    def __init__(self, offices):
        super().__init__('localizer')
        self.route = Route(offices, DEBOUNCE, PATCH_CONFIRM_SECONDS, LINE_CONFIRM_SECONDS)
        self.pid = PID(KP, KI, KD, MAX_TURN)
        self.bayes = BayesLocalizer(MAP, MEASUREMENT_MODEL)
        self.votes = PatchVotes(VOTE_FRAMES, VOTE_MIN_SHARE)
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
        self.create_subscription(UInt32, '/line_idx', self.on_line, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/mean_img_rgb', self.on_rgb, qos_profile_sensor_data)
        self.create_timer(1/CONTROL_HZ, self.control)
        self.create_timer(1.0, self.publish_belief)   # so belief_plot started later shows it too
        self.get_logger().info(f'MAP (offices 2..12): {MAP}')
        self.get_logger().info('Start on a patch; belief is uniform. Waiting for both camera topics.')

    def on_line(self, msg):
        if 0 <= msg.data <= 639:
            self.line_idx = msg.data
            self.line_time = time.monotonic()

    def on_rgb(self, msg):
        if not valid_rgb(msg.data):
            return
        now = time.monotonic()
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
            self.votes.start(self.route.votes)   # the frames that confirmed this patch
            color = None
        z = self.votes.add(color, self.route.state == 'ON_PATCH')
        if z is not None:
            self.bayes_step(z)
        if reached and self.route.state == 'DONE':
            self.publish_velocity()
            self.get_logger().info(f'Stopped after {self.route.count} offices')

    def bayes_step(self, z):
        first = self.bayes.patches == 0
        self.bayes.step(z)
        what = 'start patch: update only' if first else 'predict(u=+1) + update'
        print(f'\n=== Patch {self.bayes.patches}: z = {z}  ({what}) ===\n'
              + belief_text(self.bayes.belief, CONFIDENT_P), flush=True)
        self.publish_belief()

    def publish_belief(self):
        self.belief_pub.publish(Float64MultiArray(data=[float(v) for v in self.bayes.belief]))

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
        if self.route.state == 'DONE':
            self.publish_velocity()
            return
        if not sensors_fresh(now, self.line_time, self.rgb_time, STALE_SECONDS):
            self.publish_velocity()
            self.pid.reset()
            self.route.reset_pending()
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


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('N', nargs='?', type=int, default=None,
                        help='stop after N offices (default: run until Ctrl+C)')
    options = parser.parse_args(remove_ros_args(args=args)[1:])
    if options.N is not None and options.N < 1:
        parser.error('N must be a positive integer')
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = Localizer(options.N or 10**9)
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
