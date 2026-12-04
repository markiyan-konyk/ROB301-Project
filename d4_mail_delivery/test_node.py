"""Callback integration with small ROS stubs; does not test ROS transport/hardware."""
import copy
import importlib
import math
from pathlib import Path
import sys
import types
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent/'src/mail_robot'))
NS = types.SimpleNamespace
ROS_TIME = [100.0]


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(copy.deepcopy(msg))


class Node:
    def __init__(self, name):
        self.name = name

    def create_publisher(self, *args):
        return Publisher()

    def create_subscription(self, *args):
        pass

    def create_timer(self, *args):
        pass

    def get_logger(self):
        return NS(info=lambda msg: None, warning=lambda msg: None)

    def get_clock(self):
        return NS(now=lambda: NS(to_msg=lambda: 'timestamp', nanoseconds=int(ROS_TIME[0]*1e9)))


class TwistStamped:
    def __init__(self):
        self.header = NS(stamp=None)
        self.twist = NS(linear=NS(x=0), angular=NS(z=0))


def main():
    modules = {}
    for name, attributes in {
        'rclpy': {}, 'rclpy.node': {'Node': Node},
        'rclpy.qos': {'qos_profile_sensor_data': object()},
        'rclpy.signals': {'SignalHandlerOptions': NS(NO=0)},
        'rclpy.utilities': {'remove_ros_args': lambda args=None: sys.argv if args is None else args},
        'std_msgs': {}, 'std_msgs.msg': {'UInt32': NS, 'Float64MultiArray': NS},
        'geometry_msgs': {}, 'geometry_msgs.msg': {'TwistStamped': TwistStamped},
        'nav_msgs': {}, 'nav_msgs.msg': {'Odometry': NS},
        'sensor_msgs': {}, 'sensor_msgs.msg': {'Image': NS},
    }.items():
        module = types.ModuleType(name)
        module.__dict__.update(attributes)
        modules[name] = module
    with patch.dict(sys.modules, modules):
        node_module = importlib.import_module('mail_robot.mail_robot')
        logic = importlib.import_module('mail_robot.logic')
        now = ROS_TIME
        with patch.object(node_module.time, 'monotonic', lambda: now[0]), \
             patch.object(node_module.time, 'sleep', lambda _: None), \
             patch.object(node_module, 'load_colors', lambda: (logic.DEFAULT_COLORS, None)), \
             patch.object(node_module, 'ALIGN_ENABLED', False):
            node = node_module.Localizer(stop_after=2)
            node.control()
            assert node.pub.messages[-1].twist.linear.x == 0

            def frame(color):
                now[0] += .1
                node.on_line(NS(data=320))
                node.on_rgb(NS(data=logic.DEFAULT_COLORS[color]))
                node.control()

            for _ in range(8):
                frame('blue')
            assert node.bayes.patches == 1
            assert len(node.belief_pub.messages[-1].data) == 11
            assert node.pub.messages[-1].twist.linear.x == .05
            # Timeout stops before processing more frames; recovery must not duplicate start.
            now[0] += 2
            node.control()
            assert node.pub.messages[-1].twist.linear.x == 0
            for _ in range(15):
                frame('line')
            for _ in range(8):
                frame('green')
            assert node.bayes.patches == 2 and node.finished
            for _ in range(20):
                frame('blue')
            assert node.bayes.patches == 2
            assert node.pub.messages[-1].twist.linear.x == 0
            node.stop()
            assert all(m.twist.linear.x == m.twist.angular.z == 0 for m in node.pub.messages[-5:])
            assert all(m.header.stamp == 'timestamp' for m in node.pub.messages)
            if hasattr(node_module, 'MailRobot'):
                robot = node_module.MailRobot([3, 7, 10])
                robot.line_time = robot.rgb_time = now[0]
                robot.control()
                assert robot.pub.messages[-1].twist.linear.x == 0  # Missing odom.
                pose_msg = NS(pose=NS(pose=NS(position=NS(x=0., y=0.),
                                              orientation=NS(x=0., y=0., z=0., w=1.))))
                robot.on_odom(pose_msg)
                robot.control()
                assert robot.pub.messages[-1].twist.linear.x == .05
                # A target wins even below the old 70% cutoff (including tied maxima).
                robot.on_measurement('green')
                assert robot.bayes.best()[0] == 3
                assert robot.bayes.best()[1] < .7
                assert robot.delivery.phase == 'CENTER'
                assert robot.bayes.patches == 1
                non_target = node_module.MailRobot([4, 5, 6])
                non_target.on_odom(pose_msg)
                non_target.on_measurement('green')
                assert non_target.bayes.best()[0] == 3
                assert non_target.delivery.phase == 'FOLLOW'  # Do not choose only among targets.
                for phase in ('CENTER', 'TURN_LEFT', 'PAUSE', 'TURN_BACK'):
                    robot.delivery.phase = phase
                    robot.line_time = robot.rgb_time = now[0]
                    robot.odom_time = now[0]-2
                    robot.control()
                    msg = robot.pub.messages[-1]
                    assert msg.twist.linear.x == msg.twist.angular.z == 0
                robot.delivery.phase = 'TURN_LEFT'
                for _ in range(20):
                    now[0] += .1
                    robot.on_line(NS(data=320))
                    robot.on_odom(pose_msg)
                    robot.on_rgb(NS(data=logic.DEFAULT_COLORS['orange']))
                assert robot.bayes.patches == 1  # Camera views during turns are ignored.
                robot.delivery.phase = 'FOLLOW'   # back after the turn: D2 switching again
                for _ in range(15):
                    now[0] += .1
                    robot.on_line(NS(data=320))
                    robot.on_odom(pose_msg)
                    robot.on_rgb(NS(data=logic.DEFAULT_COLORS['line']))
                    robot.control()
                assert robot.route.state == 'FOLLOW_LINE'
                assert robot.pub.messages[-1].twist.linear.x == .05
                for _ in range(8):
                    now[0] += .1
                    robot.on_line(NS(data=320))
                    robot.on_odom(pose_msg)
                    robot.on_rgb(NS(data=logic.DEFAULT_COLORS['blue']))
                assert robot.bayes.patches == 2  # next office measured

            # Exercise alignment with real synthetic images and the real edge detector.
            with patch.object(node_module, 'ALIGN_ENABLED', True):
                def fresh(robot, yaw=0.0):
                    now[0] += .1
                    robot.on_line(NS(data=320))
                    pose_msg.pose.pose.orientation.z = math.sin(yaw/2)
                    pose_msg.pose.pose.orientation.w = math.cos(yaw/2)
                    robot.on_odom(pose_msg)
                    robot.rgb_time = now[0]

                def picture(robot, slope=0.0, visible=True, capture_age=0.0):
                    width, height = 160, 120
                    data = bytearray()
                    for y in range(height):
                        for x in range(width):
                            inside = visible and 16 <= x < 144 and 16 <= y < 72+slope*(x-80)
                            data.extend(logic.DEFAULT_COLORS['green' if inside else 'line'])
                    now[0] += .02
                    timestamp = int((now[0]-capture_age)*1e9)
                    msg = NS(header=NS(stamp=NS(sec=timestamp//1_000_000_000,
                                               nanosec=timestamp%1_000_000_000)),
                             data=data, width=width, height=height, step=width*3, encoding='rgb8')
                    robot.on_image(msg)
                    return msg

                for targets, delivery_expected in (([3, 7, 10], True), ([4, 5, 6], False)):
                    aligned = node_module.MailRobot(targets)
                    fresh(aligned)
                    # Feed the normal callback chain: alignment must fire once per patch.
                    for _ in range(8):
                        fresh(aligned)
                        aligned.on_rgb(NS(data=logic.DEFAULT_COLORS['green']))
                    assert aligned.alignment_phase == 'ALIGN'
                    assert aligned.bayes.patches == 1
                    assert aligned.delivery.phase == 'FOLLOW'  # target turn waits for alignment
                    picture(aligned, .25)
                    aligned.control()
                    assert aligned.pub.messages[-1].twist.linear.x == 0
                    assert -node_module.ALIGN_MAX_TURN <= aligned.pub.messages[-1].twist.angular.z < 0
                    # Missing/unreliable edge stops rotation immediately.
                    fresh(aligned)
                    picture(aligned, visible=False)
                    aligned.control()
                    assert aligned.pub.messages[-1].twist.angular.z == 0
                    for i in range(node_module.ALIGN_FRAMES):
                        fresh(aligned, -.1)
                        msg = picture(aligned)
                        aligned.on_image(msg)  # duplicate must not count twice
                        assert aligned.edge_frames == i+1
                        aligned.on_rgb(NS(data=logic.DEFAULT_COLORS['orange']))
                        aligned.control()
                        if i < node_module.ALIGN_FRAMES-1:
                            assert aligned.alignment_phase == 'ALIGN'
                    assert aligned.bayes.patches == 1
                    assert aligned.alignment_phase is None
                    assert aligned.delivery.phase == ('CENTER' if delivery_expected else 'FOLLOW')
                    if delivery_expected:
                        assert abs(aligned.delivery.origin[2]+.1) < 1e-9
                    else:
                        fresh(aligned, -.1)
                        aligned.control()
                        assert aligned.pub.messages[-1].twist.linear.x > 0
                    # Still viewing the same office must not trigger alignment again.
                    for _ in range(8):
                        fresh(aligned, -.1)
                        aligned.on_rgb(NS(data=logic.DEFAULT_COLORS['green']))
                    assert aligned.alignment_phase is None
                    assert aligned.bayes.patches == 1

                # A stale image must not sustain a turn even when other sensors are fresh.
                fallback = node_module.MailRobot([4, 5, 6])
                fresh(fallback)
                fallback.on_measurement('green')
                picture(fallback, -.25)
                fallback.control()
                assert fallback.pub.messages[-1].twist.angular.z > 0
                now[0] += node_module.ALIGN_IMAGE_STALE
                fresh(fallback, .1)
                fallback.control()
                assert fallback.pub.messages[-1].twist.angular.z == 0
                # Losing required odometry stops alignment, too.
                fallback.odom_time = now[0]-2
                fallback.control()
                assert fallback.pub.messages[-1].twist.angular.z == 0
                now[0] += node_module.ALIGN_TIMEOUT
                fresh(fallback, .1)
                fallback.control()
                assert fallback.alignment_phase == 'RESTORE'
                assert fallback.pub.messages[-1].twist.angular.z < 0
                fresh(fallback, 0)
                fallback.control()
                assert fallback.alignment_phase is None
                assert fallback.delivery.phase == 'FOLLOW'

                # Failed alignment on a curve preserves the original tape reference/turn.
                curve = node_module.MailRobot([4, 5, 6])
                fresh(curve)
                for idx in (340, 360, 380):
                    curve.on_line(NS(data=idx))
                curve.control()
                original_turn = curve.pub.messages[-1].twist.angular.z
                assert original_turn < 0
                curve.on_measurement('green')
                now[0] += node_module.ALIGN_TIMEOUT
                fresh(curve)
                curve.control()
                assert curve.alignment_phase is None and curve.guard.good == 380
                curve.control()
                assert curve.pub.messages[-1].twist.angular.z == original_turn

                # Increasing but old capture timestamps must not count as fresh images.
                delayed = node_module.MailRobot([4, 5, 6])
                fresh(delayed)
                delayed.on_measurement('green')
                for _ in range(node_module.ALIGN_FRAMES):
                    picture(delayed, capture_age=.2)  # recent, but captured before alignment
                    assert delayed.edge_frames == 0 and delayed.edge_angle is None
                    delayed.control()
                    assert delayed.alignment_phase == 'ALIGN'
                    assert delayed.pub.messages[-1].twist.angular.z == 0
                now[0] += .6
                picture(delayed, capture_age=.5)  # captured after start, but now too old
                assert delayed.edge_frames == 0
                picture(delayed, capture_age=-.1)  # future-dated frame cannot poison ordering
                assert delayed.edge_frames == 0
                picture(delayed)
                assert delayed.edge_frames == 1

                # An accepted delayed frame expires based on capture time, not receipt.
                now[0] += .4
                fresh(delayed)
                picture(delayed, .25, capture_age=.35)
                delayed.control()
                assert delayed.pub.messages[-1].twist.angular.z < 0
                now[0] += .06
                delayed.control()
                assert delayed.pub.messages[-1].twist.angular.z == 0

                # No image at all: bounded wait, then continue without pretending to align.
                missing = node_module.MailRobot([3, 7, 10])
                fresh(missing)
                missing.on_measurement('green')
                now[0] += node_module.ALIGN_TIMEOUT
                fresh(missing)
                missing.control()
                assert missing.alignment_phase is None and missing.delivery.phase == 'CENTER'

                # A correction that reaches its yaw limit is undone; failure to undo stops.
                limited = node_module.MailRobot([4, 5, 6])
                fresh(limited)
                limited.on_measurement('green')
                fresh(limited, node_module.ALIGN_MAX_YAW+.01)
                limited.control()
                assert limited.alignment_phase == 'RESTORE'
                now[0] += node_module.ALIGN_RESTORE_TIMEOUT
                fresh(limited, node_module.ALIGN_MAX_YAW+.01)
                limited.control()
                assert limited.finished
                assert limited.pub.messages[-1].twist.linear.x == limited.pub.messages[-1].twist.angular.z == 0
    print('Node callback and stop checks passed (ROS stubbed).')


if __name__ == '__main__':
    main()
