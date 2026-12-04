"""Callback integration with small ROS stubs; does not test ROS transport/hardware."""
import copy
import importlib
from pathlib import Path
import sys
import types
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent/'src/mail_robot'))
NS = types.SimpleNamespace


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
        return NS(now=lambda: NS(to_msg=lambda: 'timestamp'))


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
    }.items():
        module = types.ModuleType(name)
        module.__dict__.update(attributes)
        modules[name] = module
    with patch.dict(sys.modules, modules):
        node_module = importlib.import_module('mail_robot.mail_robot')
        logic = importlib.import_module('mail_robot.logic')
        now = [100.0]
        with patch.object(node_module.time, 'monotonic', lambda: now[0]), \
             patch.object(node_module.time, 'sleep', lambda _: None), \
             patch.object(node_module, 'load_colors', lambda: (logic.DEFAULT_COLORS, None)):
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
                # A target wins even below 70%; exact ties retain the existing first maximum.
                robot.on_measurement('green')
                assert robot.bayes.best()[0] == 3
                assert robot.bayes.best()[1] < .7
                assert robot.delivery.phase == 'CENTER'
                assert robot.bayes.patches == 1
                # Compare all offices, not just targets: best office 3 is not a target here.
                non_target = node_module.MailRobot([4, 5, 6])
                non_target.on_odom(pose_msg)
                non_target.on_measurement('green')
                assert non_target.bayes.best()[0] == 3
                assert non_target.delivery.phase == 'FOLLOW'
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
    print('Node callback and stop checks passed (ROS stubbed).')


if __name__ == '__main__':
    main()
