"""Drive the real D4 node through its callbacks on a simulated course (ROS stubbed).

Plain Python, no ROS. The course is the map unrolled onto straight tape: 20 cm patches every
70 cm. The camera model is crude but has the two things that broke D4 in the lab:
- /mean_img_rgb sees further ahead (12-27 cm) than the rows /line_idx uses (8-17 cm), so the
  colour view says "tape" again while the line rows are still on the patch;
- on a bare patch /line_idx is not the tape but a steady bright spot (column 600, on the right):
  every patch is brighter than the floor, so the brightest column is wherever the light is.
Does not test ROS transport, real camera geometry or real colours.
"""
import copy
import importlib
import math
from pathlib import Path
import random
import sys
import types
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent/'src/mail_robot'))
NS = types.SimpleNamespace

# Calibration from our robot (lab run 1, also in test_logic.py)
LAB = {'blue': [186.5, 181.6, 183.2], 'green': [184.7, 189.3, 184.2],
       'yellow': [199.6, 170.6, 151.8], 'orange': [250.3, 124.9, 101.3],
       'line': [150.8, 133.5, 140.9]}
MAP = None   # the node's MAP, set in main()
PATCH_LEN, SPACING, FIRST = 0.20, 0.70, 0.10
RGB_VIEW, LINE_VIEW = (0.12, 0.27), (0.08, 0.17)   # metres ahead of the robot
SPOT = 600                                          # /line_idx on a bare patch
PX_PER_M = 4000                                     # tape offset -> pixels at the line rows
DT = 0.05


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(copy.deepcopy(msg))


class Node:
    def __init__(self, name):
        self.name = name
        self.log = []

    def create_publisher(self, *args):
        return Publisher()

    def create_subscription(self, *args):
        pass

    def create_timer(self, *args):
        pass

    def get_logger(self):
        return NS(info=self.log.append, warning=lambda m: self.log.append('WARNING ' + m))

    def get_clock(self):
        return NS(now=lambda: NS(to_msg=lambda: 'timestamp'))


class TwistStamped:
    def __init__(self):
        self.header = NS(stamp=None)
        self.twist = NS(linear=NS(x=0), angular=NS(z=0))


def stubs():
    modules = {}
    for name, attributes in {
        'rclpy': {}, 'rclpy.node': {'Node': Node},
        'rclpy.qos': {'qos_profile_sensor_data': object()},
        'rclpy.signals': {'SignalHandlerOptions': NS(NO=0)},
        'rclpy.utilities': {'remove_ros_args': lambda args=None: sys.argv if args is None else args},
        'std_msgs': {}, 'std_msgs.msg': {'UInt32': NS, 'Float64MultiArray': NS},
        'geometry_msgs': {}, 'geometry_msgs.msg': {'TwistStamped': TwistStamped, 'Twist': NS},
        'nav_msgs': {}, 'nav_msgs.msg': {'Odometry': NS},
    }.items():
        module = types.ModuleType(name)
        module.__dict__.update(attributes)
        modules[name] = module
    return modules


class Course:
    def __init__(self, start_office, first=FIRST, n=45, hidden=()):
        self.hidden = hidden    # patch numbers whose colour the camera does not recognise
        self.patches = [(first + k*SPACING, first + k*SPACING + PATCH_LEN, 1 + (start_office-1+k) % 11)
                        for k in range(n)]

    def nearest_office(self, x):
        return min(self.patches, key=lambda p: abs((p[0]+p[1])/2 - x))[2]

    def office_at(self, x, y):
        for x0, x1, office in self.patches:
            if x0 <= x <= x1 and abs(y) <= 0.10:
                return office
        return None

    def patch_share(self, pose, view):
        """Share of the view on a patch (and which office), sampling along the heading."""
        x, y, yaw = pose
        hits = []
        for i in range(30):
            d = view[0] + (view[1]-view[0])*(i+.5)/30
            hits.append(self.office_at(x + d*math.cos(yaw), y + d*math.sin(yaw)))
        offices = [h for h in hits if h is not None]
        return len(offices)/len(hits), (offices[0] if offices else None)

    def rgb(self, pose):
        share, office = self.patch_share(pose, RGB_VIEW)
        color = MAP[office-1] if office else 'line'
        patch_rgb = LAB[color]
        if office and any(p[2] == office and k in self.hidden for k, p in enumerate(self.patches)
                          if p[0] <= pose[0] + RGB_VIEW[1] and pose[0] <= p[1]):
            # glare: 12 % brighter is outside every colour gate, but still clearly not the tape
            patch_rgb = [min(255, 1.12*a) for a in patch_rgb]
        return [share*a + (1-share)*b for a, b in zip(patch_rgb, LAB['line'])]

    def line_idx(self, pose, rng):
        x, y, yaw = pose
        share, _ = self.patch_share(pose, LINE_VIEW)
        d = sum(LINE_VIEW)/2
        left = -math.sin(yaw)*d - math.cos(yaw)*y    # tape position, left of the robot [m]
        if share > 0.6:
            return SPOT + rng.randint(-5, 5)          # the light on the patch, not the tape
        if abs(left) > 0.07 or abs(yaw) > 1.0:
            return rng.randint(0, 639)                # tape out of view: noise
        return max(0, min(639, round(320 - PX_PER_M*left)))


def odom(pose):
    x, y, yaw = pose
    return NS(pose=NS(pose=NS(position=NS(x=x, y=y),
                              orientation=NS(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))))


def drive(node_module, start_office, targets, seconds=900, seed=0, first=FIRST, hidden=()):
    """Run the node on the course. Returns a summary dict."""
    rng = random.Random(seed)
    course = Course(start_office, first, hidden=hidden)
    clock = [100.0]
    with patch.object(node_module.time, 'monotonic', lambda: clock[0]), \
         patch.object(node_module.time, 'sleep', lambda _: None), \
         patch.object(node_module, 'load_colors', lambda: (dict(LAB), None)):
        node = node_module.MailRobot(targets)
        pose = (0.0, 0.0, 0.0)
        worst_offset = worst_yaw = 0.0
        deliveries = []
        delivered_count = 0
        for _ in range(int(seconds/DT)):
            clock[0] += DT
            node.on_odom(odom(pose))
            node.on_line(NS(data=course.line_idx(pose, rng)))
            node.on_rgb(NS(data=course.rgb(pose)))
            node.control()
            msg = node.pub.messages[-1]
            speed, turn = msg.twist.linear.x, msg.twist.angular.z
            x, y, yaw = pose
            yaw += turn*DT
            pose = (x + speed*math.cos(yaw)*DT, y + speed*math.sin(yaw)*DT,
                    math.atan2(math.sin(yaw), math.cos(yaw)))
            if node.delivery.phase == 'FOLLOW':
                worst_offset = max(worst_offset, abs(pose[1]))
                worst_yaw = max(worst_yaw, abs(pose[2]))
            if len(node.delivery.delivered) > delivered_count:
                delivered_count += 1
                deliveries.append((node.delivery.delivered[-1], course.nearest_office(pose[0])))
            if node.finished or abs(pose[1]) > 0.3:
                break
        passed = sum(1 for x0, _, _ in course.patches if x0 < pose[0] + RGB_VIEW[0])
        return dict(node=node, pose=pose, worst_offset=worst_offset, worst_yaw=worst_yaw,
                    deliveries=deliveries, finished=node.finished, passed=passed,
                    measured=node.bayes.patches, stopped=node.pub.messages[-1].twist.linear.x == 0)


def main():
    with patch.dict(sys.modules, stubs()):
        node_module = importlib.import_module('mail_robot.mail_robot')
        global MAP
        MAP = node_module.MAP

        # 1. Stops without sensors; START reads the start office while standing still.
        clock = [100.0]
        with patch.object(node_module.time, 'monotonic', lambda: clock[0]), \
             patch.object(node_module.time, 'sleep', lambda _: None), \
             patch.object(node_module, 'load_colors', lambda: (dict(LAB), None)):
            robot = node_module.MailRobot([3, 7, 10])
            robot.control()
            assert robot.pub.messages[-1].twist.linear.x == 0
            for _ in range(5):                                  # no /odom yet: still stopped
                clock[0] += .05
                robot.on_line(NS(data=320))
                robot.on_rgb(NS(data=LAB['blue']))
                robot.control()
            assert robot.mode == 'START' and robot.pub.messages[-1].twist.linear.x == 0
            for _ in range(12):
                clock[0] += .05
                robot.on_odom(odom((0., 0., .3)))
                robot.on_line(NS(data=320))
                robot.on_rgb(NS(data=LAB['blue']))
                robot.control()
            assert robot.mode == 'CROSS' and robot.bayes.patches == 1
            # 2. CROSS ignores /line_idx completely: a bright spot far right must not turn it.
            for _ in range(10):
                clock[0] += .05
                robot.on_odom(odom((0., 0., .3)))
                robot.on_line(NS(data=SPOT))
                robot.on_rgb(NS(data=LAB['blue']))
                robot.control()
                msg = robot.pub.messages[-1]
                assert msg.twist.linear.x == .05 and msg.twist.angular.z == 0
            robot.on_odom(odom((0., 0., .2)))                  # drifted right: steer back left
            robot.control()
            assert robot.pub.messages[-1].twist.angular.z > 0
            # 3. Stale camera: stop.
            clock[0] += 2
            robot.on_odom(odom((0., 0., .3)))
            robot.control()
            assert robot.pub.messages[-1].twist.linear.x == 0
            robot.stop()
            assert all(m.twist.linear.x == m.twist.angular.z == 0 for m in robot.pub.messages[-5:])
            assert all(m.header.stamp == 'timestamp' for m in robot.pub.messages)

        # 4. Starting on the tape instead of an office: no start measurement, still works.
        r = drive(node_module, 1, [3, 7, 10], first=0.45)
        assert r['finished'] and r['measured'] == r['passed']
        assert any(m.startswith('Start: no office colour') for m in r['node'].log)

        # 5. A patch whose colour is not recognised (glare on office 2): still crossed straight
        # (the view is not the tape), and it still ends at the right offices.
        r = drive(node_module, 1, [3, 7, 10], hidden=(1,))
        assert r['finished'] and all(said == at for said, at in r['deliveries']), r['deliveries']
        assert r['worst_offset'] < 0.03

        # 6. drive_test: same driving, counts every office, never delivers.
        with patch.object(node_module.MailRobot, '__init__',
                          lambda self, targets, deliver=True, _init=node_module.MailRobot.__init__:
                          _init(self, targets, deliver=False)):
            r = drive(node_module, 4, [5, 6, 7], seconds=200)
        assert not r['deliveries'] and r['measured'] == r['passed'] > 5 and r['worst_offset'] < .03

        # 7. Whole demo from every start office, several target sets.
        cases = 0
        for start in range(1, 12):
            for targets in ([3, 7, 10], [11, 1, 5], [4, 8, 11], [6, 9, 2]):
                r = drive(node_module, start, targets, seed=start)
                label = f'start {start}, targets {targets}'
                assert r['finished'] and r['stopped'], (label, r['node'].log[-5:])
                assert sorted(o for o, _ in r['deliveries']) == sorted(targets), label
                assert all(said == at for said, at in r['deliveries']), (label, r['deliveries'])
                assert r['worst_offset'] < 0.03, (label, r['worst_offset'])   # stayed on the tape
                assert r['worst_yaw'] < 0.15, (label, r['worst_yaw'])         # never spun
                assert r['measured'] == r['passed'], (label, r['measured'], r['passed'])
                cases += 1
    print(f'Node checks passed: sensor gating, START, CROSS ignores /line_idx, and {cases} '
          'simulated demos (all start offices) deliver to the right offices and stay on the tape.')


if __name__ == '__main__':
    main()
