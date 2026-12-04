"""Delivery geometry and all-three-target completion, without ROS."""
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent/'src/mail_robot'))
from mail_robot.logic import Delivery, angle_error, rotate_turn, validate_targets


def main():
    for targets in ([2, 3], [2, 2, 3], [0, 3, 4], [2, 3, 12], [2, 3, 4, 5]):
        try:
            validate_targets(targets)
        except ValueError:
            pass
        else:
            raise AssertionError(f'Accepted invalid targets: {targets}')
    assert validate_targets([10, 3, 7]) == [10, 3, 7]
    assert abs(angle_error(-math.pi+.1, math.pi-.1)-.2) < 1e-10
    delivery = Delivery([3, 7, 10])
    pose = (0, 0, math.radians(170))  # Left turn crosses the +/-pi boundary.
    assert not delivery.consider(3, .69, pose)
    assert not delivery.consider(5, .99, pose)
    now = 0.0
    for index, office in enumerate([7, 3, 10]):
        assert delivery.consider(office, .7, pose)
        assert not delivery.consider(office, .99, pose)
        start_yaw = pose[2]
        pause_ticks = 0
        phases = set()
        for tick in range(1000):
            phases.add(delivery.phase)
            speed, turn = delivery.step(pose, now)
            if delivery.phase == 'PAUSE':
                pause_ticks += 1
                assert speed == turn == 0
            x, y, yaw = pose
            pose = (x+speed*math.cos(yaw)*.05, y+speed*math.sin(yaw)*.05,
                    angle_error(yaw+turn*.05, 0))
            now += .05
            if delivery.phase in ('FOLLOW', 'DONE'):
                break
        else:
            raise AssertionError('Delivery failed to complete')
        assert {'CENTER', 'TURN_LEFT', 'PAUSE', 'TURN_BACK'} <= phases
        assert pause_ticks >= 39
        assert abs(angle_error(start_yaw, pose[2])) <= .04
        assert delivery.delivered[-1] == office
        if index < 2:
            assert delivery.phase == 'FOLLOW'  # straight back to line following (lab fix)
            assert not delivery.consider(office, .99, pose)
        else:
            assert delivery.phase == 'DONE'
            assert delivery.step(pose, now) == (0, 0)
            assert not delivery.consider(3, 1, pose)
    assert delivery.remaining == []

    # Driving onto the office holds the heading: drifted right (yaw < start) -> steer left.
    stuck = Delivery([3, 7, 10])
    assert stuck.consider(3, .9, (0, 0, 0))
    speed, turn = stuck.step((0, 0, -.1), 0)
    assert speed == .05 and turn > 0
    # A turn that never reaches its angle (wheels slipping, /odom frozen) ends after the timeout,
    # with a warning, instead of hanging the demo.
    stuck.step((1, 0, 0), 0)
    assert stuck.phase == 'TURN_LEFT'
    for t in range(1, 200):
        stuck.step((1, 0, 0), t*.1)
        if stuck.phase != 'TURN_LEFT':
            break
    assert stuck.phase == 'PAUSE' and stuck.warning and 9.9 <= t*.1 <= 10.1
    # Turns slow down near the target angle (less overshoot from /odom lag), never below 0.15.
    assert rotate_turn(math.pi/2, 0, .4, .15, 1.0) == .4
    assert abs(rotate_turn(.3, 0, .4, .15, 1.0) - .3) < 1e-12
    assert rotate_turn(.05, 0, .4, .15, 1.0) == .15 and rotate_turn(-.05, 0, .4, .15, 1.0) == -.15
    print('Delivery geometry and completion checks passed.')


if __name__ == '__main__':
    main()
