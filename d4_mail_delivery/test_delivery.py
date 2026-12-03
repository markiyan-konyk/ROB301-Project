"""Delivery geometry and all-three-target completion, without ROS."""
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent/'src/mail_robot'))
from mail_robot.logic import Delivery, angle_error, validate_targets


def main():
    for targets in ([2, 3], [2, 2, 3], [1, 3, 4], [2, 3, 13], [2, 3, 4, 5]):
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
            if delivery.phase in ('EXIT', 'DONE'):
                break
        else:
            raise AssertionError('Delivery failed to complete')
        assert {'CENTER', 'TURN_LEFT', 'PAUSE', 'TURN_BACK'} <= phases
        assert pause_ticks >= 39
        assert abs(angle_error(start_yaw, pose[2])) <= .04
        assert delivery.delivered[-1] == office
        if index < 2:
            assert delivery.phase == 'EXIT'
            assert delivery.step(pose, now) == (.05, 0)
            delivery.line_reacquired()
            assert delivery.phase == 'FOLLOW'
            assert not delivery.consider(office, .99, pose)
        else:
            assert delivery.phase == 'DONE'
            assert delivery.step(pose, now) == (0, 0)
            assert not delivery.consider(3, 1, pose)
    assert delivery.remaining == []
    print('Delivery geometry and completion checks passed.')


if __name__ == '__main__':
    main()
