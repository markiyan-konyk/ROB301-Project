"""Delivery geometry and all-three-target completion, without ROS."""
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent/'src/mail_robot'))
from mail_robot.logic import Delivery, Realign, angle_error, validate_targets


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
    # Colour -> tape: stop, turn on the spot onto the tape, creep, then normal.
    r = Realign()
    assert not any(r.observe(True, t) for t in range(5))          # tape only: nothing
    for t in range(4):
        assert not r.observe(False, t)                              # on a colour
    assert not r.observe(True, 5) and not r.observe(True, 5.1)
    assert r.observe(True, 5.2) and r.phase == 'STOP'               # 3 tape frames after it
    assert r.step(5.3, 420, True) == (0, 0)                         # standing still
    r.step(5.6, 420, True)
    assert r.phase == 'ROTATE'
    speed, turn = r.step(5.7, 420, True)                            # tape right of centre
    assert speed == 0 and turn < 0                                  # turn right, on the spot
    assert r.step(5.8, 600, True) == (0, 0)                         # far spot (280 px): not chased
    assert r.step(5.9, 330, True) == (0, 0)                         # aligned: 2 readings
    r.step(6.0, 325, True)
    assert r.phase == 'SLOW' and r.step(6.5, 320, True) is None
    r.step(7.1, 320, True)
    assert r.phase is None                                          # back to normal speed
    r = Realign()
    for t in range(4):
        r.observe(False, t)
    for t in (5, 5.1, 5.2):
        r.observe(True, t)
    r.step(5.6, 500, True)
    r.step(7.7, 500, True)
    assert r.phase == 'SLOW'                                        # timeout: never hangs
    r = Realign(max_error=120)                                      # far spot only: no waiting
    for t in range(4):
        r.observe(False, t)
    for t in (5, 5.1, 5.2):
        r.observe(True, t)
    r.step(5.6, 560, True)
    assert r.step(5.7, 560, True) == (0, 0) and r.step(5.8, 560, True) == (0, 0)
    assert r.phase == 'SLOW'
    print('Delivery geometry and completion checks passed.')


if __name__ == '__main__':
    main()
