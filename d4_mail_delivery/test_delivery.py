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
    # Colour -> tape: stop, a tiny turn towards the tape, creep, then normal.
    def started(**kw):
        r = Realign(**kw)
        for t in range(4):
            assert not r.observe(False, t)                          # on a colour
        assert not r.observe(True, 5) and not r.observe(True, 5.1)
        assert r.observe(True, 5.2) and r.phase == 'STOP'           # 3 tape frames after it
        return r
    assert not any(Realign().observe(True, t) for t in range(9))   # tape only: nothing
    r = started()
    for t, idx in ((5.25, 420), (5.35, 425), (5.45, 600)):          # 600: bright spot, not used
        assert r.step(t, idx, True) == (0, 0)                       # standing still
    speed, turn = r.step(5.55, 420, True)
    assert r.phase == 'TURN' and speed == 0 and turn == -.2         # tape right: turn right
    assert abs(r.angle + .5*100/530) < 1e-9                         # half of ~11 deg = ~5 deg
    turned, t = 0.0, 5.55
    while r.phase == 'TURN':
        turned += turn*.05
        t += .05
        speed, turn = r.step(t, 420, True) or (None, 0)
    assert abs(turned) <= .15 and r.phase == 'SLOW'                 # tiny, capped
    assert r.step(t+1.0, 320, True) is None and r.phase == 'SLOW'
    r.step(t+1.6, 320, True)
    assert r.phase is None                                          # back to normal speed
    r = started(max_error=250)                                      # tape far left: capped 9 deg
    r.step(5.3, 100, True)
    r.step(5.6, 100, True)
    assert r.angle == .15
    r = started()                                                   # only a far spot: no turn
    r.step(5.3, 630, True)
    assert r.step(5.6, 630, True) == (0, 0) and r.angle == 0 and r.phase == 'SLOW'
    print('Delivery geometry and completion checks passed.')


if __name__ == '__main__':
    main()
