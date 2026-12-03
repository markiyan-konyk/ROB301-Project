"""Run with plain Python; no ROS, numpy, or installation needed."""
import json
import math
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent / 'src/mail_robot'))
from mail_robot.logic import (DEFAULT_COLORS, PID, LineGuard, Route, calibration_warnings,
                                  classify, confirmed_line, load_colors, patch_color,
                                  sensors_fresh, valid_rgb)
from mail_robot.logic import Delivery, parse_targets, wrap_angle
from mail_robot.logic import (BayesLocalizer, PatchVotes, belief_text, best_office,
                                      measurement, predict, uniform, update)

MAP = ['yellow', 'green', 'blue', 'orange', 'orange', 'green', 'blue', 'orange', 'yellow', 'green', 'blue']


def close(a, b, tol=1e-9):
    return len(a) == len(b) and all(abs(x - y) <= tol for x, y in zip(a, b))


def bayes_tests():
    n = len(MAP)
    # Same math as D1: the Table 3 scenario must end at office 8 with p ~ 0.87.
    U = [1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, None]
    Z = [None, 'orange', 'yellow', 'green', 'blue', 'nothing', 'green', 'blue', 'green',
         'orange', 'yellow', 'green', 'blue']
    p = uniform(n)
    for u, z in zip(U, Z):
        if z is not None:
            p = update(p, z, MAP)
        if u is not None:
            p = predict(p, u)
    office, prob = best_office(p)
    assert office == 8 and 0.865 < prob < 0.875, (office, prob)
    assert close(update(uniform(n), 'nothing', MAP), uniform(n))
    assert close(predict([1] + [0] * 10, 1), [0.10, 0.85] + [0] * 8 + [0.05])

    # Measurement: majority of the first 8 patch frames, 'nothing' below 60 %.
    assert measurement(['orange'] * 8) == 'orange'
    assert measurement(['blue'] * 5 + ['green'] * 3) == 'blue'          # 5/8 = 0.625
    assert measurement(['blue'] * 4 + ['green'] * 4) == 'nothing'
    assert measurement(['yellow'] * 4) == 'yellow'                      # fewer frames is fine
    assert measurement([]) == 'nothing'
    assert measurement(['green'] * 8 + ['blue'] * 20) == 'green'        # only the first 8 count

    votes = PatchVotes(8, 0.6)
    assert votes.active                                  # start patch is collected first
    for _ in range(7):
        assert votes.add('orange', True) is None
    assert votes.add('line', True) is None               # line frames do not vote
    assert votes.add('orange', True) == 'orange'
    assert votes.add('orange', True) is None             # only once per patch
    votes.start(['yellow'] * 4)
    assert votes.add('yellow', False) == 'yellow'        # back on the line: finish early
    votes.start(['blue'] * 4)
    for _ in range(3):
        assert votes.add('blue', True) is None
    assert votes.add('blue', True) == 'blue'

    # Converges from every start with correct readings (p > 0.8 after 4 to 6 offices on this map).
    for start in range(n):
        loc = BayesLocalizer(MAP)
        for k in range(6):
            loc.step(MAP[(start + k) % n])
            office, prob = best_office(loc.belief)
            if prob > 0.8:
                break
        assert office == (start + k) % n + 2, (start, k, office)
        assert k + 1 <= 6, (start, k + 1)
    # ... and still converges if every blue reads green and vice versa (our robot).
    swap = {'blue': 'green', 'green': 'blue'}
    for start in range(n):
        loc = BayesLocalizer(MAP)
        for k in range(11):
            loc.step(swap.get(MAP[(start + k) % n], MAP[(start + k) % n]))
        office, prob = best_office(loc.belief)
        assert office == (start + 10) % n + 2 and prob > 0.5, (start, office, prob)
    text = belief_text(BayesLocalizer(MAP).step('orange'))
    assert text.count('office') == 12 and 'Best guess: office' in text
    assert 'CONFIDENT' in belief_text([0.9] + [0.01] * 10)
    try:
        BayesLocalizer(['red'] * 11)
    except ValueError:
        pass
    else:
        raise AssertionError('unknown map colour accepted')
    print('All Bayes assertions passed.')


def main():
    for color, rgb in DEFAULT_COLORS.items():
        assert classify(rgb, DEFAULT_COLORS) == color
    assert not valid_rgb([float('nan'), 0, 0])
    assert not valid_rgb([0, 256, 0])
    assert not valid_rgb([1, 2])
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory)/'colors.json'
        assert load_colors(path)[1] is not None
        path.write_text(json.dumps(DEFAULT_COLORS))
        assert load_colors(path) == (DEFAULT_COLORS, None)
        path.write_text('{"blue": [0, 0, 0]}')
        assert load_colors(path)[1] is not None

    pid = PID(.002, 0, 0, .5)
    assert pid.update(0, .05) == 0
    assert pid.update(100, .05) == .2
    assert pid.update(320, .05) == .5
    assert pid.update(-319, .05) == -.5
    pid = PID(0, 1, 1, 10)
    assert pid.update(1, 1) == 1
    assert pid.update(2, 1) == 4
    pid.reset()
    assert pid.update(2, 1) == 2

    route = Route()
    for _ in range(10):
        assert route.observe('orange') is None
    assert route.count == 0  # Starting patch is not an arrival.
    for color in ['line', 'line', 'blue', 'line', 'line']:
        route.observe(color)
    assert route.state == 'ON_PATCH'  # Flicker must not trigger a transition.
    route.reset_pending()  # A stale-data stop breaks consecutiveness.
    route.observe('line')
    assert route.state == 'ON_PATCH'
    route.observe('line')
    route.observe('line')
    assert route.state == 'FOLLOW_LINE'
    # Repeated same-color offices are distinct only after a line segment.
    colors = ['orange', 'orange', 'blue', 'green', 'yellow', 'blue',
              'green', 'orange', 'yellow', 'green', 'blue']
    for index, color in enumerate(colors, 1):
        assert route.observe(color) is None
        assert route.observe(color) is None
        assert route.observe(color) == color
        assert route.count == index
        for _ in range(10):
            assert route.observe(color) is None
        for _ in range(3):
            route.observe('line')
    assert route.state == 'DONE' and route.count == 11
    for _ in range(20):
        route.observe('green')
        route.observe('line')
    assert route.state == 'DONE' and route.count == 11
    short = Route(1)
    for c in ['line']*3 + ['blue', 'green', 'yellow']:
        short.observe(c)
    assert short.state == 'DONE'  # Debounce patch-vs-line, not exact patch hue.
    for n in [0, -1]:
        try:
            Route(n)
        except ValueError:
            pass
        else:
            raise AssertionError('invalid count accepted')
    assert not sensors_fresh(10, None, 10, 1)
    assert not sensors_fresh(10, 10, None, 1)
    assert not sensors_fresh(10, 8.99, 10, 1)
    assert not sensors_fresh(10, 10, 8.99, 1)
    assert sensors_fresh(10, 9, 10, 1)

    # Regression, calibration from our robot (lab run 1): half-visible blue/orange patches mix
    # with the floor and land nearest to yellow. They must not count as extra offices.
    lab = {'blue': [186.5, 181.6, 183.2], 'green': [184.7, 189.3, 184.2],
           'yellow': [199.6, 170.6, 151.8], 'orange': [250.3, 124.9, 101.3],
           'line': [150.8, 133.5, 140.9]}

    for means in (DEFAULT_COLORS, lab):
        for color in ('blue', 'green', 'yellow', 'orange'):
            assert classify(means[color], means) == color
            # Hue comparisons survive uniform brightness scaling. The raw gate
            # intentionally limits the full classifier's brightness tolerance.
            for scale in (.5, .8, 1.0):
                assert patch_color([x*scale for x in means[color]], means) == color
            assert classify([x*.97 for x in means[color]], means) == color
        assert classify([0, 0, 0], means) == 'line'
        assert classify([255, 255, 255], means) == 'line'
    assert calibration_warnings(lab)  # Blue/green separation is small on our robot.
    assert not calibration_warnings(DEFAULT_COLORS)
    identical = dict(lab, green=lab['blue'])
    assert patch_color(lab['blue'], identical) == 'line'
    assert calibration_warnings(identical)
    overlapping = dict(lab, yellow=lab['green'])
    assert patch_color(lab['orange'], overlapping) == 'line'
    assert calibration_warnings(overlapping)

    def mix(patch, f):
        return [f*a + (1-f)*b for a, b in zip(lab[patch], lab['line'])]

    assert classify(mix('blue', .5), lab) == 'line'      # was 'yellow'
    assert classify(mix('orange', .5), lab) == 'line'    # was 'yellow'
    assert not confirmed_line(mix('orange', .5), lab)
    assert confirmed_line(lab['line'], lab)
    assert classify(lab['yellow'], lab) == 'yellow'
    # Per-colour limits (orange was never detected with 25: it is far from the floor colour,
    # so a patch/floor mix only got within 25 when the patch filled ~80 % of the view).
    gates = {'blue': 25.0, 'green': 25.0, 'yellow': 25.0, 'orange': 40.0}
    assert classify(mix('orange', .7), lab) == 'line'            # old limit: missed
    assert classify(mix('orange', .7), lab, gates) == 'orange'   # new: detected
    assert classify(mix('orange', .5), lab, gates) == 'line'     # half visible: still not
    assert classify(mix('blue', .5), lab, gates) == 'line'       # the yellow bug stays fixed
    for patch in ('blue', 'green', 'yellow', 'orange'):
        for f in [i / 20 for i in range(21)]:    # any patch/floor mix: never another colour
            ok = {'blue': 'green', 'green': 'blue'}.get(patch)   # known blue/green confusion
            assert classify(mix(patch, f), lab, gates) in (patch, 'line', ok), (patch, f)
        assert classify(lab[patch], lab, gates) == patch
    lap = Route(3, debounce=4)
    for _ in range(4):
        lap.observe('line')
    reported = []
    for patch in ['blue', 'orange', 'yellow']:
        frames = [mix(patch, f) for f in (.3, .5, .7)] + [lab[patch]]*8 + \
                 [mix(patch, f) for f in (.7, .5, .3)] + [lab['line']]*6
        for rgb in frames:
            hit = lap.observe(classify(rgb, lab))
            if hit:
                reported.append(hit)
    assert reported == ['blue', 'orange', 'yellow'], reported

    # Fast camera frames alone must not confirm a patch or a line gap.
    timed = Route(2, debounce=4, patch_seconds=.5, line_seconds=1.0)
    for t in (0, .1, .2, .3):
        timed.observe('line', t)
    assert timed.state == 'ON_PATCH'
    timed.observe('line', 1.0)
    assert timed.state == 'FOLLOW_LINE'
    for t in (1.1, 1.2, 1.3, 1.4):
        assert timed.observe('yellow', t) is None
    # Brief early glimpse does not count.
    timed.observe('line', 1.5, line_confirmed=False)
    assert timed.count == 0
    for t in (2, 2.2, 2.4):
        assert timed.observe('yellow', t) is None
    assert timed.observe('yellow', 2.6) == 'yellow'
    # Even a long unknown gap cannot split the same patch into two arrivals.
    for t in (3, 3.5, 4, 4.5):
        timed.observe('line', t, line_confirmed=False)
    for t in (5, 5.2, 5.4, 5.6):
        assert timed.observe('yellow', t) is None
    assert timed.count == 1
    # Short actual-line flicker is also insufficient to re-arm.
    for t in (6, 6.1, 6.2, 6.3):
        timed.observe('line', t)
    timed.observe('yellow', 6.4)
    assert timed.state == 'ON_PATCH'
    # A stale stop clears partial confirmation; elapsed downtime cannot count.
    for t in (7, 7.2, 7.4):
        timed.observe('line', t)
    timed.reset_pending()
    timed.observe('line', 10)
    assert timed.state == 'ON_PATCH'
    for t in (10.4, 10.8, 11.2):
        timed.observe('line', t)
    assert timed.state == 'FOLLOW_LINE'
    # Separate offices may legitimately have the same colour.
    for t in (12, 12.2, 12.4):
        timed.observe('yellow', t)
    assert timed.observe('yellow', 12.6) == 'yellow'
    assert timed.count == 2 and timed.state == 'DONE'
    # Line guard: the bug seen on the robot. Turning right on a curve (tape right of centre),
    # then the patch comes into view and /line_idx jumps far right onto it.
    guard = LineGuard(max_jump=60, reacquire=5, center=320)
    for idx in (330, 350, 370, 390, 400, 405):        # following the tape into a right curve
        assert guard.check(idx, patch_in_view=False)
    for idx in (630, 620, 635, 600, 625, 630, 615, 620, 640, 630):
        assert not guard.check(idx, patch_in_view=True)   # jump onto the patch: ignored
    assert guard.good == 405
    assert guard.check(420, patch_in_view=True)        # the tape itself is still followed
    for idx in (600, 30, 610, 600, 605, 600, 600):      # patch spot steady: never accepted
        assert not guard.check(idx, patch_in_view=True)
    # Patch out of view, tape found again elsewhere: accepted after 5 steady readings.
    for idx in (200, 205, 198, 202):
        assert not guard.check(idx, patch_in_view=False)
    assert guard.check(201, patch_in_view=False) and guard.good == 201
    # Scattered readings (no tape anywhere) are never accepted.
    for idx in (50, 400, 120, 560, 30, 610, 90, 500):
        assert not guard.check(idx, patch_in_view=False)
    # Starting on a patch: nothing far from the centre is followed, so it drives straight.
    start = LineGuard()
    assert not start.check(620, patch_in_view=True) and start.good == 320
    print('All D2 driving/colour assertions passed.')


def simulate_delivery(start_yaw, distance=0.10, dt=0.05):
    """Ideal robot integrating the commanded speed/turn; returns the commands' trace."""
    d = Delivery(distance, 0.05, 0.4, 2.0, 0.03)
    x = y = 0.0
    yaw = start_yaw
    t, trace = 0.0, []
    while not d.done and t < 60:
        v, w = d.update(t, x, y, yaw)
        trace.append((t, d.phase, v, w, yaw))
        x += v * dt * math.cos(yaw)
        y += v * dt * math.sin(yaw)
        yaw = wrap_angle(yaw + w * dt)
        t += dt
    return d, trace, (x, y, yaw)


def delivery_tests():
    assert parse_targets(['3', '7', '10']) == [3, 7, 10]
    assert parse_targets([12, 2, 5]) == [12, 2, 5]
    for bad in ([], ['3', '7'], ['3', '7', '10', '11'], ['1', '7', '10'], ['3', '7', '13'],
                ['3', '3', '10'], ['a', 'b', 'c']):
        try:
            parse_targets(bad)
        except ValueError:
            pass
        else:
            raise AssertionError(f'bad targets accepted: {bad}')
    assert abs(wrap_angle(3 * math.pi / 2) + math.pi / 2) < 1e-12
    for start_yaw in (0.0, 1.0, math.pi - 0.2, -math.pi + 0.1, -2.0):  # incl. the +-pi jump
        d, trace, (x, y, yaw) = simulate_delivery(start_yaw)
        assert d.done
        assert 0.10 <= math.hypot(x, y) <= 0.11, math.hypot(x, y)     # drove 10 cm
        assert abs(wrap_angle(yaw - start_yaw)) <= 0.03                  # back on heading
        lefts = [r for r in trace if r[1] == 'TURN_LEFT']
        assert lefts and all(r[3] > 0 for r in lefts)                    # turned LEFT first
        peak = max((wrap_angle(r[4] - start_yaw) for r in trace), default=0)
        assert abs(peak - math.pi / 2) <= 0.05, peak                     # ~90 deg
        pause = [r[0] for r in trace if r[1] == 'PAUSE']
        assert 1.9 <= pause[-1] - pause[0] <= 2.1                        # 2 s pause
        assert all(r[2] == 0 for r in trace if r[1] != 'DRIVE')          # turn on the spot
    print('All delivery assertions passed.')


if __name__ == '__main__':
    main()
    bayes_tests()
    delivery_tests()
