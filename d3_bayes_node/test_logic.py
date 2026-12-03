"""Run with plain Python; no ROS, numpy, or installation needed."""
import json
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent / 'src/bayes_localization'))
from bayes_localization.logic import (DEFAULT_COLORS, PID, LineGuard, Route, calibration_warnings,
                                  classify, confirmed_line, load_colors, patch_color,
                                  sensors_fresh, valid_rgb)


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
    # Lab: on straight tape it turned right on entering a patch. With the patch filling the
    # view the brightest column is noise; 60 px steps let it creep right step by step.
    creep = [350, 300, 340, 390, 440, 490, 540, 590, 630]   # each step <= 60 px
    loose = LineGuard(max_jump=60, patch_jump=60)            # the old behaviour
    assert loose.check(320, False) and all(loose.check(i, True) for i in creep)
    assert loose.good == 630                                  # crept all the way right
    strict = LineGuard()                                     # patch_jump = 20
    for idx in (320, 322, 318, 321):
        assert strict.check(idx, patch_in_view=False)
    for idx in creep:
        strict.check(idx, patch_in_view=True)
    assert abs(strict.good - 321) <= 20, strict.good          # stays on the tape position
    for idx in (330, 340, 350, 360, 370):                      # the tape moving (curve): followed
        assert strict.check(idx, patch_in_view=True)
    # Lab: after a delivery turn / between close patches a patch stays in view and the tape
    # reappeared > 20 px away: it was never accepted and the robot drove straight off.
    after = LineGuard()
    for idx in (230, 233, 229, 231):
        assert not after.check(idx, patch_in_view=True)
    assert after.check(230, patch_in_view=True) and after.good == 230   # steady near centre
    for idx in (500, 502, 499, 501, 500, 500, 501):                     # steady but far out:
        assert not after.check(idx, patch_in_view=True)                 # still ignored
    for idx in (380, 330, 290, 345, 300, 370):                         # wandering: ignored
        assert not after.check(idx, patch_in_view=True)
    assert after.good == 230
    # Starting on a patch: nothing far from the centre is followed, so it drives straight.
    start = LineGuard()
    assert not start.check(620, patch_in_view=True) and start.good == 320
    print('All copied D2 logic assertions passed.')


if __name__ == '__main__':
    main()
