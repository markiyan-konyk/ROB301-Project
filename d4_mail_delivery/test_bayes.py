"""ROS-free integration checks: D1 math and D2's patch/line switching as the nodes use it."""
from pathlib import Path
import math
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / 'src/mail_robot'))
from mail_robot.logic import (BLUE_GREEN_SAME_MODEL, BayesFilter, Route, motion_with_skip, predict, update,
                           MEASUREMENT_MODEL, normalize)

MAP = ['yellow', 'green', 'blue', 'orange', 'orange', 'green',
       'blue', 'orange', 'yellow', 'green', 'blue']


def main():
    for column in range(4):
        assert math.isclose(sum(row[column] for row in MEASUREMENT_MODEL.values()), 1)
    p = [0]*11
    p[-1] = 1
    q = predict(p, 1)
    assert math.isclose(q[0], .85) and math.isclose(q[-1], .1) and math.isclose(q[-2], .05)
    assert all(math.isclose(a, b) for a, b in zip(update(q, 'nothing', MAP), q))
    # Reproduce D1's supplied sequence, including the stationary command.
    u = [1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1]
    z = ['orange', 'yellow', 'green', 'blue', 'nothing', 'green', 'blue',
         'green', 'orange', 'yellow', 'green', 'blue']
    p = [1/11]*11
    for command, measurement in zip(u, z):
        p = update(predict(p, command), measurement, MAP)
    assert max(range(11), key=p.__getitem__) + 2 == 8
    assert .86 < p[6] < .88
    bayes = BayesFilter(MAP)
    assert bayes.observe('orange') == update([1/11]*11, 'orange', MAP)
    previous = list(bayes.belief)
    assert bayes.observe('green') == update(predict(previous, 1), 'green', MAP)
    assert bayes.patches == 2
    # Every possible starting office eventually tracks clean repeated laps.
    for start in range(11):
        bayes = BayesFilter(MAP)
        for step in range(33):
            bayes.observe(MAP[(start+step) % 11])
        assert bayes.best()[0] == (start+32) % 11 + 1
        assert math.isclose(sum(bayes.belief), 1)

    # Our course (offices 1..11). Green read as blue (lab: they read alike): with the course
    # table office 5 (green after green) stays near the delivery threshold (0.69 with Table 1,
    # 0.61 with the skip model) on every lap; with blue = green it is comfortably above (0.79).
    ours = ['blue', 'blue', 'yellow', 'green', 'green', 'orange', 'yellow', 'orange', 'blue', 'orange', 'yellow']
    seen = ['blue' if c == 'green' else c for c in ours]
    lowest = {}
    for name, model in (('table', MEASUREMENT_MODEL), ('same', BLUE_GREEN_SAME_MODEL)):
        bayes = BayesFilter(ours, model, motion_with_skip(.1))
        lowest[name] = 1
        for step in range(44):
            bayes.observe(seen[step % 11])
            if step >= 22 and step % 11 == 4:
                lowest[name] = min(lowest[name], bayes.belief[4])
    assert lowest['table'] < .65 and lowest['same'] > .75, lowest
    for column in range(4):
        assert math.isclose(sum(row[column] for row in BLUE_GREEN_SAME_MODEL.values()), 1)
    assert math.isclose(sum(motion_with_skip(.1).values()), 1)
    # One patch missed (not counted): the skip model finds the true office again within a lap.
    bayes = BayesFilter(ours, BLUE_GREEN_SAME_MODEL, motion_with_skip(.1))
    for step in list(range(15)) + list(range(16, 27)):           # office of step 15 never seen
        bayes.observe(seen[step % 11])
    assert bayes.best() == (26 % 11 + 1, bayes.belief[26 % 11]) and bayes.belief[26 % 11] > .6

    # The nodes use D2's Route unchanged, started in FOLLOW_LINE so the start patch is measured.
    route = Route(float('inf'), 4, .5, 1)
    route.state = 'FOLLOW_LINE'
    now = 0.0
    events = []

    def feed(colors, confirmed=True, dt=.1):
        nonlocal now
        for color in colors:
            now += dt
            measurement = route.observe(color, now, confirmed)
            if measurement is not None:
                events.append(measurement)

    feed(['blue']*3 + ['green']*3)
    assert events == ['blue']        # start patch: sees a colour -> one measurement (tie: first)
    assert route.state == 'ON_PATCH'
    feed(['yellow']*20)
    assert events == ['blue']        # same patch: no second measurement
    feed(['line']*20, confirmed=False)
    feed(['yellow']*10)
    assert events == ['blue']        # unknown/mixed gap is not the tape: still the same office
    feed(['line']*15)                # sees the tape -> follow it, ready for the next office
    assert route.state == 'FOLLOW_LINE'
    feed(['yellow']*3)
    feed(['line'])                   # a short glimpse is not an office
    assert events == ['blue']
    feed(['orange']*8)
    assert events == ['blue', 'orange']
    feed(['line']*15)
    feed(['blue']*5 + ['green']*3)
    assert events[-1] == 'blue'      # majority of the frames seen at arrival
    feed(['line']*15)
    feed(['green']*6, dt=.11)        # short patch: still measured while on it
    assert events[-1] == 'green' and route.state == 'ON_PATCH'
    feed(['line']*15)
    assert len(events) == 4 and route.count == 4
    feed(['orange']*3)
    route.reset_pending()            # sensor outage
    feed(['green']*8)
    assert events[-1] == 'green' and len(events) == 5
    print('Bayes and patch integration checks passed.')


if __name__ == '__main__':
    main()
