"""ROS-free integration checks: D1 math, patch voting and office sequencing."""
from pathlib import Path
import math
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / 'src/bayes_localization'))
from bayes_localization.logic import (BayesFilter, PatchMeasurements, Route, predict, update,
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
        assert bayes.best()[0] == (start+32) % 11 + 2
        assert math.isclose(sum(bayes.belief), 1)

    route = Route(float('inf'), 4, .5, 1)
    observer = PatchMeasurements(route)
    now = 0.0
    events = []

    def feed(colors, confirmed=True, dt=.1):
        nonlocal now
        for color in colors:
            now += dt
            measurement = observer.observe(color, now, confirmed)
            if measurement is not None:
                events.append(measurement)

    feed(['blue']*4 + ['green']*4)
    assert events == ['nothing']  # 50/50 vote, initial patch update only.
    feed(['yellow']*20)
    assert events == ['nothing']  # Same patch, no duplicate update.
    feed(['line']*20, confirmed=False)
    feed(['yellow']*10)
    assert events == ['nothing']  # Unknown gap cannot create another measurement.
    feed(['line']*15)
    feed(['yellow']*3)
    feed(['line'])  # Broken candidate must not contaminate the next eight votes.
    feed(['orange']*8)
    assert events == ['nothing', 'orange']
    assert route.count == 1
    feed(['line']*15)
    feed(['blue']*5 + ['green']*3)
    assert events[-1] == 'blue'  # Emitted at arrival: 5 blue of 6 frames >= .6.
    assert route.count == 2
    feed(['line']*15)
    feed(['green']*6, dt=.11)  # Arrival confirmed with fewer than eight frames:
    assert events[-1] == 'green'  # measured at arrival, while still ON_PATCH (lab fix).
    assert route.state == 'ON_PATCH'
    feed(['line']*15)
    assert events[-1] == 'green'  # no second measurement when leaving
    assert len(events) == 4
    feed(['orange']*3)
    observer.reset_pending()
    feed(['green']*8)
    assert events[-1] == 'green'
    print('Bayes and patch integration checks passed.')


if __name__ == '__main__':
    main()
