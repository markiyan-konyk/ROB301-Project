"""ROS-free colour classification, PID, route state machine, Bayes filter and delivery."""
import json
import math
from pathlib import Path

CLASSES = ('blue', 'green', 'yellow', 'orange', 'line')
DEFAULT_COLORS = {
    'blue': [40, 60, 180], 'green': [50, 160, 60],
    'yellow': [210, 200, 50], 'orange': [220, 110, 30],
    'line': [160, 160, 160],
}
COLOR_FILE = Path.home() / 'rob301_colors.json'
# A reading counts as a patch only if it is this close (RGB distance) to that patch's calibrated
# mean. While a patch is only partly in view the camera mean is a patch/floor mix, and on our
# robot those mixes land nearest to yellow: without this limit they count as extra offices.
PATCH_MAX_DIST = 25.0


def valid_rgb(rgb):
    return len(rgb) == 3 and all(math.isfinite(x) and 0 <= x <= 255 for x in rgb)


def load_colors(path=COLOR_FILE):
    """Return means and a warning (None on success)."""
    try:
        means = json.loads(Path(path).read_text())
        if not all(valid_rgb(means[c]) for c in CLASSES):
            raise ValueError('expected three finite RGB values in [0, 255] per class')
        return {c: means[c] for c in CLASSES}, None
    except (OSError, ValueError, KeyError, TypeError) as exc:
        return DEFAULT_COLORS.copy(), f'WARNING: USING UNCALIBRATED DEFAULT COLORS: {exc}. Run calibrate_colors!'


def nearest(rgb, means):
    """Return (class, RGB distance) of the closest calibrated mean."""
    if not valid_rgb(rgb):
        raise ValueError('invalid RGB sample')
    name = min(CLASSES, key=lambda c: math.dist(rgb, means[c]))
    return name, math.dist(rgb, means[name])


def color_features(rgb):
    """Brightness-normalized (red share, blue-minus-green, red-minus-green)."""
    if not valid_rgb(rgb):
        raise ValueError('invalid RGB sample')
    total = sum(rgb)
    if total == 0:
        return (0.0, 0.0, 0.0)
    r, g, b = (channel / total for channel in rgb)
    return r, b-g, r-g


def patch_color(rgb, means):
    """Explicit calibrated if/else rules; no nearest-colour selection here."""
    features = {c: color_features(means[c]) for c in CLASSES[:-1]}
    red, blue_green, red_green = color_features(rgb)
    # Put the boundary between the warm and cool reference ranges.
    cool_max = max(features[c][0] for c in ('blue', 'green'))
    warm_min = min(features[c][0] for c in ('yellow', 'orange'))
    if cool_max >= warm_min or sum(rgb) == 0:
        return 'line'  # Calibration cannot support this decision tree.
    if red > (cool_max + warm_min) / 2:
        yellow, orange = features['yellow'][2], features['orange'][2]
        if yellow == orange:
            return 'line'
        if (red_green - (yellow + orange) / 2) * (orange - yellow) > 0:
            return 'orange'
        return 'yellow'
    blue, green = features['blue'][1], features['green'][1]
    if blue == green:
        return 'line'
    if (blue_green - (blue + green) / 2) * (blue - green) > 0:
        return 'blue'
    return 'green'


def calibration_warnings(means):
    """Flag unusable rules and close colour references before a driving trial."""
    warnings = []
    for color in CLASSES[:-1]:
        if patch_color(means[color], means) != color:
            warnings.append(f'{color} reference fails the colour rules; recalibrate placement/lighting.')
    for first, second, feature in [('blue', 'green', 1), ('yellow', 'orange', 2)]:
        gap = abs(color_features(means[first])[feature] - color_features(means[second])[feature])
        if gap < 0.02:
            warnings.append(f'{first}/{second} comparison differs by only {gap:.4f}; '
                            'small camera changes may swap these colours.')
    return warnings


def patch_gate(max_dist, name):
    """max_dist is one number for every patch colour, or a dict {colour: distance}."""
    return max_dist[name] if isinstance(max_dist, dict) else max_dist


def classify(rgb, means, max_dist=PATCH_MAX_DIST):
    """Keep the lab-tested patch gate, then identify hue using channel comparisons."""
    nearest_name, dist = nearest(rgb, means)
    if nearest_name == 'line' or dist > patch_gate(max_dist, nearest_name):
        return 'line'
    name = patch_color(rgb, means)
    # A rule must not assign a colour far from its own calibrated reference.
    if name == 'line' or math.dist(rgb, means[name]) > patch_gate(max_dist, name):
        return 'line'
    return name


def confirmed_line(rgb, means, max_dist=PATCH_MAX_DIST):
    """Unknown/mixed colours are not evidence that we have left an office."""
    name, dist = nearest(rgb, means)
    return name == 'line' and dist <= max_dist


class PID:
    def __init__(self, kp, ki, kd, limit):
        self.kp, self.ki, self.kd, self.limit = kp, ki, kd, limit
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.previous = None

    def update(self, error, dt):
        if dt <= 0:
            raise ValueError('dt must be positive')
        derivative = 0 if self.previous is None else (error-self.previous)/dt
        candidate = self.integral + error*dt
        raw = self.kp*error + self.ki*candidate + self.kd*derivative
        # Integrate only if not saturating further in the same direction.
        if abs(raw) <= self.limit or raw*self.ki*error < 0:
            self.integral = candidate
        self.previous = error
        return max(-self.limit, min(self.limit, raw))


class LineGuard:
    """Decide whether a /line_idx reading is the tape.

    /line_idx is only the brightest image column. Near an office the colour patch is brighter
    than the floor, so the brightest column can jump from the tape onto the patch (hundreds of
    pixels): steering on that spun the robot off the course. The tape itself moves smoothly, so:
    - a reading within `max_jump` pixels of the last tape position is the tape;
    - a bigger jump is ignored (the caller keeps its previous turn rate);
    - with no patch in view, a new position that stays put for `reacquire` readings is accepted
      (tape found again); with a patch in view it never is (that is the patch)."""

    def __init__(self, max_jump=60, reacquire=5, center=320):
        self.max_jump, self.reacquire = max_jump, reacquire
        self.good = center          # last tape position
        self.candidate, self.count = None, 0

    def check(self, idx, patch_in_view):
        """Call once per /line_idx message. True: steer on idx. False: ignore it."""
        if abs(idx - self.good) <= self.max_jump:
            self.good, self.candidate, self.count = idx, None, 0
            return True
        if patch_in_view:
            self.candidate, self.count = None, 0
            return False
        if self.candidate is not None and abs(idx - self.candidate) <= self.max_jump:
            self.count += 1
        else:
            self.count = 1
        self.candidate = idx
        if self.count >= self.reacquire:
            self.good, self.candidate, self.count = idx, None, 0
            return True
        return False


class Route:
    def __init__(self, offices=11, debounce=3, patch_seconds=0.0, line_seconds=0.0):
        if offices < 1 or debounce < 1:
            raise ValueError('offices and debounce must be positive')
        self.target, self.debounce = offices, debounce
        if not all(math.isfinite(t) and t >= 0 for t in (patch_seconds, line_seconds)):
            raise ValueError('confirmation durations must be finite and nonnegative')
        self.patch_seconds, self.line_seconds = patch_seconds, line_seconds
        self.state = 'ON_PATCH'
        self.count = 0
        self.reset_pending()

    def reset_pending(self):
        self.pending = None
        self.frames = 0
        self.votes = []
        self.pending_since = None

    def observe(self, color, now=None, line_confirmed=True):
        """Confirm arrivals and real line gaps; unknown readings break confirmation."""
        if color not in CLASSES:
            raise ValueError('unknown color')
        if self.state == 'DONE':
            return None
        if now is None:
            if self.patch_seconds or self.line_seconds:
                raise ValueError('timed confirmation requires a timestamp')
            now = 0.0
        if color == 'line' and not line_confirmed:
            self.reset_pending()
            return None
        kind = 'line' if color == 'line' else 'patch'
        if kind == self.pending:
            self.frames += 1
        else:
            self.pending, self.frames, self.votes = kind, 1, []
            self.pending_since = now
        if kind == 'patch' and self.state == 'FOLLOW_LINE':
            self.votes.append(color)
        duration = self.line_seconds if kind == 'line' else self.patch_seconds
        if self.frames < self.debounce or now-self.pending_since < duration:
            return None
        if self.state == 'ON_PATCH' and kind == 'line':
            self.state = 'FOLLOW_LINE'
        elif self.state == 'FOLLOW_LINE' and kind == 'patch':
            self.count += 1
            self.state = 'DONE' if self.count >= self.target else 'ON_PATCH'
            return max(self.votes, key=self.votes.count)
        return None


def sensors_fresh(now, line_time, rgb_time, timeout):
    return all(t is not None and 0 <= now-t <= timeout for t in (line_time, rgb_time))


# ---- Bayes filter (copied from d1_bayes_sim/bayes.py + logic.py) ----
# State = office index: index 0 is office 2, index 10 is office 12; the loop wraps 12 -> 2.

# Table 1: command u -> probabilities of actually moving (-1, 0, +1) offices.
MOTION_MODEL = {
    -1: (0.85, 0.10, 0.05),
    0: (0.05, 0.90, 0.05),
    1: (0.05, 0.10, 0.85),
}

# Table 2: p(z | true colour). Rows = measurement z, columns = TRUE colour in COLORS order.
COLORS = ('blue', 'green', 'yellow', 'orange')
MEASUREMENT_MODEL = {
    'blue':    (0.60, 0.20, 0.05, 0.05),
    'green':   (0.20, 0.60, 0.05, 0.05),
    'yellow':  (0.05, 0.05, 0.65, 0.20),
    'orange':  (0.05, 0.05, 0.15, 0.60),
    'nothing': (0.10, 0.10, 0.10, 0.10),
}


def normalize(values):
    """Return a fresh probability list from nonnegative finite weights."""
    weights = list(values)
    if not weights or any(not math.isfinite(v) or v < 0 for v in weights):
        raise ValueError('belief must contain finite, nonnegative weights')
    total = sum(weights)
    if not math.isfinite(total) or total <= 0:
        raise ValueError('belief must have positive finite total weight')
    return [v / total for v in weights]


def uniform(n):
    return [1.0 / n] * n


def predict(p, u, motion=MOTION_MODEL):
    """Prediction step: spread each office's belief to offsets -1, 0, +1 (cyclic)."""
    p = normalize(p)
    result = [0.0] * len(p)
    for source, mass in enumerate(p):
        for offset, prob in zip((-1, 0, 1), motion[u]):
            result[(source + offset) % len(p)] += mass * prob
    return normalize(result)


def update(p, z, office_map, model=MEASUREMENT_MODEL):
    """Update step: multiply by p(z | colour of each office) and normalize."""
    p = normalize(p)
    if len(p) != len(office_map):
        raise ValueError('belief must have one entry per office')
    row = model[z]
    return normalize([mass * row[COLORS.index(color)] for mass, color in zip(p, office_map)])


def measurement(votes, frames=8, min_share=0.6):
    """z for one patch: majority of its first `frames` patch frames, 'nothing' if unclear."""
    votes = [v for v in votes if v in COLORS][:frames]
    if not votes:
        return 'nothing'
    best = max(COLORS, key=votes.count)   # ties -> first in COLORS order
    return best if votes.count(best) / len(votes) >= min_share else 'nothing'


def best_office(p):
    """(office number, probability) of the most likely office."""
    i = max(range(len(p)), key=lambda k: p[k])
    return i + 2, p[i]


def belief_text(p, confident=0.8):
    """Terminal printout: one line per office with a bar, then the best guess."""
    lines = [f'  office {i + 2:2d}: {v:4.2f} {"#" * round(v * 40)}' for i, v in enumerate(p)]
    office, prob = best_office(p)
    lines.append(f'Best guess: office {office} (p = {prob:.2f})'
                 + ('  CONFIDENT' if prob > confident else ''))
    return '\n'.join(lines)


class PatchVotes:
    """Collect the patch-colour frames of one office, then give its measurement z once.

    The start patch is collected from the first frames; every later office starts from the
    frames Route used to confirm the arrival. The patch is finished when enough frames are in
    or the robot is back on the line (whichever comes first)."""

    def __init__(self, frames=8, min_share=0.6):
        self.frames, self.min_share = frames, min_share
        self.votes = []
        self.active = True          # start patch

    def start(self, first_votes):
        self.votes = [v for v in first_votes if v in COLORS]
        self.active = True

    def add(self, color, on_patch):
        """Call once per fresh frame (after Route.observe). Returns z when this patch is done."""
        if not self.active:
            return None
        if on_patch and color in COLORS:
            self.votes.append(color)
        if len(self.votes) >= self.frames or not on_patch:
            self.active = False
            return measurement(self.votes, self.frames, self.min_share)
        return None


class BayesLocalizer:
    """First patch: update only. Every later patch: predict(u=+1), then update(z)."""

    def __init__(self, office_map, model=MEASUREMENT_MODEL, motion=MOTION_MODEL):
        for color in office_map:
            if color not in COLORS:
                raise ValueError(f'unknown map colour {color}')
        self.map, self.model, self.motion = list(office_map), model, motion
        self.belief = uniform(len(office_map))
        self.patches = 0

    def step(self, z):
        if self.patches > 0:
            self.belief = predict(self.belief, 1, self.motion)
        self.belief = update(self.belief, z, self.map, self.model)
        self.patches += 1
        return self.belief


# ---- Delivery manoeuvre (D4), driven by /odom ----

def yaw_from_quaternion(q):
    """Yaw [rad] from a geometry_msgs Quaternion (as in labs/lab_0/lab_0/odometry.py)."""
    siny_cosp = 2 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(a):
    """Angle wrapped to [-pi, pi]: safe across the +-180 deg jump of the odometry yaw."""
    return math.atan2(math.sin(a), math.cos(a))


def parse_targets(values, first=2, last=12):
    """Exactly 3 different offices in first..last, else ValueError."""
    targets = [int(v) for v in values]
    if len(targets) != 3:
        raise ValueError('give exactly 3 target offices, e.g. 3 7 10')
    if any(not first <= t <= last for t in targets):
        raise ValueError(f'target offices must be in {first}..{last}')
    if len(set(targets)) != 3:
        raise ValueError('the 3 target offices must be different')
    return targets


class Delivery:
    """Drive `distance` straight, turn +90 deg (left), pause, turn back -90 deg, done.

    update(now, x, y, yaw) -> (speed, turn) every control tick; `done` becomes True at the end.
    The turns are measured from the heading at the start of the first turn."""

    def __init__(self, distance=0.10, speed=0.05, angular_speed=0.4, pause=2.0, tol=0.03):
        self.distance, self.speed, self.angular_speed = distance, speed, angular_speed
        self.pause, self.tol = pause, tol
        self.phase = 'DRIVE'
        self.start = self.heading = self.pause_until = None

    @property
    def done(self):
        return self.phase == 'DONE'

    def _turn(self, target, yaw):
        error = wrap_angle(target - yaw)
        if abs(error) <= self.tol:
            return None
        return math.copysign(self.angular_speed, error)

    def update(self, now, x, y, yaw):
        if self.start is None:
            self.start = (x, y)
        if self.phase == 'DRIVE':
            if math.hypot(x - self.start[0], y - self.start[1]) < self.distance:
                return self.speed, 0.0
            self.phase, self.heading = 'TURN_LEFT', yaw
        if self.phase == 'TURN_LEFT':
            turn = self._turn(self.heading + math.pi / 2, yaw)
            if turn is not None:
                return 0.0, turn
            self.phase, self.pause_until = 'PAUSE', now + self.pause
        if self.phase == 'PAUSE':
            if now < self.pause_until:
                return 0.0, 0.0
            self.phase = 'TURN_BACK'
        if self.phase == 'TURN_BACK':
            turn = self._turn(self.heading, yaw)
            if turn is not None:
                return 0.0, turn
            self.phase = 'DONE'
        return 0.0, 0.0
