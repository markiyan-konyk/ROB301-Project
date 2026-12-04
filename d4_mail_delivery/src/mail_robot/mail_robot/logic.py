"""ROS-free color classification, PID, and route state machine."""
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
    - a reading within `max_jump` pixels of the last tape position is the tape; while a patch is
      in view only `patch_jump` (smaller): on a patch the brightest column is noise, and accepting
      60 px steps let the steering creep onto the patch (robot turned on straight tape);
    - a bigger jump is ignored (the caller keeps its previous turn rate);
    - with no patch in view, a new position that stays put for `reacquire` readings is accepted
      (tape found again); with a patch in view it never is (that is the patch)."""

    def __init__(self, max_jump=60, reacquire=5, center=320, patch_jump=20):
        self.max_jump, self.reacquire, self.patch_jump = max_jump, reacquire, patch_jump
        self.good = center          # last tape position
        self.candidate, self.count = None, 0

    def check(self, idx, patch_in_view):
        """Call once per /line_idx message. True: steer on idx. False: ignore it."""
        if abs(idx - self.good) <= (self.patch_jump if patch_in_view else self.max_jump):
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


"""ROS-free discrete Bayes-filter math; uses only the Python standard library."""

from math import isfinite


def normalize(values):
    """Return a fresh probability list from nonnegative finite weights."""
    weights = list(values)
    if not weights or any(not isfinite(v) or v < 0 for v in weights):
        raise ValueError("Belief must contain finite, nonnegative weights.")
    total = sum(weights)
    if not isfinite(total) or total <= 0:
        raise ValueError("Belief must have positive finite total weight.")
    return [v / total for v in weights]


def predict_cyclic(p, probabilities):
    """Distribute each state's belief to offsets -1, 0, +1, cyclically."""
    p = normalize(p)
    result = [0.0] * len(p)
    for source, mass in enumerate(p):
        for offset, probability in zip((-1, 0, 1), probabilities):
            result[(source + offset) % len(p)] += mass * probability
    return normalize(result)


def update_likelihood(p, likelihood):
    """Multiply prior by measurement likelihood and normalize."""
    p = normalize(p)
    if len(p) != len(likelihood):
        raise ValueError("Belief and likelihood must have the same length.")
    return normalize([mass * chance for mass, chance in zip(p, likelihood)])

# ---- Course Table 1 and Table 2 (measurement rows, true-colour columns) ----
COLORS = ('blue', 'green', 'yellow', 'orange')
MOTION_MODEL = {-1: (0.85, 0.10, 0.05), 0: (0.05, 0.90, 0.05), 1: (0.05, 0.10, 0.85)}
MEASUREMENT_MODEL = {
    'blue': (0.60, 0.20, 0.05, 0.05),
    'green': (0.20, 0.60, 0.05, 0.05),
    'yellow': (0.05, 0.05, 0.65, 0.20),
    'orange': (0.05, 0.05, 0.15, 0.60),
    'nothing': (0.10, 0.10, 0.10, 0.10),
}


def predict(p, u):
    if u not in MOTION_MODEL:
        raise ValueError('Command must be -1, 0, or +1.')
    return predict_cyclic(p, MOTION_MODEL[u])


def update(p, z, office_map, model=MEASUREMENT_MODEL):
    if len(p) != len(office_map):
        raise ValueError('Belief must have one entry per office.')
    return update_likelihood(p, [model[z][COLORS.index(c)] for c in office_map])


class BayesFilter:
    def __init__(self, office_map):
        if len(office_map) != 11 or any(c not in COLORS for c in office_map):
            raise ValueError('MAP must contain 11 office colours, offices 2..12.')
        self.office_map = list(office_map)
        self.belief = [1/11]*11
        self.patches = 0

    def observe(self, measurement):
        if self.patches:
            self.belief = predict(self.belief, 1)
        self.belief = update(self.belief, measurement, self.office_map)
        self.patches += 1
        return self.belief

    def best(self):
        index = max(range(11), key=self.belief.__getitem__)
        return index+2, self.belief[index]


def angle_error(target, current):
    return math.atan2(math.sin(target-current), math.cos(target-current))


def validate_targets(targets):
    targets = list(targets)
    if len(targets) != 3 or len(set(targets)) != 3 or any(
            not isinstance(n, int) or not 2 <= n <= 12 for n in targets):
        raise ValueError('Provide three distinct target offices, each in 2..12.')
    return targets


class Delivery:
    """ROS-free odometry-guided delivery; caller gates fresh sensors every tick."""
    def __init__(self, targets, center_dist=.1, speed=.05,
                 angular_speed=.4, yaw_tolerance=.04, pause_seconds=2.0):
        self.remaining = validate_targets(targets)
        self.delivered = []
        self.center_dist = center_dist
        self.speed, self.angular_speed = speed, angular_speed
        self.yaw_tolerance, self.pause_seconds = yaw_tolerance, pause_seconds
        self.phase = 'FOLLOW'
        self.target = None
        self.origin = None
        self.pause_start = None

    def consider(self, office, pose):
        """The caller supplies the most probable office; no confidence cutoff."""
        if self.phase != 'FOLLOW' or office not in self.remaining:
            return False
        self.target, self.origin = office, pose
        self.phase = 'CENTER'
        return True

    def step(self, pose, now):
        x, y, yaw = pose
        if self.phase == 'CENTER':
            if math.hypot(x-self.origin[0], y-self.origin[1]) < self.center_dist:
                return self.speed, 0.0
            self.phase = 'TURN_LEFT'
            return 0.0, 0.0
        if self.phase in ('TURN_LEFT', 'TURN_BACK'):
            target_yaw = self.origin[2] + (math.pi/2 if self.phase == 'TURN_LEFT' else 0)
            error = angle_error(target_yaw, yaw)
            if abs(error) > self.yaw_tolerance:
                return 0.0, math.copysign(self.angular_speed, error)
            if self.phase == 'TURN_LEFT':
                self.phase, self.pause_start = 'PAUSE', now
            else:
                self.remaining.remove(self.target)
                self.delivered.append(self.target)
                # Straight back to line following (lab: the blind straight EXIT phase drove off
                # the tape when the office was on a curve and never came back). The patch
                # was already measured, so it is not counted or delivered twice.
                self.phase = 'FOLLOW' if self.remaining else 'DONE'
            return 0.0, 0.0
        if self.phase == 'PAUSE':
            if now-self.pause_start >= self.pause_seconds:
                self.phase = 'TURN_BACK'
            return 0.0, 0.0
        return 0.0, 0.0


def _edge_median(values):
    ordered = sorted(values)
    middle = len(ordered) // 2
    return (ordered[middle] + ordered[~middle]) / 2


def _fit_patch_edge(points, min_span, max_residual, min_points, min_inliers,
                    max_slope):
    """Theil-Sen seed, residual trimming, then least squares (pixel coordinates)."""
    if len(points) < min_points or points[-1][0] - points[0][0] < min_span:
        return None
    slopes = [(y2-y1)/(x2-x1) for i, (x1, y1) in enumerate(points)
              for x2, y2 in points[i+1:] if x2-x1 >= min_span/2]
    if not slopes:
        return None
    slope = _edge_median(slopes)
    intercept = _edge_median([y-slope*x for x, y in points])
    good = [(x, y) for x, y in points
            if abs(y-slope*x-intercept) <= max_residual]
    if (len(good) < max(min_points, min_inliers*len(points)) or
            good[-1][0]-good[0][0] < min_span):
        return None
    mx = sum(x for x, y in good)/len(good)
    my = sum(y for x, y in good)/len(good)
    slope = sum((x-mx)*(y-my) for x, y in good)/sum((x-mx)**2 for x, y in good)
    rms = math.sqrt(sum((y-my-slope*(x-mx))**2 for x, y in good)/len(good))
    if abs(slope) > max_slope or rms > max_residual:
        return None
    return math.atan(slope)


def patch_edge_angle(data, width, height, step, encoding, patch_rgb, line_rgb,
                     stride=8, min_span=.25, max_residual=1.5, *,
                     min_points=6, min_projection=.5, min_cosine=.85,
                     floor_tolerance=60.0, min_inliers=.8, max_slope=.75):
    """Estimate the near/bottom patch edge; return image radians or None.

    x points right and y down: positive means the edge descends to the right.
    This is NOT world yaw; an upright camera is assumed. A horizontal edge is
    the visual alignment target, not proof of physical perpendicularity.
    No ROS types are needed: data is a contiguous byte buffer, step is bytes
    per row (including padding). Only rgb8/bgr8/rgba8/bgra8 are supported.

    Segment on a stride-pixel grid using the ray from floor (line_rgb) to
    patch_rgb: projection has no upper limit, allowing saturated pixels when
    calibrated means contain floor. Keep the largest 8-connected component.
    Extract its bottommost transition in each column, refine at pixel
    resolution, and require two floor samples below it. Cropped components
    are rejected. Tape can split a patch; only the dominant piece is used.

    min_span is a fraction of image width; max_residual is vertical pixels.
    min_points counts edge columns; min_projection is reference-ray length,
    min_cosine limits colour direction error, floor_tolerance is RGB distance.
    min_inliers limits outliers; max_slope rejects steep side-like edges.
    Small, occluded, ambiguous or strongly tilted patches may return None.
    """
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}
    try:
        if encoding not in channels:
            return None
        bpp = channels[encoding]
        if (any(type(v) is not int or v <= 0 for v in
                (width, height, step, stride, min_points)) or min_points < 3 or
                step < width*bpp or not valid_rgb(patch_rgb) or not valid_rgb(line_rgb)):
            return None
        if (not all(math.isfinite(v) for v in
                    (min_span, max_residual, min_projection, min_cosine,
                     floor_tolerance, min_inliers, max_slope)) or
                not 0 < min_span <= 1 or max_residual <= 0 or min_projection <= 0 or
                not 0 < min_cosine <= 1 or floor_tolerance <= 0 or
                not .5 < min_inliers <= 1 or max_slope <= 0):
            return None
        pixels = memoryview(data)
        if pixels.itemsize != 1 or not pixels.c_contiguous:
            return None
        pixels = pixels.cast('B')
        if len(pixels) != step*height:
            return None
        direction = [p-f for p, f in zip(patch_rgb, line_rgb)]
        norm2 = sum(v*v for v in direction)
        if norm2 < 1:
            return None
    except (TypeError, ValueError, OverflowError):
        return None

    def kind(x, y):
        offset = y*step+x*bpp
        rgb = pixels[offset:offset+3]
        if encoding.startswith('bgr'):
            rgb = rgb[::-1]
        delta = [v-f for v, f in zip(rgb, line_rgb)]
        length2 = sum(v*v for v in delta)
        dot = sum(a*b for a, b in zip(delta, direction))
        if dot >= min_projection*norm2 and dot*dot >= min_cosine**2*norm2*length2:
            return 1
        return 0 if length2 <= floor_tolerance**2 else -1

    xs = list(range(0, width, stride))
    ys = list(range(0, height, stride))
    mask = {(i, j) for j, y in enumerate(ys) for i, x in enumerate(xs)
            if kind(x, y) == 1}
    largest = set()
    while mask:
        seed = min(mask)
        mask.remove(seed)
        component, pending = {seed}, [seed]
        while pending:
            i, j = pending.pop()
            for di, dj in ((-1, -1), (0, -1), (1, -1), (-1, 0),
                           (1, 0), (-1, 1), (0, 1), (1, 1)):
                neighbor = (i+di, j+dj)
                if neighbor in mask:
                    mask.remove(neighbor)
                    component.add(neighbor)
                    pending.append(neighbor)
        if len(component) > len(largest):
            largest = component
    if not largest or any(j == len(ys)-1 for i, j in largest):
        return None
    bottoms = {}
    for i, j in largest:
        bottoms[i] = max(j, bottoms.get(i, -1))
    points = []
    for i, j in sorted(bottoms.items()):
        # Two patch rows prevent isolated dots/thin streaks becoming an edge.
        if (i, j-1) not in largest:
            continue
        x, y = xs[i], ys[j]
        while y+1 < height and kind(x, y+1) == 1:
            y += 1
        if y+2*stride >= height:
            continue
        if kind(x, y+stride) == 0 and kind(x, y+2*stride) == 0:
            points.append((x, y+.5))
    return _fit_patch_edge(points, min_span*width, max_residual, min_points,
                           min_inliers, max_slope)
