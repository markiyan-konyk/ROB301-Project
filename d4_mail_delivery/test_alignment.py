"""Synthetic byte-image checks: python d4_mail_delivery/test_alignment.py."""
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / 'src/mail_robot'))
from mail_robot.logic import patch_edge_angle

FLOOR = (140, 140, 140)
REFERENCE = (100, 110, 180)
PATCH = (60, 80, 220)  # Twice the calibrated floor-to-patch vector.


def frame(slope=0, encoding='rgb8', padding=0, scene='rectangle'):
    width, height = 320, 240
    bpp = 4 if 'a' in encoding else 3
    step = width*bpp+padding
    data = bytearray([237])*(step*height)
    angle = math.atan(slope)
    for y in range(height):
        for x in range(width):
            u = (x-160)*math.cos(angle)+(y-110)*math.sin(angle)
            v = -(x-160)*math.sin(angle)+(y-110)*math.cos(angle)
            inside = abs(u) < 125 and abs(v) < 40
            if scene == 'uniform':
                inside = True
            elif scene == 'floor':
                inside = False
            elif scene == 'crop':
                inside = 40 < x < 280 and y > 60
            elif scene == 'narrow':
                inside = abs(x-160) < 16 and 60 < y < 160
            elif scene == 'noisy':
                inside = 32 < x < 288 and 50 < y < 140+(18 if (x//8)%2 else -18)
            elif scene == 'outliers':
                inside = 32 < x < 288 and 50 < y < 140+(15 if x//8 in (10, 20) else 0)
            rgb = PATCH if inside else FLOOR
            if scene == 'tape' and 144 <= x <= 160:
                rgb = (245, 245, 245)
            if scene == 'distractor' and 8 <= x < 24 and 180 <= y < 200:
                rgb = PATCH
            if scene == 'unknown_below' and not inside:
                rgb = (220, 50, 40)
            if encoding.startswith('bgr'):
                rgb = rgb[::-1]
            offset = y*step+x*bpp
            data[offset:offset+3] = bytes(rgb)
            if bpp == 4:
                data[offset+3] = (x+y)%256  # Alpha must be ignored.
    return bytes(data), width, height, step, encoding


def estimate(image, **kwargs):
    return patch_edge_angle(*image, REFERENCE, FLOOR, **kwargs)


def main():
    for slope in (-.35, -.15, 0, .15, .35):
        for encoding in ('rgb8', 'bgr8', 'rgba8', 'bgra8'):
            for padding in (0, 13):
                result = estimate(frame(slope, encoding, padding))
                assert result is not None, (slope, encoding, padding)
                assert abs(result-math.atan(slope)) < .015, (slope, result)
    for scene in ('tape', 'distractor'):
        for slope in (-.2, 0, .2):
            result = estimate(frame(slope, scene=scene))
            assert result is not None and abs(result-math.atan(slope)) < .02, (scene, result)
    assert abs(estimate(frame(scene='outliers'))) < .01
    for scene in ('uniform', 'floor', 'crop', 'narrow', 'noisy', 'unknown_below'):
        assert estimate(frame(scene=scene)) is None, scene
    assert estimate(frame(.95)) is None  # Steep side-like edge.
    image = frame()
    data, width, height, step, encoding = image
    for bad in (data[:-1], data+b'\0', None, [0]*len(data), memoryview(data)[::2]):
        assert estimate((bad, width, height, step, encoding)) is None
    for bad_encoding in ('mono8', 'rgb16', 'RGB8', None, []):
        assert estimate((data, width, height, step, bad_encoding)) is None
    for dimensions in ((0, height, step), (width, -1, step),
                       (width, height, step-1), (width+.5, height, step)):
        assert estimate((data, *dimensions, encoding)) is None
    for kwargs in ({'stride': 0}, {'stride': 1.5}, {'min_span': 0},
                   {'max_residual': float('nan')}, {'min_points': 2},
                   {'min_inliers': .4}, {'max_slope': -1}):
        assert estimate(image, **kwargs) is None
    for reference in (FLOOR, (1, 2), (float('nan'), 1, 2), None):
        assert patch_edge_angle(*image, reference, FLOOR) is None
    assert estimate(image, stride=4) is not None
    print('Patch-edge alignment tests passed.')


if __name__ == '__main__':
    main()
