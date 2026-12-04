"""Synthetic-image tests for lane_vision (needs OpenCV: runs on the car; skipped where cv2 is missing)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
try:
    import cv2
    import numpy as np
except ImportError:          # laptop without OpenCV
    print('skipped: no OpenCV here')
    sys.exit(0)
from race_checkpoints_pkg import lane_vision  # noqa: E402

W, H = 640, 400


def hsv_bgr(h, s, v):
    return tuple(int(c) for c in cv2.cvtColor(np.uint8([[[h, s, v]]]), cv2.COLOR_HSV2BGR)[0, 0])


WOOD = hsv_bgr(17, 110, 190)      # median wood floor from the track photo
WHITE = hsv_bgr(100, 18, 245)     # white dashes
BLUE = hsv_bgr(107, 140, 180)     # blue edge tape (measured on the Dec 2 run)
JEANS = hsv_bgr(103, 110, 35)


def floor():
    img = np.full((H, W, 3), WOOD, np.uint8)
    rng = np.random.default_rng(0)       # wood grain: small brightness/saturation noise
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV).astype(int)
    hsv[..., 1] += rng.integers(-35, 36, (H, W))
    hsv[..., 2] += rng.integers(-30, 31, (H, W))
    return cv2.cvtColor(np.clip(hsv, 0, 255).astype(np.uint8), cv2.COLOR_HSV2BGR)


def stripe(img, x_frac, color, width=14):
    x = int(x_frac * W)
    cv2.rectangle(img, (x - width // 2, int(H * 0.65)), (x + width // 2, H - 5), color, -1)
    return img


def cfg(**kw):
    return dict(lane_vision.DEFAULTS, **kw)


def find(img, **kw):
    kw.setdefault('entry_detect', False)   # straight test stripes would look like an entry; tested on its own
    return lane_vision.find_lines(img, cfg(**kw))[0]


def test_bare_floor_white_dashes_and_jeans_are_not_the_edge():
    assert not find(floor())['found']
    assert not find(stripe(floor(), 0.75, WHITE))['found']
    assert not find(stripe(floor(), 0.75, JEANS, width=30))['found']


def arc(img, pts, color=BLUE, width=14):
    cv2.polylines(img, [np.int32([(x * W, y * H) for x, y in pts])], False, color, width)
    return img


def test_entry_ahead_when_the_edge_straightens():
    ring = arc(floor(), [(0.95, 0.99), (0.85, 0.85), (0.72, 0.72), (0.62, 0.64)])      # leans left: plain ring
    res = find(ring, entry_detect=True, entry_bend=-0.06)
    assert res['found'] and res['bend'] < -0.13 and not res['entry'] and res['error'] > -0.95
    entry = arc(floor(), [(0.80, 0.99), (0.79, 0.85), (0.82, 0.72), (0.90, 0.64)])     # turns out: entry road
    res = find(entry, entry_detect=True, entry_bend=-0.06)
    assert res['found'] and res['bend'] > -0.06 and res['entry'] and res['error'] == lane_vision.DEFAULTS['lost_bias']
    assert not find(entry, entry_detect=False, entry_bend=-0.06)['entry']              # switched off


def test_edge_only_far_away_means_heading_at_it():
    beside = arc(floor(), [(0.95, 0.99), (0.85, 0.85), (0.72, 0.72), (0.62, 0.64)])   # plain ring: reaches the bottom
    res = find(beside, entry_detect=True, edge_near=0.45)
    assert res['near'] > 0.9 and not res['ahead'] and not res['entry']
    ahead = arc(floor(), [(0.70, 0.66), (0.85, 0.68), (0.99, 0.70)])                    # window corner: only far away, right
    res = find(ahead, entry_detect=True, edge_near=0.45)
    assert res['found'] and res['near'] < 0.45 and res['ahead'] and res['error'] == lane_vision.DEFAULTS['lost_bias']
    assert not find(ahead, entry_detect=True, edge_near=0.0)['ahead']                  # 0 = off
    assert not find(ahead, entry_detect=False, edge_near=0.45)['ahead']                # entry detection off


RUG = hsv_bgr(110, 60, 100)       # dark blue-grey rug outside the ring (measured Dec 3: floor V 94-133)


def test_blue_on_the_dark_rug_is_not_the_edge():
    img = floor()
    cv2.rectangle(img, (int(0.55 * W), int(0.62 * H)), (W, H), RUG, -1)
    rng = np.random.default_rng(1)
    for _ in range(60):                  # rug speckles that pass the blue filter
        x, y = int(rng.integers(int(0.6 * W), W - 8)), int(rng.integers(int(0.66 * H), H - 8))
        cv2.circle(img, (x, y), 4, BLUE, -1)
    assert find(img, bg_v_min=0)['found']                      # without the check the rug looks like the edge
    res = find(img, bg_v_min=140)
    assert not res['found'] and res['rug'] >= 1                # with it: no edge -> gap turn
    ring = stripe(floor(), 0.78, BLUE)                         # tape on wood still counts
    assert find(ring, bg_v_min=140)['found']


def test_follows_the_outer_edge_not_the_island_line():
    img = stripe(stripe(floor(), 0.25, BLUE), 0.78, BLUE)
    res = find(img)
    assert res['found'] and abs(res['x'] - 0.78) < 0.02 and len(res['candidates']) == 1
    assert abs(res['raw_error'] - (res['x'] - 0.80) / 0.20) < 1e-9
    assert abs(res['error'] - (-0.5 + res['raw_error'])) < 1e-9 and not res['capped']


def test_edge_can_only_fine_tune_the_fixed_turn():
    out = find(stripe(floor(), 0.97, BLUE))             # edge bending out at an entry
    assert out['capped'] and abs(out['error'] - (-0.5 + 0.25)) < 1e-9
    inn = find(stripe(floor(), 0.40, BLUE))             # drifting out: more left, up to the limit
    assert inn['capped'] and abs(inn['error'] - (-0.5 - 0.4)) < 1e-9


def test_large_frames_are_scaled_and_debug_image_draws():
    big = cv2.resize(stripe(floor(), 0.78, BLUE), (1280, 800))
    res, small, mask, y0 = lane_vision.find_lines(big, cfg())
    assert small.shape[1] == 640 and res['found'] and abs(res['x'] - 0.78) < 0.02
    assert lane_vision.debug_image(small, res, mask, y0).shape == small.shape
    none, small, mask, y0 = lane_vision.find_lines(floor(), cfg())
    lane_vision.debug_image(small, none, mask, y0)          # "no edge: gap turn"


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok', name)
