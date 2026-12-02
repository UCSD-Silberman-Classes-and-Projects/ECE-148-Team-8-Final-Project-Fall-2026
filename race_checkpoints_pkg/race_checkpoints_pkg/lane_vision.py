"""Circle following on the indoor roundabout: follow the blue outer edge tape (OpenCV + numpy, no ROS).

Looks at a band near the bottom of the image, keeps blue pixels (the ring's outer edge tape; jeans have
the same hue but are much darker) and turns each tape-shaped blob into a candidate. It follows ONE: the
candidate closest to where the edge was in the last frame (or, with no recent edge, closest to
`blue_target_x`). Blue left of `blue_min_x` (the island line) is ignored.

Circle mode: the car always drives the ring's fixed left turn (`curve_bias`); the edge only fine-tunes it,
by at most `correction_limit` more left and `correction_right` less left. Just before each entry the edge
bends outward along the entry road, and the straights have blue edges too, so without these limits the
car follows them off the ring. With no edge in view (the gap at each entry) the error is `lost_bias`
(a firmer left), sent by lane_detection_node.

The error has the class lane_detection_node's meaning (<0 = steer left), so the class lane_guidance_node
steers from /centroid unchanged:
    line error = (edge_x - blue_target_x) / min(blue_target_x, 1 - blue_target_x)
    error      = curve_bias + clamp(line error, -correction_limit, +correction_right)
"""
import cv2
import numpy as np

DEFAULTS = {
    'curve_bias': -0.5,                          # the ring's fixed turn (<0 = left, counterclockwise)
    'correction_limit': 0.4,                     # the edge may add at most this much more LEFT
    'correction_right': 0.25,                    # ...and take at most this much of the left turn away
    'lost_bias': -0.9,                           # error with no edge in view (gap at each entry)
    'blue_target_x': 0.80,                       # where the outer edge should sit (fraction of width)
    'blue_min_x': 0.35,                          # blue left of this is ignored (island line)
    'blue_h_low': 98, 'blue_h_high': 118, 'blue_s_min': 90, 'blue_v_min': 110,   # tape V 140-220, jeans V < 50
    'roi_top': 0.62, 'roi_bottom': 1.0,          # band of the image to look at (class: rows_offset 0.62)
    'process_width': 640,
    'min_area_px': 40,                           # at process_width: smaller blobs are noise
    'max_thick_px': 60,                          # thicker blobs are glare/clothes, unless they are thin arcs
}
TINT_BGR = (255, 0, 255)                         # blue tape shown magenta in the Lane view


def blue_mask(hsv, cfg):
    m = cv2.inRange(hsv, (int(cfg['blue_h_low']), int(cfg['blue_s_min']), int(cfg['blue_v_min'])),
                    (int(cfg['blue_h_high']), 255, 255))
    kernel = np.ones((3, 3), np.uint8)           # drop speckle, then join the pixels of one piece of tape
    return cv2.dilate(cv2.morphologyEx(m, cv2.MORPH_OPEN, kernel), kernel, iterations=2)


def find_lines(frame_bgr, cfg, last_x=None):
    """Return (result, frame, mask, y0): frame is the (resized) image the work was done on, mask the blue
    mask of the band starting at row y0.
    result = {'found', 'x', 'error', 'raw_error', 'capped', 'candidates': [(x, y, area)], 'target_x'};
    x values are fractions of the image width (0..1), y values rows of `frame`."""
    h, w = frame_bgr.shape[:2]
    if w > cfg['process_width']:
        s = cfg['process_width'] / float(w)
        frame_bgr = cv2.resize(frame_bgr, (int(w * s), int(h * s)))
        h, w = frame_bgr.shape[:2]
    y0, y1 = int(h * cfg['roi_top']), max(int(h * cfg['roi_bottom']), int(h * cfg['roi_top']) + 2)
    mask = blue_mask(cv2.cvtColor(frame_bgr[y0:y1], cv2.COLOR_BGR2HSV), cfg)
    cands = []
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contours:
        area = cv2.contourArea(c)
        if area < cfg['min_area_px']:
            continue
        (_, _), (rw, rh), _ = cv2.minAreaRect(c)
        if min(rw, rh) > cfg['max_thick_px'] and area / max(rw * rh, 1.0) > 0.35:
            continue                             # fat and filled: not tape (a curved tape arc fills little)
        mo = cv2.moments(c)
        if mo['m00'] == 0:
            continue
        cx = mo['m10'] / mo['m00'] / w
        if cx < cfg['blue_min_x']:
            continue                             # island line
        cands.append((cx, mo['m01'] / mo['m00'] + y0, area))
    tx = float(cfg['blue_target_x'])
    res = {'found': False, 'x': None, 'error': None, 'raw_error': None, 'capped': False,
           'candidates': cands, 'target_x': tx}
    if cands:
        ref = tx if last_x is None else last_x
        x = min(cands, key=lambda c: (abs(c[0] - ref), -c[2]))[0]
        raw = (x - tx) / max(min(tx, 1.0 - tx), 0.05)
        corr = max(-float(cfg['correction_limit']), min(float(cfg['correction_right']), raw))
        res.update(found=True, x=x, raw_error=raw, error=float(cfg['curve_bias']) + corr, capped=corr != raw)
    return res, frame_bgr, mask, y0


def debug_image(frame_bgr, res, mask, y0):
    """Camera band with blue tape tinted, candidate dots, the followed edge (red) and the target (green)."""
    img = frame_bgr.copy()
    h, w = img.shape[:2]
    band = img[y0:]
    sel = mask[:band.shape[0]] > 0
    band[sel] = (0.45 * band[sel] + 0.55 * np.array(TINT_BGR)).astype(np.uint8)
    img[:y0] = (img[:y0] * 0.45).astype(np.uint8)          # dim what the lane finder ignores
    cv2.line(img, (0, y0), (w, y0), (200, 200, 200), 1)
    tx = int(res['target_x'] * w)
    cv2.line(img, (tx, y0), (tx, h), (80, 220, 80), 2)
    for x, y, _ in res['candidates']:
        cv2.circle(img, (int(x * w), int(y)), 5, TINT_BGR, -1)
    if res['found']:
        cv2.line(img, (int(res['x'] * w), y0), (int(res['x'] * w), h), (0, 0, 255), 3)
        text = f"blue edge  error {res['error']:+.2f}  (edge {res['raw_error']:+.2f})"
        if res['capped']:
            text += '  LIMITED'
    else:
        text = 'no edge: gap turn'
    for col, th in (((0, 0, 0), 4), ((255, 255, 255), 1)):
        cv2.putText(img, text, (10, max(y0 - 10, 24)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, th)
    return img
