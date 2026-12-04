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
    'lost_bias': -1.0,                           # error with no edge in view (gap at each entry)
    'entry_detect': True,                        # on/off: take the gap turn early when an entry is ahead
    'entry_bend': -0.06,                         # edge leaning less than this = entry ahead: gap turn early
    'edge_near': 0.0,                            # (off; 0.45 tried Dec 3: worse) edge ends above this fraction of the band = heading at it: gap turn (0 = off)
    'blue_target_x': 0.80,                       # where the outer edge should sit (fraction of width)
    'blue_min_x': 0.35,                          # blue left of this is ignored (island line)
    'blue_h_low': 98, 'blue_h_high': 118, 'blue_s_min': 90, 'blue_v_min': 110,   # tape V 140-220, jeans V < 50
    'bg_v_min': 140,                             # floor around a blue blob darker than this = rug, ignored (0 = off)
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
    hsv = cv2.cvtColor(frame_bgr[y0:y1], cv2.COLOR_BGR2HSV)
    mask = blue_mask(hsv, cfg)
    bg_min = float(cfg.get('bg_v_min', 0))
    near_blue = cv2.dilate(mask, np.ones((3, 3), np.uint8), iterations=3) if bg_min > 0 else None
    cands, bends, nears = [], [], []
    rug = 0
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
        if bg_min > 0 and surroundings_v(c, hsv, near_blue) < bg_min:
            rug += 1
            continue                             # dark around it: the blue rug outside the ring, not tape on wood
        cands.append((cx, mo['m01'] / mo['m00'] + y0, area))
        bends.append(edge_bend(c, w))
        nears.append((float(c[:, 0, 1].max()) + 1) / max(y1 - y0, 1))   # 1 = reaches the bottom (beside the car)
    tx = float(cfg['blue_target_x'])
    res = {'found': False, 'x': None, 'error': None, 'raw_error': None, 'capped': False,
           'candidates': cands, 'target_x': tx, 'bend': None, 'entry': False, 'near': None, 'ahead': False, 'rug': rug}
    if cands:
        ref = tx if last_x is None else last_x
        k = min(range(len(cands)), key=lambda i: (abs(cands[i][0] - ref), -cands[i][2]))
        x = cands[k][0]
        raw = (x - tx) / max(min(tx, 1.0 - tx), 0.05)
        corr = max(-float(cfg['correction_limit']), min(float(cfg['correction_right']), raw))
        res.update(found=True, x=x, raw_error=raw, error=float(cfg['curve_bias']) + corr, capped=corr != raw,
                   bend=bends[k], near=nears[k])
        # Entry ahead: on the ring the outer edge leans clearly (its far end further left than its near
        # end, bend -0.13 to -0.32 measured); where it turns out along an entry road it straightens
        # (-0.05 to +0.26). Easing the turn there is what drifted the car out, so turn like in the gap.
        if cfg.get('entry_detect', True) and bends[k] is not None and bends[k] > float(cfg['entry_bend']):
            res.update(entry=True, error=float(cfg['lost_bias']))
        # Edge ahead: on the ring the outer edge runs down beside the car to the bottom of the image. If it
        # only shows up far away (window corner, Dec 3 evening) the car is heading AT it; its x then looks
        # 'too far right' and would ease the turn, so turn like in the gap instead.
        elif cfg.get('entry_detect', True) and nears[k] < float(cfg.get('edge_near', 0)):
            res.update(entry=True, ahead=True, error=float(cfg['lost_bias']))
    return res, frame_bgr, mask, y0


def surroundings_v(contour, hsv, near_blue, pad=12):
    """Median brightness (V) of the floor in a ~12 px ring around the blob, other blue left out.
    Tape lies on wood (159-229 on Dec 3), speckles of the blue rug lie on rug (94-133)."""
    x, y, bw, bh = cv2.boundingRect(contour)
    hh, ww = hsv.shape[:2]
    x0, y0, x1, y1 = max(x - pad, 0), max(y - pad, 0), min(x + bw + pad, ww), min(y + bh + pad, hh)
    blob = np.zeros((y1 - y0, x1 - x0), np.uint8)
    cv2.drawContours(blob, [contour - np.array([x0, y0])], -1, 255, -1)
    ring = (cv2.dilate(blob, np.ones((3, 3), np.uint8), iterations=pad) > 0) & (near_blue[y0:y1, x0:x1] == 0)
    vals = hsv[y0:y1, x0:x1, 2][ring]
    return float(np.median(vals)) if vals.size >= 50 else 255.0


def edge_bend(contour, w, min_height_px=20):
    """(x of the blob's far end - x of its near end) / image width; None if the blob is too short."""
    p = contour[:, 0, :]
    ys, xs = p[:, 1], p[:, 0]
    y0, y1 = int(ys.min()), int(ys.max())
    if y1 - y0 < min_height_px:
        return None
    q = 0.25 * (y1 - y0)
    return float(xs[ys <= y0 + q].mean() - xs[ys >= y1 - q].mean()) / w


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
        if res['ahead']:
            text = f"edge ahead (near {res['near']:.2f}): gap turn {res['error']:+.2f}"
        elif res['entry']:
            text = f"entry ahead (bend {res['bend']:+.2f}): gap turn {res['error']:+.2f}"
        elif res['capped']:
            text += '  LIMITED'
    else:
        text = 'no edge: gap turn'
    if res.get('rug'):
        text += f"  (rug ignored: {res['rug']})"
    for col, th in (((0, 0, 0), 4), ((255, 255, 255), 1)):
        cv2.putText(img, text, (10, max(y0 - 10, 24)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, th)
    return img
