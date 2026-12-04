"""Shared ArUco detector setup (used by the detector, identify tool and GUI).

Tuned for markers at the side of the track: seen at an angle, near the image edge, and
against bright backgrounds. Measured on the car (marker near the left edge, window behind
it, 640 px wide image): default parameters 0/46 frames, these parameters 46/46.
"""
import cv2


def tune(p):
    p.adaptiveThreshWinSizeMin = 3      # wider range of threshold windows: copes with backlight
    p.adaptiveThreshWinSizeMax = 53
    p.adaptiveThreshWinSizeStep = 4
    p.minMarkerPerimeterRate = 0.01     # accept smaller (farther) markers; default 0.03
    p.polygonalApproxAccuracyRate = 0.05  # accept more squashed squares (viewed at an angle)
    p.perspectiveRemovePixelPerCell = 8
    p.perspectiveRemoveIgnoredMarginPerCell = 0.2
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return p


def make_aruco(dict_name='DICT_4X4_50'):
    """Returns detect(gray) -> (corners, ids). Works with old (<4.7) and new OpenCV APIs."""
    aruco = cv2.aruco
    dict_id = getattr(aruco, dict_name)
    if hasattr(aruco, 'ArucoDetector'):
        det = aruco.ArucoDetector(aruco.getPredefinedDictionary(dict_id), tune(aruco.DetectorParameters()))
        return lambda gray: det.detectMarkers(gray)[:2]
    dictionary = aruco.Dictionary_get(dict_id)
    params = tune(aruco.DetectorParameters_create())
    return lambda gray: aruco.detectMarkers(gray, dictionary, parameters=params)[:2]


# Live view drawing, shared by the GUI (identify/demo) and the detector (race view)
COLORS = {'START': (80, 200, 255), 'A': (255, 170, 60), 'B': (120, 220, 120),
          'C': (230, 120, 230), 'GOAL': (80, 80, 255)}


def pretty(label):
    return label.title() if len(label) > 1 else label


def draw_markers(frame, corners, ids, labels):
    """Coloured box + name for each marker (grey 'id N?' for unknown ids). Returns the labels in view."""
    visible = set()
    if ids is None:
        return visible
    for c, i in zip(corners, ids.flatten()):
        lbl = labels.get(int(i))
        pts = c.reshape(-1, 2).astype(int)
        color = COLORS.get(lbl, (160, 160, 160))
        cv2.polylines(frame, [pts], True, color, 3)
        x, y = pts[:, 0].min(), pts[:, 1].min()
        text = pretty(lbl) if lbl else f'id {int(i)}?'
        cv2.putText(frame, text, (int(x), max(int(y) - 8, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5)
        cv2.putText(frame, text, (int(x), max(int(y) - 8, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2)
        if lbl:
            visible.add(lbl)
    return visible
