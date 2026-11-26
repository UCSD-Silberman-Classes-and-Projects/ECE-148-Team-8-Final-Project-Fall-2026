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
