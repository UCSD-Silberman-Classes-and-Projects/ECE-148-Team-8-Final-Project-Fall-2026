"""Writes printable ArUco marker PNGs: ros2 run race_checkpoints_pkg make_markers [out_dir]"""
import os
import sys

import cv2
import numpy as np

MARKERS = [(0, 'START'), (1, 'A'), (2, 'B'), (3, 'C'), (4, 'FINISH')]


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/home/projects/race_markers'
    os.makedirs(out, exist_ok=True)
    aruco = cv2.aruco
    d = (aruco.getPredefinedDictionary if hasattr(aruco, 'ArucoDetector') else aruco.Dictionary_get)(
        aruco.DICT_4X4_50)
    draw = aruco.generateImageMarker if hasattr(aruco, 'generateImageMarker') else aruco.drawMarker
    for mid, label in MARKERS:
        marker = draw(d, mid, 800)
        page = np.full((1100, 1000), 255, np.uint8)       # white border = quiet zone
        page[100:900, 100:900] = marker
        cv2.putText(page, f'{label}  (ArUco 4x4 id {mid})', (110, 1020), cv2.FONT_HERSHEY_SIMPLEX, 1.6, 0, 3)
        path = os.path.join(out, f'marker_{mid}_{label}.png')
        cv2.imwrite(path, page)
        print(path)


if __name__ == '__main__':
    main()
