#!/usr/bin/env python3
"""Generate the 12 ArUco marker textures used by models/aruco_marker_0..11.

Run this once on a machine with opencv-contrib installed (the same env
where aruco_localizer_node runs), from the dagger_sim package root:

    python3 scripts/generate_aruco_markers.py

It writes models/aruco_marker_<id>/materials/textures/marker_<id>.png
for id in 0..11, using the same dictionary (DICT_4X4_50) that
aruco_localizer_node must use for detection.
"""
import os

import cv2
from cv2 import aruco

DICTIONARY = aruco.DICT_4X4_50
NUM_MARKERS = 12
IMAGE_SIZE_PX = 400
BORDER_BITS = 1

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def generate_marker(dictionary, marker_id, size_px, border_bits):
    if hasattr(aruco, "generateImageMarker"):
        return aruco.generateImageMarker(dictionary, marker_id, size_px, borderBits=border_bits)
    return aruco.drawMarker(dictionary, marker_id, size_px, borderBits=border_bits)


def main():
    aruco_dict = aruco.getPredefinedDictionary(DICTIONARY)

    for marker_id in range(NUM_MARKERS):
        out_dir = os.path.join(
            REPO_ROOT, "models", f"aruco_marker_{marker_id}", "materials", "textures"
        )
        os.makedirs(out_dir, exist_ok=True)
        out_path = os.path.join(out_dir, f"marker_{marker_id}.png")

        image = generate_marker(aruco_dict, marker_id, IMAGE_SIZE_PX, BORDER_BITS)
        cv2.imwrite(out_path, image)
        print(f"wrote {out_path}")


if __name__ == "__main__":
    main()