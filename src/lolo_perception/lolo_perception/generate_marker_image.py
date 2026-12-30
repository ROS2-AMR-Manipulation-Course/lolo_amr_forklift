"""Write printable marker PNGs (for real pallets). Simulation pallets do not use these files.

  ros2 run lolo_perception generate_marker_image --ids 0 1 2 --out ~/lolo_markers
Print so that the BLACK square is exactly marker_size (config/aruco.yaml) wide.
"""
import argparse
import os

import cv2
import numpy as np

from lolo_perception.detector import marker_cells


def main():
    parser = argparse.ArgumentParser(description='Generate ArUco marker images')
    parser.add_argument('--ids', type=int, nargs='+', default=[0, 1, 2])
    parser.add_argument('--dict', default='DICT_4X4_100')
    parser.add_argument('--cell-px', type=int, default=100)
    parser.add_argument('--out', default='markers')
    args = parser.parse_args()
    out = os.path.expanduser(args.out)
    os.makedirs(out, exist_ok=True)
    for marker_id in args.ids:
        cells = marker_cells(args.dict, marker_id)
        black = np.kron(cells, np.ones((args.cell_px, args.cell_px), dtype=bool))
        image = np.pad(np.where(black, 0, 255).astype(np.uint8), args.cell_px, constant_values=255)
        path = os.path.join(out, f'marker_{args.dict}_id{marker_id}.png')
        cv2.imwrite(path, image)
        print(f'saved {path}')


if __name__ == '__main__':
    main()
