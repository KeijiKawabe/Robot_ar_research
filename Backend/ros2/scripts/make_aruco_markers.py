#!/usr/bin/env python3
"""箱に貼る ArUco マーカーの画像 (PNG) を作る。ROS は不要。

  python3 make_aruco_markers.py --ids 0 1 2 --size-mm 40 --out markers
      -> markers/aruco_4x4_50_id0_40mm.png ...  (白い余白と ID の文字付き)

印刷するときは「実際のサイズ (100%)」で。PNG に解像度 (dpi) を埋め込めないので、画像の一辺が
(size-mm + 2 * margin-mm) になるように貼り付ける。印刷後に黒い枠の一辺を定規で測り、
config/aruco_boxes.yaml の marker_size に入れる。
"""
import argparse
import os

import cv2
import numpy as np


def marker_image(dictionary, marker_id, pixels):
    if hasattr(cv2.aruco, 'generateImageMarker'):
        return cv2.aruco.generateImageMarker(dictionary, marker_id, pixels)
    return cv2.aruco.drawMarker(dictionary, marker_id, pixels)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ids', type=int, nargs='+', required=True, help='マーカー ID')
    ap.add_argument('--dictionary', default='DICT_4X4_50')
    ap.add_argument('--size-mm', type=float, default=40.0, help='黒い枠の外側の一辺 [mm]')
    ap.add_argument('--margin-mm', type=float, default=5.0, help='まわりの白い余白 [mm] (検出に必要)')
    ap.add_argument('--dpi', type=int, default=600)
    ap.add_argument('--out', default='markers')
    args = ap.parse_args()

    dict_id = getattr(cv2.aruco, args.dictionary)
    dictionary = (cv2.aruco.getPredefinedDictionary(dict_id) if hasattr(cv2.aruco, 'getPredefinedDictionary')
                  else cv2.aruco.Dictionary_get(dict_id))
    px = round(args.size_mm / 25.4 * args.dpi)
    margin = round(args.margin_mm / 25.4 * args.dpi)
    os.makedirs(args.out, exist_ok=True)
    name = args.dictionary.replace('DICT_', '').lower()
    for marker_id in args.ids:
        canvas = np.full((px + 2 * margin, px + 2 * margin), 255, dtype=np.uint8)
        canvas[margin:margin + px, margin:margin + px] = marker_image(dictionary, marker_id, px)
        scale = margin / 60.0
        cv2.putText(canvas, f'id {marker_id}', (margin, canvas.shape[0] - round(margin * 0.25)),
                    cv2.FONT_HERSHEY_SIMPLEX, scale, 0, max(1, round(scale * 2)), cv2.LINE_AA)
        path = os.path.join(args.out, f'aruco_{name}_id{marker_id}_{args.size_mm:g}mm.png')
        cv2.imwrite(path, canvas)
        print(f'{path}  ({canvas.shape[0]} px = {args.size_mm + 2 * args.margin_mm:g} mm)')


if __name__ == '__main__':
    main()
