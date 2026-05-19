#!/usr/bin/env python3
import argparse
import os
import pickle
import sys
import time

import cv2
import numpy as np


ROOT = "/home/trungbao/cyberrunner_local_ws"
sys.path.insert(0, os.path.join(ROOT, "src/cyberrunner/cyberrunner_dreamer"))

from cyberrunner_dreamer.path import LinearPath  # noqa: F401, needed for pickle
from cyberrunner_dreamer.cyberrunner_layout import cyberrunner_hard_layout as layout


def load_live_frame(timeout=5.0):
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    class OneFrame(Node):
        def __init__(self):
            super().__init__("map_overlay_capture_once")
            self.bridge = CvBridge()
            self.frame = None
            self.sub = self.create_subscription(
                Image, "/cyberrunner_camera/image", self.cb, 1
            )

        def cb(self, msg):
            self.frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    rclpy.init(args=None)
    node = OneFrame()
    deadline = time.time() + timeout
    while rclpy.ok() and node.frame is None and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    frame = None if node.frame is None else node.frame.copy()
    node.destroy_node()
    rclpy.shutdown()
    if frame is None:
        raise RuntimeError("Could not receive /cyberrunner_camera/image")
    return frame


def scaled(points, path, scale, dx, dy):
    points = np.asarray(points, dtype=np.float32)
    center = np.array([path.width / 2.0, path.height / 2.0], dtype=np.float32)
    return (points - center) * scale + center + np.array([dx, dy], dtype=np.float32)


def draw_overlay(frame, path, markers, scale=1.0, dx=0.0, dy=0.0, alpha=0.78):
    # markers.csv is saved in estimator order after calibration:
    # [screen top-right, screen top-left, screen bottom-right, screen bottom-left].
    # For visual projection we use board order: bottom-left, bottom-right, top-right, top-left.
    dst_screen = np.array([markers[3], markers[2], markers[0], markers[1]], dtype=np.float32)

    c2c_x = 0.2835
    c2c_y = 0.2385
    mx = (c2c_x - path.width) / 2.0
    my = (c2c_y - path.height) / 2.0
    src_marker_rect = np.array(
        [
            [-mx, -my],
            [path.width + mx, -my],
            [path.width + mx, path.height + my],
            [-mx, path.height + my],
        ],
        dtype=np.float32,
    )
    homography, _ = cv2.findHomography(src_marker_rect, dst_screen)

    def project(points):
        pts = scaled(points, path, scale, dx, dy).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts.astype(np.float32), homography).reshape(-1, 2)

    layer = frame.copy()

    board_rect = project([[0, 0], [path.width, 0], [path.width, path.height], [0, path.height]])
    cv2.polylines(
        layer,
        [np.round(board_rect).astype(np.int32)],
        True,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )

    for x0, x1, y in layout["walls_h"]:
        pts = project([[x0, y], [x1, y]])
        cv2.line(
            layer,
            tuple(np.round(pts[0]).astype(int)),
            tuple(np.round(pts[1]).astype(int)),
            (25, 25, 25),
            4,
            cv2.LINE_AA,
        )
    for y0, y1, x in layout["walls_v"]:
        pts = project([[x, y0], [x, y1]])
        cv2.line(
            layer,
            tuple(np.round(pts[0]).astype(int)),
            tuple(np.round(pts[1]).astype(int)),
            (25, 25, 25),
            4,
            cv2.LINE_AA,
        )
    for x, y in layout["holes"]:
        c = project([[x, y]])[0]
        cv2.circle(layer, tuple(np.round(c).astype(int)), 6, (0, 0, 255), 2, cv2.LINE_AA)

    path_px = project(path.points[::2])
    cv2.polylines(
        layer,
        [np.round(path_px).astype(np.int32)],
        False,
        (0, 255, 0),
        2,
        cv2.LINE_AA,
    )

    start_px, finish_px = project([path.points[0], path.points[-1]])
    cv2.circle(layer, tuple(np.round(start_px).astype(int)), 7, (255, 0, 0), -1, cv2.LINE_AA)
    cv2.putText(
        layer,
        "START",
        tuple(np.round(start_px + [8, -8]).astype(int)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (255, 0, 0),
        1,
        cv2.LINE_AA,
    )
    cv2.circle(layer, tuple(np.round(finish_px).astype(int)), 7, (0, 0, 255), -1, cv2.LINE_AA)
    cv2.putText(
        layer,
        "FINISH",
        tuple(np.round(finish_px + [8, -8]).astype(int)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (0, 0, 255),
        1,
        cv2.LINE_AA,
    )

    labels = [("TR", 0), ("TL", 1), ("BR", 2), ("BL", 3)]
    for label, idx in labels:
        x, y = markers[idx]
        cv2.drawMarker(
            layer,
            (int(round(x)), int(round(y))),
            (255, 255, 255),
            cv2.MARKER_CROSS,
            18,
            2,
        )
        cv2.putText(
            layer,
            label,
            (int(x) + 8, int(y) - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )

    cv2.putText(
        layer,
        f"scale={scale:.2f} dx={dx:+.3f} dy={dy:+.3f}",
        (12, 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )
    return cv2.addWeighted(layer, alpha, frame, 1.0 - alpha, 0)


def make_scale_sheet(frame, path, markers, scales, out):
    thumbs = []
    for scale in scales:
        img = draw_overlay(frame, path, markers, scale=scale)
        thumb = cv2.resize(img, (320, 200), interpolation=cv2.INTER_AREA)
        thumbs.append(thumb)
    rows = []
    for i in range(0, len(thumbs), 3):
        rows.append(np.hstack(thumbs[i : i + 3]))
    sheet = np.vstack(rows)
    cv2.imwrite(out, sheet)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scale", type=float, default=1.0)
    parser.add_argument("--dx", type=float, default=0.0, help="x offset in meters")
    parser.add_argument("--dy", type=float, default=0.0, help="y offset in meters")
    parser.add_argument("--input", default="", help="optional existing camera image")
    parser.add_argument("--output", default=os.path.join(ROOT, "map_check_camera_overlay.png"))
    parser.add_argument("--scale-sheet", action="store_true")
    args = parser.parse_args()

    pkl_path = os.path.join(
        ROOT, "src/cyberrunner/cyberrunner_dreamer/data/path_0002_hard.pkl"
    )
    markers_path = os.path.join(
        ROOT, "src/cyberrunner/cyberrunner_state_estimation/markers.csv"
    )
    with open(pkl_path, "rb") as f:
        path = pickle.load(f)
    markers = np.loadtxt(markers_path, delimiter=",").astype(np.float32)

    if args.input:
        frame = cv2.imread(args.input)
        if frame is None:
            raise RuntimeError(f"Could not read {args.input}")
    else:
        frame = load_live_frame()
        cv2.imwrite(os.path.join(ROOT, "map_check_camera_raw.png"), frame)

    if args.scale_sheet:
        make_scale_sheet(
            frame,
            path,
            markers,
            [0.82, 0.88, 0.94, 1.00, 1.06, 1.12, 1.18, 1.24, 1.30],
            args.output,
        )
    else:
        img = draw_overlay(frame, path, markers, args.scale, args.dx, args.dy)
        cv2.imwrite(args.output, img)
    print(args.output)


if __name__ == "__main__":
    main()
