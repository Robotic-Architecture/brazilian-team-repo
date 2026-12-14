"""Localization on synthetic views of the arena: project the map from a known robot pose, then recover it."""
import math
import os

import cv2
import numpy as np
import pytest

from wavego_ros.arena_localization import (camera_in_robot, load_map, localize, make_pose, marker_object_points,
                                           rot_z_up)
from wavego_ros.aruco_detector import ArucoDetector

MAP = os.path.join(os.path.dirname(__file__), "..", "config", "aruco_map.yaml")
SIZE, MARKERS = load_map(MAP)
W, H = 640, 480
K = np.array([[500.0, 0, W / 2], [0, 500.0, H / 2], [0, 0, 1]])
NO_DIST = np.zeros(5)
T_R_C = camera_in_robot(0.10, 0.0, 0.10, 5.0)

# on the trajectory, facing the next side, plus a diagonal view
POSES = [(0.60, 0.385, 0), (1.64, 0.70, 90), (1.00, 1.085, 180), (0.36, 0.70, -90), (1.00, 0.70, 30)]


def robot_pose(x, y, yaw_deg):
    a = math.radians(yaw_deg)
    return make_pose(np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]),
                     [x, y, 0])


def project(T_W_M, T_W_R):
    """Pixel corners of a marker seen from the robot, or None if not fully visible from the front."""
    T_C_M = np.linalg.inv(T_W_R @ T_R_C) @ T_W_M
    pts = (T_C_M @ np.c_[marker_object_points(SIZE), np.ones(4)].T).T[:, :3]
    to_cam = -T_C_M[:3, 3]
    if np.any(pts[:, 2] < 0.05) or T_C_M[:3, 2] @ to_cam <= 0:
        return None
    px = (K @ pts.T).T
    px = px[:, :2] / px[:, 2:]
    inside = np.all((px > 5) & (px < [W - 5, H - 5]))
    return px if inside else None


def visible(T_W_R, markers=MARKERS):
    return [(i, c) for i, T in markers.items() if (c := project(T, T_W_R)) is not None]


def marker_bitmap(marker_id, cell=20):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    draw = cv2.aruco.generateImageMarker if hasattr(cv2.aruco, "generateImageMarker") else cv2.aruco.drawMarker
    return cv2.copyMakeBorder(draw(d, marker_id, 6 * cell), cell, cell, cell, cell, cv2.BORDER_CONSTANT, value=255)


def render(T_W_R, cell=20):
    """Gray wall image with every visible marker warped in place (white margin around each one)."""
    img = np.full((H, W), 170, np.uint8)
    for marker_id, corners in visible(T_W_R):
        bmp = marker_bitmap(marker_id, cell)
        src = np.float32([[cell, cell], [7 * cell, cell], [7 * cell, 7 * cell], [cell, 7 * cell]])
        Hm = cv2.getPerspectiveTransform(src, np.float32(corners))
        warped = cv2.warpPerspective(bmp, Hm, (W, H))
        mask = cv2.warpPerspective(np.full_like(bmp, 255), Hm, (W, H))
        img[mask > 0] = warped[mask > 0]
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def angle_diff_deg(a, b):
    return abs((math.degrees(a) - b + 180) % 360 - 180)


@pytest.mark.parametrize("pose", POSES)
def test_exact_corners_give_exact_pose(pose):
    dets = visible(robot_pose(*pose))
    assert dets, "each test pose should see a marker"
    r = localize(dets, MARKERS, SIZE, K, NO_DIST, T_R_C)
    assert r is not None
    assert math.hypot(r["x"] - pose[0], r["y"] - pose[1]) < 0.002
    assert angle_diff_deg(r["yaw"], pose[2]) < 0.2


@pytest.mark.parametrize("pose", POSES)
def test_rendered_image_through_detector(pose):
    frame = render(robot_pose(*pose))
    _, dets = ArucoDetector(marker_size_m=SIZE).detect(frame, K, NO_DIST, undistort=False, draw=False)
    r = localize([(d["id"], d["corners"]) for d in dets], MARKERS, SIZE, K, NO_DIST, T_R_C)
    assert r is not None
    assert math.hypot(r["x"] - pose[0], r["y"] - pose[1]) < 0.03
    assert angle_diff_deg(r["yaw"], pose[2]) < 2.0


def test_single_marker_is_enough():
    pose = POSES[0]
    dets = visible(robot_pose(*pose))[:1]
    r = localize(dets, MARKERS, SIZE, K, NO_DIST, T_R_C)
    assert r is not None and r["ids"] == [dets[0][0]]
    assert math.hypot(r["x"] - pose[0], r["y"] - pose[1]) < 0.002


def test_turret_target_with_a_reused_id_is_rejected():
    pose = robot_pose(*POSES[0])
    target = {5: make_pose(rot_z_up(180), [2.0, 0.49, 0.35])}       # ID 5, but on top of the wall
    seen = visible(pose, target)
    assert seen and localize(seen, MARKERS, SIZE, K, NO_DIST, T_R_C) is None
    real = [d for d in visible(pose) if d[0] == 6]                    # mixed with a real marker
    r = localize(seen + real, MARKERS, SIZE, K, NO_DIST, T_R_C)
    assert r is not None and r["ids"] == [6]


def test_nothing_known_in_view():
    assert localize([], MARKERS, SIZE, K, NO_DIST, T_R_C) is None
    fake = [(42, np.float32([[0, 0], [10, 0], [10, 10], [0, 10]]))]   # ID not in the map
    assert localize(fake, MARKERS, SIZE, K, NO_DIST, T_R_C) is None
