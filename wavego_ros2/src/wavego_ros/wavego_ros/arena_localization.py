"""Robot pose in the arena from ArUco marker corners (challenge 3). Numpy/OpenCV only, no ROS.

Frames (all right-handed, meters):
    W  arena: origin at the corner of the official drawing, x along the 2.00 m wall, y along the 1.47 m wall, z up
    M  marker (OpenCV): x to the right and y up when looking at it, z out of the wall (toward the viewer)
    C  camera (OpenCV): x right, y down, z forward
    R  robot: x forward, y left, z up, origin on the floor under the body center
T_A_B is the 4x4 pose of frame B expressed in frame A.

Method: each marker alone gives a camera pose (IPPE, two candidate solutions). The candidate that puts the
robot on the floor (known camera height) is kept; markers with no such candidate are rejected, which also
rejects the turret targets on top of the walls even if they reuse IDs 1-12. The corners of all kept markers
then go into one solvePnP, refined from the best single-marker pose.
"""
import math

import cv2
import numpy as np
import yaml


def rot_z_up(normal_yaw_deg):
    """R_W_M of a marker on a vertical wall whose normal (pointing into the arena) has this yaw."""
    a = math.radians(normal_yaw_deg)
    z = np.array([math.cos(a), math.sin(a), 0.0])   # out of the wall
    y = np.array([0.0, 0.0, 1.0])                    # up
    return np.column_stack([np.cross(y, z), y, z])


def marker_object_points(size):
    """Corners in the marker frame, in the order returned by the ArUco detector (TL, TR, BR, BL)."""
    h = size / 2.0
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)


def make_pose(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def load_map(path):
    """aruco_map.yaml -> (marker_size, {id: T_W_M})."""
    with open(path) as f:
        data = yaml.safe_load(f)
    markers = {int(k): make_pose(rot_z_up(m["yaw"]), [m["x"], m["y"], m["z"]]) for k, m in data["markers"].items()}
    return float(data["marker_size"]), markers


def camera_in_robot(x, y, z, pitch_down_deg):
    """T_R_C of a camera at (x, y, z) in the robot frame, looking forward, tilted down by pitch_down_deg."""
    R0 = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=np.float64)   # columns: x_C, y_C, z_C in R
    p = math.radians(pitch_down_deg)
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    return make_pose(Ry @ R0, [x, y, z])


def to_pose(rvec, tvec):
    R, _ = cv2.Rodrigues(rvec)
    return make_pose(R, np.ravel(tvec))


def robot_xy_yaw(T_W_R):
    """(x, y, yaw_rad, z) of the robot; z is ~0 for a physically possible pose."""
    x_axis = T_W_R[:3, 0]
    return T_W_R[0, 3], T_W_R[1, 3], math.atan2(x_axis[1], x_axis[0]), T_W_R[2, 3]


def reprojection_error(obj, img, rvec, tvec, K, dist):
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    return float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))


def localize(detections, markers, size, K, dist, T_R_C, max_height_error=0.08, max_reproj_px=3.0):
    """Robot pose from detections [(id, corners (4, 2) in pixels), ...].

    Returns None if no marker gives a valid pose, else a dict:
        x, y (m), yaw (rad, from +x, counterclockwise), ids (markers used), reproj_px (joint fit error)
    """
    obj_m = marker_object_points(size)
    T_C_R = np.linalg.inv(T_R_C)
    kept = []        # (pixel area, id, corners, T_W_C)
    for marker_id, corners in detections:
        if marker_id not in markers:
            continue
        img = np.asarray(corners, dtype=np.float64).reshape(4, 2)
        n, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj_m, img, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        best = None
        for rvec, tvec in zip(rvecs[:n], tvecs[:n]):
            T_W_C = markers[marker_id] @ np.linalg.inv(to_pose(rvec, tvec))
            height = abs(robot_xy_yaw(T_W_C @ T_C_R)[3])
            if height < max_height_error and (best is None or height < best[0]):
                best = (height, T_W_C)
        if best is not None:
            kept.append((cv2.contourArea(img.astype(np.float32)), marker_id, img, best[1]))
    if not kept:
        return None

    # Joint fit of all kept corners in the arena frame, starting from the biggest (closest) marker
    kept.sort(key=lambda k: -k[0])
    obj = np.vstack([(markers[i] @ np.c_[obj_m, np.ones(4)].T).T[:, :3] for _, i, _, _ in kept])
    img = np.vstack([c for _, _, c, _ in kept])
    T_C_W = np.linalg.inv(kept[0][3])
    rvec, _ = cv2.Rodrigues(T_C_W[:3, :3])
    tvec = T_C_W[:3, 3].reshape(3, 1)
    if len(kept) > 1:
        _, rvec, tvec = cv2.solvePnP(obj, img, K, dist, rvec, tvec, useExtrinsicGuess=True,
                                     flags=cv2.SOLVEPNP_ITERATIVE)
    err = reprojection_error(obj, img, rvec, tvec, K, dist)
    if err > max_reproj_px:
        return None
    x, y, yaw, _ = robot_xy_yaw(np.linalg.inv(to_pose(rvec, tvec)) @ T_C_R)
    return {"x": x, "y": y, "yaw": yaw, "ids": [i for _, i, _, _ in kept], "reproj_px": err}
