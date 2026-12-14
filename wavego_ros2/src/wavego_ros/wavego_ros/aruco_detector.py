import os
import cv2
import numpy as np


def load_calibration(npz_path="camera_calibration.npz"):
    """Load K and dist_coeffs from a .npz file, if it exists."""
    if os.path.exists(npz_path):
        data = np.load(npz_path)
        print(f"Calibration loaded from: {npz_path}")
        return data["camera_matrix"].astype(np.float32), data["dist_coeffs"].astype(np.float32)
    return None, None


class ArucoDetector:
    def __init__(self, dict_id=cv2.aruco.DICT_4X4_50, marker_size_m=0.095, use_clahe=True):
        """
        dict_id: ArUco dictionary of the arena markers (DICT_4X4_50, IDs 1-12)
        marker_size_m: side of the printed marker in meters (arena: 9.5 cm)
        use_clahe: apply CLAHE on the gray image to improve detection (slide 13)
        """
        self.marker_size_m = marker_size_m
        self.use_clahe = use_clahe
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) if use_clahe else None
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)

        # Works with OpenCV >= 4.7 and older versions (< 4.7)
        if hasattr(cv2.aruco, "ArucoDetector"):
            self.params = cv2.aruco.DetectorParameters()
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.params)
            self._use_new_api = True
        else:
            self.params = cv2.aruco.DetectorParameters_create()
            self._use_new_api = False

        # 3D corners in the marker frame (OpenCV order: top-left, top-right, bottom-right, bottom-left)
        half = marker_size_m / 2.0
        self.obj_points = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0],
        ], dtype=np.float32)

    def detect(self, frame, camera_matrix=None, dist_coeffs=None, undistort=True, draw=True):
        """
        Detect markers in a BGR frame, following the pipeline of slide 13:
        1. Undistort (if calibrated) -> 2. Grayscale + CLAHE -> 3. ArUco -> 4. solvePnP.
        Returns (annotated_frame, detections), detections being a list of dicts:
        [{"id": int, "corners": ndarray(4,2), "rvec": ..., "tvec": ..., "distance_m": float}, ...]
        """
        work_frame = frame
        pnp_dist = dist_coeffs

        if undistort and camera_matrix is not None and dist_coeffs is not None:
            work_frame = cv2.undistort(frame, camera_matrix, dist_coeffs)
            # The image is already undistorted, so solvePnP uses zero distortion
            pnp_dist = np.zeros((5, 1), dtype=np.float32)

        gray = cv2.cvtColor(work_frame, cv2.COLOR_BGR2GRAY)
        if self.clahe is not None:
            gray = self.clahe.apply(gray)

        if self._use_new_api:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.params
            )

        output = work_frame.copy() if draw else work_frame
        detections = []

        if ids is None:
            return output, detections

        if draw:
            cv2.aruco.drawDetectedMarkers(output, corners, ids)

        for marker_corners, marker_id in zip(corners, ids.flatten()):
            img_pts = marker_corners.reshape((4, 2)).astype(np.float32)
            item = {
                "id": int(marker_id),
                "corners": img_pts,
                "rvec": None,
                "tvec": None,
                "distance_m": None,
            }

            # 3D pose only if the camera calibration is given
            if camera_matrix is not None and pnp_dist is not None:
                ok, rvec, tvec = cv2.solvePnP(
                    self.obj_points,
                    img_pts,
                    camera_matrix,
                    pnp_dist,
                    flags=cv2.SOLVEPNP_IPPE_SQUARE,
                )
                if ok:
                    item["rvec"] = rvec
                    item["tvec"] = tvec.flatten()  # [x, y, z] in meters, camera frame
                    item["distance_m"] = float(np.linalg.norm(tvec))

                    if draw:
                        cv2.drawFrameAxes(
                            output, camera_matrix, pnp_dist,
                            rvec, tvec, self.marker_size_m * 0.5
                        )

            detections.append(item)

        return output, detections


def main():
    # Desktop test with a webcam (on the robot, use the ROS node aruco_localizer)
    detector = ArucoDetector(dict_id=cv2.aruco.DICT_4X4_50, marker_size_m=0.095, use_clahe=True)

    # 0 = default webcam of the PC
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        raise RuntimeError("Cannot open the camera.")

    camera_matrix, dist_coeffs = load_calibration("camera_calibration.npz")
    if camera_matrix is None:
        print("Warning: camera_calibration.npz not found, using an approximate matrix.")
        ret, test_frame = cap.read()
        if not ret:
            raise RuntimeError("Cannot read the first frame.")
        h, w = test_frame.shape[:2]
        camera_matrix = np.array([
            [w, 0, w / 2.0],
            [0, w, h / 2.0],
            [0, 0, 1.0],
        ], dtype=np.float32)
        dist_coeffs = np.zeros((5, 1), dtype=np.float32)

    print("Press 'q' to quit.")
    while True:
        ret, frame = cap.read()
        if not ret:
            break

        annotated, detections = detector.detect(
            frame,
            camera_matrix=camera_matrix,
            dist_coeffs=dist_coeffs,
            undistort=True,
            draw=True,
        )

        for d in detections:
            t = d["tvec"]
            print(f"ID={d['id']} | dist={d['distance_m']:.2f}m | tvec={np.round(t, 3)}")

        cv2.imshow("ArUco Test", annotated)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()