import os
import cv2
import numpy as np


def load_calibration(npz_path="camera_calibration.npz"):
    """Carrega K e dist_coeffs de um arquivo .npz, se existir."""
    if os.path.exists(npz_path):
        data = np.load(npz_path)
        print(f"Calibração carregada de: {npz_path}")
        return data["camera_matrix"].astype(np.float32), data["dist_coeffs"].astype(np.float32)
    return None, None


class ArucoDetector:
    def __init__(self, dict_id=cv2.aruco.DICT_4X4_50, marker_size_m=0.10, use_clahe=True):
        """
        dict_id: dicionário usado pelo professor (ex.: DICT_4X4_50, DICT_5X5_100, DICT_APRILTAG_36h11)
        marker_size_m: tamanho físico do lado do marcador em metros (ex.: 0.10 = 10 cm)
        use_clahe: aplica CLAHE na imagem em cinza para melhorar a detecção (Slide 13)
        """
        self.marker_size_m = marker_size_m
        self.use_clahe = use_clahe
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) if use_clahe else None
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)

        # Compatibilidade entre OpenCV >= 4.7 e versões anteriores (< 4.7)
        if hasattr(cv2.aruco, "ArucoDetector"):
            self.params = cv2.aruco.DetectorParameters()
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.params)
            self._use_new_api = True
        else:
            self.params = cv2.aruco.DetectorParameters_create()
            self._use_new_api = False

        # Pontos 3D dos 4 cantos no referencial do marcador (ordem padrão do OpenCV)
        half = marker_size_m / 2.0
        self.obj_points = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0],
        ], dtype=np.float32)

    def detect(self, frame, camera_matrix=None, dist_coeffs=None, undistort=True, draw=True):
        """
        Detecta marcadores no frame BGR seguindo o pipeline do Slide 13:
        1. Undistort (se calibrado) -> 2. Grayscale + CLAHE -> 3. ArUco -> 4. solvePnP.
        Retorna (annotated_frame, detections), onde detections é uma lista de dicts:
        [{"id": int, "corners": ndarray(4,2), "rvec": ..., "tvec": ..., "distance_m": float}, ...]
        """
        work_frame = frame
        pnp_dist = dist_coeffs

        if undistort and camera_matrix is not None and dist_coeffs is not None:
            work_frame = cv2.undistort(frame, camera_matrix, dist_coeffs)
            # Como a imagem já foi corrigida, o solvePnP usa distorção nula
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

            # Estima pose 3D se a calibração da câmera foi fornecida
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
                    item["tvec"] = tvec.flatten()  # [x, y, z] em metros no referencial da câmera
                    item["distance_m"] = float(np.linalg.norm(tvec))

                    if draw:
                        cv2.drawFrameAxes(
                            output, camera_matrix, pnp_dist,
                            rvec, tvec, self.marker_size_m * 0.5
                        )

            detections.append(item)

        return output, detections


def main():
    # Troque o dicionário e o tamanho físico conforme os marcadores do professor
    detector = ArucoDetector(dict_id=cv2.aruco.DICT_4X4_50, marker_size_m=0.10, use_clahe=True)

    # No PC: 0 abre a webcam padrão. No robô, substitua pela captura da Raspberry Pi.
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        raise RuntimeError("Não foi possível abrir a câmera.")

    camera_matrix, dist_coeffs = load_calibration("camera_calibration.npz")
    if camera_matrix is None:
        print("Aviso: camera_calibration.npz não encontrado. Usando matriz aproximada.")
        ret, test_frame = cap.read()
        if not ret:
            raise RuntimeError("Falha ao capturar frame inicial.")
        h, w = test_frame.shape[:2]
        camera_matrix = np.array([
            [w, 0, w / 2.0],
            [0, w, h / 2.0],
            [0, 0, 1.0],
        ], dtype=np.float32)
        dist_coeffs = np.zeros((5, 1), dtype=np.float32)

    print("Pressione 'q' para sair.")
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