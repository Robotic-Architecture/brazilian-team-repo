import argparse
import glob
import cv2
import numpy as np


def build_object_points(cols, rows, square_size_m):
    """Gera as coordenadas 3D dos cantos internos do tabuleiro (z = 0)."""
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_size_m
    return objp


def find_corners(gray, cols, rows):
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    found, corners = cv2.findChessboardCorners(gray, (cols, rows), None)
    if found:
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
    return found, corners


def calibrate_from_images(image_glob, cols, rows, square_size_m):
    paths = sorted(glob.glob(image_glob))
    if not paths:
        raise FileNotFoundError(f"Nenhuma imagem encontrada em: {image_glob}")

    objp = build_object_points(cols, rows, square_size_m)
    objpoints, imgpoints = [], []
    img_shape = None

    for path in paths:
        img = cv2.imread(path)
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        img_shape = gray.shape[::-1]
        found, corners = find_corners(gray, cols, rows)
        if found:
            objpoints.append(objp)
            imgpoints.append(corners)
            print(f"[OK] {path}")
        else:
            print(f"[IGNORADA - cantos não encontrados] {path}")

    return objpoints, imgpoints, img_shape


def calibrate_from_camera(cam_index, cols, rows, square_size_m):
    cap = cv2.VideoCapture(cam_index)
    if not cap.isOpened():
        raise RuntimeError(f"Não foi possível abrir a câmera {cam_index}.")

    objp = build_object_points(cols, rows, square_size_m)
    objpoints, imgpoints = [], []
    img_shape = None

    print("Instruções:")
    print("  - Mostre o tabuleiro de xadrez em vários ângulos e distâncias.")
    print("  - Pressione 'c' ou ESPAÇO para capturar (recomenda-se 15-20 fotos).")
    print("  - Pressione 'q' para calcular a calibração.")

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        img_shape = gray.shape[::-1]
        found, corners = find_corners(gray, cols, rows)

        display = frame.copy()
        if found:
            cv2.drawChessboardCorners(display, (cols, rows), corners, found)

        cv2.putText(
            display,
            f"Capturas: {len(objpoints)} | 'c'=capturar, 'q'=calibrar",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0) if found else (0, 0, 255),
            2,
        )
        cv2.imshow("Calibracao Zhang", display)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("c"), ord(" ")) and found:
            objpoints.append(objp)
            imgpoints.append(corners)
            print(f"Captura {len(objpoints)} salva.")
        elif key == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()
    return objpoints, imgpoints, img_shape


def main():
    parser = argparse.ArgumentParser(description="Calibração intrínseca da câmera (Método de Zhang)")
    parser.add_argument("--cols", type=int, default=9, help="Cantos internos na horizontal")
    parser.add_argument("--rows", type=int, default=6, help="Cantos internos na vertical")
    parser.add_argument("--square-size", type=float, default=0.025, help="Lado do quadrado em metros")
    parser.add_argument("--camera", type=int, default=0, help="Índice da câmera")
    parser.add_argument("--images", type=str, default=None, help="Glob de imagens (modo sem interface)")
    parser.add_argument("--output", type=str, default="camera_calibration.npz", help="Arquivo de saída")
    args = parser.parse_args()

    if args.images:
        objpoints, imgpoints, img_shape = calibrate_from_images(
            args.images, args.cols, args.rows, args.square_size
        )
    else:
        objpoints, imgpoints, img_shape = calibrate_from_camera(
            args.camera, args.cols, args.rows, args.square_size
        )

    if len(objpoints) < 5:
        raise RuntimeError(f"Poucas capturas válidas ({len(objpoints)}). Capture pelo menos 5 (ideal 15+).")

    ret, camera_matrix, dist_coeffs, _, _ = cv2.calibrateCamera(
        objpoints, imgpoints, img_shape, None, None
    )

    np.savez(
        args.output,
        camera_matrix=camera_matrix,
        dist_coeffs=dist_coeffs,
        reprojection_error=ret,
    )

    print(f"\nCalibração concluída! Erro de reprojeção RMS: {ret:.4f} px")
    print("Matriz intrínseca K:\n", camera_matrix)
    print("Coeficientes de distorção d:\n", dist_coeffs.ravel())
    print(f"Salvo em: {args.output}")


if __name__ == "__main__":
    main()
