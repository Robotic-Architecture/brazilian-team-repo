"""Capture checkerboard pictures for calibrate_camera.py: one key press = one picture, with a live preview.

    docker exec -it wavego bash            # -it: the keyboard must reach the program
    source /ws/install/setup.bash
    ros2 run wavego_ros calib_capture      # options: --ros-args -p dir:=/data/calib -p cols:=8 -p rows:=6

Live preview in a browser: http://<robot IP>:8080  (green corners = board found, the picture is usable).
Keys: any key = save the current frame, q = quit. Then calibrate:
    python3 -m wavego_ros.calibrate_camera --images '/data/calib/*.jpg' --output /data/camera_calibration.npz

The raw JPEGs of /camera/image_raw/compressed are saved, so the calibration matches what the localizer sees.
"""
import os
import sys
import termios
import threading
import time
import tty
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

PREVIEW_WIDTH = 648      # board search on a half-size copy: fast enough at 5 Hz on the Pi
PREVIEW_PERIOD = 0.2     # s


class CalibCapture(Node):
    def __init__(self):
        super().__init__("calib_capture")
        self.declare_parameter("dir", "/data/calib")
        self.declare_parameter("cols", 8)
        self.declare_parameter("rows", 6)
        self.declare_parameter("port", 8080)
        self.dir = self.get_parameter("dir").value
        self.board = (self.get_parameter("cols").value, self.get_parameter("rows").value)
        os.makedirs(self.dir, exist_ok=True)
        self.saved = len([f for f in os.listdir(self.dir) if f.endswith(".jpg")])
        self.jpeg, self.preview, self.found, self.last_preview = None, None, False, 0.0
        self.create_subscription(CompressedImage, "camera/image_raw/compressed", self.on_image, 1)

    def on_image(self, msg):
        self.jpeg = bytes(msg.data)
        if time.monotonic() - self.last_preview < PREVIEW_PERIOD:
            return
        self.last_preview = time.monotonic()
        frame = cv2.imdecode(np.frombuffer(self.jpeg, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        small = cv2.resize(frame, (PREVIEW_WIDTH, PREVIEW_WIDTH * frame.shape[0] // frame.shape[1]))
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        self.found, corners = cv2.findChessboardCorners(gray, self.board, flags=cv2.CALIB_CB_FAST_CHECK)
        cv2.drawChessboardCorners(small, self.board, corners, self.found)
        text = f"{self.saved} saved | board {'FOUND' if self.found else 'not found'}"
        cv2.putText(small, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0) if self.found else (0, 0, 255), 2)
        self.preview = cv2.imencode(".jpg", small)[1].tobytes()

    def save(self):
        if self.jpeg is None:
            print("no image yet: is the camera running (start_ros.sh)?", flush=True)
            return
        self.saved += 1
        path = os.path.join(self.dir, f"frame_{self.saved:03d}.jpg")
        with open(path, "wb") as f:
            f.write(self.jpeg)
        note = "" if self.found else "  (board NOT found: calibration will skip it)"
        print(f"saved {path}{note}", flush=True)


def serve_preview(node, port):
    """MJPEG stream of the preview, viewable in any browser."""
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while True:
                    if node.preview is not None:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + node.preview + b"\r\n")
                    time.sleep(PREVIEW_PERIOD)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *args):
            pass

    ThreadingHTTPServer(("0.0.0.0", port), Handler).serve_forever()


def main():
    if not sys.stdin.isatty():
        sys.exit("needs a keyboard: run it in an interactive terminal (docker exec -it wavego bash)")
    rclpy.init()
    node = CalibCapture()
    port = node.get_parameter("port").value
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    threading.Thread(target=serve_preview, args=(node, port), daemon=True).start()
    print(f"preview: http://<robot IP>:{port}  |  saving to {node.dir}  |  any key = picture, q = quit", flush=True)
    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin)   # keys arrive one by one, without Enter
        while sys.stdin.read(1) not in ("q", "Q", ""):
            node.save()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        print(f"{node.saved} pictures in {node.dir}", flush=True)
        rclpy.try_shutdown()   # first stop spinning, then destroy the node
        spin.join(timeout=2)
        node.destroy_node()


if __name__ == "__main__":
    main()
