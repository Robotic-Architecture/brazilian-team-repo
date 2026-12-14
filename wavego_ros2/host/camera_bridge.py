#!/usr/bin/env python3
"""Camera bridge, HOST side (Raspberry Pi OS, outside Docker).

The ROS 2 image cannot use the Raspberry Pi 5 cameras (its libcamera has no Pi pipeline),
but Raspberry Pi OS can, through Picamera2 (the same stack as the Waveshare app).
This script reads the camera with Picamera2, encodes JPEG and serves the frames on a local
TCP port; the `camera_bridge` ROS 2 node in the container publishes them.

Frame format on the socket: 8-byte double timestamp (s) + 4-byte uint length + JPEG bytes (big-endian).

    python3 camera_bridge.py                       # 1296x972, 15 fps, color (OV5647 160 deg, full field binned)
    python3 camera_bridge.py --width 1456 --height 1088 --gray   # IMX296 mono, full size
"""
import argparse
import socket
import struct
import time

import simplejpeg
from picamera2 import Picamera2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8555)
    ap.add_argument("--width", type=int, default=1296)  # the camera calibration is valid for this size only
    ap.add_argument("--height", type=int, default=972)
    ap.add_argument("--fps", type=float, default=15.0)
    ap.add_argument("--quality", type=int, default=80)
    ap.add_argument("--gray", action="store_true", help="send 1-channel images (mono camera such as IMX296 BW)")
    args = ap.parse_args()

    cam = Picamera2()
    cfg = cam.create_video_configuration(
        main={"size": (args.width, args.height), "format": "RGB888"},  # RGB888 = BGR byte order
        controls={"FrameRate": args.fps},
    )
    cam.configure(cfg)
    cam.start()
    print(f"camera started: {cam.camera_properties.get('Model')} {args.width}x{args.height} @ {args.fps} fps",
          flush=True)

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", args.port))  # local only: the container uses the host network
    srv.listen(1)
    print(f"waiting for the ROS 2 node on 127.0.0.1:{args.port}", flush=True)

    while True:
        conn, _ = srv.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print("ROS 2 node connected", flush=True)
        sent, t0 = 0, time.monotonic()
        try:
            while True:
                frame = cam.capture_array("main")
                stamp = time.time()
                if args.gray:
                    jpeg = simplejpeg.encode_jpeg(frame[:, :, 1:2].copy(), quality=args.quality, colorspace="GRAY")
                else:
                    jpeg = simplejpeg.encode_jpeg(frame, quality=args.quality, colorspace="BGR")
                conn.sendall(struct.pack("!dI", stamp, len(jpeg)) + jpeg)
                sent += 1
                if sent % 150 == 0:
                    print(f"{sent / (time.monotonic() - t0):.1f} fps, {len(jpeg) / 1024:.0f} kB/frame", flush=True)
        except (BrokenPipeError, ConnectionResetError):
            print("ROS 2 node disconnected", flush=True)
        finally:
            conn.close()


if __name__ == "__main__":
    main()
