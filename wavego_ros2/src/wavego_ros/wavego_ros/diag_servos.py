#!/usr/bin/env python3
"""Servo diagnostic for the WAVEGO Pro: reads the real position of the 12 servos while you test the legs.

It sends {"T":106} to the ESP32 several times per second through /wavego/json and reads the answer
{"T":-106,"fb":[12 positions]} on /wavego/feedback (units 0-1023 over 300 deg, i.e. 0.293 deg/unit).
Runs where motion_tests.py runs (inside the robot container, or on a laptop with ROS 2 Jazzy).

Modes
    push  robot standing still; for each leg you push it gently sideways / wiggle it for a few seconds.
          Encoder range per servo tells where the play is:
            leg wobbles but its servos barely move (< ~2 deg) -> mechanical play (horn screw, bracket, links)
            a servo moves a lot (> ~5 deg) under a light push  -> that servo yields (weak, damaged, overloaded)
    walk  robot walks forward; compares the motion range of each servo between the 4 legs
          (a leg whose WAVE / FORE / BACK range differs from its mirror leg is suspicious)

    python3 diag_servos.py push
    python3 diag_servos.py walk --duration 6
Results: diag_<mode>_<date>.csv (raw samples) in --output-dir.
"""
import argparse
import csv
import json
import statistics
import threading
import time
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

DEG_PER_UNIT = 300.0 / 1024.0
# Joint indices from the firmware (BodyCtrl.cpp #define LEG_x_FORE/BACK/WAVE) and leg names from its
# diagram: A = left front, B = left hind, C = right front, D = right hind.
LEGS = {
    "front-left  (A)": {"FORE": 0, "BACK": 1, "WAVE": 2},
    "hind-left   (B)": {"FORE": 4, "BACK": 5, "WAVE": 3},
    "front-right (C)": {"FORE": 6, "BACK": 7, "WAVE": 8},
    "hind-right  (D)": {"FORE": 10, "BACK": 11, "WAVE": 9},
}
MIRROR = [("front-left  (A)", "front-right (C)"), ("hind-left   (B)", "hind-right  (D)")]


class Probe(Node):
    def __init__(self):
        super().__init__("diag_servos")
        self.cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.json = self.create_publisher(String, "wavego/json", 10)
        self.create_subscription(String, "wavego/feedback", self.on_feedback, 50)
        self.samples = []      # (time, [12 positions])
        self.recording = False

    def on_feedback(self, msg):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if data.get("T") == -106 and len(data.get("fb", [])) == 12 and self.recording:
            self.samples.append((time.time(), list(data["fb"])))

    def record(self, seconds, rate=8.0, twist=None):
        """Request positions at `rate` Hz for `seconds`; optionally publish a Twist meanwhile."""
        self.samples = []
        self.recording = True
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.json.publish(String(data='{"T":106}'))
            if twist is not None:
                self.cmd.publish(twist)
            time.sleep(1.0 / rate)
        time.sleep(0.3)
        self.recording = False
        if twist is not None:
            for _ in range(5):
                self.cmd.publish(Twist())
                time.sleep(0.05)
        return list(self.samples)


def ranges(samples):
    """Per joint: (range in deg, std in deg) over the samples."""
    out = []
    for j in range(12):
        v = [s[1][j] for s in samples]
        out.append(((max(v) - min(v)) * DEG_PER_UNIT, statistics.pstdev(v) * DEG_PER_UNIT))
    return out


def save(samples, path, label):
    new = not path.exists()
    with open(path, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["label", "time"] + [f"j{i}" for i in range(12)])
        for t, fb in samples:
            w.writerow([label, f"{t:.3f}"] + fb)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["push", "walk"])
    ap.add_argument("--duration", type=float, default=5.0, help="seconds per leg (push) or walking (walk)")
    ap.add_argument("--rate", type=float, default=8.0, help="position requests per second")
    ap.add_argument("--output-dir", default="diag_results")
    args = ap.parse_args()
    out = Path(args.output_dir)
    out.mkdir(parents=True, exist_ok=True)
    csv_path = out / f"diag_{args.mode}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"

    rclpy.init()
    node = Probe()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spinner = threading.Thread(target=ex.spin, daemon=True)
    spinner.start()

    try:
        print("Checking the link with the ESP32...")
        test = node.record(2.0, args.rate)
        if not test:
            print("!! no {\"T\":-106} answer on /wavego/feedback: is ROS 2 running on the robot (start_ros.sh)?")
            return
        print(f"OK: {len(test) / 2.0:.1f} position readings per second")

        if args.mode == "push":
            print("\nRobot standing on the floor (or on a stand). For each leg: press Enter, then push the leg")
            print(f"gently sideways and back, several times, during {args.duration:.0f} s. Same force for every leg.")
            rest = ranges(test)
            print("\n" + "leg".ljust(17) + "".join(f"{n:>16s}" for n in ("WAVE", "FORE", "BACK"))
                  + "   (range of the encoder while pushing, deg)")
            for leg, joints in LEGS.items():
                input(f"\n[{leg.strip()}] Enter = start, then push this leg... ")
                s = node.record(args.duration, args.rate)
                save(s, csv_path, f"push {leg.strip()}")
                rg = ranges(s)
                cells = "".join(f"{rg[joints[n]][0]:12.1f} deg" for n in ("WAVE", "FORE", "BACK"))
                verdict = max(rg[joints[n]][0] for n in joints)
                hint = ("servo yields" if verdict > 5 else "servos hold: if the leg wobbles, the play is mechanical"
                        if verdict < 2 else "slight")
                print(f"{leg:17s}{cells}   -> {hint}")
            noise = max(r[0] for r in rest)
            print(f"\n(reference: max encoder variation with nobody touching = {noise:.1f} deg)")
        else:
            input(f"\nFree space in front of the robot (~1 m). Enter = walk forward {args.duration:.0f} s ")
            fwd = Twist()
            fwd.linear.x = 0.2
            s = node.record(args.duration, args.rate, twist=fwd)
            save(s, csv_path, "walk forward")
            rg = ranges(s)
            print(f"\n{len(s)} readings. Motion range of each servo while walking (deg):")
            print("leg".ljust(17) + "".join(f"{n:>10s}" for n in ("WAVE", "FORE", "BACK")))
            for leg, joints in LEGS.items():
                print(leg.ljust(17) + "".join(f"{rg[joints[n]][0]:10.1f}" for n in ("WAVE", "FORE", "BACK")))
            print("\nLeft/right comparison (a large difference points to the weaker side):")
            for left, right in MIRROR:
                for n in ("WAVE", "FORE", "BACK"):
                    a, b = rg[LEGS[left][n]][0], rg[LEGS[right][n]][0]
                    diff = abs(a - b) / max(a, b, 1e-6) * 100
                    flag = "  <-- check" if diff > 25 else ""
                    print(f"  {n:4s} {left.split()[0]:>11s} {a:5.1f} vs {right.split()[0]:<11s} {b:5.1f}  "
                          f"({diff:3.0f} %){flag}")
        print(f"\nRaw samples: {csv_path}")
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        for _ in range(5):
            node.cmd.publish(Twist())
            time.sleep(0.05)
        ex.shutdown()
        spinner.join(timeout=2)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
