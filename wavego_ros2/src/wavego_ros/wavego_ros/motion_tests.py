#!/usr/bin/env python3
"""Repeatable motion tests for the WAVEGO Pro, to measure its real speeds for the challenges.

Plain rclpy script, run inside the robot container (docker exec) or on a laptop on the robot's network:
it publishes timed /cmd_vel commands to the wavego_driver, asks for the measurements after each trial,
logs the battery voltage, then computes mean / std per test and the calibration values
(v_forward, w_left, w_right, heading_drift_deg_per_m) used by the open_loop node (challenge 2).

    python3 motion_tests.py                                   # forward, backward, turns, 3 trials each
    python3 motion_tests.py --tests forward --repeats 5 --duration 8

Measurements asked after each trial (Enter = skip a value):
    forward / backward : distance travelled (m), lateral drift (cm, + = to the robot's left),
                         heading change (deg, + = turned left)
    turn_left / right  : angle turned (deg), shift of the robot's center (cm)
Results: <output-dir>/tests_<date>.csv, summary_<date>.json, calibration_<date>.json
"""
import argparse
import csv
import json
import math
import statistics
import threading
import time
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

# test name -> (linear.x, angular.z, kind). The driver maps them to FB/LR = -1/0/1.
TESTS = {
    "forward": (0.2, 0.0, "linear"),
    "backward": (-0.2, 0.0, "linear"),
    "turn_left": (0.0, 0.5, "turn"),     # ROS: +angular.z = left
    "turn_right": (0.0, -0.5, "turn"),
}
LOW_BATTERY_V = 7.0  # 2S Li-ion, 8.4 V full; our Raspberry Pi rebooted at ~6.5 V while turning


class TestBench(Node):
    def __init__(self):
        super().__init__("motion_tests")
        self.cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.voltage = None
        self.create_subscription(BatteryState, "wavego/battery", self.on_battery, 10)

    def on_battery(self, msg):
        self.voltage = msg.voltage

    def drive(self, vx, wz, seconds, rate=10.0):
        """Publish a constant Twist for `seconds`, then stop (several zero messages)."""
        t = Twist()
        t.linear.x, t.angular.z = vx, wz
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.cmd.publish(t)
            time.sleep(1.0 / rate)
        self.stop()

    def stop(self):
        for _ in range(5):
            self.cmd.publish(Twist())
            time.sleep(0.05)


def ask_float(prompt):
    """Float from the keyboard; Enter = None (value not measured)."""
    while True:
        s = input(prompt).strip().replace(",", ".")
        if not s:
            return None
        try:
            return float(s)
        except ValueError:
            print("   number expected (or Enter to skip)")


def stats(values):
    v = [x for x in values if x is not None]
    if not v:
        return None
    return {"mean": statistics.mean(v), "std": statistics.stdev(v) if len(v) > 1 else 0.0, "n": len(v)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tests", default="forward,backward,turn_left,turn_right",
                    help="comma-separated, among: " + ", ".join(TESTS))
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--duration", type=float, default=5.0, help="walking tests (s)")
    ap.add_argument("--turn-duration", type=float, default=10.0, help="turning tests (s)")
    ap.add_argument("--output-dir", default="motion_tests_results")
    args = ap.parse_args()

    tests = [t.strip() for t in args.tests.split(",") if t.strip()]
    unknown = [t for t in tests if t not in TESTS]
    if unknown:
        ap.error(f"unknown test(s): {unknown}")
    out = Path(args.output_dir)
    out.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = out / f"tests_{stamp}.csv"

    rclpy.init()
    node = TestBench()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    def close():
        executor.shutdown()
        spinner.join(timeout=2)
        node.destroy_node()
        rclpy.try_shutdown()

    print("Waiting for the robot (wavego_driver subscribed to /cmd_vel)...")
    t0 = time.monotonic()
    while node.cmd.get_subscription_count() == 0 and time.monotonic() - t0 < 15:
        time.sleep(0.2)
    if node.cmd.get_subscription_count() == 0:
        print("!! no subscriber on /cmd_vel: is ROS 2 running on the robot? same ROS_DOMAIN_ID / Wi-Fi?")
        close()
        return
    time.sleep(1.5)  # receive a battery message
    print(f"Robot found. Battery: {node.voltage if node.voltage is not None else '?'} V")
    if node.voltage is not None and node.voltage < LOW_BATTERY_V:
        print(f"!! battery below {LOW_BATTERY_V} V: charge it before measuring (2S pack, full = 8.4 V)")

    rows = []
    fields = ["time", "test", "trial", "duration_s", "battery_v", "distance_m", "drift_cm", "heading_deg",
              "angle_deg", "center_shift_cm", "speed"]
    try:
        with open(csv_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            for test in tests:
                vx, wz, kind = TESTS[test]
                dur = args.duration if kind == "linear" else args.turn_duration
                print(f"\n===== {test}: {args.repeats} trial(s) of {dur:.1f} s =====")
                for trial in range(1, args.repeats + 1):
                    ans = input(f"[{test} {trial}/{args.repeats}] place the robot on the marks, "
                                f"Enter = GO, s = skip test: ").strip().lower()
                    if ans == "s":
                        break
                    volt = node.voltage
                    if volt is not None and volt < LOW_BATTERY_V:
                        print(f"   !! battery {volt:.2f} V < {LOW_BATTERY_V} V: results are biased and the Raspberry Pi "
                              f"may reboot during the manoeuvre. Charge the battery (full = 8.4 V).")
                    node.drive(vx, wz, dur)
                    time.sleep(1.0)  # let the robot settle
                    row = {"time": datetime.now().isoformat(timespec="seconds"), "test": test, "trial": trial,
                           "duration_s": dur, "battery_v": volt}
                    if kind == "linear":
                        row["distance_m"] = ask_float("   distance travelled (m): ")
                        row["drift_cm"] = ask_float("   lateral drift (cm, + = left): ")
                        row["heading_deg"] = ask_float("   heading change (deg, + = turned left): ")
                        if row["distance_m"] is not None:
                            row["speed"] = row["distance_m"] / dur          # m/s
                    else:
                        row["angle_deg"] = ask_float("   angle turned (deg): ")
                        row["center_shift_cm"] = ask_float("   shift of the robot's center (cm): ")
                        if row["angle_deg"] is not None:
                            row["speed"] = row["angle_deg"] / dur           # deg/s
                    writer.writerow(row)
                    f.flush()
                    rows.append(row)
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        node.stop()

    # ------------------------------------------------------------- summary
    summary = {}
    for test in tests:
        r = [x for x in rows if x["test"] == test]
        if not r:
            continue
        s = {"speed": stats([x.get("speed") for x in r])}
        if TESTS[test][2] == "linear":
            s["drift_cm"] = stats([x.get("drift_cm") for x in r])
            drifts = [x["drift_cm"] / x["distance_m"] for x in r
                      if x.get("drift_cm") is not None and x.get("distance_m")]
            s["drift_cm_per_m"] = stats(drifts)
            s["heading_deg"] = stats([x.get("heading_deg") for x in r])
            # per meter: heading turn, and the sideways slip left once the part caused by that turn is removed
            # (turning uniformly by h over a distance d moves the end point sideways by about d*h/2)
            hpm, slip = [], []
            for x in r:
                d, h, dr = x.get("distance_m"), x.get("heading_deg"), x.get("drift_cm")
                if d and h is not None:
                    hpm.append(h / d)
                    if dr is not None:
                        slip.append((dr - 100 * d * math.radians(h) / 2) / d)
            s["heading_deg_per_m"] = stats(hpm)
            s["slip_cm_per_m"] = stats(slip)
        else:
            s["center_shift_cm"] = stats([x.get("center_shift_cm") for x in r])
        s["battery_v"] = stats([x.get("battery_v") for x in r])
        summary[test] = s

    print("\n===== SUMMARY =====")
    for test, s in summary.items():
        sp = s["speed"]
        unit = "m/s" if TESTS[test][2] == "linear" else "deg/s"
        line = f"{test:11s} speed " + (f"{sp['mean']:.3f} ± {sp['std']:.3f} {unit} (n={sp['n']})" if sp else "-")
        if s.get("drift_cm_per_m"):
            line += f" | drift {s['drift_cm_per_m']['mean']:+.1f} cm/m"
        if s.get("heading_deg_per_m"):
            line += f" | heading {s['heading_deg_per_m']['mean']:+.1f} deg/m"
        if s.get("slip_cm_per_m"):
            line += f" | slip {s['slip_cm_per_m']['mean']:+.1f} cm/m"
        if s.get("center_shift_cm"):
            line += f" | center shift {s['center_shift_cm']['mean']:.1f} cm"
        print(line)

    calib = {}
    if summary.get("forward", {}).get("speed"):
        calib["v_forward"] = round(summary["forward"]["speed"]["mean"], 4)
    fwd = summary.get("forward", {})
    if fwd.get("heading_deg_per_m"):
        calib["heading_drift_deg_per_m"] = round(fwd["heading_deg_per_m"]["mean"], 2)
    if summary.get("backward", {}).get("speed"):
        calib["v_backward"] = round(summary["backward"]["speed"]["mean"], 4)
    if summary.get("turn_left", {}).get("speed"):
        calib["w_left"] = round(summary["turn_left"]["speed"]["mean"], 2)
    if summary.get("turn_right", {}).get("speed"):
        calib["w_right"] = round(summary["turn_right"]["speed"]["mean"], 2)
    (out / f"summary_{stamp}.json").write_text(json.dumps(summary, indent=2))
    (out / f"calibration_{stamp}.json").write_text(json.dumps(calib, indent=2))
    print(f"\nSaved {csv_path}, summary_{stamp}.json, calibration_{stamp}.json in {out}/")
    if {"v_forward", "w_left", "w_right"} <= calib.keys():
        comp = f" -p heading_drift_deg_per_m:={calib['heading_drift_deg_per_m']}" if "heading_drift_deg_per_m" in calib else ""
        print("open_loop (challenge 2) with these values:\n"
              f"  python3 open_loop_node.py --ros-args -p v_forward:={calib['v_forward']} "
              f"-p w_left:={calib['w_left']} -p w_right:={calib['w_right']}{comp}")
    close()


if __name__ == "__main__":
    main()
