"""ROS 2 driver for the WAVEGO Pro: bridges ROS topics and the ESP32 JSON serial link.

Subscribed
    /cmd_vel        geometry_msgs/Twist   linear.x (forward) and angular.z (+ = left)
    /wavego/json    std_msgs/String       raw JSON command sent as is (e.g. {"T":400,...})
    /wavego/func    std_msgs/Int32        1 stay low, 2 handshake, 3 jump, 4 steady on, 5 steady off
Published
    /wavego/battery   sensor_msgs/BatteryState  voltage from the ESP32 feedback
    /wavego/feedback  std_msgs/String           every JSON line received from the ESP32

Safety: the robot is stopped when no /cmd_vel arrives for `cmd_timeout` seconds,
and when the node exits.
"""
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Int32, String

from wavego_ros.protocol import FEEDBACK_BASE, func_cmd, move_cmd, parse_line, twist_to_fb_lr


def default_port():
    model = Path("/proc/device-tree/model")
    if model.exists() and "Raspberry Pi 5" in model.read_text(errors="ignore"):
        return "/dev/ttyAMA0"
    return "/dev/serial0"


class WavegoDriver(Node):
    def __init__(self):
        super().__init__("wavego_driver")
        self.declare_parameter("port", "")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("resend_period", 0.2)
        self.declare_parameter("linear_threshold", 0.05)
        self.declare_parameter("angular_threshold", 0.1)
        self.declare_parameter("prefer", "turn")  # when walking and turning are both asked
        self.declare_parameter("dry_run", False)  # no serial port: log the commands

        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.dry_run = p("dry_run")
        port = p("port") or default_port()
        self.ser = None
        if not self.dry_run:
            import serial
            self.ser = serial.Serial(port, p("baud"), timeout=0.1)
            self.get_logger().info(f"serial link to the ESP32 on {port} @ {p('baud')}")
        else:
            self.get_logger().warn("dry_run: commands are only logged")

        self.lock = threading.Lock()
        self.fb_lr = (0, 0)
        self.last_cmd = 0.0
        self.sent = None

        self.create_subscription(Twist, "cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(String, "wavego/json", self.on_json, 10)
        self.create_subscription(Int32, "wavego/func", self.on_func, 10)
        self.pub_batt = self.create_publisher(BatteryState, "wavego/battery", 10)
        self.pub_fb = self.create_publisher(String, "wavego/feedback", 10)
        self.create_timer(p("resend_period"), self.tick)

        self.running = True
        if self.ser is not None:
            threading.Thread(target=self.read_loop, daemon=True).start()

    # ----------------------------------------------------------- outgoing
    def write(self, line: str):
        with self.lock:
            if self.ser is None:
                self.get_logger().info(f"-> {line}")
            else:
                self.ser.write((line + "\n").encode("utf-8"))

    def on_cmd_vel(self, msg: Twist):
        self.fb_lr = twist_to_fb_lr(msg.linear.x, msg.angular.z,
                                    self.get_parameter("linear_threshold").value,
                                    self.get_parameter("angular_threshold").value,
                                    self.get_parameter("prefer").value)
        self.last_cmd = time.monotonic()
        self.send_move()

    def tick(self):
        """Watchdog + periodic resend of the current command."""
        if self.fb_lr != (0, 0) and time.monotonic() - self.last_cmd > self.get_parameter("cmd_timeout").value:
            self.fb_lr = (0, 0)
            self.get_logger().info("cmd_vel timeout: stop")
        self.send_move(force=self.fb_lr != (0, 0))

    def send_move(self, force=False):
        if force or self.fb_lr != self.sent:
            self.write(move_cmd(*self.fb_lr))
            self.sent = self.fb_lr

    def on_json(self, msg: String):
        if parse_line(msg.data) is None:
            self.get_logger().error(f"not a JSON object: {msg.data}")
            return
        self.write(msg.data.strip())

    def on_func(self, msg: Int32):
        self.write(func_cmd(msg.data))

    # ----------------------------------------------------------- incoming
    def read_loop(self):
        buf = b""
        while self.running:
            try:
                chunk = self.ser.read(256)
            except Exception as e:  # serial unplugged, etc.
                self.get_logger().error(f"serial read error: {e}")
                time.sleep(1)
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self.handle_line(raw.decode("utf-8", errors="ignore"))

    def handle_line(self, line: str):
        data = parse_line(line)
        if data is None:
            return
        self.pub_fb.publish(String(data=line.strip()))
        if data.get("T") == FEEDBACK_BASE and "v" in data:
            b = BatteryState()
            b.header.stamp = self.get_clock().now().to_msg()
            b.voltage = float(data["v"])
            b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
            b.present = True
            self.pub_batt.publish(b)

    def shutdown(self):
        self.running = False
        try:
            self.write(move_cmd(0, 0))
        except Exception:
            pass
        if self.ser is not None:
            self.ser.close()


def main():
    rclpy.init()
    node = WavegoDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
