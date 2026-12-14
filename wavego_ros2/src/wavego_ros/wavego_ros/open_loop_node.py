"""Challenge 2 as a ROS 2 node: follow a loop of waypoints in open loop by publishing /cmd_vel.

The loop is a polygon of waypoints (x, y in meters). For each leg the robot turns in place
by the heading change, then walks straight; durations come from the calibrated speeds.

    python3 open_loop_node.py                                            # challenge 2 rectangle, compensated
    python3 open_loop_node.py --ros-args -p heading_drift_deg_per_m:=0.0 # same, without compensation
    python3 open_loop_node.py --ros-args -p waypoints:="[0.0, 0.0, 2.0, 0.0, 2.0, 1.0]" -p laps:=2
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def plan(waypoints):
    """[('turn', deg), ('walk', m), ...] for one closed lap, starting facing waypoint 1. + deg = left."""
    pts = waypoints + [waypoints[0]]
    heading = start = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
    steps = []
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        target = math.atan2(y1 - y0, x1 - x0)
        turn = math.degrees(math.atan2(math.sin(target - heading), math.cos(target - heading)))
        if abs(turn) > 1:
            steps.append(("turn", turn))
        steps.append(("walk", math.hypot(x1 - x0, y1 - y0)))
        heading = target
    back = math.degrees(math.atan2(math.sin(start - heading), math.cos(start - heading)))
    if abs(back) > 1:
        steps.append(("turn", back))
    return steps


def compensate(steps, heading_drift_deg_per_m=0.0):
    """Correct the arc the robot makes when told to walk straight (k deg per meter, + = it curves left).

    Pre-aim: turn by -k*d/2 before a walk of d meters. The chord of the arc then points at the target, so the
    robot ends on it, heading +k*d/2 off; that is removed by the next turn (merged into the corner).
    Largest gap to the straight line, in the middle of a side: k*d^2/8 (k in rad/m), ~4 cm for 12 deg/m and 1.28 m.
    """
    out = []
    for kind, value in steps:
        if kind == "walk":
            half = -heading_drift_deg_per_m * value / 2
            out += [("turn", half), ("walk", value), ("turn", half)]
        else:
            out.append((kind, value))
    # merge consecutive turns, drop turns too small to execute
    merged = []
    for kind, value in out:
        if merged and merged[-1][0] == kind:
            merged[-1] = (kind, merged[-1][1] + value)
        else:
            merged.append((kind, value))
    return [(k, v) for k, v in merged if not (k == "turn" and abs(v) < 0.5)]


class OpenLoop(Node):
    def __init__(self):
        super().__init__("open_loop")
        # default = the challenge 2 rectangle in the classroom (128 x 70 cm, counterclockwise: left turns only)
        self.declare_parameter("waypoints", [0.0, 0.0, 1.28, 0.0, 1.28, 0.70, 0.0, 0.70])
        # defaults = measured with motion_tests.py on 30/11
        self.declare_parameter("v_forward", 0.111)  # m/s
        self.declare_parameter("w_left", 63.3)      # deg/s
        self.declare_parameter("w_right", 56.3)     # deg/s
        self.declare_parameter("laps", 1)
        self.declare_parameter("pause", 0.5)        # s between steps
        # the robot curves this much to the left per meter walked (motion_tests); 0.0 = no compensation
        self.declare_parameter("heading_drift_deg_per_m", 11.76)
        # true = the robot is placed by hand already turned by the first (small) pre-aim turn, which is skipped
        self.declare_parameter("start_aimed", False)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        flat = list(g("waypoints"))
        if len(flat) < 4 or len(flat) % 2:
            raise ValueError("waypoints must be a flat list x0, y0, x1, y1, ... (>= 2 points)")
        wps = [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]

        # all laps compensated together: the end of a lap and the pre-aim of the next merge into one turn
        steps = compensate(plan(wps) * g("laps"), float(g("heading_drift_deg_per_m")))
        self.get_logger().info(f"drift compensation: {g('heading_drift_deg_per_m')} deg/m")
        if steps and steps[0][0] == "turn":
            side = "left" if steps[0][1] > 0 else "right"
            if g("start_aimed"):
                self.get_logger().info(f"start_aimed: place the robot turned {abs(steps[0][1]):.1f} deg to the {side}")
                steps = steps[1:]
            else:
                self.get_logger().info(f"first turn {abs(steps[0][1]):.1f} deg to the {side} "
                                       "(if too short to happen: place the robot so by hand and use start_aimed:=true)")
        self.queue = []  # (twist_x, twist_wz, duration, label)
        for kind, value in steps:
            if kind == "walk":
                self.queue.append((0.2, 0.0, value / g("v_forward"), f"walk {value:.2f} m"))
            else:
                w = g("w_left") if value > 0 else g("w_right")
                self.queue.append((0.0, 0.5 if value > 0 else -0.5, abs(value) / w,
                                   f"turn {value:+.1f} deg"))
            self.queue.append((0.0, 0.0, g("pause"), "pause"))
        total = sum(q[2] for q in self.queue)
        self.get_logger().info(f"{len(wps)} waypoints, {g('laps')} lap(s), {len(self.queue)} steps, ~{total:.0f} s")

        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.step = -1
        self.step_end = 0.0
        self.done = False
        self.create_timer(0.1, self.tick)  # cmd_vel at 10 Hz (driver watchdog is 0.5 s)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def tick(self):
        if self.done:
            return
        if self.now() >= self.step_end:
            self.step += 1
            if self.step >= len(self.queue):
                self.pub.publish(Twist())
                self.get_logger().info("loop finished")
                self.done = True
                raise SystemExit
            vx, wz, dur, label = self.queue[self.step]
            self.step_end = self.now() + dur
            if label != "pause":
                self.get_logger().info(f"{label} ({dur:.1f} s)")
        vx, wz, _, _ = self.queue[self.step]
        t = Twist()
        t.linear.x, t.angular.z = vx, wz
        self.pub.publish(t)


def main():
    rclpy.init()
    node = OpenLoop()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
