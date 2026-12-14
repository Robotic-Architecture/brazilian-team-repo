import math

from wavego_ros.open_loop_node import compensate, plan
from wavego_ros.protocol import move_cmd, parse_line, twist_to_fb_lr


def test_twist_mapping():
    assert twist_to_fb_lr(0.2, 0.0) == (1, 0)          # forward
    assert twist_to_fb_lr(-0.2, 0.0) == (-1, 0)        # backward
    assert twist_to_fb_lr(0.0, 0.5) == (0, -1)         # +wz = left -> firmware LR=-1
    assert twist_to_fb_lr(0.0, -0.5) == (0, 1)         # right
    assert twist_to_fb_lr(0.01, 0.01) == (0, 0)        # below thresholds = stop
    assert twist_to_fb_lr(0.2, 0.5, prefer="turn") == (0, -1)
    assert twist_to_fb_lr(0.2, 0.5, prefer="walk") == (1, 0)


def test_messages():
    assert move_cmd(1, 0) == '{"T":111,"FB":1,"LR":0}'
    assert parse_line('{"T":1001,"v":8.1}\r\n') == {"T": 1001, "v": 8.1}
    assert parse_line("Server Starts.") is None


def test_plan_rectangle():
    steps = plan([(0, 0), (2, 0), (2, 1), (0, 1)])
    assert [k for k, _ in steps] == ["walk", "turn", "walk", "turn", "walk", "turn", "walk", "turn"]
    assert all(abs(v - 90) < 1e-6 for k, v in steps if k == "turn")


def run(steps, k):
    """End position (m) of a robot that curves k deg/m to the left while walking."""
    x = y = th = 0.0
    for kind, v in steps:
        if kind == "turn":
            th += math.radians(v)
            continue
        for _ in range(100):
            ds = v / 100
            th += math.radians(k) * ds / 2
            x, y = x + ds * math.cos(th), y + ds * math.sin(th)
            th += math.radians(k) * ds / 2
    return math.hypot(x, y)


def test_compensate_closes_the_rectangle():
    rect = plan([(0, 0), (1.28, 0), (1.28, 0.70), (0, 0.70)])
    k = 11.76
    assert run(rect, k) > 0.5                       # without compensation: far from the start
    assert run(compensate(rect, k), k) < 0.01       # with it: back at the start
    assert compensate(rect, 0.0) == rect            # k = 0 changes nothing
