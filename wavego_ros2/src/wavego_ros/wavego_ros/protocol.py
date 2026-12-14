"""WAVEGO Pro ESP32 JSON protocol helpers (pure Python, no ROS, unit-testable).

Facts read in the WAVEGO_Pro firmware (BodyCtrl.cpp / main.cpp):
- {"T":111,"FB":fb,"LR":lr}: FB and LR are integers -1/0/1.
    FB=+-1 walk forward/backward, LR=-1 turn left in place, LR=+1 turn right in place,
    FB=1 with LR=+-1 walks diagonally without rotating; there is no arc and no speed control.
- {"T":112,"func":n}: 1 stay low, 2 handshake, 3 jump, 4 steady on, 5 steady off.
- The ESP32 prints {"T":1001,...,"v":voltage} periodically (only "v" is filled).
"""
import json

CMD_BASIC_MOVE = 111
CMD_BASIC_FUNC = 112
FEEDBACK_BASE = 1001


def twist_to_fb_lr(vx: float, wz: float, lin_thr: float = 0.05, ang_thr: float = 0.1,
                   prefer: str = "turn"):
    """Map a ROS Twist (vx m/s, wz rad/s, +wz = left) to the firmware's discrete FB/LR.

    The gait cannot walk and turn at the same time: when both are requested,
    `prefer` decides ("turn" or "walk").
    """
    fb = (vx > lin_thr) - (vx < -lin_thr)
    turn = (wz > ang_thr) - (wz < -ang_thr)      # +1 = left (ROS convention)
    lr = -turn                                    # firmware: LR=-1 is left
    if fb and lr:
        if prefer == "turn":
            fb = 0
        else:
            lr = 0
    return fb, lr


def move_cmd(fb: int, lr: int) -> str:
    return json.dumps({"T": CMD_BASIC_MOVE, "FB": int(fb), "LR": int(lr)}, separators=(",", ":"))


def func_cmd(func: int) -> str:
    return json.dumps({"T": CMD_BASIC_FUNC, "func": int(func)}, separators=(",", ":"))


def parse_line(line: str):
    """Return the decoded JSON dict of an ESP32 line, or None if it is not JSON."""
    line = line.strip()
    if not line.startswith("{"):
        return None
    try:
        data = json.loads(line)
    except json.JSONDecodeError:
        return None
    return data if isinstance(data, dict) else None
