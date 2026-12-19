"""Map Linux input events to the original car controls without importing Pybricks."""

BUTTON = 1
AXIS = 3
STEERING = 0
REVERSE = 2
FORWARD = 5
ECO = 310
SPORT = 311

SOUNDS = {304: "motor_start.wav", 308: "horn_1.wav"}
PHRASES = {305: "eat my dust", 307: "see you!"}
MODES = {SPORT: "Sport mode", ECO: "Eco mode"}


def scale(value, low, high):
    """Convert an 8-bit controller value to a bounded output range."""
    value = max(0, min(value, 255))
    return low + (high - low) * value / 255.0


def mode_after(mode, kind, code, value):
    if kind == BUTTON and value == 1 and code in MODES:
        return code
    return mode


def duty_cycle(forward, reverse, mode):
    limit = 100 if mode == SPORT else 60
    return scale(forward, 0, limit) - scale(reverse, 0, limit)


def steering_angle(position, mode):
    limit = 18 if mode == SPORT else 80
    return scale(position, limit, -limit)
