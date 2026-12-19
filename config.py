"""Deployment settings for the EV3 brick. Check these before connecting motors."""

CONTROLLER = "/dev/input/event4"
SOUND_DIR = "/home/robot/Ferrari/sounds"
# Native struct input_event layout on the original brick.
EVENT_FORMAT = "llHHI"
STEERING_SPEED = 9999
