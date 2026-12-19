#!/usr/bin/env pybricks-micropython
"""Drive, steering and audio workers for a LEGO MINDSTORMS EV3 car."""

import struct
from threading import Thread

from pybricks.ev3devices import Motor
from pybricks.hubs import EV3Brick
from pybricks.parameters import Port, Stop

import config
import controls as car


def events():
    """Each worker opens the input device so it receives its own event stream."""
    size = struct.calcsize(config.EVENT_FORMAT)
    with open(config.CONTROLLER, "rb") as stream:
        while True:
            record = stream.read(size)
            if len(record) != size:
                return
            _, _, kind, code, value = struct.unpack(config.EVENT_FORMAT, record)
            yield kind, code, value


def engine():
    left = Motor(Port.B)
    right = Motor(Port.C)
    forward = reverse = 0
    mode = car.SPORT
    try:
        for kind, code, value in events():
            mode = car.mode_after(mode, kind, code, value)
            if kind == car.AXIS and code == car.FORWARD:
                forward = value
            elif kind == car.AXIS and code == car.REVERSE:
                reverse = value
            duty = car.duty_cycle(forward, reverse, mode)
            left.dc(duty)
            right.dc(duty)
    finally:
        left.stop()
        right.stop()


def steering():
    motor = Motor(Port.D)
    position = 124
    mode = car.SPORT
    try:
        for kind, code, value in events():
            mode = car.mode_after(mode, kind, code, value)
            if kind == car.AXIS and code == car.STEERING:
                position = value
            angle = car.steering_angle(position, mode)
            motor.run_target(config.STEERING_SPEED, angle, then=Stop.HOLD, wait=False)
    finally:
        motor.stop()


def audio():
    speaker = EV3Brick().speaker
    for kind, code, value in events():
        if kind != car.BUTTON:
            continue
        if value == 0 and code in car.SOUNDS:
            speaker.play_file(config.SOUND_DIR + "/" + car.SOUNDS[code])
        elif value == 0 and code in car.PHRASES:
            speaker.say(car.PHRASES[code])
        elif value == 1 and code in car.MODES:
            speaker.say(car.MODES[code])


def main():
    for worker in (engine, audio, steering):
        Thread(target=worker).start()


if __name__ == "__main__":
    main()
