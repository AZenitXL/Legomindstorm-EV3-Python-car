"""Desktop checks with a simulated input device and motor/speaker spies."""

import importlib
import struct
import sys
import unittest
from unittest.mock import MagicMock, mock_open, patch

import config
import controls as car


class WorkerTests(unittest.TestCase):
    def setUp(self):
        modules = {name: MagicMock() for name in (
            "pybricks", "pybricks.ev3devices", "pybricks.hubs", "pybricks.parameters"
        )}
        with patch.dict(sys.modules, modules):
            self.app = importlib.import_module("main")

    def test_device_events_reach_both_motors_then_stop(self):
        data = b"".join(struct.pack(config.EVENT_FORMAT, 0, 0, *event) for event in (
            (car.AXIS, car.FORWARD, 255), (car.BUTTON, car.ECO, 1),
            (car.AXIS, car.REVERSE, 255),
        ))
        left, right = MagicMock(), MagicMock()
        self.app.Motor.side_effect = [left, right]
        with patch("builtins.open", mock_open(read_data=data)):
            self.app.engine()
        for motor in (left, right):
            self.assertEqual([call.args[0] for call in motor.dc.call_args_list], [100, 60, 0])
            motor.stop.assert_called_once_with()

    def test_steering_stops_on_read_error(self):
        def disconnected():
            yield car.AXIS, car.STEERING, 255
            raise OSError("disconnected")

        with patch.object(self.app, "events", disconnected), self.assertRaises(OSError):
            self.app.steering()
        motor = self.app.Motor.return_value
        self.assertEqual(motor.run_target.call_args.args[1], -18)
        motor.stop.assert_called_once_with()

    def test_audio_on_release(self):
        events = [(car.BUTTON, 308, 1), (car.BUTTON, 308, 0), (car.BUTTON, car.ECO, 1)]
        with patch.object(self.app, "events", return_value=events):
            self.app.audio()
        speaker = self.app.EV3Brick.return_value.speaker
        speaker.play_file.assert_called_once_with(config.SOUND_DIR + "/horn_1.wav")
        speaker.say.assert_called_once_with("Eco mode")
