import unittest
import wave
from pathlib import Path

import controls as car


class ControlsTests(unittest.TestCase):
    def test_drive_limits_and_cancellation(self):
        for mode, limit in [(car.SPORT, 100), (car.ECO, 60)]:
            self.assertEqual(car.duty_cycle(255, 0, mode), limit)
            self.assertEqual(car.duty_cycle(0, 255, mode), -limit)
            self.assertEqual(car.duty_cycle(130, 130, mode), 0)
            self.assertEqual(car.duty_cycle(300, -1, mode), limit)

    def test_steering_limits_and_direction(self):
        for mode, limit in [(car.SPORT, 18), (car.ECO, 80)]:
            self.assertEqual(car.steering_angle(0, mode), limit)
            self.assertEqual(car.steering_angle(255, mode), -limit)
            self.assertAlmostEqual(car.steering_angle(127.5, mode), 0)

    def test_only_mode_button_press_changes_mode(self):
        self.assertEqual(car.mode_after(car.SPORT, car.BUTTON, car.ECO, 1), car.ECO)
        self.assertEqual(car.mode_after(car.ECO, car.BUTTON, car.SPORT, 1), car.SPORT)
        for event in [(car.BUTTON, car.ECO, 0), (car.AXIS, car.ECO, 1), (car.BUTTON, 304, 1)]:
            self.assertEqual(car.mode_after(car.SPORT, *event), car.SPORT)

    def test_audio_assets(self):
        for filename in car.SOUNDS.values():
            path = Path(__file__).resolve().parents[1] / "sounds" / filename
            with wave.open(str(path)) as clip:
                self.assertEqual(clip.getnchannels(), 1)
                self.assertEqual(clip.getframerate(), 22050)
                self.assertGreater(clip.getnframes(), 0)
