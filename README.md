# LEGO MINDSTORMS EV3 · Controller-driven car

Drive a three-motor EV3 car with a PS4 controller. The two triggers control forward and reverse power, the left stick sets steering, and two buttons switch between Sport and Eco. The brick also plays a starting sound, a horn and voice lines.

[Brick program](main.py) · [Device settings](config.py) · [Control mapping](controls.py) · [Sound files](sounds/)

## Hardware and runtime

| Connection | Role |
| --- | --- |
| Motor B | Left drive |
| Motor C | Right drive |
| Motor D | Steering |
| PS4 controller | Linux input events on the EV3 brick |
| EV3 speaker | WAV playback and speech |

The program targets the EV3 Linux environment used by the original project. It needs `pybricks-micropython`, the EV3 Pybricks modules, `threading.Thread` and `struct` with the native input event format. Check that the brick provides these modules. The desktop tests use standard Python 3.10+ and simulated hardware.

## Set up the brick

1. Connect the brick in the EV3 extension for Visual Studio Code and pair the controller with the brick. Check which input device corresponds to the controller. On the brick, `ls -l /dev/input/by-id/` can help when those links are available.
2. Edit [config.py](config.py). The original device was `/dev/input/event4`. Set `CONTROLLER` to the actual event path and `SOUND_DIR` to the absolute directory holding both WAV files.
3. Upload `main.py`, `config.py`, `controls.py` and the [sounds/](sounds/) folder together. With the default settings the project lives in `/home/robot/Ferrari/`. If the WAV files are already beside `main.py` on an older installation, set `SOUND_DIR` to that directory.
4. Centre the steering mechanism, lift the drive wheels off the floor and run [main.py](main.py) on the brick. Check direction, trigger release and steering travel before driving. The program starts in **Sport**.

## Controls

| Input | Linux event | Effect |
| --- | --- | --- |
| Right / left trigger | Axis 5 / 2 | Forward / reverse. Equal pressures cancel. |
| Left stick, horizontal | Axis 0 | Steering motor target angle |
| Sport / Eco | Button 311 / 310, press | Select mode and announce it |
| Engine / horn | Button 304 / 308, release | Play [engine](sounds/motor_start.wav) or [horn](sounds/horn_1.wav) |
| Voice lines | Button 305 / 307, release | Speak “eat my dust” or “see you!” |

| Mode | Maximum drive duty | Steering motor target range |
| --- | --- | --- |
| Sport | ±100% | ±18° |
| Eco | ±60% | ±80° |

These are the original motor settings. The wheel angle depends on the linkage. The control mapping assumes 0–255 axis readings. If the controller uses different event codes, adjust [controls.py](controls.py). The drive and steering workers call `stop()` when their input loop exits, but a blocked input read has no timeout.

## Check the project on a computer

```bash
python -m unittest discover -s tests -v
```

[Control tests](tests/test_controls.py) check power, steering, mode changes and WAV files. [Worker tests](tests/test_workers.py) feed simulated events to the brick program and check motor and speaker calls. Actual pairing, mechanical travel, audio playback and the brick runtime require the physical EV3.
