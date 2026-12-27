# Hybrid Quadruped Robot

I designed and built a robot that walks on four legs and drives on four wheels. One ESP32-S3 sketch runs everything: twelve leg servos through a PCA9685, four wheel motors through two TB6612 drivers, and a FlySky controller whose commands arrive over ESP-NOW. It changes between walking and driving by itself.

**Project by Vraj Patel · Built in Grade 12 (2025-26), walking and car modes reworked December 2026** · Write-up and 3D demo: [originalgoodusername.github.io/projects/spider-robot/](https://originalgoodusername.github.io/projects/spider-robot/)

<img src="media/1000010254.jpg" alt="Current green hybrid robot resting on a shelf" width="640">

Current green robot, with the leg assemblies, wheels and wiring visible.

<!-- HERO SLOT: a short GIF of the robot walking, then rolling on its wheels, saved as media/walk-drive.gif, would replace the photo above. -->

## Features

- **Legs and wheels:** three servo joints per leg, with a driven wheel at each foot. <!-- I-19 -->
- **Walk from X to X:** one flick of the stick moves each foot once and ends in the same stable X stance. Let go at any moment and it finishes in the X.
- **Car mode:** the legs spread, the belly hangs just above the floor and the omni wheels drive, turn or slide sideways. Each leg has its own pose and each motor its own power balance.
- **Car to spider:** the body sinks onto its belly while the feet skim in, then the legs press straight up. This needs much less servo torque than pulling the feet in under load.
- **50 Hz servo task:** a FreeRTOS task moves all joints, separate from the commands.
- **Safety stops:** it sits when the signal is lost, stops when the servo board stops answering, needs centred sticks before the wheels turn, and typing `x` switches all servos and wheels off.
- **Checks without the robot:** `tests/run.sh` runs the real sketch on a computer and checks balance, joint limits, speeds and signal loss.

## Hardware

| Part | Role |
|---|---|
| Waveshare ESP32-S3-Nano | Main controller, built as Arduino Nano ESP32 |
| PCA9685 at 0x40 | Twelve leg servo signals over I2C |
| 12 × servos | Three joints per leg |
| 2 × TB6612 dual motor drivers | Four DC wheel motors |
| 4 × DC gear motors with omni wheels | Wheel drive |
| 3D-printed body and legs | Structure, my design |
| 2S 7.4 V LiPo and LM2596S converter at 6 V | Servo supply, common ground with the logic |
| FlySky FS-i6X, FS-iA6B receiver and a second ESP32 | Remote control |

Check the pin map at the top of each sketch against your board and wiring.

## Architecture

```mermaid
flowchart LR
    F[FlySky FS-i6X] -->|radio| Q[FS-iA6B receiver] -->|i-BUS| E[ESP32: spider_flysky_tx]
    E -->|ESP-NOW| M[ESP32-S3: spider_walk]
    M --> S[Servo task, 50 Hz] -->|I2C| P[PCA9685] --> J[12 leg servos]
    M --> T[2 × TB6612] --> W[4 wheel motors]
```

| Control | As a spider | As a car |
|---|---|---|
| Channel 5 knob | Stand or sit | |
| Channel 6 knob | Change to car | Change to spider |
| Right stick | Walk forward or back, turn | Drive forward or back, turn |
| Left stick, sideways | Turn | Slide sideways |
| Left stick, up and down | | Power of the two faster motors |

## Code

Open each sketch separately in the Arduino IDE, keeping its folder and `.ino` filename together.

| Folder | Contents |
| --- | --- |
| [firmware/spider_walk](firmware/spider_walk/) | **The current robot code:** walking, car mode, FlySky control and calibration. Every typed command is listed at the top of the file. |
| [firmware/spider_flysky_tx](firmware/spider_flysky_tx/) | Runs on the second ESP32: reads the FlySky receiver and sends it to the robot. |
| [tests](tests/) | Runs `spider_walk` on a computer, without the robot. |
| [firmware/spider_servo_only](firmware/spider_servo_only/) | Earlier ESP32 walking port, kept for reference. `CONTROL_MODE` selects ESP-NOW joystick control (default), USB serial commands or automatic walking. Servo-only: no wheel control. |
| [legacy/avr/spider_robot](legacy/avr/spider_robot/) | Earlier combined walking and wheel sketch, using AVR `FlexiTimer2` and `SerialCommand`. |
| [tools/i2c_scanner](tools/i2c_scanner/) | Scan the I2C bus for the PCA9685. |
| [tools/servo_90](tools/servo_90/) | Centre all PCA9685 channels before fitting servo horns. |
| [tools/hardware_test](tools/hardware_test/) | Test individual servos and bounded motor bursts over serial. |
| [tools/servo_calibration](tools/servo_calibration/) | Adjust reference-angle pulse counts and print the calibration table. |

## Setup and build

- The ESP32 sketches need the matching Arduino board package, `Wire` plus (except the scanner) Adafruit PWM Servo Driver.
- The two current sketches need the board setting *Arduino Nano ESP32* with *By Arduino pin* numbering for `spider_walk`, and *ESP32 Dev Module* for `spider_flysky_tx`.
- First start of `spider_walk`: support the robot, type `cal`, correct each joint with `t <channel> <degrees>`, then `save`. The servos stay off until you ask for a pose.
- Set the failsafe on the FlySky controller so the sticks centre when the signal is lost. Without it the receiver keeps sending the last stick position.
- Joystick mode of `spider_servo_only` also needs rtlopez's `espnow-rclink` with `EspNowRcLink/Receiver.h` available.
- The legacy sketch needs AVR board support, `FlexiTimer2`, `SerialCommand`, `Wire` and Adafruit PWM Servo Driver.
- Serial speed is 115200 baud for the ESP32 sketches and 9600 for the legacy sketch.
- In the serial mode of `spider_servo_only`, send `w 0 1` to stand, `w 0 0` to sit, `w 1 x` / `w 2 x` to step forward or back and `w 3 x` / `w 4 x` to turn.

Use a separate servo supply with a common ground, support the robot for motor tests and calibrate the inherited pulse table for the fitted servos. The hardware tester's `x` command is processed after blocking motor bursts, so it is not an immediate stop.

## Status

- **On the floor:** it stands, walks and turns with the FlySky, drives on its wheels, and changes from car to spider by itself.
- **Newest change:** a smoother car-to-spider movement, tested on the robot with its feet in the air, not yet on the floor.
- **Known limits:** the printed feet slip on smooth wood, and one wheel motor cuts out at times.

## Credits

The walking code builds on the SunFounder crawling robot code, with Spiderbot modifications by Regis Hsu and Anuchit. Their original credits remain in the legacy source. `spider_walk` still uses their leg geometry, calibration table and original gait (`gait 0`). My work: the mechanical design, power distribution, servo calibration, the FreeRTOS port of the servo update loop plus the wheel control and ESP-NOW gamepad integration.

## Build photos

<img src="media/1000010255.jpg" alt="Current green hybrid robot held upright" width="320">

Current robot held upright, showing the leg joints and wheels.

<img src="media/SpiderRobotV1.png" alt="V1 earlier purple four-legged robot" width="400">

V1: the earlier purple four-legged build.
