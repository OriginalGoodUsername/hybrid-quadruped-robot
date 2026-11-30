# Hybrid Quadruped Robot

I designed and built a robot that walks on four legs and drives on four wheels. The Arduino Nano ESP32 walking firmware controls twelve leg servos through a PCA9685 and receives gamepad commands over ESP-NOW. The earlier AVR sketch also drives the four wheel motors through two TB6612 drivers.

**Project by Vraj Patel · Grade 12, semester 2 (2025-26)** · Write-up and 3D demo: [originalgoodusername.github.io/projects/spider-robot/](https://originalgoodusername.github.io/projects/spider-robot/)

<img src="media/1000010254.jpg" alt="Current green hybrid robot resting on a shelf" width="640">

Current green robot, with the leg assemblies, wheels and wiring visible.

<!-- HERO SLOT: a short GIF of the robot walking, then rolling on its wheels, saved as media/walk-drive.gif, would replace the photo above. -->

## Features

- **Legs and wheels:** three servo joints per leg, with a driven wheel at each foot. <!-- I-19 -->
- **FreeRTOS gait loop:** a 50 Hz servo task on the application core replaces the original AVR `FlexiTimer2` interrupt.
- **Gamepad control:** an ESP-NOW receiver task keeps the link alive during blocking gait steps; the robot sits if no packet arrives for 500 ms.
- **Three control modes:** ESP-NOW joystick (default), USB serial commands or automatic walking.
- **Bring-up tools:** I2C scan, servo centring, per-servo pulse calibration and a single-output hardware tester.

## Hardware

| Part | Role |
|---|---|
| Arduino Nano ESP32 (ABX00083) | Main controller |
| PCA9685 at 0x40 | Twelve leg servo signals over I2C |
| 12 × servos | Three joints per leg |
| 2 × TB6612 dual motor drivers | Four DC wheel motors |
| 4 × DC motors with wheels | Wheel drive |
| 3D-printed body and legs | Structure, my design |
| Separate servo supply | Common ground with the logic |

The tools also refer to the Waveshare ESP32-S3-Nano; check each sketch's pin map against your board and wiring.

## Architecture

```mermaid
flowchart LR
    G[F310 gamepad + ESP32-S3 transmitter] -->|ESP-NOW| R[Receiver task, every 5 ms]
    R --> L[Gait logic: foot targets to joint angles]
    L --> S[Servo task, 50 Hz] -->|I2C| P[PCA9685] --> J[12 leg servos]
    L -.legacy sketch.-> T[2 × TB6612] --> W[4 wheel motors]
```

Joystick mapping: right stick forward and back to walk, left stick sideways to turn, RB to stand, LB to sit, with a ±200 deadband around centre.

## Code

Open each sketch separately in the Arduino IDE, keeping its folder and `.ino` filename together.

| Folder | Contents |
| --- | --- |
| [firmware/spider_servo_only](firmware/spider_servo_only/) | ESP32 walking port with a FreeRTOS servo task. `CONTROL_MODE` selects ESP-NOW joystick control (default), USB serial commands or automatic walking. Servo-only: no wheel control. |
| [legacy/avr/spider_robot](legacy/avr/spider_robot/) | Earlier combined walking and wheel sketch, using AVR `FlexiTimer2` and `SerialCommand`. |
| [tools/i2c_scanner](tools/i2c_scanner/) | Scan the I2C bus for the PCA9685. |
| [tools/servo_90](tools/servo_90/) | Centre all PCA9685 channels before fitting servo horns. |
| [tools/hardware_test](tools/hardware_test/) | Test individual servos and bounded motor bursts over serial. |
| [tools/servo_calibration](tools/servo_calibration/) | Adjust reference-angle pulse counts and print the calibration table. |

## Setup and build

- The ESP32 sketches need the matching Arduino board package, `Wire` plus (except the scanner) Adafruit PWM Servo Driver.
- Joystick mode also needs rtlopez's `espnow-rclink` with `EspNowRcLink/Receiver.h` available.
- The legacy sketch needs AVR board support, `FlexiTimer2`, `SerialCommand`, `Wire` and Adafruit PWM Servo Driver.
- Serial speed is 115200 baud for the ESP32 sketches and 9600 for the legacy sketch.
- In serial mode, send `w 0 1` to stand, `w 0 0` to sit, `w 1 x` / `w 2 x` to step forward or back and `w 3 x` / `w 4 x` to turn.

Use a separate servo supply with a common ground, support the robot for motor tests and calibrate the inherited pulse table for the fitted servos. The hardware tester's `x` command is processed after blocking motor bursts, so it is not an immediate stop.

## Status

I tested both modes on the robot. It walks on its legs and drives on its wheels in car mode.

- **ESP32 walking firmware:** legs only, with joystick, serial and auto-walk modes.
- **Wheel drive:** in the legacy AVR sketch; not yet ported to the ESP32 firmware.

## Credits

The walking code builds on the SunFounder crawling robot code, with Spiderbot modifications by Regis Hsu and Anuchit. Their original credits remain in the legacy source. My work: the mechanical design, power distribution, servo calibration, the FreeRTOS port of the servo update loop plus the wheel control and ESP-NOW gamepad integration.

## Build photos

<img src="media/1000010255.jpg" alt="Current green hybrid robot held upright" width="320">

Current robot held upright, showing the leg joints and wheels.

<img src="media/SpiderRobotV1.png" alt="V1 earlier purple four-legged robot" width="400">

V1: the earlier purple four-legged build.
