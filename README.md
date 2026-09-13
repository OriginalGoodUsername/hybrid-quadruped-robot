# Hybrid Quadruped Robot

A robot designed and built to walk on four legs and drive on four wheels, using an Arduino Nano ESP32, twelve leg servos, a PCA9685, and two TB6612 motor drivers.

## Repository status

This release contains hardware bring-up and calibration tools. The current integrated walking/wheeled firmware is on another computer and is not included. These tools are not a complete robot controller.

The project work includes adapting legacy AVR gait code to an ESP32 FreeRTOS task, integrating wheel control, and adding an ESP-NOW gamepad link. The older gait sources carry SunFounder, Regis Hsu, and Anuchit attribution. Designing this robot does not imply authorship of the original gait algorithms.

## Available tools

| Sketch | Purpose |
| --- | --- |
| `tools/i2c_scanner` | Find devices on the I2C bus before connecting the gait controller |
| `tools/servo_90` | Centre PCA9685 channels before fitting servo horns |
| `tools/hardware_test` | Command individual servos and bounded motor bursts over serial |
| `tools/servo_calibration` | Record pulse counts at reference angles and print a calibration table |

The tools use Arduino `Wire`; servo tools also require the Adafruit PWM Servo Driver library. Serial output is 115200 baud. Check the sketch's board and pin definitions against the actual board: the local versions mention both Nano ESP32 and Waveshare ESP32-S3-Nano hardware.

The hardware tester uses motor inputs D2/D3, D4/D5, D6/D7, and D8/D9, with PWM on A0, A1, A3, and A6. Keep servo power separate from ESP32 logic power with a common ground. Lift the robot for wheel tests, and centre unloaded servos before attaching the leg linkages.

The `x` command stops motors when the serial command loop processes it; the motor-burst routine uses blocking delays. It is not a hardware emergency stop.

## Version notes

- `SpiderRobotv2` supplied these tools.
- `spider_robot.ino` still uses AVR `FlexiTimer2`; it is not published as the finished ESP32 port.
- The servo-only port and the older Wi-Fi controller are incomplete local variants, so they remain outside this release.
- `code.txt` in the local robot folder contains a drone transmitter sketch and does not belong in this repository.

The seed calibration table is inherited from the legacy robot code, not a completed calibration for every servo in this build. Upstream calibration provenance is retained in the source comments. Recalibrate for the assembled hardware.

Comment edits were checked for unchanged executable tokens. No hardware or Arduino build was run during publication. Add the working controller, CAD, wiring drawings, and demonstrations when the other computer is available.
