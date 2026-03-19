# 4WD Robot with Obstacle Avoidance

This repository contains firmware and documentation for a 4-wheel autonomous robot built around the PIC18F45K22 microcontroller.

The robot uses an HC-SR04 ultrasonic sensor mounted on an SG90 servo to scan for nearby obstacles. Based on the measured distance, the firmware slows down, backs up, and turns toward the clearer side.

## Hardware

- PIC18F45K22 microcontroller
- L298N motor driver
- HC-SR04 ultrasonic sensor
- SG90 servo motor
- 4 DC motors

## Project Contents

- `clean.c`: main embedded C firmware
- `report.pdf`: project report and supporting documentation

## Behavior

- Initializes GPIO, PWM, and Timer1
- Drives left and right motor pairs with PWM speed control
- Measures forward distance with the ultrasonic sensor
- Rotates the servo to check right and left when an obstacle is detected
- Chooses an avoidance maneuver based on measured clearance

## Build Notes

This code targets a Microchip PIC18 device and uses PIC-specific headers such as `p18f45k22.h` and `delays.h`. Build it with a compatible Microchip toolchain and project configuration for the PIC18F45K22.

## Suggested Next Steps

- Add the original MPLAB project files if you have them
- Include wiring diagrams or photos in a `docs/` folder
- Add build and flashing instructions for your exact IDE/compiler setup
