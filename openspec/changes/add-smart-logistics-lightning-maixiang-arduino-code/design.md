## Context

The project uses an Arduino Uno as the controller for a two-wheel self-driving car. The required hardware includes an L9110 motor driver for two DC motors, an HC-SR04P ultrasonic distance sensor, a TCRT5000 infrared tracking module, and a Bluetooth module for command input.

There is no existing Arduino sketch in this change. The implementation will add a standalone sketch that can be uploaded from the Arduino IDE and understood by students during demonstration.

## Goals / Non-Goals

**Goals:**

- Provide a complete Arduino C++ sketch with detailed Traditional Chinese comments.
- Document suggested Arduino Uno wiring at the top of the sketch.
- Support three Bluetooth-selectable modes: manual control, ultrasonic automatic obstacle avoidance, and infrared automatic line tracking.
- Keep obstacle avoidance and line tracking logic in independent functions.
- Keep motor control reusable through helper functions such as stop, forward, backward, left, and right.

**Non-Goals:**

- No mobile app implementation for Bluetooth control.
- No PID line tracking or servo-mounted ultrasonic scanning.
- No hardware calibration UI, persistent settings, or EEPROM storage.
- No support for additional motor drivers beyond the L9110 wiring described here.

## Decisions

1. Use `SoftwareSerial` for Bluetooth on pins D10 and D11.

   Rationale: Arduino Uno pins D0 and D1 are used by USB serial during upload and debugging. Using `SoftwareSerial` avoids disconnecting the Bluetooth module for each upload.

   Alternative considered: hardware serial on D0/D1. This is simpler in code but less convenient and more error-prone during upload.

2. Use PWM-capable pins for the L9110 motor input lines.

   Suggested mapping:

   - Left motor A-IA: D5
   - Left motor A-IB: D6
   - Right motor B-IA: D9
   - Right motor B-IB: D3

   Rationale: these pins support PWM on Arduino Uno, allowing speed control with `analogWrite`.

3. Use digital pins D7 and D8 for the HC-SR04P trigger and echo pins.

   Rationale: the ultrasonic sensor does not require PWM pins, and this mapping keeps PWM pins available for motors.

4. Support either a single digital TCRT5000 module output or two digital tracking sensors.

   Rationale: TCRT5000 modules are commonly sold as single-channel units, but line tracking cars often use left and right sensors. The sketch should be easy to adapt while still having a clear default. The recommended implementation will define left and right tracking pins, with comments explaining how to use one or two modules.

5. Represent modes with an enum.

   Rationale: explicit modes make Bluetooth command handling easier to read than scattered boolean flags.

6. Keep automatic behaviors non-blocking where practical.

   Rationale: the car must continue reading Bluetooth commands so the user can switch modes or stop the car. Short delays are acceptable for motor maneuvers, but long blocking loops should be avoided.

## Risks / Trade-offs

- Ultrasonic sensor readings can be noisy -> take conservative timeout values and treat zero or invalid reads as no reliable obstacle.
- L9110 motor polarity can vary by wiring -> include comments that users may swap motor direction pins or adjust helper functions if forward/backward are reversed.
- TCRT5000 output polarity can vary by module potentiometer and board design -> define constants for line-detected logic level and explain calibration in comments.
- `SoftwareSerial` can be unreliable at high baud rates -> use 9600 baud by default for common HC-05/HC-06 modules.
- Using short `delay()` calls during avoidance turns can temporarily slow command response -> keep maneuver delays small and return to the main loop after each automatic step.
