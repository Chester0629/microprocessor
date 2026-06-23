# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

**智能閃電麥香** — an Arduino Uno-based two-wheel self-driving car for smart logistics demonstration. The only source file is `smart_logistics_lightning_maixiang/smart_logistics_lightning_maixiang.ino`.

## Development Workflow

This project targets Arduino Uno. All compilation, upload, and monitoring is done through the **Arduino IDE** (not the CLI by default). Open the `.ino` file in the Arduino IDE, select *Board: Arduino Uno*, and use *Sketch → Upload*.

To verify the sketch compiles without uploading: *Sketch → Verify/Compile* (Ctrl+R).

If the Arduino CLI is available, the equivalent commands are:
```
arduino-cli compile --fqbn arduino:avr:uno smart_logistics_lightning_maixiang/
arduino-cli upload  --fqbn arduino:avr:uno -p <PORT> smart_logistics_lightning_maixiang/
arduino-cli monitor -p <PORT> --config baudrate=9600
```

## Hardware Pin Map

| Module | Signal | Arduino Pin |
|--------|--------|-------------|
| L9110 left motor | A-IA / A-IB | D5 (PWM) / D6 (PWM) |
| L9110 right motor | B-IA / B-IB | D9 (PWM) / D3 (PWM) |
| HC-SR04P ultrasonic | Trig / Echo | D7 / D8 |
| TCRT5000 tracking | Left OUT / Right OUT | D12 / D4 |
| Bluetooth HC-05/06 | TXD→RX / RXD←TX | D10 / D11 (SoftwareSerial) |

## Architecture

The sketch is structured as a single flat C++ file with these layers:

- **Pin and speed constants** — `const byte` / `const int` at file scope; adjust speed or threshold values here without touching logic.
- **`DriveMode` enum** — `MODE_MANUAL`, `MODE_OBSTACLE_AVOIDANCE`, `MODE_LINE_TRACKING`; `activeMode` is the only shared mutable state.
- **Motor helpers** — `setLeftMotor(int speed)`, `setRightMotor(int speed)` take signed values (positive = forward, negative = backward); `driveForward`, `driveBackward`, `turnLeft`, `turnRight`, `stopMotors` wrap them.
- **Sensor helpers** — `readUltrasonicDistanceCm()` returns 0 on timeout (treat as no obstacle); `isLineDetected(pin)` abstracts polarity via `LINE_DETECTED_LEVEL`.
- **Command parsing** — `processBluetoothCommand()` handles a single char; `readBluetoothCommands()` drains the SoftwareSerial buffer. `S` (stop) overrides any active mode.
- **`serviceCommandsFor(mode, durationMs)`** — replaces `delay()` inside automatic behaviors so Bluetooth commands remain responsive during maneuvers; returns `true` if the mode was changed mid-wait.
- **`loop()`** — reads Bluetooth, then dispatches to `runObstacleAvoidance()` or `runLineTracking()` based on `activeMode`.

## Bluetooth Commands

| Command | Action |
|---------|--------|
| `M` | Switch to manual mode, stop motors |
| `O` | Switch to ultrasonic obstacle avoidance mode |
| `T` | Switch to infrared line tracking mode |
| `F` / `B` / `L` / `R` | Manual forward / backward / left / right (manual mode only) |
| `S` | Emergency stop — stops motors and resets to manual mode regardless of current mode |

Lowercase letters are accepted; `normalizeCommand()` converts them to uppercase.

## Key Tuning Constants

- `OBSTACLE_DISTANCE_CM` (20) — stop distance in cm
- `LINE_DETECTED_LEVEL` (LOW) — change to HIGH if your TCRT5000 module inverts the signal
- `MANUAL_SPEED`, `AUTO_SPEED`, `TURN_SPEED`, etc. — PWM values (0–255)
- `AVOID_STOP_MS`, `AVOID_BACKWARD_MS`, `AVOID_TURN_MS` — timing for obstacle avoidance maneuver phases

## Code Style

- All comments are in Traditional Chinese.
- Constants use `const byte` / `const int`; magic numbers are forbidden in logic.
- Each behavioral concern (obstacle avoidance, line tracking, motor control, Bluetooth parsing) lives in its own function.
