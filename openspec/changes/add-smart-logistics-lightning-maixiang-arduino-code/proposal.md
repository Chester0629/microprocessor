## Why

The smart logistics self-driving car needs a clear, maintainable Arduino control program that can demonstrate multiple operating modes on the target hardware. A structured implementation will make the project easier to wire, test, present, and extend.

## What Changes

- Add an Arduino C++ sketch for the "智能物流閃電麥香" autonomous car project.
- Support Bluetooth command reception for switching between manual control, ultrasonic automatic obstacle avoidance, and infrared automatic line tracking modes.
- Provide independent functions for automatic obstacle avoidance logic and automatic line tracking logic.
- Include detailed Traditional Chinese comments and a header wiring guide for Arduino Uno, L9110 motor driver, HC-SR04P ultrasonic sensor, TCRT5000 tracking module, and Bluetooth module.
- Keep behavior suitable for two DC motors driven by an L9110 module.

## Capabilities

### New Capabilities

- `arduino-self-driving-car-control`: Arduino sketch behavior for Bluetooth mode switching, motor control, ultrasonic obstacle avoidance, infrared line tracking, and documented wiring.

### Modified Capabilities

None.

## Impact

- Adds a new Arduino `.ino` sketch or source file for the self-driving car project.
- Requires no new external Arduino libraries if Bluetooth is read through hardware serial or `SoftwareSerial`.
- Affects wiring documentation, pin assignment, and runtime control behavior for the target Arduino Uno hardware.
