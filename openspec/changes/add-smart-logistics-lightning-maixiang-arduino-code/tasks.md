## 1. Sketch Structure and Wiring Documentation

- [x] 1.1 Create the Arduino sketch file for the smart logistics self-driving car.
- [x] 1.2 Add a header comment documenting recommended Arduino Uno pin assignments for L9110, HC-SR04P, TCRT5000, and Bluetooth wiring.
- [x] 1.3 Define constants for motor pins, ultrasonic pins, tracking sensor pins, Bluetooth pins, speed values, and obstacle distance threshold.
- [x] 1.4 Define an enum or equivalent state representation for manual, obstacle avoidance, and line tracking modes.

## 2. Bluetooth and Mode Control

- [x] 2.1 Configure Bluetooth serial communication at 9600 baud using `SoftwareSerial`.
- [x] 2.2 Implement Bluetooth command parsing for mode switching.
- [x] 2.3 Implement manual commands for forward, backward, left, right, and stop movement.
- [x] 2.4 Ensure the stop command stops both motors regardless of the active mode.

## 3. Motor and Sensor Helpers

- [x] 3.1 Implement reusable motor helper functions for stop, forward, backward, left turn, and right turn.
- [x] 3.2 Implement an ultrasonic distance helper using trigger, echo, timeout, and centimeters conversion.
- [x] 3.3 Implement tracking sensor reads with documented line-detected polarity.

## 4. Automatic Behaviors

- [x] 4.1 Implement the independent ultrasonic obstacle avoidance function.
- [x] 4.2 Implement the independent infrared line tracking function.
- [x] 4.3 Dispatch the active mode from `loop()` after reading any pending Bluetooth command.
- [x] 4.4 Keep automatic behavior steps short enough that Bluetooth mode changes remain responsive.

## 5. Comments and Verification

- [x] 5.1 Add detailed Traditional Chinese comments for wiring, commands, modes, motor control, obstacle avoidance, and line tracking.
- [x] 5.2 Verify the sketch compiles in the Arduino IDE for Arduino Uno.
- [x] 5.3 Verify each Bluetooth command maps to the expected mode or movement.
- [x] 5.4 Verify obstacle avoidance behavior at distances above and below the configured threshold.
- [x] 5.5 Verify line tracking behavior for left, right, both, and no-line sensor states.
