## ADDED Requirements

### Requirement: Sketch documents recommended wiring
The Arduino sketch SHALL begin with comments that document recommended Arduino Uno pin assignments for the L9110 motor driver, HC-SR04P ultrasonic sensor, TCRT5000 tracking module, and Bluetooth module.

#### Scenario: Wiring guide is visible before code
- **WHEN** a user opens the sketch
- **THEN** the first comment block lists each hardware module and its suggested Arduino pin connections

### Requirement: Bluetooth command mode switching
The sketch SHALL receive Bluetooth serial commands and switch between manual control, ultrasonic automatic obstacle avoidance, and infrared automatic line tracking modes.

#### Scenario: Manual mode command received
- **WHEN** the Bluetooth module sends the manual mode command
- **THEN** the sketch switches to manual control mode and waits for movement commands

#### Scenario: Obstacle avoidance mode command received
- **WHEN** the Bluetooth module sends the obstacle avoidance mode command
- **THEN** the sketch switches to ultrasonic automatic obstacle avoidance mode

#### Scenario: Line tracking mode command received
- **WHEN** the Bluetooth module sends the line tracking mode command
- **THEN** the sketch switches to infrared automatic line tracking mode

### Requirement: Manual movement control
In manual mode, the sketch SHALL support Bluetooth commands for forward, backward, left, right, and stop movement.

#### Scenario: Manual forward command
- **WHEN** the sketch is in manual mode and receives the forward command
- **THEN** both motors drive the car forward

#### Scenario: Manual stop command
- **WHEN** the sketch receives the stop command
- **THEN** both motors stop regardless of the current mode

### Requirement: Independent obstacle avoidance logic
The sketch SHALL implement ultrasonic automatic obstacle avoidance in a dedicated function separate from Bluetooth command parsing and line tracking logic.

#### Scenario: Clear path detected
- **WHEN** obstacle avoidance mode is active and the measured distance is above the configured safety threshold
- **THEN** the car drives forward

#### Scenario: Obstacle detected
- **WHEN** obstacle avoidance mode is active and the measured distance is at or below the configured safety threshold
- **THEN** the car stops, backs up briefly, turns, and returns control to the main loop

### Requirement: Independent line tracking logic
The sketch SHALL implement infrared automatic line tracking in a dedicated function separate from Bluetooth command parsing and obstacle avoidance logic.

#### Scenario: Both sensors detect the line
- **WHEN** line tracking mode is active and both tracking inputs detect the line
- **THEN** the car drives forward

#### Scenario: Left sensor detects the line
- **WHEN** line tracking mode is active and only the left tracking input detects the line
- **THEN** the car adjusts left

#### Scenario: Right sensor detects the line
- **WHEN** line tracking mode is active and only the right tracking input detects the line
- **THEN** the car adjusts right

#### Scenario: No sensor detects the line
- **WHEN** line tracking mode is active and no tracking input detects the line
- **THEN** the car stops or performs a conservative search behavior documented in comments

### Requirement: Chinese code comments explain behavior
The sketch SHALL include detailed Traditional Chinese comments explaining pin assignments, Bluetooth commands, mode selection, motor helper functions, obstacle avoidance, and line tracking logic.

#### Scenario: Student reads the control flow
- **WHEN** a student reads the sketch
- **THEN** the comments explain how the main loop dispatches behavior based on the selected mode
