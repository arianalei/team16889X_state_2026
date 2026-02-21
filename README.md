# VEX VRC Robot - Team 16889X

A VEX VRC robot control system using [LemLib](https://github.com/LemLib/LemLib) for advanced motion control and odometry.

## Overview

This project implements a complete robot control system with:
- **LemLib Chassis**: Advanced odometry-based movement and path following
- **Dual-Motor Intake System**: Configurable intake modes for game piece manipulation
- **Pneumatic Controls**: Match load and descore mechanisms
- **Flexible Drive Modes**: Supports both tank and arcade drive
- **Real-time Telemetry**: LCD display showing position, heading, and sensor data

## Hardware Configuration

### Motors
- **Drivetrain**: 
  - Left: Ports -8, -10, -19 (reversed)
  - Right: Ports 6, 7, 20
- **Intake**:
  - Front: Port 11
  - Back: Port -14 (reversed)

### Sensors
- **IMU**: Port 16
- **Horizontal Encoder**: Port 15
- **Vertical Encoder**: Port 5 (reversed)

### Pneumatics (ADI Ports)
- **Match Load**: Port 7
- **Descore**: Port 8

### Physical Constants
- **Track Width**: 11.25 inches
- **Wheel Type**: New 4" omni wheels (NEW_325)
- **Drivetrain RPM**: 450

## Features

### Drive Control
- **Tank Drive**: Traditional left/right stick control (configurable)
- **Arcade Drive**: Single-stick control with forward/back and turning (configurable)
- Toggle between modes in `robot-config.hpp`:
  ```cpp
  constexpr bool USE_ARCADE_DRIVE = true;  // true for arcade, false for tank
  ```

### Intake System
Pre-configured intake modes:
- **R1 Button**: Normal intake (-600, -50 RPM)
- **R2 Button**: Outtake (400, -600 RPM)
- **L1 Button**: Mode 1 (-600, 600 RPM)
- **L2 Button**: Mode 2 (-400, 500 RPM)
- **B Button**: Reverse intake motors (toggles direction)

Use the simplified API:
```cpp
intake.normal();    // Normal intake mode
intake.outtake();   // Outtake mode
intake.mode1();     // Mode 1
intake.mode2();     // Mode 2
intake.stop();      // Stop motors
```

### Pneumatics
- **X Button**: Toggle match load pneumatic
- **A Button**: Toggle descore pneumatic

### Autonomous
The autonomous system uses LemLib's path following capabilities:
- Odometry-based movement with `moveToPose()`
- Heading control with `turnToHeading()`
- Configurable PID tuning for precision

## Building and Running

### Prerequisites
- [PROS CLI](https://pros.cs.purdue.edu/v5/getting-started/index.html) installed
- VEX V5 Brain firmware up to date
- Robot hardware configured as specified in `robot-config.hpp`

### Build Commands
```bash
# Build the project
pros make

# Upload to robot
pros upload

# Clean build files
pros make clean
```

### Configuration
All hardware ports and settings are configured in `include/robot-config.hpp`. Modify the constants in the `robot_config` namespace to match your hardware setup.

## Control Mappings

### Drive Control
- **Tank Mode**:
  - Left Stick Y: Left side power
  - Right Stick Y: Right side power

- **Arcade Mode**:
  - Left Stick Y: Forward/backward
  - Left Stick X: Turn left/right

### Intake
- **R1**: Normal intake
- **R2**: Outtake
- **L1**: Intake mode 1
- **L2**: Intake mode 2
- **B**: Reverse motors

### Pneumatics
- **X**: Match load toggle
- **A**: Descore toggle

## File Structure

```
LemLib16889X/
├── src/
│   ├── main.cpp          # Global objects, chassis setup, initialize()
│   ├── drive_control.cpp # Operator control code
│   └── auton.cpp         # Autonomous routines
├── include/
│   ├── robot-config.hpp  # Hardware configuration
│   └── lemlib/          # LemLib library headers
├── firmware/            # Compiled libraries
└── README.md           # This file
```

## PID Tuning

PID controller settings are defined in `src/main.cpp`:

### Lateral Controller (forward/backward, strafe)
- kP: 10
- kI: 0
- kD: 3
- Small error range: 1 inch, 100ms timeout
- Large error range: 3 inches, 500ms timeout
- Max acceleration: 20

### Angular Controller (turning)
- kP: 2
- kI: 0
- kD: 10
- No error ranges (uses timeout only)

Adjust these values in `main.cpp` to tune robot movement behavior.

## Telemetry

The robot displays real-time information on the V5 Brain screen:
- **Line 0**: X position (inches)
- **Line 1**: Y position (inches)
- **Line 2**: Heading/Theta (degrees)
- **Line 3**: Horizontal encoder position
- **Line 4**: Vertical encoder position

The telemetry task runs continuously and updates every 50ms.

## Troubleshooting

### Motors Not Moving
1. Check motor ports in `robot-config.hpp`
2. Verify motor wiring and power connections
3. Check brake modes are set correctly

### IMU/Odometry Issues
1. Ensure IMU is calibrated (happens in `initialize()`)
2. Verify encoder ports match configuration
3. Check tracking wheel diameters and offsets are correct

### Autonomous Not Working
1. Ensure `chassis.calibrate()` completes before autonomous
2. Set brake mode to HOLD for autonomous: `chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD)`
3. Use synchronous movement calls: `chassis.turnToHeading(90, 5000, {}, false)`

## Dependencies

- **PROS**: VEX V5 SDK
- **LemLib**: Advanced motion control library
- **LVGL**: Graphics library (included with PROS)

## License

This project uses PROS and LemLib libraries. Please refer to their respective licenses.

## Team

VEX VRC Team 16889X

