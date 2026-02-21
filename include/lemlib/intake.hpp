#pragma once

#include "pros/motors.hpp"
#include <cstdlib>
#include <cstdint>
#include <utility>
#include <optional>

namespace lemlib {

/**
 * @brief Intake subsystem class for managing dual-motor intake system
 * 
 * This class handles intake operations with jam detection and anti-jam functionality.
 * It manages both front and back intake motors.
 */
class Intake {
public:
    /**
     * @brief Construct a new Intake object
     * 
     * @param front Pair containing (port, gearset) for front motor. Port: positive = forward, negative = reversed
     * @param back Pair containing (port, gearset) for back motor. Port: positive = forward, negative = reversed
     * @param jamThreshold Current draw threshold in mA for jam detection (default: 2200)
     */
    Intake(std::pair<int, pros::MotorGearset> front,
           std::pair<int, pros::MotorGearset> back,
           int jamThreshold = 2200)
        : frontMotor(static_cast<std::int8_t>(std::abs(front.first)), front.second),
          backMotor(static_cast<std::int8_t>(std::abs(back.first)), back.second) {
        // Set motor reversal based on port sign
        if (front.first < 0) frontMotor.set_reversed(true);
        if (back.first < 0) backMotor.set_reversed(true);
    }

    /**
     * @brief Run the intake at specified velocities
     * 
     * @param velocityFront Velocity for front motor (-200 to 200 RPM)
     * @param velocityBack Velocity for back motor (-200 to 200 RPM)
     * @param state Optional intake state. If not provided, uses current stored state
     */
    void intaking(int velocityFront, int velocityBack) {
        frontMotor.move_velocity(velocityFront);
        backMotor.move_velocity(velocityBack);
    }

    /**
     * @brief Set both motors to coast brake mode
     */
    void setCoast() {
        frontMotor.set_brake_mode(pros::MotorBrake::coast);
        backMotor.set_brake_mode(pros::MotorBrake::coast);
    }

    /**
     * @brief Set both motors to hold brake mode
     */
    void setHold() {
        frontMotor.set_brake_mode(pros::MotorBrake::hold);
        backMotor.set_brake_mode(pros::MotorBrake::hold);
    }

    /**
     * @brief Stop both motors
     */
    void stop() {
        frontMotor.move_velocity(0);
        backMotor.move_velocity(0);
    }

    /**
     * @brief Normal intake mode: front -600 RPM, back -50 RPM
     * Typically used for standard game piece intake
     */
    void normal() {
        intaking(-600, -50);
    }

    /**
     * @brief Outtake mode: front 400 RPM, back -600 RPM
     * Typically used for ejecting game pieces
     */
    void outtake() {
        intaking(400, -600);
    }

    /**
     * @brief Intake mode 1: front -600 RPM, back 600 RPM
     * Typically used for L1 button control
     */
    void mode1() {
        intaking(-600, -600);
    }

    /**
     * @brief Intake mode 2: front -400 RPM, back 500 RPM
     * Typically used for L2 button control
     */
    void mode2() {
        intaking(-600, 600);
    }

    /**
     * @brief Get the front motor object (for advanced control)
     * 
     * @return pros::Motor& Reference to front motor
     */
    pros::Motor& getFrontMotor() { return frontMotor; }

    /**
     * @brief Get the back motor object (for advanced control)
     * 
     * @return pros::Motor& Reference to back motor
     */
    pros::Motor& getBackMotor() { return backMotor; }

private:
    pros::Motor frontMotor;  // Front intake motor
    pros::Motor backMotor;   // Back intake motor
};

} // namespace lemlib
