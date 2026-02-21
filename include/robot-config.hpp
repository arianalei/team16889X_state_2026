#pragma once

#include "lemlib/api.hpp"
#include "lemlib/intake.hpp"
#include "pros/adi.hpp"
#include "pros/imu.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

/**
 * @file robot-config.hpp
 * @brief Robot configuration parameters - ports, speeds, and physical constants
 * 
 * This file contains all hardware configuration values. Modify these values
 * to change robot ports, motor speeds, and physical dimensions.
 */

namespace robot_config {
    // ========================================================================
    // MOTOR PORTS
    // ========================================================================
    
    // Intake motors
    constexpr int INTAKE_FRONT_PORT = -11;//new bot, dwl 5 reversed
    constexpr int INTAKE_BACK_PORT = -14;  // Negative = reversed
    
    // Drivetrain motors
    constexpr int DRIVETRAIN_LEFT_PORTS[] = {-8, -10, -19};
    constexpr int DRIVETRAIN_RIGHT_PORTS[] = {6, 7, 20};
    
    // Sensors
    constexpr int IMU_PORT = 16;
    constexpr int HORIZONTAL_ENCODER_PORT = 15; 
    constexpr int VERTICAL_ENCODER_PORT = 5; // Negative = reversed
    
    // ADI Ports (Three Wire Port)
    constexpr int ADI_MATCH_LOAD_PORT = 7;
    constexpr int ADI_DESCORE_PORT = 8;
    constexpr int ADI_PORT_F = 6;  // Port F for new pneumatic
    constexpr int ADI_PORT_E = 5;  // Port E for new pneumatic
    
    // ========================================================================
    // INTAKE SETTINGS
    // ========================================================================
    
    constexpr int INTAKE_JAM_THRESHOLD = 2200;  // Current draw in mA
    
    // ========================================================================
    // DRIVETRAIN SETTINGS
    // ========================================================================
    
    constexpr double DRIVETRAIN_TRACK_WIDTH = 11.25;  // inches
    constexpr int DRIVETRAIN_RPM = 450;
    constexpr int DRIVETRAIN_HORIZONTAL_DRIFT = 2;
    
    // ========================================================================
    // DRIVE CONTROL SETTINGS
    // ========================================================================
    
    // Drive mode: true for arcade drive, false for tank drive
    constexpr bool USE_ARCADE_DRIVE = true;  // Set to true for arcade, false for tank
}

// ========================================================================
// GLOBAL OBJECT DECLARATIONS
// ========================================================================

// External declarations - actual definitions are in main.cpp
extern lemlib::Chassis chassis;
extern pros::Controller controller;
extern lemlib::Intake intake;
extern pros::Imu imu;
extern pros::Rotation horizontalEnc;
extern pros::Rotation verticalEnc;

// Pneumatics state structure
struct Pneumatics {
    bool is_match_load = false;
    bool is_descore = false;
    bool is_intake_backward = false;
    bool is_port_f_active = false;  // State for port F pneumatic
    bool is_port_e_active = false;  // State for port E pneumatic
};
extern Pneumatics pneumaticsStates;

// Pneumatics devices
extern pros::adi::DigitalOut match_load;
extern pros::adi::DigitalOut descore;
extern pros::adi::DigitalOut port_f_pneumatic;
extern pros::adi::DigitalOut port_e_pneumatic;
