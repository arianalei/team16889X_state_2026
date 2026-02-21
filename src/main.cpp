#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/intake.hpp"
#include "pros/adi.hpp"
#include "robot-config.hpp"

using namespace lemlib;

// Controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// Intake subsystem
lemlib::Intake intake(
    {robot_config::INTAKE_FRONT_PORT, pros::MotorGearset::blue},
    {robot_config::INTAKE_BACK_PORT, pros::MotorGearset::blue},
    robot_config::INTAKE_JAM_THRESHOLD
);

// Motor groups for drivetrain
pros::MotorGroup left_motor_group(
    {robot_config::DRIVETRAIN_LEFT_PORTS[0],
     robot_config::DRIVETRAIN_LEFT_PORTS[1],
     robot_config::DRIVETRAIN_LEFT_PORTS[2]},
    pros::MotorGearset::blue
);
pros::MotorGroup right_motor_group(
    {robot_config::DRIVETRAIN_RIGHT_PORTS[0],
     robot_config::DRIVETRAIN_RIGHT_PORTS[1],
     robot_config::DRIVETRAIN_RIGHT_PORTS[2]},
    pros::MotorGearset::blue
);

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motor_group, // left motor group
    &right_motor_group, // right motor group
    robot_config::DRIVETRAIN_TRACK_WIDTH, // track width in inches
    lemlib::Omniwheel::NEW_325, // using new 4" omnis
    robot_config::DRIVETRAIN_RPM, // drivetrain rpm
    robot_config::DRIVETRAIN_HORIZONTAL_DRIFT // horizontal drift
);

// Inertial Sensor
pros::Imu imu(robot_config::IMU_PORT);

// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 15, not reversed
pros::Rotation horizontalEnc(robot_config::HORIZONTAL_ENCODER_PORT);
// vertical tracking wheel encoder. Rotation sensor, port 5, reversed
pros::Rotation verticalEnc(robot_config::VERTICAL_ENCODER_PORT);
// // horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
// lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_275, -0.375, 1.f);
// // vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
// lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_275, -3.0, 1.f);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, -3.0, 1.f);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
// lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -0.375, 1.f);
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -0.675, 1.f);

// Pneumatics
pros::adi::DigitalOut match_load(robot_config::ADI_MATCH_LOAD_PORT);
pros::adi::DigitalOut descore(robot_config::ADI_DESCORE_PORT);
pros::adi::DigitalOut port_f_pneumatic(robot_config::ADI_PORT_F);
pros::adi::DigitalOut port_e_pneumatic(robot_config::ADI_PORT_E);

Pneumatics pneumaticsStates;


// lateral PID controller
lemlib::ControllerSettings lateral_controller(13, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              54, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in inches
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in inches
                                              0, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(1.0, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              5.3, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in degrees
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in degrees
                                              0, // large error range
                                              0 // maximum acceleration (slew)
                                            );

// sensors for odometry
lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
    nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
    &horizontal, // horizontal tracking wheel
    nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
    &imu // inertial sensor
);

// create the chassis
lemlib::Chassis chassis(drivetrain, // drivetrain settings
    lateral_controller, // lateral PID settings
    angular_controller, // angular PID settings
    sensors // odometry sensors
);

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
void on_center_button() {
    static bool pressed = false;
    pressed = !pressed;
    // Don't use set_text here - it conflicts with screen_task printing
    // Just toggle a flag or do something that doesn't affect the display
    // The screen_task will handle all LCD updates
    if (pressed) {
        pros::lcd::set_text(2, "I was pressed!");
    } else {
        pros::lcd::clear_line(2);
    }
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    pros::lcd::register_btn1_cb(on_center_button);
    
    chassis.calibrate(); // calibrate sensors
    
    // print position to brain screen
    pros::Task screen_task([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %.2f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %.2f", chassis.getPose().y); // y
            pros::lcd::print(2, "T: %.2f", chassis.getPose().theta); // heading (Theta)
            // print measurements from the rotation sensors (raw values)
            // These are the actual encoder readings - should change when wheels move
            pros::lcd::print(3, "H: %d", (int)horizontalEnc.get_position());
            pros::lcd::print(4, "V: %d", (int)verticalEnc.get_position());
            
            // log position telemetry
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());

            // delay to save resources
            pros::delay(50);

            controller.clear();
			pros::lcd::print(1,"Battery: %.0f%%", pros::battery::get_capacity());
			pros::delay(50);			
			
			pros::delay(50);
			// pros::lcd::print(3, teamcolor[team]);	
			// pros::delay(50);
			controller.print(0, 0,"X: %.3f", chassis.getPose().x); // x
			pros::delay(50);
            controller.print(1,0, "Y: %.3f", chassis.getPose().y); // y
			pros::delay(50);
            controller.print(2,0, "Theta: %.3f", chassis.getPose().theta); // heading
			
        }
    });
}