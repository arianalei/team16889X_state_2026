#include "main.h"
#include "robot-config.hpp"

using namespace lemlib;

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
    // Set brake modes
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    intake.setCoast(); 

    // TODO: Add your other device initializations here if needed:
    // optical.set_led_pwm(0);
    // Odom.set_value(true);
    
    // Drivetrain & Intake Control Task
    pros::Task drivetrainTask([&]() {
        while (true) {
            if (robot_config::USE_ARCADE_DRIVE) {
                // Arcade drive: left stick Y for forward/back, left stick X for turning
                int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
                int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);
                
                // move the robot with arcade controls
                chassis.arcade(leftY, leftX);
            } else {
                // Tank drive: left stick Y for left side, right stick Y for right side
                int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
                int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

                // move the robot with tank controls
                chassis.tank(leftY, rightY);
            }

            // Intake button controls (R1 also controls pneumatic below)
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
                // Normal intake: front -600 RPM, back -50 RPM
                intake.intaking(-600, -50);
            } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
                // Outtake: both motors reverse at -600 RPM
                intake.intaking(400, -600);
            } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
                intake.intaking(-600, 600);
            } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
                intake.intaking(-500, -600);
            } else {
                // Stop: both motors at 0 RPM
                intake.intaking(0, 0);
            }

            // Port F Pneumatic control (R1 button) - Hold to activate
            // Separate from intake control so both can work simultaneously
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
                pneumaticsStates.is_port_f_active = true;
                port_f_pneumatic.set_value(true);
            } else {
                pneumaticsStates.is_port_f_active = false;
                port_f_pneumatic.set_value(false);
            }

            pros::delay(10);
            
        }
    });

    // Buttons Control Task
    pros::Task buttonTask{[&]() {
        while (true) {
            // Port E pneumatic toggle (B button)
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
                pneumaticsStates.is_port_e_active = !pneumaticsStates.is_port_e_active;
                while (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {}
            }
            port_e_pneumatic.set_value(pneumaticsStates.is_port_e_active);

            // Intake state toggle (X button)
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
                pneumaticsStates.is_match_load = !pneumaticsStates.is_match_load;
                while (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {}
            }
            match_load.set_value(pneumaticsStates.is_match_load);

            // Descore toggle (A button)
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
                pneumaticsStates.is_descore = !pneumaticsStates.is_descore;
                while (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {}
            }
            descore.set_value(pneumaticsStates.is_descore);
        }
    }};
    
    // Main loop - keeps opcontrol() running while tasks handle control logic
    // screen_task from initialize() (in main.cpp) handles all LCD updates
    while (true) {
        pros::delay(20);
    }
}

