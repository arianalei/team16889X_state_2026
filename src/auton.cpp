#include "lemlib/chassis/chassis.hpp"
#include "main.h"
#include "pros/abstract_motor.hpp"
#include "robot-config.hpp"
#include "test_functions.hpp"

using namespace lemlib;

void auton_15_start_square_red() {
    // initial pase, aligned with x,y axis
    chassis.setPose(-46, -14, 90);
    match_load.set_value(false);

    // get the first 3 balls
    chassis.turnToHeading(105, 1000, {.maxSpeed = 60,.minSpeed=20});
    intake.normal();
    chassis.moveToPoint(-27.15, -22.20, 2000, {.maxSpeed = 70,.minSpeed=20});
    pros::delay(520);

    // lower the match loader to ensure to get all 3 balls
    match_load.set_value(true);
    chassis.moveToPoint(-19.75, -25.5, 2000, {.maxSpeed = 40,.minSpeed=10});
    pros::delay(300);
    chassis.turnToHeading(230, 1000, {.maxSpeed = 50,.minSpeed=20});
    pros::delay(300);

    // move to the first load zone
    chassis.moveToPoint(-48.00, -48, 5000, {.maxSpeed = 80,.minSpeed=20});
    pros::delay(300);
    chassis.turnToHeading(270, 500);
    pros::delay(100);
    chassis.moveToPose(-72, -48, 270, 2500, {.maxSpeed = 80,.minSpeed=40});
    pros::delay(1300);
    match_load.set_value(false);
    pros::delay(200);
    intake.stop();

    // back off
    chassis.moveToPoint(-52, -48, 2000, {.forwards=false,.maxSpeed = 60,.minSpeed=20});

    // move to the goal and outtake
    chassis.moveToPoint(-26, -48, 2000, {.forwards=false,.maxSpeed = 60,.minSpeed=20});
    pros::delay(500);
    intake.mode2();
    pros::delay(2700);

    // back off
    chassis.moveToPoint(-52, -48, 1000, {.forwards=true,.maxSpeed = 60,.minSpeed=20});
    //pros::delay(200); previously commented out
    intake.stop();

    // push the balls with the descore
    chassis.moveToPose(-35.0, -35, 240, 2000, {.forwards=false,.maxSpeed = 60,.minSpeed=20});
    chassis.turnToHeading(270, 500);
    descore.set_value(false);
    //pros::delay(200); previously commented out
    chassis.moveToPose(-11, -36, 270, 2000, {.forwards=false,.maxSpeed = 80,.minSpeed=40});
    pros::MotorBrake::hold;
}

void auton_15s_match_blue() {
    // initial pase, aligned with x,y axis
    chassis.setPose(48.5, 17.6, 180);

    //get matchlaod
    pros::delay(500);
    chassis.moveToPoint(48.5,-12.8,1000, {.maxSpeed = 70,.minSpeed=20});
    chassis.turnToHeading(90, 500);
    intake.normal();
    match_load.set_value(true);
    chassis.moveToPoint(60.5,-12,1000, {.maxSpeed = 60,.minSpeed=20});
    pros::delay(650);

    //go to goal
    chassis.moveToPoint(29.3,-12,1000, {.forwards=false,.maxSpeed = 60,.minSpeed=20});
    pros::delay(1000);
    intake.mode2();
    pros::delay(1400);
    chassis.moveToPoint(45,-12,1000, {.maxSpeed = 60,.minSpeed=20});
    chassis.turnToHeading(330, 500);
    match_load.set_value(false);

    //get three on floor and score
    intake.normal();
    chassis.moveToPoint(20.5,19,1000, {.maxSpeed = 60,.minSpeed=20},false);
    chassis.turnToHeading(140, 1000,{.maxSpeed = 60,.minSpeed=20}, false);
    chassis.moveToPoint(12,25.2,1000, {.forwards=false,.maxSpeed = 60,.minSpeed=20},false);
    pneumaticsStates.is_port_f_active = true;
    port_f_pneumatic.set_value(true);
    intake.mode1();

    // // get the first 3 balls
    // chassis.turnToHeading(75, 1000, {.maxSpeed = 60,.minSpeed=20});
    // intake.normal();
    // chassis.moveToPoint(-27.15, 22.20, 2000, {.maxSpeed = 60,.minSpeed=20});
    // pros::delay(500);

    // // lower the match loader to ensure to get all 3 balls
    // match_load.set_value(true);
    // chassis.moveToPoint(-20.25, 23.5, 2000, {.maxSpeed = 20,.minSpeed=10});
    // pros::delay(100);
    // chassis.moveToPoint(-22.5, 22.5, 200, {.maxSpeed = 60,.minSpeed=40});
    // chassis.turnToHeading(50, 800, {.maxSpeed = 50,.minSpeed=20});
    // pros::delay(300);
    // match_load.set_value(false);

    // // move to the first load zone
    // chassis.moveToPoint(-48.00, 48, 5000, {.maxSpeed = 40,.minSpeed=20});
    // pros::delay(300);
    // match_load.set_value(true);
    // chassis.turnToHeading(-90, 500);
    // pros::delay(100);
    // chassis.moveToPose(-70.5, 48, -90, 2500, {.maxSpeed = 80,.minSpeed=40});
    // pros::delay(1430);
    // match_load.set_value(false);
    // intake.stop();

    // // back off
    // chassis.moveToPoint(-52, 48, 2000, {.forwards=false,.maxSpeed = 40,.minSpeed=20});

    // // move to the goal and outtake
    // chassis.moveToPoint(-26, 48, 2000, {.forwards=false,.maxSpeed = 40,.minSpeed=20});
    // pros::delay(500);
    // intake.mode2();
    // pros::delay(2700);

    // // back off
    // chassis.moveToPoint(-52, 48, 1000, {.forwards=true,.maxSpeed = 60,.minSpeed=20});
    // pros::delay(200);
    // intake.stop();

    // // push the balls with the descore
    // chassis.moveToPose(-37.0, 58.5, -120, 2000, {.forwards=false,.maxSpeed = 40,.minSpeed=20});
    // chassis.turnToHeading(-90, 500);
    // descore.set_value(false);
    // pros::delay(200);
    // chassis.moveToPose(-10.5, 58.5, -90, 2000, {.forwards=false,.maxSpeed = 80,.minSpeed=40});
}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */

 constexpr float GOAL_BOTTOM_Y = 46; // y coordinate aligned with the goal (bottom side)
 constexpr float BACKLINE_BOTTOM_Y = 62; // y coordinate of the line behind the high goals (bottom side)
 constexpr float GOAL_TOP_Y = 47; // y coordinate aligned with the goal (top side)
 constexpr float BACKLINE_TOP_Y = 63; // y coordinate of the line behind the high goals (top side)

 // Enum for coordinate axes
 enum class AXIS {
     X,
     Y,
     THETA
 };

 inline void reset_pose(AXIS axis, float value) {
     // Get current pose
     Pose currentPose = chassis.getPose();
     
     // Update the specified coordinate
     switch (axis) {
         case AXIS::X:
             chassis.setPose(value, currentPose.y, currentPose.theta);
             break;
         case AXIS::Y:
             chassis.setPose(currentPose.x, value, currentPose.theta);
             break;
         case AXIS::THETA:
             chassis.setPose(currentPose.x, currentPose.y, value);
             break;
     }
 }

 /**
  * @brief Loads balls by performing repeated back-and-forth motions between a loader position and an offset position.
  *
  * The robot will first move to the specified loader coordinates, then perform several cycles
  * of moving between the loader position and a position offset in the X direction. This is intended
  * to load balls into the intake by agitation. Delays are inserted after each movement to allow
  * for mechanical settling or intake operation.
  *
  * @param loader_x       X coordinate of the loader position.
  * @param loader_y       Y coordinate of the loader position.
  * @param offset_x       Offset to apply in the X direction when moving away from the loader position (positive value means farther from loader).
  * @param initial_timeout Timeout (ms) for the initial movement to the loader position.
  * @param cycle_timeout   Timeout (ms) for each subsequent back-and-forth movement.
  * @param delay_ms        Delay (ms) to wait after each movement.
  * @param cycles          Number of complete back-and-forth cycles to perform.
  */
 inline void load_balls(float loader_x, float loader_y, float offset_x, 
                       int initial_timeout, int cycle_timeout, int delay_ms, int cycles) {
     // Move to loader position initially
     chassis.moveToPoint(loader_x, loader_y, initial_timeout, {.forwards=true}, false);
     pros::delay(delay_ms-100);
     
     // Perform back-and-forth cycles
     for (int i = 0; i < (cycles-2); i++) {
         // Move backward to offset position
         chassis.moveToPoint(loader_x + offset_x, loader_y, cycle_timeout, {.forwards=false}, false);
         pros::delay(delay_ms-100);
         
         // Move forward back to loader position
         chassis.moveToPoint(loader_x, loader_y, cycle_timeout, {.forwards=true}, false);
         pros::delay(delay_ms);
     }
 }

 void skills_auton(){
    // initial pase, aligned with x,y axis
    chassis.setPose(-49, -19, 180);
    descore.set_value(true);

    // move to the first load zone and take the balls
    match_load.set_value(true);
    chassis.turnToHeading(160, 500);
    chassis.moveToPoint(-43, -GOAL_BOTTOM_Y, 1000, {.maxSpeed = 60,.minSpeed=40}, false);
    chassis.turnToHeading(270, 1000, {});
    intake.normal();
    pros::delay(500);
    match_load.set_value(false);
    chassis.moveToPoint(-80.5, -GOAL_BOTTOM_Y-2, 1500, {.maxSpeed=70,.minSpeed=40});
    pros::delay(1800);

    // back off and move to the goal on the other side
    chassis.moveToPoint(-49, -GOAL_BOTTOM_Y, 800, {.forwards=false,.maxSpeed = 60,.minSpeed=20});
    chassis.swingToHeading(180, DriveSide::LEFT, 600, {.maxSpeed = 60,.minSpeed=20}, false);
    chassis.swingToHeading(115, DriveSide::LEFT, 600, {.direction = AngularDirection::CCW_COUNTERCLOCKWISE,.maxSpeed = 60,.minSpeed=20}, false);
    chassis.moveToPoint(-28, -BACKLINE_BOTTOM_Y, 500, {.maxSpeed = 60,.minSpeed=20}, false);
    chassis.turnToHeading(90, 400);
    chassis.moveToPoint(38, -BACKLINE_BOTTOM_Y+1, 4000, {.maxSpeed = 80,.minSpeed=40}, false);

    // turn to the goal and shoot the balls
    chassis.turnToHeading(0, 800, {.maxSpeed = 60,.minSpeed=20}, false); // Synchronous turn - wait for completion
    chassis.moveToPoint(38, -GOAL_BOTTOM_Y-3, 600, {.maxSpeed = 60,.minSpeed=20});
    pros::delay(500);
    chassis.turnToHeading(90, 600, {.maxSpeed = 60,.minSpeed=20}, false); // Synchronous turn - wait for completion
    chassis.moveToPoint(24, -GOAL_BOTTOM_Y-3,800, {.forwards=false,.maxSpeed = 40,.minSpeed=20}, false);
    //reset_pose(AXIS::X, 24);
    //reset_pose(AXIS::Y, -GOAL_BOTTOM_Y-1);
    // reset_pose(AXIS::THETA, 90);
    intake.mode2();
    pros::delay(2700);
    intake.stop();

    // move to the second load zone and load the balls
    chassis.moveToPoint(38, -GOAL_BOTTOM_Y-3, 1000, {.maxSpeed = 40,.minSpeed=20});
    match_load.set_value(true); 
    intake.normal();
    pros::delay(500);
    //chassis.moveToPoint(68, -GOAL_BOTTOM_Y-2, 800, {.maxSpeed = 80,.minSpeed=40}, false);
    //pros::delay(3500); originally active, along with prevous line
    chassis.moveToPoint(68, -GOAL_BOTTOM_Y-3, 1800,{.maxSpeed=80,.minSpeed=40});
    pros::delay(1800);
    match_load.set_value(false);

    // shoot the balls to the goal and 
    chassis.moveToPoint(24, -GOAL_BOTTOM_Y-3, 1000, {.forwards=false,.maxSpeed = 60,.minSpeed=40}, false);
    pros::delay(200);
    intake.mode2();
    pros::delay(2700);
    chassis.moveToPoint(41, -GOAL_BOTTOM_Y-3, 800, {.maxSpeed = 40,.minSpeed=20});
    intake.stop();
    pros::delay(400);
    chassis.turnToHeading(0, 800, {}, false);  // Increased timeout for reliability

    // ============================ second half of the field ============================

    // move to the second half of the field
    chassis.moveToPoint(38, GOAL_TOP_Y+4, 3000, {.maxSpeed = 60,.minSpeed=40});
    match_load.set_value(true);
    pros::delay(1300);
    chassis.turnToHeading(90, 1000);
    intake.normal();
    pros::delay(1000);
    //chassis.moveToPoint(68, GOAL_TOP_Y+3, 1000, {.maxSpeed = 80,.minSpeed=60}, false);
    pros::delay(500);//3000
    load_balls(68, GOAL_TOP_Y+4, -6, 1000, 500, 500, 5);//originally commented out
    match_load.set_value(false);
 
    // back off and move to the goal on the other side
    chassis.moveToPoint(46, GOAL_TOP_Y+4, 1000, {.forwards=false,.maxSpeed = 60,.minSpeed=20});
    intake.stop();
    chassis.swingToHeading(180, DriveSide::RIGHT, 600, {.direction = AngularDirection::CW_CLOCKWISE,.maxSpeed = 60,.minSpeed=20});
    chassis.swingToHeading(215, DriveSide::RIGHT, 600, {.direction = AngularDirection::CW_CLOCKWISE,.maxSpeed = 60,.minSpeed=20});
    chassis.moveToPoint(28, 35, 500, {.maxSpeed = 60,.minSpeed=20}, false);
    chassis.turnToHeading(270, 400);
    chassis.moveToPoint(-45, 35, 4000, {.forwards=true,.maxSpeed = 80,.minSpeed=60}, false);
    
    // turn to the goal and shoot the balls
    chassis.turnToHeading(0, 800, {.maxSpeed = 60,.minSpeed=20}, false); // Synchronous turn - wait for completion
    chassis.moveToPoint(-45, 75, 800, {.maxSpeed = 60,.minSpeed=20}, false);
    pros::delay(400);
    reset_pose(AXIS::Y, 62);
    chassis.moveToPoint(-45, GOAL_TOP_Y+4, 800, {.forwards=false,.maxSpeed = 60,.minSpeed=20}, false);
    chassis.turnToHeading(270, 600, {.maxSpeed = 60,.minSpeed=20}, false); // Synchronous turn - wait for completion
    chassis.moveToPoint(-22, GOAL_TOP_Y+4, 800, {.forwards=false,.maxSpeed = 60,.minSpeed=20}, false);
    reset_pose(AXIS::X, -24);
    reset_pose(AXIS::Y, GOAL_TOP_Y+3);
    intake.mode2();
    pros::delay(2700);
    intake.stop();

    // load from the forth load zone and move to the goal
    chassis.moveToPoint(-45, GOAL_TOP_Y+3, 1000, {.maxSpeed = 40,.minSpeed=20});
    match_load.set_value(true);
    intake.normal();
    pros::delay(500);
    //chassis.moveToPoint(-68, GOAL_TOP_Y+3, 1000, {.maxSpeed = 80,.minSpeed=60}, false);
    //pros::delay(3500);
    load_balls(-68, GOAL_BOTTOM_Y+3, 6, 1000, 500, 500, 3);
    pros::delay(300);
    match_load.set_value(false);

    // shoot the balls to the goal and 
    chassis.moveToPoint(-24, GOAL_TOP_Y+3, 1000, {.forwards=false,.maxSpeed = 60,.minSpeed=40}, false);
    intake.stop();
    pros::delay(200);
    intake.mode2();
    pros::delay(2700);
    chassis.moveToPoint(-41, GOAL_TOP_Y+3, 800, {.maxSpeed = 40,.minSpeed=20});
    intake.stop();
    pros::delay(400);
    chassis.turnToHeading(215, 600, {}, false); // Synchronous turn - wait for completion

    // for DEBUGGING only
    // chassis.setPose(-24, GOAL_TOP_Y+3, 270);
    // chassis.moveToPoint(-41, GOAL_TOP_Y+3, 800, {.maxSpeed = 40,.minSpeed=20});
    // chassis.turnToHeading(230, 600, {}, false); // Synchronous turn - wait for completion

    // do the final parking
    chassis.moveToPose(-61.5, 32.5, 230, 800, {.maxSpeed = 60,.minSpeed=40}, false);
    intake.normal();
    chassis.moveToPose(-61.5, -20, 180, 2000, {.maxSpeed = 100,.minSpeed=80});
    pros::delay(200);
    match_load.set_value(true);
}

void awp_auton(){
    chassis.setPose(46.582, 7.758, 180);
    intake.normal();

    //move to get alliance preload
    chassis.moveToPoint(46, 0.23, 1000, {.maxSpeed = 60,.minSpeed=20}, false);
    //move to matchloader
    chassis.moveToPoint(47,45,2000, {.forwards=false,.maxSpeed = 80,.minSpeed=40}, false);
    match_load.set_value(true);
    chassis.turnToHeading(90, 600, {.maxSpeed = 60,.minSpeed=20});
    chassis.moveToPoint(65,52,1000, {.maxSpeed = 60,.minSpeed=40}, false);
    //move to long goal
    chassis.moveToPoint(25,52,1000, {.forwards=false,.maxSpeed = 80,.minSpeed=30}, false);
    intake.mode2();
    pros::delay(2000);
    intake.stop();
    match_load.set_value(false);

    //get 3 on the floor and score low
    chassis.moveToPoint(47,52,1000, {.maxSpeed = 70,.minSpeed=20},false);
    chassis.turnToHeading(222, 600, {.maxSpeed = 70,.minSpeed=20},false);
    intake.normal();
    //chassis.moveToPoint(18.4,15.4,1000, {.maxSpeed = 60,.minSpeed=20},false);
    chassis.moveToPoint(10.5,13,1000, {.maxSpeed = 60,.minSpeed=20},false);//13.5
    pros::delay(700);
    intake.outtake();
    pros::delay(1000);
    intake.stop();
    
    //get 3 on the floor and score middle
    chassis.moveToPoint(17,17,1000, {.forwards=false,.maxSpeed = 70,.minSpeed=20});
    chassis.turnToHeading(180, 600, {.maxSpeed = 70,.minSpeed=20}, false);
    intake.normal();
    chassis.moveToPoint(20,-22,1000, {.maxSpeed = 70,.minSpeed=20});//21.5
    pros::delay(800);
    match_load.set_value(true);
    chassis.turnToHeading(135,600,{.maxSpeed = 70,.minSpeed=20}, false);
    chassis.moveToPoint(12,-12,1000, {.forwards=false,.maxSpeed = 70,.minSpeed=20}, false);

    pneumaticsStates.is_port_f_active = true;
    port_f_pneumatic.set_value(true);
    intake.mode1();

    //working code stops here
    

}

void skill_auton58(){
    // initial pase, aligned with x,y axis
    chassis.setPose(-49, -19, 180);
    descore.set_value(true);

    // move to the first load zone and take the balls
    match_load.set_value(true);
    chassis.turnToHeading(160, 500);
    chassis.moveToPoint(-43, -GOAL_BOTTOM_Y, 1000, {.maxSpeed = 60,.minSpeed=40}, false);
    chassis.turnToHeading(270, 1000, {});
    intake.normal();
    pros::delay(500);
    chassis.moveToPoint(-80.5, -GOAL_BOTTOM_Y-2, 1500, {.maxSpeed=70,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(-59,-GOAL_BOTTOM_Y-2,1000, {.maxSpeed = 60,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(-80.5, -GOAL_BOTTOM_Y-2, 1500, {.maxSpeed=70,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(-59,-GOAL_BOTTOM_Y-2,1000, {.maxSpeed = 60,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(-80.5, -GOAL_BOTTOM_Y-2, 1500, {.maxSpeed=70,.minSpeed=40});
    pros::delay(2000);
    match_load.set_value(false);
    pros::delay(500);

    //back off and score
    chassis.moveToPoint(-35, -GOAL_BOTTOM_Y-2, 800, {.forwards=false,.maxSpeed = 60,.minSpeed=20},false);
    intake.mode2();
    pros::delay(2700);
    chassis.moveToPoint(-37,-GOAL_BOTTOM_Y-2,1000, {.maxSpeed = 60,.minSpeed=40});
    chassis.moveToPoint(-30,-GOAL_BOTTOM_Y-2,1000, {.forwards=false,.maxSpeed = 70,.minSpeed=40});

    //move to second matchloader
    chassis.moveToPoint(-41, -GOAL_TOP_Y+3, 800, {.maxSpeed = 40,.minSpeed=20});
    intake.normal();
    pros::delay(500);
    chassis.turnToHeading(0,500);
    pros::delay(500);
    chassis.moveToPoint(-41, GOAL_TOP_Y, 3000, {.maxSpeed = 60,.minSpeed=40});
    pros::delay(500);

    chassis.turnToHeading(270,500);
    pros::delay(500);
    match_load.set_value(true);
    chassis.moveToPoint(-80.5, GOAL_TOP_Y+3, 3000, {.maxSpeed = 60,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(-59,GOAL_TOP_Y+3,1000, {.maxSpeed = 60,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(-80.5, GOAL_TOP_Y+3, 1500, {.maxSpeed=70,.minSpeed=40});
    pros::delay(2000);
    match_load.set_value(false);
    pros::delay(500);

    //back off and score
    chassis.moveToPoint(-33, GOAL_TOP_Y+3, 800, {.forwards=false,.maxSpeed = 60,.minSpeed=20},false);
    intake.mode2();
    pros::delay(2700);
    chassis.moveToPoint(-37,GOAL_TOP_Y+3,1000, {.maxSpeed = 60,.minSpeed=40});
    chassis.moveToPoint(-30,GOAL_TOP_Y+3,1000, {.forwards=false,.maxSpeed = 70,.minSpeed=40});
    pros::delay(500);

    //park
    chassis.moveToPose(-61.5, 32.5, 230, 800, {.maxSpeed = 60,.minSpeed=40}, false);
    intake.normal();
    chassis.moveToPose(-61.5, -5, 180, 2000, {.maxSpeed = 100,.minSpeed=80});
    pros::delay(200);
    match_load.set_value(true);
}

void skill_auton58_2(){
    // initial pase, aligned with x,y axis
    chassis.setPose(-49, -19, 180);
    descore.set_value(true);

    // move to the first load zone and take the balls
    match_load.set_value(true);
    chassis.turnToHeading(160, 500);
    chassis.moveToPoint(-43, -GOAL_BOTTOM_Y, 1000, {.maxSpeed = 60,.minSpeed=40}, false);
    chassis.turnToHeading(270, 1000, {});
    intake.normal();
    pros::delay(500);
    chassis.moveToPoint(-80.5, -GOAL_BOTTOM_Y-2, 1500, {.maxSpeed=70,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(-59,-GOAL_BOTTOM_Y-2,1000, {.maxSpeed = 60,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(-80.5, -GOAL_BOTTOM_Y-2, 1500, {.maxSpeed=70,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(-59,-GOAL_BOTTOM_Y-2,1000, {.maxSpeed = 60,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(-80.5, -GOAL_BOTTOM_Y-2, 1500, {.maxSpeed=70,.minSpeed=40});
    pros::delay(2000);
    match_load.set_value(false);
    pros::delay(500);

    // back off and move to the goal on the other side
    chassis.moveToPoint(-49, -GOAL_BOTTOM_Y, 800, {.forwards=false,.maxSpeed = 60,.minSpeed=20});
    chassis.swingToHeading(180, DriveSide::LEFT, 600, {.maxSpeed = 60,.minSpeed=20}, false);
    chassis.swingToHeading(115, DriveSide::LEFT, 600, {.direction = AngularDirection::CCW_COUNTERCLOCKWISE,.maxSpeed = 60,.minSpeed=20}, false);
    chassis.moveToPoint(-28, -BACKLINE_BOTTOM_Y, 500, {.maxSpeed = 60,.minSpeed=20}, false);
    chassis.turnToHeading(90, 400);
    chassis.moveToPoint(38, -BACKLINE_BOTTOM_Y+1, 4000, {.maxSpeed = 80,.minSpeed=40}, false);

    // turn to the goal and shoot the balls
    chassis.turnToHeading(0, 800, {.maxSpeed = 60,.minSpeed=20}, false); // Synchronous turn - wait for completion
    chassis.moveToPoint(38, -GOAL_BOTTOM_Y-3, 600, {.maxSpeed = 60,.minSpeed=20});
    pros::delay(500);
    chassis.turnToHeading(90, 600, {.maxSpeed = 60,.minSpeed=20}, false); // Synchronous turn - wait for completion
    chassis.moveToPoint(24, -GOAL_BOTTOM_Y-3,800, {.forwards=false,.maxSpeed = 40,.minSpeed=20}, false);
    //reset_pose(AXIS::X, 24);
    //reset_pose(AXIS::Y, -GOAL_BOTTOM_Y-1);
    // reset_pose(AXIS::THETA, 90);
    intake.mode2();
    pros::delay(2700);
    intake.stop();

    // move to the second load zone and load the balls
    chassis.moveToPoint(38, -GOAL_BOTTOM_Y-3, 1000, {.maxSpeed = 40,.minSpeed=20});
    match_load.set_value(true); 
     intake.normal();
    pros::delay(500);
    chassis.moveToPoint(80.5, -GOAL_BOTTOM_Y-3, 1500, {.maxSpeed=70,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(59,-GOAL_BOTTOM_Y-3,1000, {.maxSpeed = 60,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(80.5, -GOAL_BOTTOM_Y-3, 1500, {.maxSpeed=70,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(59,-GOAL_BOTTOM_Y-3,1000, {.maxSpeed = 60,.minSpeed=40});
    pros::delay(500);
    chassis.moveToPoint(80.5, -GOAL_BOTTOM_Y-3, 1500, {.maxSpeed=70,.minSpeed=40});
    pros::delay(2000);
    match_load.set_value(false);

    // shoot the balls to the goal and 
    chassis.moveToPoint(24, -GOAL_BOTTOM_Y-3, 1000, {.forwards=false,.maxSpeed = 60,.minSpeed=40}, false);
    pros::delay(200);
    intake.mode2();
    pros::delay(2700);
    chassis.moveToPoint(41, -GOAL_BOTTOM_Y-3, 800, {.maxSpeed = 40,.minSpeed=20});
    intake.stop();
    pros::delay(400);
    chassis.turnToHeading(0, 800, {}, false);

    //move to position
    chassis.moveToPoint(41, -32.5, 1000, {.maxSpeed = 40,.minSpeed=20});
    chassis.turnToHeading(270, 500);
    pros::delay(500);
    chassis.moveToPoint(-41, -32.5, 1000, {.maxSpeed = 40,.minSpeed=20});

    //park
    chassis.moveToPose(-61.5, -32.5, -230, 800, {.maxSpeed = 60,.minSpeed=40}, false);
    intake.normal();
    chassis.moveToPose(-61.5, 2, 0, 2000, {.maxSpeed = 100,.minSpeed=80});
    pros::delay(200);
    match_load.set_value(true);
}

void autonomous() {
    //auton_15_start_square_red();
    //auton_15s_match_blue();
    skill_auton58();
    //skill_auton58_2();
    //skills_auton();
    //awp_auton();
    //test_angular_pid();
    //test_linear_pid();
    //test_instructions({MovementTest::TURN_TO_HEADING});
    //test_load_balls();
}