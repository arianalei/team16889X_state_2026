#include "test_functions.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "robot-config.hpp"
#include "pros/llemu.hpp"

using namespace lemlib;

/**
 * @brief Quick angular PID & drift test, focused on 180° spins.
 *
 * This test is designed to expose both heading accuracy and XY drift:
 * - Starts at (0, 0, 0)
 * - Turns to 180° and back to 0° multiple times (pure rotations)
 * - After each turn, prints pose (X, Y, Theta) to the LCD
 *
 * Use this when you notice drift after 180° turns. If heading is correct but
 * X/Y move away from (0, 0), adjust tracking wheel offsets / drivetrain config.
 */
void test_angular_pid() {
    // Reset pose - make sure we start at a known state
    chassis.setPose(0, 0, 0);
    pros::delay(1000);  // Give time for pose to settle

    // IMPORTANT: Start by turning to 90 first to ensure movement
    // Use async mode first (like in auton.cpp) then wait
    chassis.turnToHeading(90, 5000, {.maxSpeed = 60, .minSpeed = 20}); // async by default
    pros::delay(3000);  // Wait for movement

    // ===== CYCLE 1 =====
    chassis.turnToHeading(180, 5000, {.maxSpeed = 60, .minSpeed = 20}); // async
    pros::delay(3000);  // Wait for movement

    chassis.turnToHeading(0, 5000, {.maxSpeed = 60, .minSpeed = 20}); // async
    pros::delay(3000);  // Wait for movement

    // ===== CYCLE 2 =====
    chassis.turnToHeading(180, 5000, {.maxSpeed = 60, .minSpeed = 20}); // async
    pros::delay(3000);  // Wait for movement

    chassis.turnToHeading(0, 5000, {.maxSpeed = 60, .minSpeed = 20}); // async
    pros::delay(3000);  // Wait for movement

    // ===== CYCLE 3 =====
    chassis.turnToHeading(180, 5000, {.maxSpeed = 60, .minSpeed = 20}); // async
    pros::delay(3000);  // Wait for movement

    chassis.turnToHeading(0, 5000, {.maxSpeed = 60, .minSpeed = 20}); // async
    pros::delay(3000);  // Wait for movement
}

/**
 * @brief Tests the linear PID controller by commanding the chassis to move forward.
 *
 * This function sets the robot's initial pose to (0, 0, 0), then requests the chassis to move to the point (0, 24)
 * using moveToPoint with a max speed of 40 and min speed of 20. A 500ms delay is added after the movement.
 */
void test_linear_pid() {
    chassis.setPose(0, 0, 0);
    match_load.set_value(true);
    pros::delay(500);

    chassis.moveToPoint(0, 24, 10000, {.maxSpeed = 64,.minSpeed=20}, false);
    pros::delay(1000);
    chassis.moveToPoint(0, 0, 10000, {.forwards=false,.maxSpeed = 64,.minSpeed=20}, false);
    pros::delay(1000);
    chassis.moveToPoint(0, -24, 10000, {.forwards=false,.maxSpeed = 64,.minSpeed=20}, false);
    pros::delay(1000);
    chassis.moveToPoint(0, 24, 10000, {.maxSpeed = 64,.minSpeed=20}, false);
    pros::delay(1000);

    match_load.set_value(false);
}

void calibrate_initial_pose() {
    chassis.setPose(-47.329, -16.795, 105);
    chassis.moveToPoint(0, 0, 10000, {.maxSpeed = 40,.minSpeed=20});
    chassis.turnToHeading(0, 1000);
}

/**
 * @brief Helper function to check if a test should be run
 * @param test The test to check
 * @param testsToRun Vector of tests to run
 * @return true if test should be run (either testsToRun is empty or contains the test)
 */
bool shouldRunTest(MovementTest test, const std::vector<MovementTest>& testsToRun) {
    // If empty vector, run all tests
    if (testsToRun.empty()) {
        return true;
    }
    // Otherwise, check if the test is in the list
    for (const auto& t : testsToRun) {
        if (t == test) {
            return true;
        }
    }
    return false;
}

/**
 * @brief Tests the main movement functions: turnToHeading, turnToPoint, swingToHeading, swingToPoint
 * 
 * This function demonstrates the four main turning functions in LemLib:
 * 1. turnToHeading: Turns to face an absolute heading (angle in degrees) using both sides of drivetrain
 * 2. turnToPoint: Turns to face a specific point (x, y) using both sides of drivetrain
 * 3. swingToHeading: Turns to a heading using only one side of drivetrain (swing turn)
 * 4. swingToPoint: Turns to face a point using only one side of drivetrain (swing turn)
 * 
 * @param testsToRun Vector of MovementTest enum values specifying which tests to run.
 *                   If empty, runs all tests.
 */
void test_instructions(const std::vector<MovementTest>& testsToRun) {
    // Set initial pose at origin facing 0 degrees (right/east)
    chassis.setPose(0, 0, 0);
    pros::delay(500);
    
    // ============================================================================
    // TEST 1: turnToHeading - Turn to face an absolute heading using both wheels
    // ============================================================================
    if (shouldRunTest(MovementTest::TURN_TO_HEADING, testsToRun)) {
        // turnToHeading(theta, timeout, params, async)
        // - theta: Target heading in degrees (0 = east, 90 = north, -90 = south, 180/-180 = west)
        // - Uses BOTH sides of drivetrain (normal turn, robot stays in place)
        
        chassis.turnToHeading(90, 2000, {.maxSpeed = 60, .minSpeed = 20}); // Turn to face north (90°)
        pros::delay(500);
        
        chassis.turnToHeading(180, 2000, {.maxSpeed = 60, .minSpeed = 20}); // Turn to face west (180°)
        pros::delay(500);
        
        chassis.turnToHeading(0, 2000, {.maxSpeed = 60, .minSpeed = 20}); // Turn back to east (0°)
        pros::delay(500);
        
        chassis.turnToHeading(-90, 2000, {.maxSpeed = 60, .minSpeed = 20}); // Turn to face south (-90°)
        pros::delay(500);
        
        chassis.turnToHeading(0, 2000, {.maxSpeed = 60, .minSpeed = 20}); // Return to east
        pros::delay(500);
        
        // Example with custom direction (force clockwise turn)
        chassis.turnToHeading(45, 2000, {.direction = AngularDirection::CW_CLOCKWISE, .maxSpeed = 60, .minSpeed = 20});
        pros::delay(500);
        chassis.turnToHeading(0, 2000, {.maxSpeed = 60, .minSpeed = 20}); // Return to east
        pros::delay(500);
    }
    
    // ============================================================================
    // TEST 2: turnToPoint - Turn to face a specific point using both wheels
    // ============================================================================
    if (shouldRunTest(MovementTest::TURN_TO_POINT, testsToRun)) {
        // turnToPoint(x, y, timeout, params, async)
        // - Turns robot to face the point (x, y) in the field
        // - Uses BOTH sides of drivetrain (normal turn, robot stays in place)
        // - Can specify forwards/backwards (forwards = true means front faces the point)
        
        // Reset pose if previous test ran
        chassis.setPose(0, 0, 0);
        pros::delay(200);
        
        chassis.turnToPoint(24, 24, 2000, {.maxSpeed = 60, .minSpeed = 20}); // Turn to face point (24, 24)
        pros::delay(500);
        
        chassis.turnToPoint(0, 24, 2000, {.maxSpeed = 60, .minSpeed = 20}); // Turn to face point (0, 24) - north
        pros::delay(500);
        
        chassis.turnToPoint(-24, 0, 2000, {.maxSpeed = 60, .minSpeed = 20}); // Turn to face point (-24, 0) - west
        pros::delay(500);
        
        // Example: Turn to face a point with the BACK of the robot (forwards = false)
        chassis.turnToPoint(24, 0, 2000, {.forwards = false, .maxSpeed = 60, .minSpeed = 20});
        pros::delay(500);
        chassis.turnToHeading(0, 2000, {.maxSpeed = 60, .minSpeed = 20}); // Return to east
        pros::delay(500);
    }
    
    // ============================================================================
    // TEST 3: swingToHeading - Turn to a heading using only ONE side (swing turn)
    // ============================================================================
    if (shouldRunTest(MovementTest::SWING_TO_HEADING, testsToRun)) {
        // swingToHeading(theta, lockedSide, timeout, params, async)
        // - theta: Target heading in degrees
        // - lockedSide: Which side to lock (DriveSide::LEFT or DriveSide::RIGHT)
        // - Only ONE side moves, the other is locked (swing turn - robot moves in an arc)
        
        // Reset pose if previous test ran
        chassis.setPose(0, 0, 0);
        pros::delay(200);
        
        // Swing turn with LEFT side locked (RIGHT side moves) - robot will swing to the left
        chassis.swingToHeading(90, DriveSide::LEFT, 3000, {.maxSpeed = 60, .minSpeed = 20});
        pros::delay(500);
        
        // Swing turn with RIGHT side locked (LEFT side moves) - robot will swing to the right
        chassis.swingToHeading(0, DriveSide::RIGHT, 3000, {.maxSpeed = 60, .minSpeed = 20});
        pros::delay(500);
        
        // Swing turn to 180° with LEFT side locked
        chassis.swingToHeading(180, DriveSide::LEFT, 3000, {.maxSpeed = 60, .minSpeed = 20});
        pros::delay(500);
        
        chassis.swingToHeading(0, DriveSide::RIGHT, 3000, {.maxSpeed = 60, .minSpeed = 20}); // Return to east
        pros::delay(500);
    }
    
    // ============================================================================
    // TEST 4: swingToPoint - Turn to face a point using only ONE side (swing turn)
    // ============================================================================
    if (shouldRunTest(MovementTest::SWING_TO_POINT, testsToRun)) {
        // swingToPoint(x, y, lockedSide, timeout, params, async)
        // - Turns robot to face the point (x, y) using a swing turn
        // - lockedSide: Which side to lock (DriveSide::LEFT or DriveSide::RIGHT)
        // - Only ONE side moves, robot moves in an arc towards the point
        
        // Reset pose if previous test ran
        chassis.setPose(0, 0, 0);
        pros::delay(200);
        
        // Swing turn to point (24, 24) with LEFT side locked (robot arcs to the left)
        chassis.swingToPoint(24, 24, DriveSide::LEFT, 3000, {.maxSpeed = 60, .minSpeed = 20});
        pros::delay(500);
        
        // Move back to origin to demonstrate the swing arc movement
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        // Swing turn to point (24, 0) with RIGHT side locked (robot arcs to the right)
        chassis.swingToPoint(24, 0, DriveSide::RIGHT, 3000, {.maxSpeed = 60, .minSpeed = 20});
        pros::delay(500);
        
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        // Example: Swing turn with BACK facing the point (forwards = false)
        chassis.swingToPoint(0, 24, DriveSide::LEFT, 3000, {.forwards = false, .maxSpeed = 60, .minSpeed = 20});
        pros::delay(500);
        
        chassis.setPose(0, 0, 0);
        chassis.turnToHeading(0, 2000, {.maxSpeed = 60, .minSpeed = 20}); // Final reset to east
        pros::delay(500);
    }
}

void test_load_balls() {
    chassis.setPose(24, -48, 90);
    match_load.set_value(true);
    intake.normal();

    chassis.turnToHeading(90, 200, {.maxSpeed = 60,.minSpeed=20}, false);
    // Use moveToPose with fixed heading 90 - reset heading after each movement to prevent drift
    chassis.moveToPose(67, -48, 90, 800, {.maxSpeed = 80,.minSpeed=40}, false);
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 90); // Reset heading to prevent drift
    pros::delay(500);
    chassis.moveToPose(61, -48, 90, 800, {.forwards=false,.maxSpeed = 40,.minSpeed=20}, false);
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 90); // Reset heading to prevent drift
    pros::delay(500);
    chassis.moveToPose(67, -48, 90, 800, {.maxSpeed = 80,.minSpeed=40}, false);
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 90); // Reset heading to prevent drift
    pros::delay(500);
    chassis.moveToPose(61, -48, 90, 800, {.forwards=false,.maxSpeed = 40,.minSpeed=20}, false);
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 90); // Reset heading to prevent drift
    pros::delay(500);
    chassis.moveToPose(67, -48, 90, 800, {.maxSpeed = 80,.minSpeed=40}, false);
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 90); // Reset heading to prevent drift
    pros::delay(500);
    chassis.moveToPose(61, -48, 90, 800, {.forwards=false,.maxSpeed = 40,.minSpeed=20}, false);
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 90); // Reset heading to prevent drift
    pros::delay(500);
    chassis.moveToPose(67, -48, 90, 800, {.maxSpeed = 80,.minSpeed=40}, false);
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 90); // Reset heading to prevent drift
    pros::delay(500);
    chassis.moveToPose(61, -48, 90, 800, {.forwards=false,.maxSpeed = 40,.minSpeed=20}, false);
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 90); // Reset heading to prevent drift
    pros::delay(500);
    chassis.moveToPose(67, -48, 90, 800, {.maxSpeed = 80,.minSpeed=40}, false);
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 90); // Reset heading to prevent drift
    pros::delay(500);
    chassis.moveToPose(61, -48, 90, 800, {.forwards=false,.maxSpeed = 40,.minSpeed=20}, false);
    chassis.setPose(chassis.getPose().x, chassis.getPose().y, 90); // Reset heading to prevent drift
    pros::delay(500);
    chassis.moveToPose(67, -48, 90, 800, {.maxSpeed = 80,.minSpeed=40}, false);
    pros::delay(500);
}

/**
 * @brief Helper function to normalize angle to [-180, 180] range
 */
float normalize_angle(float angle) {
    while (angle > 180) angle -= 360;
    while (angle < -180) angle += 360;
    return angle;
}

/**
 * @brief Helper function to calculate angle error
 */
float angle_error(float target, float actual) {
    float error = normalize_angle(target - actual);
    return error;
}

/**
 * @brief Comprehensive angular motion test to diagnose turning precision issues.
 */
void test_angular_precision(bool test_small_angles, 
                            bool test_medium_angles, 
                            bool test_large_angles,
                            bool test_repeatability,
                            bool test_speeds) {
    // Clear LCD
    pros::lcd::clear();
    pros::lcd::print(0, "Angular Precision Test");
    pros::delay(1000);
    
    // Set initial pose
    chassis.setPose(0, 0, 0);
    pros::delay(500);
    
    // Helper lambda to perform and log a turn
    auto test_turn = [](float target_heading, int timeout, TurnToHeadingParams params, const char* description) {
        pros::lcd::clear();
        pros::lcd::print(0, "%s", description);
        pros::lcd::print(1, "Target: %.1f", target_heading);
        
        float initial_heading = chassis.getPose().theta;
        pros::lcd::print(2, "Start: %.1f", initial_heading);
        
        // Perform synchronous turn
        chassis.turnToHeading(target_heading, timeout, params, false);
        
        // Wait a bit for settling
        pros::delay(300);
        
        // Get final heading
        float final_heading = chassis.getPose().theta;
        float error = angle_error(target_heading, final_heading);
        
        pros::lcd::print(3, "Final: %.1f", final_heading);
        pros::lcd::print(4, "Error: %.2f", error);
        
        pros::delay(2000); // Give time to read
    };
    
    // ============================================================================
    // TEST 1: Small angle turns (15°, 30°)
    // ============================================================================
    if (test_small_angles) {
        pros::lcd::clear();
        pros::lcd::print(0, "=== Small Angles ===");
        pros::delay(1500);
        
        test_turn(15, 2000, {.maxSpeed = 60, .minSpeed = 20}, "Small: 15 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        test_turn(-15, 2000, {.maxSpeed = 60, .minSpeed = 20}, "Small: -15 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        test_turn(30, 2000, {.maxSpeed = 60, .minSpeed = 20}, "Small: 30 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        test_turn(-30, 2000, {.maxSpeed = 60, .minSpeed = 20}, "Small: -30 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
    }
    
    // ============================================================================
    // TEST 2: Medium angle turns (45°, 90°)
    // ============================================================================
    if (test_medium_angles) {
        pros::lcd::clear();
        pros::lcd::print(0, "=== Medium Angles ===");
        pros::delay(1500);
        
        test_turn(45, 2000, {.maxSpeed = 60, .minSpeed = 20}, "Med: 45 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        test_turn(-45, 2000, {.maxSpeed = 60, .minSpeed = 20}, "Med: -45 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        test_turn(90, 2000, {.maxSpeed = 60, .minSpeed = 20}, "Med: 90 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        test_turn(-90, 2000, {.maxSpeed = 60, .minSpeed = 20}, "Med: -90 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
    }
    
    // ============================================================================
    // TEST 3: Large angle turns (180°, 270°)
    // ============================================================================
    if (test_large_angles) {
        pros::lcd::clear();
        pros::lcd::print(0, "=== Large Angles ===");
        pros::delay(1500);
        
        test_turn(180, 3000, {.maxSpeed = 60, .minSpeed = 20}, "Large: 180 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        test_turn(-180, 3000, {.maxSpeed = 60, .minSpeed = 20}, "Large: -180 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        test_turn(135, 3000, {.maxSpeed = 60, .minSpeed = 20}, "Large: 135 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        test_turn(-135, 3000, {.maxSpeed = 60, .minSpeed = 20}, "Large: -135 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
    }
    
    // ============================================================================
    // TEST 4: Repeatability test (same turn multiple times)
    // ============================================================================
    if (test_repeatability) {
        pros::lcd::clear();
        pros::lcd::print(0, "=== Repeatability ===");
        pros::delay(1500);
        
        float target = 90;
        for (int i = 1; i <= 3; i++) {
            char desc[20];
            sprintf(desc, "Repeat %d/3: 90deg", i);
            test_turn(target, 2000, {.maxSpeed = 60, .minSpeed = 20}, desc);
            chassis.setPose(0, 0, 0);
            pros::delay(500);
        }
    }
    
    // ============================================================================
    // TEST 5: Different speed settings
    // ============================================================================
    if (test_speeds) {
        pros::lcd::clear();
        pros::lcd::print(0, "=== Speed Tests ===");
        pros::delay(1500);
        
        test_turn(90, 2000, {.maxSpeed = 40, .minSpeed = 10}, "Slow: 90 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        test_turn(90, 2000, {.maxSpeed = 60, .minSpeed = 20}, "Med: 90 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
        
        test_turn(90, 2000, {.maxSpeed = 80, .minSpeed = 30}, "Fast: 90 deg");
        chassis.setPose(0, 0, 0);
        pros::delay(500);
    }
    
    // ============================================================================
    // TEST 6: Direction forcing (clockwise vs counterclockwise)
    // ============================================================================
    pros::lcd::clear();
    pros::lcd::print(0, "=== Direction Test ===");
    pros::delay(1500);
    
    // Test 45° turn with forced clockwise
    chassis.setPose(0, 0, 0);
    pros::delay(500);
    test_turn(45, 2000, {.direction = AngularDirection::CW_CLOCKWISE, .maxSpeed = 60, .minSpeed = 20}, "45deg CW forced");
    
    chassis.setPose(0, 0, 0);
    pros::delay(500);
    test_turn(45, 2000, {.direction = AngularDirection::CCW_COUNTERCLOCKWISE, .maxSpeed = 60, .minSpeed = 20}, "45deg CCW forced");
    
    // Final summary
    pros::lcd::clear();
    pros::lcd::print(0, "Test Complete!");
    pros::lcd::print(1, "Check errors above");
    pros::lcd::print(2, "Typical: <2 deg");
    pros::lcd::print(3, "Good: <1 deg");
    pros::lcd::print(4, "Excellent: <0.5 deg");
    pros::delay(3000);
}