#pragma once

#include <vector>
#include <string>

/**
 * @file test_functions.hpp
 * @brief Header file for test and calibration functions
 * 
 * Contains function declarations for testing and calibrating the robot's movement systems.
 */

/**
 * @brief Enum class for identifying different movement tests
 */
enum class MovementTest {
    TURN_TO_HEADING,    /** Test turnToHeading function */
    TURN_TO_POINT,      /** Test turnToPoint function */
    SWING_TO_HEADING,   /** Test swingToHeading function */
    SWING_TO_POINT      /** Test swingToPoint function */
};

/**
 * @brief Tests the angular PID controller by commanding the chassis to turn to several headings in sequence.
 *
 * This function sets the robot's initial pose to (0, 0, 0), then requests the chassis to turn to 90°, 0°, -90°, and 180°, 
 * each with a max speed of 60 and min speed of 20. There is a 500ms delay between each turn to allow the robot 
 * to complete each movement before starting the next.
 */
void test_angular_pid();

/**
 * @brief Tests the linear PID controller by commanding the chassis to move forward.
 *
 * This function sets the robot's initial pose to (0, 0, 0), then requests the chassis to move to the point (0, 24)
 * using moveToPoint with a max speed of 40 and min speed of 20. A 500ms delay is added after the movement.
 */
void test_linear_pid();

/**
 * @brief Calibrates the initial pose by moving to origin and aligning heading.
 *
 * Sets the robot's pose to a known starting position, then moves to (0, 0) and turns to heading 0.
 */
void calibrate_initial_pose();

/**
 * @brief Tests the main movement functions: turnToHeading, turnToPoint, swingToHeading, swingToPoint
 * 
 * This function demonstrates the four main turning functions in LemLib:
 * 1. turnToHeading: Turns to face an absolute heading (angle in degrees) using both sides of drivetrain
 * 2. turnToPoint: Turns to face a specific point (x, y) using both sides of drivetrain
 * 3. swingToHeading: Turns to a heading using only one side of drivetrain (swing turn)
 * 4. swingToPoint: Turns to face a point using only one side of drivetrain (swing turn)
 */
void test_instructions();

/**
 * @brief Tests the load balls function by moving the robot back and forth between a loader position and an offset position.
 * This function tests the load balls function by moving the robot back and forth between a loader position and an offset position.
 */
void test_load_balls();

/**
 * @brief Comprehensive angular motion test to diagnose turning precision issues.
 * 
 * This function performs a series of angular motion tests to help identify precision problems:
 * - Tests various turn angles (small: 15°, medium: 45°, large: 90°, 180°)
 * - Tests both clockwise and counterclockwise directions
 * - Tests with different speed settings
 * - Uses synchronous calls to ensure completion
 * - Prints actual vs expected heading after each turn
 * - Tests repeatability (same turn multiple times)
 * 
 * The test results are printed to the LCD screen showing:
 * - Target heading
 * - Actual heading after turn
 * - Error (difference between target and actual)
 * 
 * @param test_small_angles If true, tests small angle turns (15°, 30°)
 * @param test_medium_angles If true, tests medium angle turns (45°, 90°)
 * @param test_large_angles If true, tests large angle turns (180°, 270°)
 * @param test_repeatability If true, performs repeatability test (same turn 3 times)
 * @param test_speeds If true, tests different speed settings
 */
void test_angular_precision(bool test_small_angles = true, 
                            bool test_medium_angles = true, 
                            bool test_large_angles = true,
                            bool test_repeatability = true,
                            bool test_speeds = true);