#include "robot-config.h"
using namespace vex;
brain Brain;
controller Controller1(primary);
competition Competition;

// Change the motor direction setting here if needed.
motor LeftFront(LEFT_FRONT_PORT, ratio18_1, true);
motor LeftMiddle(LEFT_MIDDLE_PORT, ratio18_1, true);
motor LeftBack(LEFT_BACK_PORT, ratio18_1, true);

// Reverse the right-side motors so positive commands drive both sides forward.
motor RightFront(RIGHT_FRONT_PORT, ratio18_1, false);
motor RightMiddle(RIGHT_MIDDLE_PORT, ratio18_1, false);
motor RightBack(RIGHT_BACK_PORT, ratio18_1, false);

motor_group LeftDrive(LeftFront, LeftMiddle, LeftBack);
motor_group RightDrive(RightFront, RightMiddle, RightBack);

// Construct the inertial sensor on the configured Smart Port. It reports heading
// and rotation and must be calibrated before its readings are used for control.
inertial Inertial(INERTIAL_PORT);