#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include "vex.h"

using namespace vex;

// Change these ports to match the robot's wiring.
constexpr int LEFT_FRONT_PORT = 4;
constexpr int LEFT_MIDDLE_PORT = 5;
constexpr int LEFT_BACK_PORT = 6;
constexpr int RIGHT_FRONT_PORT = 1;
constexpr int RIGHT_MIDDLE_PORT = 2;
constexpr int RIGHT_BACK_PORT = 3;
// The inertial sensor is connected to an unused Smart Port and remains available
// to both driver control and autonomous routines through this shared declaration.
constexpr int INERTIAL_PORT = 9;

extern brain Brain;
extern controller Controller1;
extern competition Competition;

extern motor LeftFront;
extern motor LeftMiddle;
extern motor LeftBack;
extern motor RightFront;
extern motor RightMiddle;
extern motor RightBack;

extern motor_group LeftDrive;
extern motor_group RightDrive;

extern inertial Inertial;

#endif