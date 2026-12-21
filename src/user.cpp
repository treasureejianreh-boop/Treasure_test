/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       user.cpp                                                */
/*    Author:       Treasure                                                     */
/*    Description:  V5 project                                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/
// vex.h provides the VEX V5 classes, types, and functions used by this program.
#include "vex.h"

// robot-config.h declares the controller and drivetrain objects created in
// src/robot-config.cpp, allowing this file to use Controller1 and both motors.
#include "robot-config.h"

// Import vex names such as Controller1, directionType, velocityUnits, percent,
// and wait into this file so they do not need to be written as vex:: names.
using namespace vex;

// Keep constants and helper functions private to this source file. This prevents
// other source files from accidentally defining or using the same names.
namespace {

// Controller stick values are noisy near their resting position. Ignore small
// offsets of this size so the robot does not drift or creep when the stick is
// centered. VEX stick positions are measured on a scale from -100 to 100.
constexpr int STICK_DEADZONE = 5;

// Convert stick input to zero when it is inside the deadzone. Inputs outside
// the deadzone are returned unchanged so all larger stick movements are preserved.
int applyDeadzone(int value) {
  // The limits are exclusive: values of exactly -5 or 5 are retained, while
  // only values strictly between -5 and 5 are replaced with zero.
  if (value > -STICK_DEADZONE && value < STICK_DEADZONE) {
    return 0;
  }

  // Returning the original value leaves normal controller input intact.
  return value;
}

// Limit a calculated drivetrain speed to the valid motor percentage range.
// VEX motor commands accept values from -100 percent (full reverse) through
// 100 percent (full forward), so computed values outside that range must be clipped.
int clampMotorPercent(int value) {
  // If forward or mixed arcade calculations exceed full forward, cap the command.
  if (value > 100) {
    return 100;
  }

  // If reverse or mixed arcade calculations exceed full reverse, cap the command.
  if (value < -100) {
    return -100;
  }

  // Valid values can be sent directly to the motor without any adjustment.
  return value;
}
}  // namespace

// This function runs continuously during the competition's driver-control period.
// It reads the paired controller sticks, translates their inputs into left and
// right motor speeds, sends those speeds to the drivetrain, and repeats.
void usercontrol() {
  LeftFront.setStopping(brakeType::coast);
  LeftMiddle.setStopping(brakeType::coast);
  LeftBack.setStopping(brakeType::coast);

  // A user-control loop must run until the competition period ends or the robot
  // is disabled. The VEX framework calls this function and terminates execution
  // as appropriate, so an intentional infinite loop is needed here.
  while (true) {
    // Split-arcade control uses Axis3 for forward/reverse motion and Axis1 for
    // left/right turning. Both readings are filtered by the deadzone helper.
    const int forward = applyDeadzone(Controller1.Axis3.position(percent));
    const int turn = applyDeadzone(Controller1.Axis1.position(percent));

    // In split arcade, forward and turn are combined to calculate each side.
    // Adding turn to forward increases the left side and subtracting turn from
    // forward decreases the right side, producing a right turn. clamping ensures
    // that each final command remains within the legal motor percentage range.
    const int leftSpeed = clampMotorPercent(forward + turn);
    const int rightSpeed = clampMotorPercent(forward - turn);

    // Send the calculated left-side speed to the left drivetrain motor or motor group.
    // fwd is used as the base direction, and leftSpeed supplies the signed magnitude;
    // negative values are how vex::motor::spin performs reverse motion.
    LeftDrive.spin(directionType::fwd, leftSpeed, velocityUnits::pct);

    // Send the calculated right-side speed to the right drivetrain motor or motor group
    // using the same forward-direction and percentage conventions as the left side.
    RightDrive.spin(directionType::fwd, rightSpeed, velocityUnits::pct);

    // Yield for 20 milliseconds before reading and applying controller input again.
    // This limits CPU activity and gives the VEX system time to process motor commands.
    wait(20, msec);
  }
}

// This is the program entry point for the V5 robot application.
int main() {
  // Register usercontrol as the callback for the competition's driver-control
  // phase. The Competition framework will invoke this callback at the correct time.
  Competition.drivercontrol(usercontrol);

  // Keep the main program alive after the callback has been registered. During
  // disabled and other competition states, no user-control loop is running, but
  // this wait loop prevents the application from exiting and allows the framework
  // to continue managing competition state changes.
  while (true) {
    wait(100, msec);
  }
}

