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

// While driving straight, this value controls how strongly the inertial sensor
// resists drifting away from the selected heading. The correction is intentionally
// proportional and modest so it cannot make normal controller input feel jerky.
constexpr double HEADING_CORRECTION_KP = 0.35;

// Limit the correction so a temporary sensor or heading error cannot create a
// sudden full-power left/right difference in the drivetrain.
constexpr int MAX_HEADING_CORRECTION = 12;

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


double normalizeHeadingError(double error) {
  while (error > 180.0) {
    error -= 360.0;
  }
  while (error < -180.0) {
    error += 360.0;
  }
  return error;
}

// Clamp a floating-point heading correction to the same small range used by the
// drivetrain's stability limit, while preserving its direction.
double clampHeadingCorrection(double value) {
  if (value > MAX_HEADING_CORRECTION) {
    return MAX_HEADING_CORRECTION;
  }
  if (value < -MAX_HEADING_CORRECTION) {
    return -MAX_HEADING_CORRECTION;
  }
  return value;
}
}  // namespace

// This function runs continuously during the competition's driver-control period.
// It reads the paired controller sticks, translates their inputs into left and
// right motor speeds, sends those speeds to the drivetrain, and repeats.
void usercontrol() {
  // Calibrating the inertial sensor makes it collect a stable baseline for
  // acceleration and rotation measurements. The robot must remain still while
  // isCalibrating() returns true.
  Inertial.calibrate();
  while (Inertial.isCalibrating()) {
    wait(20, msec);
  }

  // Use zero degrees as the driver-control starting heading. resetHeading also
  // sets the related heading/rotation state to a known baseline for this phase.
  Inertial.resetHeading();

  // This variable retains the heading to preserve only when the driver is moving
  // forward or backward without manual steering input.
  double straightHeading = 0.0;

  // This flag prevents a stale heading from being reused when the driver first
  // stops steering and starts moving straight again.
  bool straightHeadingLocked = false;

  // A user-control loop must run until the competition period ends or the robot
  // is disabled. The VEX framework calls this function and terminates execution
  // as appropriate, so an intentional infinite loop is needed here.
  while (true) {
    // Split-arcade control uses Axis3 for forward/reverse motion and Axis1 for
    // left/right turning. Both readings are filtered by the deadzone helper.
    const int forward = applyDeadzone(Controller1.Axis3.position(percent));
    const int turn = applyDeadzone(Controller1.Axis1.position(percent));

    // A manual turn disables straight-heading assistance. The next time the
    // driver releases the turn stick while still moving, heading correction will
    // capture a fresh target heading instead of trying to return to an old turn.
    if (turn != 0) {
      straightHeadingLocked = false;
    }

    // Capture the current heading before applying correction. This block runs only
    // for forward/reverse travel with no manual turn command, making the feature
    // behave like light straight-line assistance rather than an autonomous steering
    // controller.
    double headingCorrection = 0.0;
    if (forward != 0 && turn == 0) {
      if (!straightHeadingLocked) {
        straightHeading = Inertial.heading(degrees);
        straightHeadingLocked = true;
      }

      // heading() is in degrees and increases clockwise in this VEX API. The
      // shortest signed difference tells us whether the robot drifted left or right.
      const double headingError =
          normalizeHeadingError(straightHeading - Inertial.heading(degrees));

      // A positive error means the robot is clockwise of the target, so the
      // correction sign is chosen to steer it back toward the target heading.
      headingCorrection =
          clampHeadingCorrection(HEADING_CORRECTION_KP * headingError);

      // Keep heading hold weaker than the forward command so it cannot reverse
      // either side when the driver is moving slowly.
      const double correctionLimit =
          (forward > 0 ? forward : -forward) / 2.0;
      if (headingCorrection > correctionLimit) {
        headingCorrection = correctionLimit;
      } else if (headingCorrection < -correctionLimit) {
        headingCorrection = -correctionLimit;
      }
    }

    // In split arcade, forward and turn are combined to calculate each side.
    // Adding turn to forward increases the left side and subtracting turn from
    // forward decreases the right side, producing a right turn. clamping ensures
    // that each final command remains within the legal motor percentage range.
    const int leftSpeed =
        clampMotorPercent(forward + turn + static_cast<int>(headingCorrection));
    const int rightSpeed =
        clampMotorPercent(forward - turn - static_cast<int>(headingCorrection));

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

