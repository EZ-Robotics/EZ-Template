/*
This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <limits>

#include "EZ-Template/util.hpp"
#include "api.h"

namespace ez {
namespace detail {
// A std::atomic<int> that can be copied, so ez::PID can be copied too. Copying reads the other value and stores it.
struct CopyableAtomicInteger : std::atomic<int> {
  using std::atomic<int>::atomic;
  CopyableAtomicInteger(const CopyableAtomicInteger& other) : std::atomic<int>(other.load()) {}
  CopyableAtomicInteger& operator=(const CopyableAtomicInteger& other) {
    store(other.load());
    return *this;
  }
};
}  // namespace detail

class PID {
public:
  /**
   * Default constructor.
   */
  PID();

  /**
   * Creates a PID object with constants.  Everything past kP has a default starting value, so you can just put kP.
   *
   * \param p
   *        kP
   * \param i
   *        kI
   * \param d
   *        kD
   * \param start_i
   *        i will start when error is within this, 0 means i always accumulates
   * \param name
   *        a string for the name of the PID
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * \endcode
   */
  PID(double p, double i = 0, double d = 0, double start_i = 0, std::string name = "");

  /**
   * Set constants for PID.
   *
   * \param p
   *        kP
   * \param i
   *        ki
   * \param d
   *        kD
   * \param p_start_i
   *        error value that i starts within, 0 means i always accumulates
   *
   * \code{.cpp}
   * ez::PID liftPID;
   *
   * void initialize() {
   *   liftPID.constants_set(1, 0, 4);
   * }
   * \endcode
   */
  void constants_set(double p, double i = 0, double d = 0, double p_start_i = 0);

  /**
   * Struct for constants.
   */
  struct Constants {
    double kp;
    double ki;
    double kd;
    double start_i;
  };

  /**
   * Struct for exit condition.
   */
  struct exit_condition_ {
    int small_exit_time = 0;
    double small_error = 0;
    int big_exit_time = 0;
    double big_error = 0;
    int velocity_exit_time = 0;
    int mA_timeout = 0;
  };

  /**
   * Sets constants for exit conditions.  To disable one of the conditions, set the constants relating to it to 0.
   *
   * \param p_small_exit_time
   *        sets small_exit_time, timer for to exit within small_error
   * \param p_small_error
   *        sets small_error, timer will start when error is within this
   * \param p_big_exit_time
   *        sets big_exit_time, timer for to exit within big_error
   * \param p_big_error
   *        sets big_error, timer will start when error is within this
   * \param p_velocity_exit_time
   *        sets velocity_exit_time, timer will start when the sensor is moving slower than the stop speed (5 units per second unless
   *        stop_speed_set() changed it) after the robot has moved.  If the robot never moves, it starts after 1 second.
   * \param p_mA_timeout
   *        sets mA_timeout, time the motor can be over its current limit before exiting.  Only checked by the exit_condition overloads that take a motor or
   *        motors.
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   *
   * void initialize() {
   *   liftPID.exit_condition_set(100, 3, 500, 7, 500, 500);
   * }
   * \endcode
   */
  void exit_condition_set(int p_small_exit_time, double p_small_error, int p_big_exit_time = 0, double p_big_error = 0, int p_velocity_exit_time = 0,
                          int p_mA_timeout = 0);

  /**
   * Sets PID target.
   *
   * \param input
   *        new target for PID
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * pros::Motor lift_motor(1);
   *
   * void opcontrol() {
   *   while (true) {
   *     if (master.get_digital(DIGITAL_L1)) {
   *       liftPID.target_set(500);
   *     } else if (master.get_digital(DIGITAL_L2)) {
   *       liftPID.target_set(0);
   *     }
   *     lift_motor.move(liftPID.compute(lift_motor.get_position()));
   *
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   * }
   * \endcode
   */
  void target_set(double input);

  /**
   * Computes PID.
   *
   * \param current
   *        current sensor value
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * pros::Motor lift_motor(1);
   *
   * void opcontrol() {
   *   while (true) {
   *     if (master.get_digital(DIGITAL_L1)) {
   *       liftPID.target_set(500);
   *     } else if (master.get_digital(DIGITAL_L2)) {
   *       liftPID.target_set(0);
   *     }
   *     lift_motor.move(liftPID.compute(lift_motor.get_position()));
   *
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   * }
   * \endcode
   */
  double compute(double current);

  /**
   * Computes PID, but you compute the error yourself.
   *
   * Current is only used to calculate the derivative, which avoids derivative kick.
   *
   * \param err
   *        error for the PID, you need to calculate this yourself
   * \param current
   *        current sensor value
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * pros::Motor lift_motor(1);
   *
   * void opcontrol() {
   *   double target = 0.0;
   *   double error = 0.0;
   *   while (true) {
   *     if (master.get_digital(DIGITAL_L1)) {
   *       target = 500.0;
   *     } else if (master.get_digital(DIGITAL_L2)) {
   *       target = 0.0;
   *     }
   *     error = target - lift_motor.get_position();
   *     lift_motor.move(liftPID.compute_error(error, lift_motor.get_position()));
   *
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   * }
   * \endcode
   */
  double compute_error(double err, double current);

  /**
   * Returns target value.
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * pros::Motor lift_motor(1);
   *
   * void opcontrol() {
   *   while (true) {
   *     if (master.get_digital(DIGITAL_L1)) {
   *       liftPID.target_set(500);
   *       printf("%.2f\n", liftPID.target_get());  // This prints 500
   *     } else if (master.get_digital(DIGITAL_L2)) {
   *       liftPID.target_set(0);
   *       printf("%.2f\n", liftPID.target_get());  // This prints 0
   *     }
   *     lift_motor.move(liftPID.compute(lift_motor.get_position()));
   *
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   * }
   * \endcode
   */
  double target_get();

  /**
   * Returns constants.
   */
  Constants constants_get();

  /**
   * Returns true if PID constants are set, returns false if they're all 0.
   */
  bool constants_set_check();

  /**
   * Resets output, target, error, previous error and the integral to 0.  This does not reset constants, exit
   * condition timers, or the previous sensor value used for the derivative (see motion_reset() and timers_reset()).
   */
  void variables_reset();

  /**
   * Constants.
   */
  Constants constants;

  /**
   * Exit.
   */
  exit_condition_ exit;

  /**
   * Updates a secondary sensor for velocity exiting.  Ideal use is IMU during normal drive motions.
   *
   * \param secondary_sensor
   *        the secondary sensor's current velocity or acceleration reading, not its position.  It counts as
   *        stopped while the absolute value of this is at or below velocity_sensor_secondary_exit_get().
   *        EZ-Template passes the IMU acceleration magnitude.
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * pros::Motor lift_motor(1);
   * pros::Rotation lift_sensor(3);
   *
   * void initialize() {
   *   liftPID.exit_condition_set(100, 3, 500, 7, 500, 500);
   *   liftPID.velocity_sensor_secondary_toggle_set(true);  // Enable the secondary sensor
   *
   *   // The lift counts as stopped within 50 centidegrees per second
   *   liftPID.velocity_sensor_secondary_exit_set(50);
   * }
   *
   * void autonomous() {
   *   liftPID.target_set(500);
   *   while (true) {
   *     // Update the secondary sensor every loop, before exit_condition()
   *     liftPID.velocity_sensor_secondary_set(lift_sensor.get_velocity());
   *
   *     if (liftPID.exit_condition(lift_motor, true) != ez::RUNNING) {
   *       break;
   *     }
   *     lift_motor.move(liftPID.compute(lift_motor.get_position()));
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   * }
   * \endcode
   */
  void velocity_sensor_secondary_set(double secondary_sensor);

  /**
   * Returns the updated secondary sensor for velocity exiting.
   *
   * \code{.cpp}
   * ez::PID liftPID;
   *
   * void initialize() {
   *   liftPID.velocity_sensor_secondary_set(0.0);
   *   printf("%.2f\n", liftPID.velocity_sensor_secondary_get());  // This prints 0.00
   * }
   * \endcode
   */
  double velocity_sensor_secondary_get();

  /**
   * Sets whether exit_condition() uses the secondary sensor for the velocity exit.  True uses this sensor, false does not.
   *
   * \param toggle
   *        true uses this sensor, false does not
   *
   * \code{.cpp}
   * ez::PID liftPID;
   *
   * void initialize() {
   *   liftPID.velocity_sensor_secondary_toggle_set(true);  // Enable the secondary sensor
   * }
   * \endcode
   */
  void velocity_sensor_secondary_toggle_set(bool toggle);

  /**
   * Returns whether exit_condition() uses the secondary sensor for the velocity exit.  True uses this sensor, false does not.
   *
   * \code{.cpp}
   * ez::PID liftPID;
   *
   * void initialize() {
   *   printf("%i\n", liftPID.velocity_sensor_secondary_toggle_get());  // This prints 0
   *   liftPID.velocity_sensor_secondary_toggle_set(true);              // Enable the secondary sensor
   *   printf("%i\n", liftPID.velocity_sensor_secondary_toggle_get());  // This prints 1
   * }
   * \endcode
   */
  bool velocity_sensor_secondary_toggle_get();

  /**
   * Sets the stop speed as the distance the sensor moves in one 10 ms tick.  The velocity exit uses the stop speed too, so this is the same as
   * stop_speed_set() with the speed in units per second divided by 100.  The speed is measured over the speed window (see speed_window_set()).
   * The default is 0.05, which is 5 units per second.
   *
   * The velocity exit's timer only starts once the robot has moved faster than this at least once, or after 1 second if it never moves.
   *
   * \param zero
   *        a small double
   *
   * \code{.cpp}
   * ez::PID liftPID;
   *
   * void initialize() {
   *   // Velocity exit runs when the sensor moves under 0.1 per 10 ms (10 units per second)
   *   liftPID.velocity_sensor_main_exit_set(0.1);
   * }
   * \endcode
   */
  void velocity_sensor_main_exit_set(double zero);

  /**
   * Returns the stop speed as the distance the sensor moves in one 10 ms tick.
   *
   * The velocity exit's timer only starts once the robot has moved faster than this at least once, or after 1 second if it never moves.
   *
   * \code{.cpp}
   * ez::PID liftPID;
   *
   * void initialize() {
   *   printf("%.2f\n", liftPID.velocity_sensor_main_exit_get());  // This prints 0.05
   * }
   * \endcode
   */
  double velocity_sensor_main_exit_get();

  /**
   * Sets the stop speed: how slow the sensor has to be moving to count as stopped, in sensor units per second.  The small and big exits only
   * count time while the sensor is under it, and the velocity exit's timer runs while the sensor is under it.  The speed is measured from the sensor over the
   * speed window (see speed_window_set()).  The default is 5.
   *
   * \param units_per_s
   *        sensor units per second
   *
   * \code{.cpp}
   * ez::PID liftPID;
   *
   * void initialize() {
   *   liftPID.stop_speed_set(10.0);  // The lift counts as stopped under 10 units per second
   * }
   * \endcode
   */
  void stop_speed_set(double units_per_s);

  /**
   * Returns the stop speed, in sensor units per second.
   *
   * \code{.cpp}
   * ez::PID liftPID;
   *
   * void initialize() {
   *   printf("Stop speed: %f\n", liftPID.stop_speed_get());
   * }
   * \endcode
   */
  double stop_speed_get();

  /**
   * Sets how long the sensor's speed is measured over, in milliseconds.  speed_get(), the stop speed and the velocity exit all read this speed.
   * A shorter window reacts sooner but is rougher, because the sensor only moves in steps.  A longer one is steadier but reacts later.  The
   * default is 30.  A window under 10 (one tick) is refused with a printed warning and the old window is kept.
   *
   * \param ms
   *        milliseconds
   *
   * \code{.cpp}
   * ez::PID liftPID;
   *
   * void initialize() {
   *   liftPID.speed_window_set(50);  // Measure the lift's speed over 50 ms
   * }
   * \endcode
   */
  void speed_window_set(int ms);

  /**
   * Returns how long the sensor's speed is measured over, in milliseconds.
   *
   * \code{.cpp}
   * ez::PID liftPID;
   *
   * void initialize() {
   *   printf("Speed window: %i ms\n", liftPID.speed_window_get());  // This prints 30
   * }
   * \endcode
   */
  int speed_window_get();

  /**
   * Returns how fast the sensor has been moving over the last speed window (30 ms by default), in sensor units per second.  It updates on every
   * compute()/compute_error().
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * pros::Motor lift_motor(1);
   *
   * void opcontrol() {
   *   liftPID.target_set(500);
   *   while (true) {
   *     lift_motor.move(liftPID.compute(lift_motor.get_position()));
   *
   *     // Updated by compute() above
   *     printf("Lift speed: %f\n", liftPID.speed_get());
   *
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   * }
   * \endcode
   */
  double speed_get();

  /**
   * Sets the threshold that the secondary sensor will read as stopped within.  Despite the name, EZ-Template
   * feeds this sensor an acceleration (the imu's), not a velocity: a steady cruise also reads near 0
   * acceleration, so this can't tell cruising from actually stalled.  That's why the secondary sensor is off
   * by default (see Drive::pid_drive_exit_condition_set and friends).
   *
   * This is defaulted to 0.075.  This is only used when the secondary sensor is enabled.
   *
   * The velocity exit's timer also waits until the robot has moved faster than the stop speed (see stop_speed_set()), or 1 second if it never moves.
   *
   * \param zero
   *        a small double
   *
   * \code{.cpp}
   * ez::PID liftPID;
   *
   * void initialize() {
   *   liftPID.velocity_sensor_secondary_toggle_set(true);  // Enable the secondary sensor
   *
   *   // The secondary sensor counts as stopped within 0.1
   *   liftPID.velocity_sensor_secondary_exit_set(0.1);
   * }
   * \endcode
   */
  void velocity_sensor_secondary_exit_set(double zero);

  /**
   * Returns the threshold that the secondary sensor will return 0 velocity within.
   *
   * This is defaulted to 0.075, and it is only used when the secondary sensor is enabled.
   *
   * The velocity exit's timer also waits until the robot has moved faster than the stop speed (see stop_speed_set()), or 1 second if it never moves.
   *
   * \code{.cpp}
   * ez::PID liftPID;
   *
   * void initialize() {
   *   printf("%.3f\n", liftPID.velocity_sensor_secondary_exit_get());  // This prints 0.075
   * }
   * \endcode
   */
  double velocity_sensor_secondary_exit_get();

  /**
   * Iterative exit condition for PID.
   *
   * Checks if the error is small for X amount of time, if the error is a little bigger for Y amount of time, or if the velocity is 0 for Z amount of time
   * (after the robot has moved), if you have constants enabled for them in exit_condition_set().  Returns one of the exit_output states.
   *
   * \param print = false
   *        if true, prints when complete
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * pros::Motor lift_motor(1);
   *
   * void initialize() {
   *   liftPID.exit_condition_set(100, 3, 500, 7, 500, 500);
   * }
   *
   * void autonomous() {
   *   liftPID.target_set(500);
   *   while (liftPID.exit_condition(true) == ez::RUNNING) {
   *     lift_motor.move(liftPID.compute(lift_motor.get_position()));
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   *
   *   liftPID.target_set(0);
   *   while (liftPID.exit_condition(true) == ez::RUNNING) {
   *     lift_motor.move(liftPID.compute(lift_motor.get_position()));
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   * }
   * \endcode
   */
  ez::exit_output exit_condition(bool print = false);

  /**
   * Iterative exit condition for PID.
   *
   * Checks if the error is small for X amount of time, if the error is a little bigger for Y amount of time, or if the velocity is 0 for Z amount of time
   * (after the robot has moved), if you have constants enabled for them in exit_condition_set().  It also exits if the motor reports over current for
   * mA_timeout ms (checked before the other exits), only if you have constants enabled for it.  Returns one of the exit_output states.
   *
   * \param sensor
   *        a pros motor on your mechanism
   * \param print = false
   *        if true, prints when complete
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * pros::Motor lift_motor(1);
   *
   * void initialize() {
   *   liftPID.exit_condition_set(100, 3, 500, 7, 500, 500);
   * }
   *
   * void autonomous() {
   *   liftPID.target_set(500);
   *   while (liftPID.exit_condition(lift_motor, true) == ez::RUNNING) {
   *     lift_motor.move(liftPID.compute(lift_motor.get_position()));
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   *
   *   liftPID.target_set(0);
   *   while (liftPID.exit_condition(lift_motor, true) == ez::RUNNING) {
   *     lift_motor.move(liftPID.compute(lift_motor.get_position()));
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   * }
   * \endcode
   */
  ez::exit_output exit_condition(pros::Motor sensor, bool print = false);

  /**
   * Iterative exit condition for PID.
   *
   * This checks the same thing as one motor, except it checks through multiple motors instead of 1.  If any of the motors are pulling too many amps
   * the function starts the timer for mA, and when the timer runs out it returns mA_EXIT.  Returns one of the exit_output states.
   *
   * \param sensor
   *        pros motors on your mechanism
   * \param print = false
   *        if true, prints when complete
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * pros::Motor l_lift_motor(1);
   * pros::Motor r_lift_motor(-2);
   *
   * void set_lift(int input) {
   *   l_lift_motor.move(input);
   *   r_lift_motor.move(input);
   * }
   *
   * void initialize() {
   *   liftPID.exit_condition_set(100, 3, 500, 7, 500, 500);
   * }
   *
   * void autonomous() {
   *   liftPID.target_set(500);
   *   while (liftPID.exit_condition({r_lift_motor, l_lift_motor}, true) == ez::RUNNING) {
   *     set_lift(liftPID.compute(l_lift_motor.get_position()));
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   *
   *   liftPID.target_set(0);
   *   while (liftPID.exit_condition({r_lift_motor, l_lift_motor}, true) == ez::RUNNING) {
   *     set_lift(liftPID.compute(l_lift_motor.get_position()));
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   * }
   * \endcode
   */
  ez::exit_output exit_condition(const std::vector<pros::Motor>& sensor, bool print = false);

  /**
   * Iterative exit condition for PID.
   *
   * This checks the same thing as one motor, except it checks through the whole motor group instead of 1 motor.  If any of the motors are pulling too many amps
   * the function starts the timer for mA, and when the timer runs out it returns mA_EXIT.  Returns one of the exit_output states.
   *
   * \param sensor
   *        pros motor group on your mechanism
   * \param print = false
   *        if true, prints when complete
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * pros::MotorGroup lift({1, -2});
   *
   * void initialize() {
   *   liftPID.exit_condition_set(100, 3, 500, 7, 500, 500);
   * }
   *
   * void autonomous() {
   *   liftPID.target_set(500);
   *   while (liftPID.exit_condition(lift, true) == ez::RUNNING) {
   *     lift.move(liftPID.compute(lift.get_position()));
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   *
   *   liftPID.target_set(0);
   *   while (liftPID.exit_condition(lift, true) == ez::RUNNING) {
   *     lift.move(liftPID.compute(lift.get_position()));
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   * }
   * \endcode
   */
  ez::exit_output exit_condition(const pros::MotorGroup& sensor, bool print = false);

  /**
   * Sets the name of the PID that prints during exit conditions.
   *
   * When you have multiple mechanisms using exit conditions and you are debugging, seeing which exit condition is doing what can be useful.
   *
   * \param name
   *        the name of the mechanism for printing
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100};
   *
   * void initialize() {
   *   liftPID.name_set("Lift");
   * }
   * \endcode
   */
  void name_set(std::string name);

  /**
   * Returns the name of the PID that prints during exit conditions.
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100};
   *
   * void initialize() {
   *   liftPID.name_set("Lift");
   *   printf("%s\n", liftPID.name_get().c_str());  // This prints Lift
   * }
   * \endcode
   */
  std::string name_get();

  /**
   * Enables / disables i resetting when sgn of error changes.
   *
   * True resets, false doesn't.
   *
   * \param toggle
   *        true resets, false doesn't
   */
  void i_reset_toggle(bool toggle);

  /**
   * Returns if i will reset when sgn of error changes.
   *
   * True resets, false doesn't.
   */
  bool i_reset_get();

  /**
   * Resets all timers for exit conditions.
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * pros::Motor lift_motor(1);
   *
   * void initialize() {
   *   liftPID.exit_condition_set(100, 3, 500, 7, 500, 500);
   * }
   *
   * void opcontrol() {
   *   while (true) {
   *     if (master.get_digital_new_press(DIGITAL_L1)) {
   *       // Start the exit timers over for the new target
   *       liftPID.timers_reset();
   *       liftPID.target_set(500);
   *     } else if (master.get_digital_new_press(DIGITAL_L2)) {
   *       liftPID.timers_reset();
   *       liftPID.target_set(0);
   *     }
   *     lift_motor.move(liftPID.compute(lift_motor.get_position()));
   *
   *     // Prints when the lift is done
   *     liftPID.exit_condition(true);
   *
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   * }
   * \endcode
   */
  void timers_reset();

  /**
   * Resets the parts of the PID that must not carry over from one motion to the next.
   * Clears the integral and primes the derivative so the first iteration of a new motion
   * does not see a spike from the previous motion's final position.  Call it when you reuse one PID for several targets, alongside timers_reset().
   *
   * \param current
   *        the sensor value the next compute() will be given
   *
   * \code{.cpp}
   * ez::PID liftPID{1, 0.003, 4, 100, "Lift"};
   * pros::Motor lift_motor(1);
   *
   * void opcontrol() {
   *   while (true) {
   *     if (master.get_digital_new_press(DIGITAL_L1)) {
   *       liftPID.motion_reset(lift_motor.get_position());  // Start fresh from where the lift is now
   *       liftPID.timers_reset();
   *       liftPID.target_set(500);
   *     } else if (master.get_digital_new_press(DIGITAL_L2)) {
   *       liftPID.motion_reset(lift_motor.get_position());
   *       liftPID.timers_reset();
   *       liftPID.target_set(0);
   *     }
   *     lift_motor.move(liftPID.compute(lift_motor.get_position()));
   *
   *     pros::delay(ez::util::DELAY_TIME);
   *   }
   * }
   * \endcode
   */
  void motion_reset(double current);

  /**
   * PID variables.
   */
  double output = 0.0;
  double cur = 0.0;
  double error = 0.0;
  double target = 0.0;
  double prev_error = 0.0;
  double prev_current = 0.0;
  double integral = 0.0;
  double derivative = 0.0;

private:
  double stop_speed = 5.0;  // units per second, gates the small and big exits and is the velocity exit's speed
  // The sensor's speed over the last speed_window ms, in units per second, and the readings it is measured from, oldest first.  Every compute
  // drops the readings that are no longer needed, so the window slides with each reading instead of restarting every speed_window ms.
  // speed_window is written by the team's task and read by the auto task.
  double speed = 0.0;
  std::deque<std::pair<std::uint32_t, double>> speed_readings;
  detail::CopyableAtomicInteger speed_window{30};
  static constexpr int SPEED_STALL_GAP = 200;
  double velocity_zero_secondary = 0.075;
  int i = 0, j = 0, k = 0, l = 0, m = 0;
  int arm_timer = 0;
  bool velocity_armed = false;
  static constexpr int VELOCITY_ARM_FALLBACK = 1000;
  std::uint32_t last_exit_ms = 0;
  bool have_last_exit_ms = false;
  int exit_elapsed_ms();
  ez::exit_output exit_condition_core(int elapsed, bool print);
  bool is_mA = false;
  // NaN, not 0.0: 0.0 would read as "not accelerating" and falsely satisfy the secondary velocity
  // exit before anyone has ever called velocity_sensor_secondary_set().  exit_condition() only treats
  // this as stopped when it's finite.
  double second_sensor = std::numeric_limits<double>::quiet_NaN();

  std::string name;
  bool name_active = false;
  void exit_condition_print(ez::exit_output exit_type);
  bool reset_i_sgn = true;
  double raw_compute();
  bool use_second_sensor = false;
};
};  // namespace ez
