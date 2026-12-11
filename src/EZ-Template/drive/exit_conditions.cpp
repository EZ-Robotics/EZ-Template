/*
This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

#include <cmath>

#include "EZ-Template/drive/drive.hpp"
#include "EZ-Template/util.hpp"

using namespace ez;

namespace {
// The speed under which a PID's velocity exit counts the robot as stopped, in units per second
double velocity_exit_speed(PID& pid) { return pid.stop_speed_get(); }
void exit_times_warn(int velocity_exit_time, int mA_timeout, bool& warned) {
  if (velocity_exit_time == 0 && mA_timeout == 0 && !warned) printf("Warning: velocity and mA exit times of 0 can't end a wait on a pinned robot\n");
  warned = warned || (velocity_exit_time == 0 && mA_timeout == 0);
}

// An mA or velocity exit means the robot was interfered with, unless it ended the wait inside big_error: then the robot got where it was going.
// A big_error of 0 is off, so nothing is inside it.
bool exit_interferes(exit_output exit, PID& pid) {
  bool arrived = std::fabs(pid.error) < pid.exit.big_error;
  return (exit == mA_EXIT || exit == VELOCITY_EXIT) && !arrived;
}
}  // namespace

void Drive::pid_drive_exit_condition_set(int p_small_exit_time, double p_small_error, int p_big_exit_time, double p_big_error, int p_velocity_exit_time,
                                         int p_mA_timeout, bool use_imu) {
  exit_times_warn(p_velocity_exit_time, p_mA_timeout, no_pinned_exit_warned);
  leftPID.exit_condition_set(p_small_exit_time, p_small_error, p_big_exit_time, p_big_error, p_velocity_exit_time, p_mA_timeout);
  rightPID.exit_condition_set(p_small_exit_time, p_small_error, p_big_exit_time, p_big_error, p_velocity_exit_time, p_mA_timeout);
  leftPID.velocity_sensor_secondary_toggle_set(use_imu);
  rightPID.velocity_sensor_secondary_toggle_set(use_imu);
  internal_leftPID.exit = leftPID.exit;
  internal_rightPID.exit = rightPID.exit;
}

void Drive::pid_drive_exit_condition_set(ez::QTime p_small_exit_time, ez::QLength p_small_error, ez::QTime p_big_exit_time, ez::QLength p_big_error,
                                         ez::QTime p_velocity_exit_time, ez::QTime p_mA_timeout, bool use_imu) {
  // Convert units to doubles
  double se = p_small_error.convert(ez::inch);
  double be = p_big_error.convert(ez::inch);
  int set = p_small_exit_time.convert(ez::millisecond);
  int bet = p_big_exit_time.convert(ez::millisecond);
  int vet = p_velocity_exit_time.convert(ez::millisecond);
  int mAt = p_mA_timeout.convert(ez::millisecond);

  pid_drive_exit_condition_set(set, se, bet, be, vet, mAt, use_imu);
}

void Drive::pid_turn_exit_condition_set(int p_small_exit_time, double p_small_error, int p_big_exit_time, double p_big_error, int p_velocity_exit_time,
                                        int p_mA_timeout, bool use_imu) {
  exit_times_warn(p_velocity_exit_time, p_mA_timeout, no_pinned_exit_warned);
  turnPID.exit_condition_set(p_small_exit_time, p_small_error, p_big_exit_time, p_big_error, p_velocity_exit_time, p_mA_timeout);
  turnPID.velocity_sensor_secondary_toggle_set(use_imu);
}

void Drive::pid_turn_exit_condition_set(ez::QTime p_small_exit_time, ez::QAngle p_small_error, ez::QTime p_big_exit_time, ez::QAngle p_big_error,
                                        ez::QTime p_velocity_exit_time, ez::QTime p_mA_timeout, bool use_imu) {
  // Convert units to doubles
  double se = p_small_error.convert(ez::degree);
  double be = p_big_error.convert(ez::degree);
  int set = p_small_exit_time.convert(ez::millisecond);
  int bet = p_big_exit_time.convert(ez::millisecond);
  int vet = p_velocity_exit_time.convert(ez::millisecond);
  int mAt = p_mA_timeout.convert(ez::millisecond);

  pid_turn_exit_condition_set(set, se, bet, be, vet, mAt, use_imu);
}

void Drive::pid_swing_exit_condition_set(int p_small_exit_time, double p_small_error, int p_big_exit_time, double p_big_error, int p_velocity_exit_time,
                                         int p_mA_timeout, bool use_imu) {
  exit_times_warn(p_velocity_exit_time, p_mA_timeout, no_pinned_exit_warned);
  swingPID.exit_condition_set(p_small_exit_time, p_small_error, p_big_exit_time, p_big_error, p_velocity_exit_time, p_mA_timeout);
  swingPID.velocity_sensor_secondary_toggle_set(use_imu);
}

void Drive::pid_swing_exit_condition_set(ez::QTime p_small_exit_time, ez::QAngle p_small_error, ez::QTime p_big_exit_time, ez::QAngle p_big_error,
                                         ez::QTime p_velocity_exit_time, ez::QTime p_mA_timeout, bool use_imu) {
  // Convert units to doubles
  double se = p_small_error.convert(ez::degree);
  double be = p_big_error.convert(ez::degree);
  int set = p_small_exit_time.convert(ez::millisecond);
  int bet = p_big_exit_time.convert(ez::millisecond);
  int vet = p_velocity_exit_time.convert(ez::millisecond);
  int mAt = p_mA_timeout.convert(ez::millisecond);

  pid_swing_exit_condition_set(set, se, bet, be, vet, mAt, use_imu);
}

void Drive::pid_odom_drive_exit_condition_set(int p_small_exit_time, double p_small_error, int p_big_exit_time, double p_big_error, int p_velocity_exit_time,
                                              int p_mA_timeout, bool use_imu) {
  exit_times_warn(p_velocity_exit_time, p_mA_timeout, no_pinned_exit_warned);
  xyPID.exit_condition_set(p_small_exit_time, p_small_error, p_big_exit_time, p_big_error, p_velocity_exit_time, p_mA_timeout);
  xyPID.velocity_sensor_secondary_toggle_set(use_imu);
}

void Drive::pid_odom_drive_exit_condition_set(ez::QTime p_small_exit_time, ez::QLength p_small_error, ez::QTime p_big_exit_time, ez::QLength p_big_error,
                                              ez::QTime p_velocity_exit_time, ez::QTime p_mA_timeout, bool use_imu) {
  // Convert units to doubles
  double se = p_small_error.convert(ez::inch);
  double be = p_big_error.convert(ez::inch);
  int set = p_small_exit_time.convert(ez::millisecond);
  int bet = p_big_exit_time.convert(ez::millisecond);
  int vet = p_velocity_exit_time.convert(ez::millisecond);
  int mAt = p_mA_timeout.convert(ez::millisecond);

  pid_odom_drive_exit_condition_set(set, se, bet, be, vet, mAt, use_imu);
}

void Drive::pid_odom_turn_exit_condition_set(int p_small_exit_time, double p_small_error, int p_big_exit_time, double p_big_error, int p_velocity_exit_time,
                                             int p_mA_timeout, bool use_imu) {
  exit_times_warn(p_velocity_exit_time, p_mA_timeout, no_pinned_exit_warned);
  current_a_odomPID.exit_condition_set(p_small_exit_time, p_small_error, p_big_exit_time, p_big_error, p_velocity_exit_time, p_mA_timeout);
  current_a_odomPID.velocity_sensor_secondary_toggle_set(use_imu);
}

void Drive::pid_odom_turn_exit_condition_set(ez::QTime p_small_exit_time, ez::QAngle p_small_error, ez::QTime p_big_exit_time, ez::QAngle p_big_error,
                                             ez::QTime p_velocity_exit_time, ez::QTime p_mA_timeout, bool use_imu) {
  // Convert units to doubles
  double se = p_small_error.convert(ez::degree);
  double be = p_big_error.convert(ez::degree);
  int set = p_small_exit_time.convert(ez::millisecond);
  int bet = p_big_exit_time.convert(ez::millisecond);
  int vet = p_velocity_exit_time.convert(ez::millisecond);
  int mAt = p_mA_timeout.convert(ez::millisecond);

  pid_odom_turn_exit_condition_set(set, se, bet, be, vet, mAt, use_imu);
}

// The speed a robot has to be under to count as stopped, in inches per second for drives and degrees per second for turns and swings.  A speed that
// can't be a stop speed (0 or less, NaN, infinity) is refused with a warning.
void Drive::pid_distance_exit_stop_speed_set(double in_per_s) {
  if (!(in_per_s > 0.0) || !std::isfinite(in_per_s)) {
    printf("pid_distance_exit_stop_speed_set needs a speed above 0, keeping %.2f in/s\n", pid_distance_exit_stop_speed_get());
    return;
  }
  for (PID* pid : {&leftPID, &rightPID, &xyPID}) pid->stop_speed_set(in_per_s);
}
void Drive::pid_distance_exit_stop_speed_set(ez::QSpeed speed) { pid_distance_exit_stop_speed_set(speed.convert(ez::inch / ez::second)); }
double Drive::pid_distance_exit_stop_speed_get() { return xyPID.stop_speed_get(); }

void Drive::pid_angle_exit_stop_speed_set(double deg_per_s) {
  if (!(deg_per_s > 0.0) || !std::isfinite(deg_per_s)) {
    printf("pid_angle_exit_stop_speed_set needs a speed above 0, keeping %.2f deg/s\n", pid_angle_exit_stop_speed_get());
    return;
  }
  for (PID* pid : {&turnPID, &swingPID, &current_a_odomPID}) pid->stop_speed_set(deg_per_s);
}
void Drive::pid_angle_exit_stop_speed_set(ez::QAngularSpeed speed) { pid_angle_exit_stop_speed_set(speed.convert(ez::degree / ez::second)); }
double Drive::pid_angle_exit_stop_speed_get() { return turnPID.stop_speed_get(); }

// How long a robot's speed is measured over for every exit.  A window under one tick is refused with a warning.
void Drive::pid_exit_speed_window_set(int ms) {
  if (ms < util::DELAY_TIME) {
    printf("pid_exit_speed_window_set needs at least %i ms, keeping %i ms\n", util::DELAY_TIME, pid_exit_speed_window_get());
    return;
  }
  for (PID* pid : {&leftPID, &rightPID, &xyPID, &turnPID, &swingPID, &current_a_odomPID}) pid->speed_window_set(ms);
}
void Drive::pid_exit_speed_window_set(ez::QTime window) { pid_exit_speed_window_set((int)window.convert(ez::millisecond)); }
int Drive::pid_exit_speed_window_get() { return xyPID.speed_window_get(); }

// xyPID's exit condition, except its velocity exit doesn't count while the robot pivots in place.  A point beside or behind the robot makes turn bias
// zero translation until the heading is close, and xyPID reads that as stopped.  A pinned robot is stopped in heading too, so that still counts.
exit_output Drive::xy_exit_condition() {
  exit_output xy_exit = xyPID.exit_condition({left_motors[0], right_motors[0]});
  bool pivoting = xy_translation_bias_gated && current_a_odomPID.speed_get() > velocity_exit_speed(current_a_odomPID);
  return xy_exit == VELOCITY_EXIT && (pivoting || xy_movement_unknown) ? RUNNING : xy_exit;
}

// User wrapper for exit condition
void Drive::pid_wait() {
  // A new motion set from another task mid-wait means this wait starts over on it
  WaitSnapshot wait_for(*this);

  // Let the PID run at least 1 iteration
  pros::delay(util::DELAY_TIME);

  if (mode == DRIVE) {
    exit_output left_exit = RUNNING;
    exit_output right_exit = RUNNING;
    while (left_exit == RUNNING || right_exit == RUNNING) {
      if (wait_for.changed()) return pid_wait();
      leftPID.velocity_sensor_secondary_set(drive_imu_accel_get());
      rightPID.velocity_sensor_secondary_set(drive_imu_accel_get());
      left_exit = left_exit != RUNNING ? left_exit : leftPID.exit_condition(left_motors[0]);
      right_exit = right_exit != RUNNING ? right_exit : rightPID.exit_condition(right_motors[0]);
      pros::delay(util::DELAY_TIME);
    }
    if (print_toggle)
      std::cout << "  Left: " << exit_to_string(left_exit) << " Exit, error: " << leftPID.error << "   Right: " << exit_to_string(right_exit)
                << " Exit, error: " << rightPID.error << "\n";

    if (exit_interferes(left_exit, leftPID) || exit_interferes(right_exit, rightPID)) interfered = true;
  }

  // Odom Exits
  else if (mode == POINT_TO_POINT || mode == PURE_PURSUIT) {
    exit_output xy_exit = RUNNING;
    exit_output a_exit = RUNNING;

    // Wait until pure pursuit is on the last point, then continue as normal
    if (mode == PURE_PURSUIT) {
      // The angle exit belongs to the point it latched at, so it starts over on every new point
      int a_exit_index = pp_index;
      // A robot pinned mid-path has stopped in xy and heading, but its exits can't all say so: the angle exit latches SMALL when the heading is
      // right.  So both speeds are checked live every pass, and the wait ends once they have both stayed stopped for the velocity exit time.
      // Like the velocity exit, it waits for the robot to move first, or for a second.  The window is the velocity exit time, or the mA timeout
      // when there is no velocity exit time.
      int stalled = 0, waited = 0;
      int stall_window = xyPID.exit.velocity_exit_time != 0 ? xyPID.exit.velocity_exit_time : xyPID.exit.mA_timeout;
      bool moved = false;
      while (pp_index != (int)pp_movements.size() - 1) {
        if (wait_for.changed()) return pid_wait();
        if (pp_index != a_exit_index) {
          a_exit_index = pp_index;
          a_exit = RUNNING;
        }
        xyPID.velocity_sensor_secondary_set(drive_imu_accel_get());
        current_a_odomPID.velocity_sensor_secondary_set(drive_imu_accel_get());
        xy_exit = xy_exit != RUNNING ? xy_exit : xy_exit_condition();
        a_exit = a_exit != RUNNING ? a_exit : current_a_odomPID.exit_condition({left_motors[0], right_motors[0]});

        bool still = xyPID.speed_get() <= velocity_exit_speed(xyPID) && current_a_odomPID.speed_get() <= velocity_exit_speed(current_a_odomPID);
        waited += util::DELAY_TIME;
        moved = moved || !still;
        stalled = still && (moved || waited > 1000) ? stalled + util::DELAY_TIME : 0;
        if (stall_window != 0 && stalled > stall_window) {
          if (print_toggle)
            std::cout << "  XY and angle stopped partway through the path, xy error: " << xyPID.error << ", angle error: " << current_a_odomPID.error << "\n";
          interfered = true;
          return;
        }

        // The heading has already settled when the xy exit gets to mA or velocity (driving into a goal or a wall), so xy ending is enough
        if ((xy_exit == mA_EXIT || xy_exit == VELOCITY_EXIT) && a_exit != RUNNING) {
          if (print_toggle)
            std::cout << "  XY: " << exit_to_string(xy_exit) << " Exited early, error: " << xyPID.error << ".   Angle: " << exit_to_string(a_exit)
                      << " Exited early, error: " << current_a_odomPID.error << ".\n";
          break;
        }

        pros::delay(util::DELAY_TIME);
      }
      if (pp_index != a_exit_index) a_exit = RUNNING;  // the move onto the last point never re-enters the loop above
    }

    // When we're at the last point in PP / we're just going to point
    while (xy_exit == RUNNING || a_exit == RUNNING) {
      if (wait_for.changed()) return pid_wait();
      xyPID.velocity_sensor_secondary_set(drive_imu_accel_get());
      current_a_odomPID.velocity_sensor_secondary_set(drive_imu_accel_get());
      xy_exit = xy_exit != RUNNING ? xy_exit : xy_exit_condition();
      a_exit = a_exit != RUNNING ? a_exit : current_a_odomPID.exit_condition({left_motors[0], right_motors[0]});
      pros::delay(util::DELAY_TIME);
    }
    if (print_toggle)
      std::cout << "  XY: " << exit_to_string(xy_exit) << " Exit, error: " << xyPID.error << ".   Angle: " << exit_to_string(a_exit)
                << " Exit, error: " << current_a_odomPID.error << ".\n";

    if (exit_interferes(xy_exit, xyPID) || exit_interferes(a_exit, current_a_odomPID)) interfered = true;

    odom_heading_target_resolve();
  }

  // Turn Exit
  else if (mode == TURN || mode == TURN_TO_POINT) {
    exit_output turn_exit = RUNNING;
    while (turn_exit == RUNNING) {
      if (wait_for.changed()) return pid_wait();
      turnPID.velocity_sensor_secondary_set(drive_imu_accel_get());
      turn_exit = turn_exit != RUNNING ? turn_exit : turnPID.exit_condition({left_motors[0], right_motors[0]});
      pros::delay(util::DELAY_TIME);
    }
    if (print_toggle) std::cout << "  Turn: " << exit_to_string(turn_exit) << " Exit, error: " << turnPID.error << "\n";

    if (exit_interferes(turn_exit, turnPID)) interfered = true;
  }

  // Swing Exit
  else if (mode == SWING) {
    exit_output swing_exit = RUNNING;
    pros::Motor& sensor = current_swing == ez::LEFT_SWING ? left_motors[0] : right_motors[0];
    while (swing_exit == RUNNING) {
      if (wait_for.changed()) return pid_wait();
      swingPID.velocity_sensor_secondary_set(drive_imu_accel_get());
      swing_exit = swing_exit != RUNNING ? swing_exit : swingPID.exit_condition(sensor);
      pros::delay(util::DELAY_TIME);
    }
    if (print_toggle) std::cout << "  Swing: " << exit_to_string(swing_exit) << " Exit, error: " << swingPID.error << "\n";

    if (exit_interferes(swing_exit, swingPID)) interfered = true;
  }
}

void Drive::wait_until_drive(double target) {
  // In an odom move leftPID and rightPID are aimed at a look-ahead point that never moves, so being near it says nothing about this checkpoint.
  // Only their velocity and mA exits count there: how far the robot has driven is what the checkpoint is judged on.
  auto drive_wait_exit = [this](exit_output exit) { return mode != DRIVE && (exit == SMALL_EXIT || exit == BIG_EXIT) ? RUNNING : exit; };
  WaitSnapshot wait_for(*this);
  pros::delay(10);

  // Make sure mode is correct
  if (!(mode == DRIVE || mode == POINT_TO_POINT || mode == PURE_PURSUIT)) {
    printf("Mode needs to be drive!\n");
    return;
  }

  // Calculate error between current and target (target needs to be an in between position)
  double l_tar = l_start + target;
  double r_tar = r_start + target;
  double l_error = l_tar - drive_sensor_left();
  double r_error = r_tar - drive_sensor_right();
  int l_sgn = util::sgn(l_error);
  int r_sgn = util::sgn(r_error);

  exit_output left_exit = RUNNING;
  exit_output right_exit = RUNNING;
  int stalled = 0, waited = 0;
  bool moved = false;

  while (true) {
    if (wait_for.changed()) return wait_until_drive(target);
    l_error = l_tar - drive_sensor_left();
    r_error = r_tar - drive_sensor_right();

    // Before robot has reached target, use the exit conditions to avoid getting stuck in this while loop
    if (util::sgn(l_error) == l_sgn || util::sgn(r_error) == r_sgn) {
      // An odom move ends on its xy exit, which only pid_wait() checks.  The left and right exits below are aimed one look ahead
      // from where the move started, so when the robot drives past that point they can never fire.  If the move ends before it
      // reaches this target, return instead of waiting forever.
      bool on_last_point = mode == POINT_TO_POINT || (mode == PURE_PURSUIT && pp_index == (int)pp_movements.size() - 1);
      if (on_last_point) {
        xyPID.velocity_sensor_secondary_set(drive_imu_accel_get());
        exit_output xy_exit = xy_exit_condition();
        if (xy_exit != RUNNING) {
          if (print_toggle) std::cout << "  XY: " << exit_to_string(xy_exit) << " Wait Until Exit Failsafe, the move ended before reaching " << target << "\n";
          if (exit_interferes(xy_exit, xyPID)) interfered = true;
          return;
        }
      }

      // On the way to the last point leftPID and rightPID are aimed at the look-ahead and their small and big exits are thrown away, which
      // restarts their velocity and mA timers every time.  A robot pinned near the look-ahead is caught on xy's speed instead, like pid_wait() does.
      if (mode != DRIVE && !on_last_point) {
        bool still = xyPID.speed_get() <= velocity_exit_speed(xyPID);
        int window = xyPID.exit.velocity_exit_time != 0 ? xyPID.exit.velocity_exit_time : xyPID.exit.mA_timeout;
        waited += util::DELAY_TIME;
        moved = moved || !still;
        stalled = still && (moved || waited > 1000) ? stalled + util::DELAY_TIME : 0;
        if (window != 0 && stalled > window) {
          if (print_toggle) std::cout << "  XY stopped partway through the path, the move ended before reaching " << target << "\n";
          interfered = true;
          return;
        }
      }

      if (left_exit == RUNNING || right_exit == RUNNING) {
        leftPID.velocity_sensor_secondary_set(drive_imu_accel_get());
        rightPID.velocity_sensor_secondary_set(drive_imu_accel_get());
        left_exit = left_exit != RUNNING ? left_exit : drive_wait_exit(leftPID.exit_condition(left_motors[0]));
        right_exit = right_exit != RUNNING ? right_exit : drive_wait_exit(rightPID.exit_condition(right_motors[0]));
      } else {
        if (print_toggle) {
          std::cout << "  Left: " << exit_to_string(left_exit) << " Wait Until Exit Failsafe, triggered at " << drive_sensor_left() - l_start << " instead of "
                    << target << "\n";
          std::cout << "  Right: " << exit_to_string(right_exit) << " Wait Until Exit Failsafe, triggered at " << drive_sensor_right() - r_start
                    << " instead of " << target << "\n";
        }
        // In an odom move leftPID and rightPID are aimed at the look-ahead, so how close the robot is to its point is the xy error
        if (exit_interferes(left_exit, mode == DRIVE ? leftPID : xyPID) || exit_interferes(right_exit, mode == DRIVE ? rightPID : xyPID)) interfered = true;
        return;
      }
    }
    // Once we've past target, return
    else if (util::sgn(l_error) != l_sgn || util::sgn(r_error) != r_sgn) {
      if (print_toggle)
        printf("  Drive Wait Until Exit Success. Triggered at: L,R(%.2f, %.2f)  Target: L,R(%.2f, %.2f)\n", drive_sensor_left() - l_start,
               drive_sensor_right() - r_start, target, target);
      leftPID.timers_reset();
      rightPID.timers_reset();
      return;
    }

    pros::delay(util::DELAY_TIME);
  }
}

// Function to wait until a certain position is reached.  Wrapper for exit condition.
void Drive::wait_until_turn_swing(double target) {
  WaitSnapshot wait_for(*this);
  // Make sure mode is correct
  if (!(mode == TURN || mode == SWING || mode == TURN_TO_POINT)) {
    printf("Mode needs to be swing or turn!\n");
    return;
  }

  // Use the heading, plus or minus whole revolutions, closest to the middle of the motion's own path (set once by the setter).  Resolving it
  // against the live heading puts a checkpoint on a cw, ccw or longest motion, or one the robot already passed, a revolution off its path.
  // raw is absolute and left as given.
  if (current_angle_behavior != raw) target += 360.0 * std::round(((chain_sensor_start + chain_target_start) / 2.0 - target) / 360.0);

  // Calculate error between current and target (target needs to be an in between position).  The side it starts on comes from the motion's
  // start, not a live read, which the robot may already be past.
  double g_error = target - drive_imu_get();
  int g_sgn = util::sgn(target - chain_sensor_start);

  exit_output turn_exit = RUNNING;
  exit_output swing_exit = RUNNING;

  pros::Motor& sensor = current_swing == ez::LEFT_SWING ? left_motors[0] : right_motors[0];

  while (true) {
    if (wait_for.changed()) return wait_until_turn_swing(target);
    g_error = target - drive_imu_get();

    // If turning...
    if (mode == TURN || mode == TURN_TO_POINT) {
      // Before robot has reached target, use the exit conditions to avoid getting stuck in this while loop
      if (util::sgn(g_error) == g_sgn) {
        if (turn_exit == RUNNING) {
          turnPID.velocity_sensor_secondary_set(drive_imu_accel_get());
          turn_exit = turn_exit != RUNNING ? turn_exit : turnPID.exit_condition({left_motors[0], right_motors[0]});
        } else {
          if (print_toggle)
            std::cout << "  Turn: " << exit_to_string(turn_exit) << " Wait Until Exit Failsafe, triggered at " << drive_imu_get() << " instead of " << target
                      << "\n";

          if (exit_interferes(turn_exit, turnPID)) interfered = true;
          return;
        }
      }
      // Once we've past target, return
      else if (util::sgn(g_error) != g_sgn) {
        if (print_toggle) printf("  Turn Wait Until Exit Success, triggered at %.2f.  Target: %.2f\n", drive_imu_get(), target);
        turnPID.timers_reset();
        return;
      }
    }

    // If swinging...
    else {
      // Before robot has reached target, use the exit conditions to avoid getting stuck in this while loop
      if (util::sgn(g_error) == g_sgn) {
        if (swing_exit == RUNNING) {
          swingPID.velocity_sensor_secondary_set(drive_imu_accel_get());
          swing_exit = swing_exit != RUNNING ? swing_exit : swingPID.exit_condition(sensor);
        } else {
          if (print_toggle)
            std::cout << "  Swing: " << exit_to_string(swing_exit) << " Wait Until Exit Failsafe, triggered at " << drive_imu_get() << " instead of " << target
                      << "\n";

          if (exit_interferes(swing_exit, swingPID)) interfered = true;
          return;
        }
      }
      // Once we've past target, return
      else if (util::sgn(g_error) != g_sgn) {
        if (print_toggle) printf("  Swing Wait Until Exit Success, triggered at %.2f. Target: %.2f\n", drive_imu_get(), target);
        swingPID.timers_reset();
        return;
      }
    }

    pros::delay(util::DELAY_TIME);
  }
}

void Drive::pid_wait_until(ez::QLength target) {
  // If robot is driving...
  if (mode == DRIVE || mode == POINT_TO_POINT || mode == PURE_PURSUIT) {
    wait_until_drive(target.convert(ez::inch));
  } else {
    printf("QLength not supported for turn or swing!\n");
  }
}

void Drive::pid_wait_until(ez::QAngle target) {
  // If robot is driving...
  if (mode == TURN || mode == SWING || mode == TURN_TO_POINT) {
    wait_until_turn_swing(target.convert(ez::degree));
  } else {
    printf("QAngle not supported for drive!\n");
  }
}

void Drive::pid_wait_until(double target) {
  // If driving...
  if (mode == DRIVE || mode == POINT_TO_POINT || mode == PURE_PURSUIT) {
    wait_until_drive(target);
  }
  // If turning or swinging...
  else if (mode == TURN || mode == SWING || mode == TURN_TO_POINT) {
    wait_until_turn_swing(target);
  } else {
    printf("Not in a valid drive mode!\n");
  }
}

void Drive::pid_wait_until_point(pose target) {
  WaitSnapshot wait_for(*this);
  pros::delay(10);

  // Make sure mode is correct
  if (mode != POINT_TO_POINT && mode != PURE_PURSUIT) {
    printf("Mode needs to be an odom mode (point to point or pure pursuit)!\n");
    return;
  }

  int xy_sgn = util::sgn(is_past_target(target, odom_pose_get()));

  exit_output xy_exit = RUNNING;
  exit_output a_exit = RUNNING;

  while (true) {
    if (wait_for.changed()) return pid_wait_until_point(target);
    xyPID.velocity_sensor_secondary_set(drive_imu_accel_get());
    current_a_odomPID.velocity_sensor_secondary_set(drive_imu_accel_get());
    xy_exit = xy_exit != RUNNING ? xy_exit : xy_exit_condition();
    a_exit = a_exit != RUNNING ? a_exit : current_a_odomPID.exit_condition({left_motors[0], right_motors[0]});

    if (xy_exit != RUNNING && a_exit != RUNNING) {
      if (print_toggle) {
        std::cout << "  XY: " << exit_to_string(xy_exit) << " Wait Until Exit Failsafe, triggered at (" << odom_x_get() << ", " << odom_y_get()
                  << ") instead of (" << target.x << ", " << target.y << ")\n";
      }
      xyPID.timers_reset();
      current_a_odomPID.timers_reset();
      if (exit_interferes(xy_exit, xyPID) || exit_interferes(a_exit, current_a_odomPID)) interfered = true;
      return;
    }

    if (util::sgn((is_past_target(target, odom_pose_get()))) != xy_sgn) {
      if (print_toggle)
        printf("  XY Wait Until Exit Success, triggered at (%.2f, %.2f).  Target: (%.2f, %.2f)\n", odom_x_get(), odom_y_get(), target.x, target.y);
      xyPID.timers_reset();
      current_a_odomPID.timers_reset();
      return;
    }

    pros::delay(util::DELAY_TIME);
  }
}

void Drive::pid_wait_until_point(united_pose target) { pid_wait_until_point(util::united_pose_to_pose(target)); }
void Drive::pid_wait_until(pose target) { pid_wait_until_point(target); }
void Drive::pid_wait_until(united_pose target) { pid_wait_until_point(target); }

// wait for pp
void Drive::pid_wait_until_index_started(int index) {
  WaitSnapshot wait_for(*this);
  // Let the PID run at least 1 iteration
  pros::delay(util::DELAY_TIME);

  // Make sure mode is correct
  if (mode != PURE_PURSUIT) {
    printf("Mode needs to be pure pursuit!\n");
    return;
  }

  if (index < 0 || index > (int)injected_pp_index.size() - 2) {
    printf("  Wait Until PP Error!  Index %i is not within range!  %i is max!\n", index, (int)injected_pp_index.size() - 2);
    return;
  }
  index += 1;

  exit_output xy_exit = RUNNING;
  exit_output a_exit = RUNNING;
  while (!wait_for.changed() && pp_index < injected_pp_index[index]) {
    xyPID.velocity_sensor_secondary_set(drive_imu_accel_get());
    current_a_odomPID.velocity_sensor_secondary_set(drive_imu_accel_get());
    xy_exit = xy_exit != RUNNING ? xy_exit : xy_exit_condition();
    a_exit = a_exit != RUNNING ? a_exit : current_a_odomPID.exit_condition({left_motors[0], right_motors[0]});

    if (xy_exit != RUNNING && a_exit != RUNNING) {
      if (print_toggle) {
        std::cout << "  XY: " << exit_to_string(xy_exit) << " Wait Until Exit Failsafe, triggered at (" << odom_x_get() << ", " << odom_y_get()
                  << ") instead of (" << pp_movements[injected_pp_index[index]].target.x << ", " << pp_movements[injected_pp_index[index]].target.y << ")\n";
      }
      xyPID.timers_reset();
      current_a_odomPID.timers_reset();
      if (exit_interferes(xy_exit, xyPID) || exit_interferes(a_exit, current_a_odomPID)) interfered = true;
      break;
    }

    pros::delay(util::DELAY_TIME);
  }
  if (wait_for.changed()) pid_wait_until_index_started(index - 1);
}

void Drive::pid_wait_until_index(int index) {
  bool interfered_before = interfered;
  pid_wait_until_index_started(index);

  // The first stage ended because the robot is blocked.  A second stage would restart the exit timers and report it up to twice as late
  // as pid_wait() does.
  if (interfered && !interfered_before) return;

  index += 1;
  if (index < 0 || index >= (int)injected_pp_index.size()) return;
  pose target = pp_movements[injected_pp_index[index]].target;
  pid_wait_until_point(target);
}

// An odom motion with a final heading leaves headingPID aimed at the equivalent angle nearest the IMU.  The raw target can be a full turn
// away from it (IMU at 270, target -90), which the next drive or relative turn would read as a 360 degree error.
void Drive::odom_heading_target_resolve() {
  ez::KillSafeGuard<pros::RecursiveMutex> lock(drive_mutex);
  if (odom_target_start.theta != ANGLE_NOT_SET) headingPID.target_set(new_turn_target_compute(odom_target_start.theta, drive_angle_get(), shortest));
}

// Pid wait, but quickly :)
void Drive::pid_wait_quick() {
  if (mode == PURE_PURSUIT) {
    pid_wait_until_index(injected_pp_index.size() - 2);
    odom_heading_target_resolve();
    return;
  } else if (mode == POINT_TO_POINT) {
    pid_wait_until_point(odom_target_start);
    odom_heading_target_resolve();
    return;
  } else if (!(mode == DRIVE || mode == TURN || mode == SWING || mode == TURN_TO_POINT)) {
    printf("Not in a valid drive mode!\n");
    return;
  }

  // This is the target the user set, not the modified chained target
  pid_wait_until(chain_target_start);
}

// Set drive motion chain constants
void Drive::pid_drive_chain_constant_set(double input) {
  pid_drive_chain_forward_constant_set(input);
  pid_drive_chain_backward_constant_set(input);
}
void Drive::pid_drive_chain_forward_constant_set(double input) { drive_forward_motion_chain_scale = fabs(input); }
void Drive::pid_drive_chain_backward_constant_set(double input) { drive_backward_motion_chain_scale = fabs(input); }
void Drive::pid_drive_chain_constant_set(ez::QLength input) { pid_drive_chain_constant_set(input.convert(ez::inch)); }
void Drive::pid_drive_chain_forward_constant_set(ez::QLength input) { pid_drive_chain_forward_constant_set(input.convert(ez::inch)); }
void Drive::pid_drive_chain_backward_constant_set(ez::QLength input) { pid_drive_chain_backward_constant_set(input.convert(ez::inch)); }

// Set turn motion chain constants
void Drive::pid_turn_chain_constant_set(double input) { turn_motion_chain_scale = fabs(input); }
void Drive::pid_turn_chain_constant_set(ez::QAngle input) { pid_turn_chain_constant_set(input.convert(ez::degree)); }

// Set swing motion chain constants
void Drive::pid_swing_chain_constant_set(double input) {
  pid_swing_chain_forward_constant_set(input);
  pid_swing_chain_backward_constant_set(input);
}
void Drive::pid_swing_chain_forward_constant_set(double input) { swing_forward_motion_chain_scale = fabs(input); }
void Drive::pid_swing_chain_backward_constant_set(double input) { swing_backward_motion_chain_scale = fabs(input); }
void Drive::pid_swing_chain_constant_set(ez::QAngle input) { pid_swing_chain_constant_set(input.convert(ez::degree)); }
void Drive::pid_swing_chain_forward_constant_set(ez::QAngle input) { pid_swing_chain_forward_constant_set(input.convert(ez::degree)); }
void Drive::pid_swing_chain_backward_constant_set(ez::QAngle input) { pid_swing_chain_backward_constant_set(input.convert(ez::degree)); }

// Get motion chain constants
double Drive::pid_drive_chain_forward_constant_get() { return drive_forward_motion_chain_scale; }
double Drive::pid_drive_chain_backward_constant_get() { return drive_backward_motion_chain_scale; }
double Drive::pid_turn_chain_constant_get() { return turn_motion_chain_scale; }
double Drive::pid_swing_chain_forward_constant_get() { return swing_forward_motion_chain_scale; }
double Drive::pid_swing_chain_backward_constant_get() { return swing_backward_motion_chain_scale; }

// Pid wait that hold momentum into the next motion
void Drive::pid_wait_quick_chain() {
  {
    ez::KillSafeGuard<pros::RecursiveMutex> lock(drive_mutex);

    // If driving, add drive_motion_chain_scale to target
    if (mode == DRIVE) {
      double chain_scale = motion_chain_backward ? drive_backward_motion_chain_scale : drive_forward_motion_chain_scale;
      used_motion_chain_scale = chain_scale * util::sgn(chain_target_start);
      leftPID.target_set(leftPID.target_get() + used_motion_chain_scale);
      rightPID.target_set(rightPID.target_get() + used_motion_chain_scale);
    }

    // If turning, add turn_motion_chain_scale to target
    else if (mode == TURN) {
      used_motion_chain_scale = turn_motion_chain_scale * util::sgn(chain_target_start - chain_sensor_start);
      turnPID.target_set(turnPID.target_get() + used_motion_chain_scale);
    }

    // If turning to a point, the turn task works out its target from the point every pass and never reads the
    // PID's target.  It adds used_motion_chain_scale to its error instead.
    else if (mode == TURN_TO_POINT) {
      used_motion_chain_scale = turn_motion_chain_scale * util::sgn(chain_target_start - chain_sensor_start);
    }

    // If swinging, add swing_motion_chain_scale to target
    else if (mode == SWING) {
      double chain_scale = motion_chain_backward ? swing_backward_motion_chain_scale : swing_forward_motion_chain_scale;
      used_motion_chain_scale = chain_scale * util::sgn(chain_target_start - chain_sensor_start);
      swingPID.target_set(swingPID.target_get() + used_motion_chain_scale);
    }

    // If odometrying, add drive_motion_chain_scale to the final target point
    // It'll be at the angle between the second to last point and the last point
    else if (mode == POINT_TO_POINT || mode == PURE_PURSUIT) {
      double chain_scale = current_drive_direction == REV ? drive_backward_motion_chain_scale : drive_forward_motion_chain_scale;
      used_motion_chain_scale = chain_scale;

      // Figure out what angle to use.
      // this will either by the angle between second to last point and last point,
      // or it'll be the boomerang end angle, turned around when going rev so the target moves the way the robot travels
      double angle = util::absolute_angle_to_point(odom_target_start, odom_second_to_last);
      if (odom_target_start.theta != ANGLE_NOT_SET) angle = odom_target_start.theta + (current_drive_direction == REV ? 180.0 : 0.0);

      // Create new point
      pose target = util::vector_off_point(used_motion_chain_scale, {odom_target_start.x, odom_target_start.y, angle});
      target.theta = odom_target_start.theta;

      // Replace target in ptp, add new final point if pp
      if (mode == POINT_TO_POINT)
        odom_target = target;
      else
        pp_movements.push_back({target, pp_movements[pp_movements.size() - 1].drive_direction, pp_movements[pp_movements.size() - 1].max_xy_speed});

    } else {
      drive_mutex.print_after_unlock("Not in a supported drive mode!\n");
      return;
    }
  }

  // Exit at the real target
  pid_wait_quick();
}
