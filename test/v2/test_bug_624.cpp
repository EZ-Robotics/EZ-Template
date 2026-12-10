// #624: ez::PID stopped compiling when a team copied or assigned one. Every release through 4.0.0-beta.6 allowed it.
#include <vector>

#include "../doctest.h"
#include "EZ-Template/api.hpp"
#include "fake_hardware.hpp"

// A team's helper that takes a PID by value
static double kp_of(ez::PID pid) { return pid.constants.kp; }

static void check_lift_settings(ez::PID& pid) {
  CHECK(pid.constants.kp == 2);
  CHECK(pid.constants.ki == 0.1);
  CHECK(pid.constants.kd == 5);
  CHECK(pid.constants.start_i == 10);
  CHECK(pid.speed_window_get() == 50);
}

TEST_CASE("#624: a team can copy, assign and pass an ez::PID by value, and the copy is its own PID") {
  test_stub::reset_all();
  ez::PID lift{2, 0.1, 5, 10, "Lift"};
  lift.speed_window_set(50);

  // Copy it into a new PID
  ez::PID copy = lift;
  check_lift_settings(copy);

  // Changing the copy leaves the original alone
  copy.constants_set(4, 0, 0);
  copy.speed_window_set(80);
  check_lift_settings(lift);

  // Assign it to a PID that already exists, and assign a new PID to it
  ez::PID assigned;
  assigned = lift;
  check_lift_settings(assigned);
  assigned = ez::PID(3, 0, 1);
  CHECK(assigned.constants.kp == 3);
  check_lift_settings(lift);

  // Pass it by value
  CHECK(kp_of(lift) == 2);

  // Put copies in a vector
  std::vector<ez::PID> pids{lift, copy};
  check_lift_settings(pids[0]);
  CHECK(pids[1].constants.kp == 4);
  CHECK(pids[1].speed_window_get() == 80);
}
