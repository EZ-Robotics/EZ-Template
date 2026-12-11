// pid_wait_quick_chain() on a reverse boomerang pushed the target the way the robot faces at the end. Going rev, that is
// behind the point, so the robot stopped about 3 in short instead of carrying through it into the next motion.
//
// No robot moves here. The test starts the boomerang the way a team does, breaks out of the wait, and checks where the
// pushed target landed. boomerang_task() puts its carrot at target - h * dir * (sin(theta), cos(theta)), so the robot
// comes in along dir * (sin(theta), cos(theta)): toward theta going fwd, and toward theta + 180 going rev.
#include <cmath>
#include <vector>

#include "../doctest.h"
#include "EZ-Template/api.hpp"
#include "autons.hpp"
#include "drive_test_access.hpp"
#include "fake_hardware.hpp"

// src/autons.cpp is compiled with `chassis` defined as `(*example_chassis)` (see robot.hpp)
extern ez::Drive* example_chassis;

namespace {

struct Boomerang {
  double x, y, theta;
};

// Drives a boomerang to the point with pid_odom_set() and pid_wait_quick_chain(), and checks the pushed target
void check_pushed_past(const Boomerang& b, ez::drive_directions dir) {
  CAPTURE(b.x);
  CAPTURE(b.y);
  CAPTURE(b.theta);
  test_stub::reset_all();
  test_stub::g_competition.autonomous = true;
  ez::Drive chassis({1, 2, 3}, {-4, -5, -6}, 7, 4.125, 343);
  example_chassis = &chassis;
  default_constants();
  example_chassis = nullptr;
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);

  bool rev = dir == ez::rev;
  double chain = rev ? chassis.pid_drive_chain_backward_constant_get() : chassis.pid_drive_chain_forward_constant_get();
  CHECK(chain == doctest::Approx(3));  // the example project's pid_drive_chain_constant_set(3_in)

  chassis.pid_odom_set({{b.x * 1_in, b.y * 1_in, b.theta * 1_deg}, dir, 110});
  REQUIRE(chassis.drive_mode_get() == ez::PURE_PURSUIT);
  std::size_t points_before = ez::DriveTestAccess::pp_movements(chassis).size();

  test_stub::g_clock.delay_calls_until_stop = 5;
  try {
    chassis.pid_wait_quick_chain();
  } catch (test_stub::StopLoop&) {}
  test_stub::g_clock.delay_calls_until_stop = -1;

  const std::vector<ez::odom>& path = ez::DriveTestAccess::pp_movements(chassis);
  REQUIRE(path.size() == points_before + 1);
  ez::pose pushed = path.back().target;

  // Which way the robot is traveling as it reaches the point
  double sign = rev ? -1.0 : 1.0;
  double travel_x = sign * std::sin(ez::util::to_rad(b.theta));
  double travel_y = sign * std::cos(ez::util::to_rad(b.theta));

  double along = (pushed.x - b.x) * travel_x + (pushed.y - b.y) * travel_y;
  CHECK(along == doctest::Approx(chain));
  CHECK(std::hypot(pushed.x - b.x, pushed.y - b.y) == doctest::Approx(chain));
  CHECK(pushed.theta == doctest::Approx(b.theta));
}

}  // namespace

TEST_CASE("pid_wait_quick_chain() on a forward boomerang pushes the target 3 in past the point") {
  for (const Boomerang& b : {Boomerang{0, 24, 0}, Boomerang{10, 24, 20}, Boomerang{-10, -24, 200}}) check_pushed_past(b, ez::fwd);
}

TEST_CASE("pid_wait_quick_chain() on a reverse boomerang pushes the target 3 in past the point, not 3 in short of it") {
  for (const Boomerang& b : {Boomerang{0, -24, 0}, Boomerang{-10, -24, 20}, Boomerang{-10, -24, 200}}) check_pushed_past(b, ez::rev);
}
