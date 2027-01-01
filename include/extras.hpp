#pragma once

#include <string>

#include "EZ-Template/api.hpp"

// These are in extras.cpp
void ez_template_extras();
void ez_screen_task();
void ez_motor_temperatures();
void screen_print_tracker(ez::tracking_wheel* tracker, std::string name, int line);
