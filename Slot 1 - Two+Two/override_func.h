#pragma once

#include "adlib.h"

#define MOVE_IN_X	1
#define MOVE_IN_Y	2

void override_initialize(adlib::Brain& brain, adlib::Controller& master, const std::string& info);

void move_slides(int power);
void slides_go_to(int position, int speed, bool async = true, int timeout = 3000);
void slides_move_absolute(int position, int speed);
void reset_slides(int initial_position = 0, bool async = true);
void side_toggle();
void detect_and_clip_pin(double expectedDistance = 6);
void score_pin_on_goal(int claw_position, int delay = 200, int speed = -40);
lemlib::Pose find_pin_cup(double targetHeading, double expectedDistance);
void find_and_clip_pin(double endHeading, double expectedDistance);
void move_to_wall(int direction, int speed);
void stop_slides_protection();
void start_slides_protection();
void drive_to_the_wall(int speed);