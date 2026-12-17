#include "main.h"
#include "lemlib/api.hpp"
#include "override_func.h"

extern lemlib::Chassis chassis;
extern adlib::Motor slide1, slide2, side_toggle1, side_toggle2;
extern adlib::Distance distance_left, distance_right, distance_front;
extern adlib::ADIDigitalOut claw_flip, claw_clip;

adlib::Controller *controller;

/******************************************************************************
 * Initialization Function
 ******************************************************************************/
void override_initialize(adlib::Brain& brain, adlib::Controller& master, const std::string& info) {
	brain.initialize();
	brain.draw_image("/usd/logo_150.img", 40, 10);
//	brain.draw_image("/usd/map1.img", -10, adlib::CENTER);
//	brain.print(9, 1, 0xc0c0c0, "%s", project_name.c_str());
//	brain.draw_line(230, 20, 230, 218, 0x666666);

	slide1.tare_position();
	slide2.tare_position();
	side_toggle1.tare_position();
	side_toggle2.tare_position();

	controller = &master;
	master.start_task();
	master.clear();

	// execute calibtation
	master.print(0, 0, "Calibrating ...");
	chassis.calibrate();
	pros::delay(100);	// wait for 100msec, rumble at the end of calibrate

	// execute self check
	master.print(0, 0, "Self Check ...");
	std::string message = brain.self_check();
	if (message.empty()) {
		master.print(0, 11, "[Passed]");
	}
	else {
		master.print(0, 11, "[Failed]");
		master.print(2, 0, message.c_str());
	}
	if (message.empty()) {
		master.print(2, 0, info.c_str());
	}

	pros::Task screen_task([&]() {
		while (true) {
			lemlib::Pose pose = chassis.getPose();
			brain.print(3, 32, 0xc0c0c0, "    X:%7.2f", pose.x);
			brain.print(4, 32, 0xc0c0c0, "    Y:%7.2f", pose.y);
			brain.print(5, 32, 0xc0c0c0, "Theta:%7.2f", pose.theta);
			brain.print(7, 32, 0xc0c0c0, " Lift:%7.2f", slide1.get_position());
			pros::delay(100);
		}
	});
}

/******************************************************************************
 * Moves the slides mechanism at a specified power level
 *  - Positive values move the slides up
 *  - Negative values move the slides down
 ******************************************************************************/
void move_slides(int power) {
	slide1.move(power);
	slide2.move(power);
}

/******************************************************************************
 * Moves the slides mechanism to a specified position at a specified speed
 *  - If wait is true, this function will block until the slides reach the position
 *  - If wait is false, this function will return immediately and the slides will move in the task
 ******************************************************************************/
void slides_go_to(int position, int power, bool wait, int timeout) {
	if(wait) {
		move_slides(power);

		if(position == 0) {
			if(slide1.get_position() > 300)
				slides_go_to(300, power, true, timeout);

			slides_move_absolute(0, power);
			return;
		}

		while(timeout > 0) {
			pros::delay(50);
			timeout -= 50;

			if (power > 0) {
				if ((int)slide1.get_position() >= position)
					break;
			}
			else {
				if ((int)slide1.get_position() <= position)
					break;
			}
		}

		if (position <= 200) {
			move_slides(0);
		}
		else {
			move_slides(10);
		}
		return;
	}

	pros::Task slides_task([=]() {
		slides_go_to(position, power, true, timeout);
	});
}

void slides_move_absolute(int position, int speed) {
	slide1.move_absolute(position, speed);
	slide2.move_absolute(position, speed);
	while (!((slide1.get_position() < position + 5) && (slide1.get_position() > position - 5))) {
		pros::delay(10);
	}
	move_slides(0);
}

/******************************************************************************
 * Resets the slides mechanism to the bottom position
 *  - If wait is true, this function will block until the reset is complete
 *  - If initial_position is not 0, the slides will move to the position after reset
 ******************************************************************************/
void reset_slides(bool wait, int initial_position) {
	if(wait) {
		double prev_deg = slide1.get_position();
		double cur_deg;

		move_slides(15);
		while(true) {
			pros::delay(100);
			cur_deg = slide1.get_position();
			if(abs(cur_deg - prev_deg) <= 2) {
				break;
			}
			prev_deg = cur_deg;
		}

		move_slides(0);
		pros::delay(100);
		slide1.tare_position();
		slide2.tare_position();
		if(initial_position != 0) {
			slides_go_to(initial_position, 127, true);
		}
		return;
	}

	pros::Task reset_slides_task([=]() {
		reset_slides(true, initial_position);
	});
}

/******************************************************************************
 * Moves the side toggles by 360 degrees
 ******************************************************************************/
double side_toggle_cur_degree = 0;
double gear_ratio = 2.5;
void side_toggle() {
	pros::Task side_toggle_task([&]() {
		side_toggle_cur_degree += 360 * gear_ratio;
		side_toggle1.move_absolute(side_toggle_cur_degree, 127);
		side_toggle2.move_absolute(side_toggle_cur_degree, 127);
	});
}

/******************************************************************************
 * Finds the pin and cup, and returns the pose of the pin and cup
 *  - targetHeading: the heading to stop if the pin and cup are not detected
 *  - expectedDistance: the expected distance from the sensor to the pin and cup
 ******************************************************************************/
lemlib::Pose find_pin_cup(double targetHeading, double expectedDistance) {
	lemlib::Pose pose = chassis.getPose();
	bool isClockwise = targetHeading > pose.theta;
	chassis.turnToHeading(targetHeading, 3000, {.maxSpeed = 30, .minSpeed = 10});

	double margin = 3;
	double d;
	while(chassis.isInMotion()) {
		d = distance_front.get_inches();
		if(abs(d - expectedDistance) <= margin) {
			chassis.cancelMotion();
			break;
		}

		pros::delay(10);
	}

	// if the object was not detected, just set the value to default
	if(abs(d - expectedDistance) > margin)
		d = expectedDistance;

	// calculate the destination
	// Over turned when detecting the pin, so we need to adjust the angle.
	// Because the distance sensor is not at the center of the robot, we need different
	// compensation for clockwise and counter-clockwise rotation.
	pose = chassis.getPose();
	double theta = pose.theta + (isClockwise? 5 : -6);
	double compensation = 4;
	// convert from degrees to radians
	double x = pose.x - (d + compensation) * sin(theta * M_PI / 180.0);
	double y = pose.y - (d + compensation) * cos(theta * M_PI / 180.0);

	// debug info
	static int cnt = 0;
//	controller->print(0, 0, "%d: %.1f %.1f %d %.1f	  ", cnt+1, x, y, (int)theta, d);
	controller->print(0, cnt*6, "%.1f           	  ", d);

	cnt++;
	return lemlib::Pose(x, y, theta);
}

/******************************************************************************
 * Detects the pin and cup, and clips it with the claw
 *  - expectedDistance: the distance from the sensor to the pin and cup
 ******************************************************************************/
void detect_and_clip_pin(double expectedDistance) {
	static int cnt = 0;
	cnt++;
	while(chassis.isInMotion()) {
		if(distance_front.get_inches() < expectedDistance) {
			controller->print(1, 12+cnt, "%d", cnt);
			break;
		}
		pros::delay(10);
	}
	claw_clip.press();
	pros::delay(150);
}

/******************************************************************************
 * Detects the pin and cup, and clips it with the claw
 *  - endHeading: the heading to stop if the pin and cup are not detected
 *  - expectedDistance: the distance from the sensor to the pin and cup
 ******************************************************************************/
void find_and_clip_pin(double endHeading, double expectedDistance, float lead) {
	lemlib::Pose pose = find_pin_cup(endHeading, expectedDistance);

	// drive to the pin, and clip the pin and cup
	if(lead == 0.6)
		chassis.moveToPose(pose.x, pose.y, pose.theta, 1000, {.forwards = false, .minSpeed = 30});
	else
		chassis.moveToPose(pose.x, pose.y, pose.theta, 1000, {.forwards = false, .lead = lead, .minSpeed = 30});
	detect_and_clip_pin(9);
	chassis.waitUntilDone();
}

/******************************************************************************
 * Scores the pin and cup on the alliance goal
 *  - claw_position: the position of the claw when scoring
 ******************************************************************************/
void score_pin_on_goal(int claw_position, int speed) {
	chassis.tank(-75, -75);
	pros::delay(100);
	slides_go_to(claw_position, -40, true);
	claw_clip.release();
	pros::delay(100);
	chassis.tank(0, 0);
//	controller->print(1, 0, "Scored at %d            ", claw_position);
}

/******************************************************************************
 * Moves the robot to the wall in the specified direction
 *  - direction: MOVE_IN_X or MOVE_IN_Y
 *  - speed: the speed to move the robot
 ******************************************************************************/
void move_to_wall(int direction, int speed) {
	lemlib::Pose pose = chassis.getPose();
	double x = pose.x;
	double y = pose.y;

	double last_pos, cur_pos;
	if(direction == MOVE_IN_X) {
		x -= 50;
	}
	else {
		y += 50;
	}

	chassis.moveToPose(x, y, direction == MOVE_IN_X? -90 : 180, 3000, {.forwards = direction == MOVE_IN_X, .maxSpeed = (float)speed, .minSpeed = (float)speed});
	last_pos = direction == MOVE_IN_X? chassis.getPose().x : chassis.getPose().y;

	pros::delay(300);
	while(true) {
		cur_pos = direction == MOVE_IN_X? chassis.getPose().x : chassis.getPose().y;
		if(abs(cur_pos - last_pos) < 0.25) {
			chassis.cancelMotion();
			break;
		}
		last_pos = cur_pos;
		pros::delay(100);
	}

	if(direction == MOVE_IN_X) {
		chassis.tank(50, 50);
	}
	else {
		chassis.tank(-50, -50);
	}
	pros::delay(200);
	chassis.tank(0, 0);
}

void move_to_loader(int speed) {
	double last_pos, cur_pos;

	chassis.tank(speed, speed);
	last_pos = chassis.getPose().y;

	pros::delay(500);
	while(true) {
		cur_pos = chassis.getPose().y;
		if(abs(cur_pos - last_pos) < 0.5) {
			chassis.tank(0, 0);
			break;
		}
		last_pos = cur_pos;
		pros::delay(50);
	}

	chassis.tank(speed, 0);
	pros::delay(100);
	chassis.tank(0, speed);
	pros::delay(100);
	chassis.tank(speed, speed);
	pros::delay(100);
}

/******************************************************************************
 * Waits until the chassis is done moving or the timeout is reached
 ******************************************************************************/
void wait_until_done(int delay, int timeout) {
	pros::delay(delay);

	lemlib::Pose prev = chassis.getPose();
	while(timeout > 0) {
		pros::delay(100);
		timeout -= 100;

		lemlib::Pose curr = chassis.getPose();

		// Calculate position change (inches)
		double dx = curr.x - prev.x;
		double dy = curr.y - prev.y;
		double distance = std::hypot(dx, dy);

		if(distance <= 0.5)
			break;

		prev = curr;
	}
	chassis.cancelMotion();
}

/******************************************************************************
 * Slides over spin protection
 ******************************************************************************/
pros::Task* slides_protection_task = nullptr;

void stop_slides_protection() {
	if (slides_protection_task != nullptr) {
		slides_protection_task->remove();
		delete slides_protection_task;
		slides_protection_task = nullptr;
	}
}

void start_slides_protection() {
	if (slides_protection_task != nullptr)
		return;

	slides_protection_task = new pros::Task([]() {
		bool protection_triggered = false;

		while (true) {
			double position = slide1.get_position();

			if (position < -80 && !protection_triggered) {
				protection_triggered = true;
				slides_go_to(-50, 60, true);
			}

			if (position >= -50) {
				protection_triggered = false;
			}

			pros::delay(100);
		}
	});
}
