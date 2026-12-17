/*--------------------------------------------------------------------------*/
/*																			*/
/*	Module:		main.cpp													*/
/*	Author:		Alvin Xu													*/
/*	Created:	  9/6/2026, 12:34:56 PM										*/
/*	Description:  Program for Match											*/
/*																			*/
/*--------------------------------------------------------------------------*/
#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/timer.hpp"
#include "adlib.h"
#include "override_func.h"

#define DRIVER_STRING	" Driver"
#define SIDE_STRING		" Side  "
#define DRIVER_STRING2	" Driver_2"
#define SIDE_STRING2	" Side_2  "
#define AUTON_NONE				0
#define AUTON_DRIVER			1
#define AUTON_SIDE				2
#define AUTON_DRIVER_2			3
#define AUTON_SIDE_2			4

int auton_option = AUTON_NONE;

enum Timers {
	DRIVER_TIME			= 105,
	RUMBLE_TIME			= 10
};

#define PORT_MOTOR_LEFT1			-11
#define PORT_MOTOR_LEFT2			-12
#define PORT_MOTOR_LEFT3			-13
#define PORT_MOTOR_RIGHT1			14
#define PORT_MOTOR_RIGHT2			15
#define PORT_MOTOR_RIGHT3			16
#define PORT_MOTOR_SLIDE1			-1
#define PORT_MOTOR_SLIDE2			2
#define PORT_MOTOR_SIDE_TOGGLE1		3
#define PORT_MOTOR_SIDE_TOGGLE2		-4
#define PORT_INERTIAL				17
#define PORT_ROTATION_ODOM			18
#define PORT_DISTANCE_LEFT			9
#define PORT_DISTANCE_RIGHT			10
#define PORT_DISTANCE_BACK			6

#define PORT_PNEUMATIC_CLAW			'A'
#define PORT_PNEUMATIC_LIFT			'B'

// controller
adlib::Controller master(pros::E_CONTROLLER_MASTER);

// brain
adlib::Brain brain;

// motor groups
adlib::MotorGroup leftMotors(
	{PORT_MOTOR_LEFT1, PORT_MOTOR_LEFT2, PORT_MOTOR_LEFT3},
	pros::MotorGearset::blue,
	"LeftMotors"
);
adlib::MotorGroup rightMotors(
	{PORT_MOTOR_RIGHT1, PORT_MOTOR_RIGHT2, PORT_MOTOR_RIGHT3},
	pros::MotorGearset::blue,
	"RightMotors"
); 

//inertial sensor
adlib::Imu imu(PORT_INERTIAL, "Inertial");

//slide and aligner motors
adlib::Motor slide1(PORT_MOTOR_SLIDE1, pros::MotorGear::blue, "MotorSlide1");
adlib::Motor slide2(PORT_MOTOR_SLIDE2, pros::MotorGear::blue, "MotorSlide2");
adlib::Motor side_toggle1(PORT_MOTOR_SIDE_TOGGLE1, pros::MotorGear::green, "SideTgl1");
adlib::Motor side_toggle2(PORT_MOTOR_SIDE_TOGGLE2, pros::MotorGear::green, "SideTgl2");

//distance sensor
adlib::Distance distance_left(PORT_DISTANCE_LEFT, "DistanceL");
adlib::Distance distance_right(PORT_DISTANCE_RIGHT, "DistanceR");
adlib::Distance distance_back(PORT_DISTANCE_BACK, "DistanceB");

//Claw Pnuematic
adlib::ADIDigitalOut claw_clip(PORT_PNEUMATIC_CLAW);
adlib::ADIDigitalOut toggle_lift(PORT_PNEUMATIC_LIFT);

// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor
//pros::Rotation horizontalEnc(20);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
adlib::Rotation verticalEnc(PORT_ROTATION_ODOM, "Tracking");
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
// lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_275, -5.75);
// vertical tracking wheel. 2" diameter, 0.344" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -0.5);	//-0.3);

// drivetrain settings
lemlib::Drivetrain drivetrain(
	&leftMotors,	// left motor group
	&rightMotors,	// right motor group
	9.625,			// track width in inches
	lemlib::Omniwheel::NEW_325, // using new 3.25" omnis
	450,			// drivetrain rpm is 600 * 36 / 48
	8				// horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(
	9, // proportional gain (kP)
	0.4, // integral gain (kI)
	80, // derivative gain (kD)
	3, // anti windup
	1, // small error range, in inches
	100, // small error range timeout, in milliseconds
	3, // large error range, in inches
	500, // large error range timeout, in milliseconds
	20 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(
	2, // proportional gain (kP)
	0.3, // integral gain (kI)
	15, // derivative gain (kD)
	3, // anti windup
	1, // small error range, in degrees
	100, // small error range timeout, in milliseconds
	3, // large error range, in degrees
	500, // large error range timeout, in milliseconds
	0 // maximum acceleration (slew)
);

// sensors for odometry
lemlib::OdomSensors sensors(
	&vertical, // vertical tracking wheel
	nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
	nullptr, //&horizontal, // horizontal tracking wheel
	nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
	&imu // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(
	15, // joystick deadband out of 127
	10, // minimum output where drivetrain will move out of 127
	1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(
	15, // joystick deadband out of 127
	10, // minimum output where drivetrain will move out of 127
	1.019 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

adlib::Brain::Button brain_button_cfg ("Wait", 0xffff00, 0x000000, 40, 175, 132, 40, 0, true);

void detect_position() {
	uint32_t begin = pros::millis();
	bool enable_manual = false;
	master.print(1, 0, " Wait...          ");
	while(auton_option == AUTON_NONE) {
		double d_left = distance_left.get_inches();
		double d_right = distance_right.get_inches();

		if((abs(d_left - 88) <= 5 && abs(d_right - 43) <= 5) ||
			(enable_manual && master.is_button_pressed(adlib::BUTTON_LEFT))) {
			auton_option = AUTON_DRIVER;
			brain_button_cfg.set_text(DRIVER_STRING);
			master.print(1, 0, DRIVER_STRING);
		}
		else if((abs(d_left - 43) <= 5 && abs(d_right - 88) <= 5) ||
			(enable_manual && master.is_button_pressed(adlib::BUTTON_RIGHT))) {
			auton_option = AUTON_SIDE;
			brain_button_cfg.set_text(SIDE_STRING);
			master.print(1, 0, SIDE_STRING);
		}
		else if(((abs(d_left - 7) < 5 || (abs(d_left - 60) < 5)) &&
		   (abs(d_right - 25) < 5 || abs(d_right - 73) < 5)) ) {
			claw_clip.press();
			auton_option = AUTON_DRIVER_2;
			brain_button_cfg.set_text(DRIVER_STRING2);
			master.print(1, 0, DRIVER_STRING2);
		}
		else if(((abs(d_right - 7) < 5 || (abs(d_right - 60) < 5)) &&
		   (abs(d_left - 25) < 5 || abs(d_left - 73) < 5)) ) {
			claw_clip.press();
			auton_option = AUTON_SIDE_2;
			brain_button_cfg.set_text(SIDE_STRING2);
			master.print(1, 0, SIDE_STRING2);
		}

		if(!enable_manual && pros::millis() - begin > 3000 && !pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
			enable_manual = true;
			master.print(1, 8, "[<] [>]");
		}
		pros::delay(100);
		//master.print(2, 0, "L: %.1f in  R: %.1f in   ", d_left, d_right);
		brain.print(11, 1, 0xc0c0c0, "L: %.1f in  R: %.1f in   ", d_left, d_right);
	}
}

/******************************************************************************
 * initialization code
 ******************************************************************************/
void initialize() {
	override_initialize(brain, master, "Check ALL license plate!");
	brain.print(11, 28, 0x00B0FF, "%s", brain.get_timestamp(__DATE__, __TIME__));
	detect_position();
}

/******************************************************************************
 * Runs while the robot is disabled
 ******************************************************************************/
void disabled() {
	stop_slides_protection();
//	chassis.setPose(0, 0, 0);
}

/******************************************************************************
 * Runs after initialize if the robot is connected to field control
 ******************************************************************************/
void competition_initialize() {}

/******************************************************************************
 * Runs during auto
 ******************************************************************************/
void autonomous() {
	brain_button_cfg.pressed(nullptr);
	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
	slide1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	slide2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	side_toggle1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	side_toggle2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	stop_slides_protection();

	//record start time
	uint32_t begin = pros::millis();
	double x, y, theta, claw_position;
	lemlib::Pose pose = chassis.getPose();

/******************************************************************************
 * This is new route, drop the preload pin first
 ******************************************************************************/
if(auton_option == AUTON_DRIVER || auton_option == AUTON_SIDE) {
	bool home = auton_option == AUTON_DRIVER;

	// Reset slides
	reset_slides(0);
	// Set the Pose
	chassis.setPose(0, 0, 0);

	/////////////////////////////////////////////////////////////
	// Score the preload pin
	/////////////////////////////////////////////////////////////
	chassis.moveToPose(0, 20, 0, 400, {.forwards = true, .maxSpeed = 60});
	// After 150 msec, release the claw and the toggle
	pros::delay(150);
	claw_clip.press();
	toggle_lift.press();
	chassis.waitUntilDone();

	/////////////////////////////////////////////////////////////
	// Get the pin + cup from the wall
	/////////////////////////////////////////////////////////////
	// Drive for 500 msec to make sure the claw grabs the cup
	// AX: if the claw cannot grab the cup, we need adjuest .maxSpeed
	chassis.moveToPose(0, -20, 0, 700, {.forwards = false, .maxSpeed = 40, .minSpeed = 30}, false);

	/////////////////////////////////////////////////////////////
	// Toggle To Alliance Color
	/////////////////////////////////////////////////////////////
	theta = home? -80 : 80;
	// AX: if it has trouble to turn, we need to adjust .minSpeed = 20
	chassis.turnToHeading(theta, 600, {.minSpeed = 15}, false);

	x = home? -20 : 20;
	theta = home? -70 : 70;
	chassis.moveToPose(x, 3, theta, 2000, {.forwards = true, .lead = 0.3, .minSpeed = 10}, false);

	theta = home? -175 : 160;
	chassis.turnToHeading(theta, 600, {.minSpeed = 10}, false);

	// Hit the wall twice
	chassis.tank(90, 90);
	pros::delay(700);
	chassis.tank(-80, -80);
	pros::delay(250);
	chassis.tank(100, 100);
	pros::delay(300);
	chassis.tank(0, 0);

	/////////////////////////////////////////////////////////////
	// Score on the alliance goal
	/////////////////////////////////////////////////////////////
	claw_position = 500;
	slides_go_to(claw_position, 127);

	// go in front of the alliance goal
	x = home? -8 : 8;
	y = home? 11.5 : 10.5;
	theta = home? -90 : 90;
	chassis.moveToPose(x, y, theta, 1250, {.forwards = false, .lead = 0.4}, false);

	score_pin_on_goal(claw_position-200, 100);

	/////////////////////////////////////////////////////////////
	// Grab the 1st pin from the field
	/////////////////////////////////////////////////////////////
	// drive back and reset the slides
	x = home? -24 : 24;
	chassis.moveToPose(x, y, theta, 1200, {.forwards = true, .minSpeed = 10});
	slides_go_to(0, -70);

	// go in front of the pin and cup
	x = home? -10 : 10;
	y = home? 24 : 24;
	theta = home? -155 : 155;
	chassis.moveToPose(x, y, theta, 1350, {.forwards = false});

	theta += home? 90 : -90;
	find_and_clip_pin(theta, 14);

	/////////////////////////////////////////////////////////////
	// Score on the alliance goal
	/////////////////////////////////////////////////////////////
	claw_position += 300;
	slides_go_to(claw_position, 127);

	// go in front of the alliance goal
	theta = home? -23 : 23;
	chassis.turnToHeading(theta, 600, {.minSpeed = 20});

	x = home? 2.5 : -2.5;
	y = home? 19 : 19;
	theta = 0;
	chassis.moveToPose(x, y, theta, 700, {.forwards = false, .lead = 0.2}, false);

	score_pin_on_goal(claw_position-350, 100);

	/////////////////////////////////////////////////////////////
	// Grab the 2nd pin from the field
	/////////////////////////////////////////////////////////////
	// drive and reset the slides
	y = home? 33 : 33;
	chassis.moveToPose(x, y, theta, 900, {.forwards = true, .minSpeed = 10}, false);
	slides_go_to(0, -70);

	// go in front of the pin and cup
	theta = home? -45 : 45;
	chassis.turnToHeading(theta, 600, {.minSpeed = 10});

	x = home? 13 : -13;
	y = home? 18 : 18;
	chassis.moveToPose(x, y, theta, 1100, {.forwards = false});

	theta += home? -90 : 90;
	find_and_clip_pin(theta, 14);

	/////////////////////////////////////////////////////////////
	// Score on the alliance goal
	/////////////////////////////////////////////////////////////
	claw_position += 300;
	slides_go_to(claw_position, 127);

	// go in front of the alliance goal
	theta = home? 70 : -70;
	chassis.turnToHeading(theta, 600, {.minSpeed = 10}, false);

	x = home? 8 : -8;
	y = home? 8 : 6;
	theta = home? 90 : -90;
	chassis.moveToPose(x, y, theta, 1100, {.forwards = false, .lead = 0.2, .minSpeed = 10, .earlyExitRange = 1}, false);

	score_pin_on_goal(claw_position-350, 100);
}

/******************************************************************************
 * This is for original position, toggle first
 ******************************************************************************/
else {
	bool home = auton_option == AUTON_DRIVER_2;

	// Set the Pose
	chassis.setPose(0, 0, 0);
	// Reset slides
	reset_slides(300);
	toggle_lift.press();

	/////////////////////////////////////////////////////////////
	// Toggle To Alliance Color
	/////////////////////////////////////////////////////////////
	chassis.tank(-80, -80);
	pros::delay(200);
	chassis.tank(100, 100);
	pros::delay(400);
	chassis.tank(-80, -80);
	pros::delay(250);
	chassis.tank(100, 100);
	pros::delay(300);
	chassis.tank(0, 0);

	/////////////////////////////////////////////////////////////
	// Score on the alliance goal
	/////////////////////////////////////////////////////////////
	// go in front of the alliance goal
	x = home? -9 : 9;
	y = home? -15 : -15;
	theta = home? 90 : -90;
	chassis.moveToPose(x, y, theta, 1000, {.forwards = false, .lead = 0.4}, false);

	score_pin_on_goal(-40);

	/////////////////////////////////////////////////////////////
	// Grab the 1st pin from the field
	/////////////////////////////////////////////////////////////
	// drive back and reset the slides
	x = home? 7 : -7;
	chassis.moveToPose(x, y, theta, 1200, {.forwards = true, .minSpeed = 10});
	slides_go_to(0, -70);

	// go in front of the pin and cup
	x = home? -6 : 6;
	y = home? -30 : -30;
	theta = home? 32 : -32;
	chassis.moveToPose(x, y, theta, 1350, {.forwards = false});

	theta += home? 90 : -90;
	find_and_clip_pin(theta, 14);

	/////////////////////////////////////////////////////////////
	// Score on the alliance goal
	/////////////////////////////////////////////////////////////
	claw_position = 550;
	slides_go_to(claw_position, 127);

	// go in front of the alliance goal
	theta = home? 165 : -165;
	chassis.turnToHeading(theta, 600, {.minSpeed = 20});

	x = home? -20 : 21;
	y = home? -22 : -22;
	theta = 180;
	chassis.moveToPose(x, y, theta, 800, {.forwards = false, .lead = 0.2}, false);

	score_pin_on_goal(claw_position-350, 100);

	/////////////////////////////////////////////////////////////
	// Grab the 2nd pin from the field
	/////////////////////////////////////////////////////////////
	// drive and reset the slides
	y = home? -43 : -43;
	chassis.moveToPose(x, y, theta, 900, {.forwards = true, .minSpeed = 10}, false);
	slides_go_to(0, -70);

	// go in front of the pin and cup
	theta = home? 124 : -124;
	chassis.turnToHeading(theta, 600, {.minSpeed = 10});

	x = home? -33 : 34;
	y = home? -29 : -28;
	chassis.moveToPose(x, y, theta, 1100, {.forwards = false});

	theta += home? 90 : -90;
	find_and_clip_pin(theta, 15);

	/////////////////////////////////////////////////////////////
	// Score on the alliance goal
	/////////////////////////////////////////////////////////////
	claw_position += 300;
	slides_go_to(claw_position, 127);

	// go in front of the alliance goal
	theta = home? -110 : 110;
	chassis.turnToHeading(theta, 600, {.minSpeed = 10}, false);

	x = home? -28 : 28;
	y = home? -11 : -12;
	theta = home? -90 : 90;
	chassis.moveToPose(x, y, theta, 1100, {.forwards = false, .lead = 0.2}, false);

	score_pin_on_goal(claw_position-350, 100);

	/////////////////////////////////////////////////////////////
	// Go to the match loader
	/////////////////////////////////////////////////////////////
	if(home) {
		chassis.moveToPose(-58, -8, -90, 1500, {.forwards = true, .minSpeed = 10});
		slides_go_to(0, -60, false);
		chassis.turnToHeading(180, 1000, {.minSpeed = 8}, false);
	}
	else {
		chassis.moveToPose(chassis.getPose().x+22, -4, 90, 2500, {.forwards = true, .minSpeed = 30});
		slides_go_to(0, -60, false);
		chassis.turnToHeading(-108, 1000, {.minSpeed = 8}, false);
	}
}

	master.print(2, 0, "Auto Time: %.1f sec     ", (pros::millis() - begin) / 1000.0);
	brain.print(9, 32, 0xc0c000, " Time: %.1f sec", (pros::millis() - begin) / 1000.0);
	slides_go_to(0, -70);
	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
}

/******************************************************************************
 * Runs in driver control
 ******************************************************************************/
void opcontrol() {
	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
	slide1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	slide2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	side_toggle1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	side_toggle2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

	master.button_pressed(adlib::BUTTON_B, []() {
		move_slides(127);
	});
	master.button_released(adlib::BUTTON_B, []() {
		move_slides(10);
	});
	master.button_pressed(adlib::BUTTON_R1, []() {
		move_slides(80);
	});
	master.button_released(adlib::BUTTON_R1, []() {
		move_slides(10);
	});

	master.button_pressed(adlib::BUTTON_DOWN, []() {
		// don't move down if already at bottom
		if(slide1.get_position() <= 0)
			return;

		move_slides(-40);
	});
	master.button_released(adlib::BUTTON_DOWN, []() {
		// if the slides are above 800, keep a little power to hold it up
		if(slide1.get_position() >= 800)
			move_slides(10);
		else
			move_slides(0);
	});
	master.button_pressed(adlib::BUTTON_R2, []() {
		// don't move down if already at bottom
		if(slide1.get_position() <= 0)
			return;

		move_slides(-40);
	});
	master.button_released(adlib::BUTTON_R2, []() {
		// if the slides are above 800, keep a little power to hold it up
		if(slide1.get_position() >= 800)
			move_slides(10);
		else
			move_slides(0);
	});

	master.button_pressed(adlib::BUTTON_Y, []() {
		claw_clip.toggle();
	});

	master.button_pressed(adlib::BUTTON_RIGHT, []() {
		side_toggle();
	});
	master.button_pressed(adlib::BUTTON_LEFT, []() {
		reset_slides(0);
	});

	master.button_pressed(adlib::BUTTON_A, []() {
		slides_move_absolute(540, 127);
		move_slides(10);
	});
	master.button_pressed(adlib::BUTTON_X, []() {
		slides_move_absolute(370, -70);
		pros::delay(100);
		claw_clip.release();
	});

	reset_slides(0);
	chassis.setPose(0, 0, 0);
	start_slides_protection();
	toggle_lift.press();

	int curTime, lastTime = 0;
	lemlib::Timer timer(DRIVER_TIME*1000);

	// loop forever
	while (true) {
		// update timer and display time left every second
		curTime = (timer.getTimeLeft() + 999) / 1000;	//get time left in seconds
		if(curTime != lastTime) {
			master.print(1, 10, "%02d:%02d ", curTime/60, curTime%60);
			lastTime = curTime;

			if(curTime == RUMBLE_TIME)
				master.rumble(".-.-.-");
		}

		// get left y and right x joystick positions
		int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
		// drivetrain movement
		chassis.arcade(leftY, rightX);

		pros::delay(25);
	}
}
