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

enum Timers {
	DRIVER_TIME			= 60,
	RUMBLE_TIME			= 5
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
#define PORT_DISTANCE_FRONT			6

#define PORT_PNEUMATIC_CLIP			'A'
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
adlib::Distance distance_front(PORT_DISTANCE_FRONT, "DistanceF");

//Claw Pnuematic
adlib::ADIDigitalOut claw_clip(PORT_PNEUMATIC_CLIP);
adlib::ADIDigitalOut toggle_lift(PORT_PNEUMATIC_LIFT);

// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor
//pros::Rotation horizontalEnc(20);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
adlib::Rotation verticalEnc(PORT_ROTATION_ODOM, "Tracking");
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
// lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_275, -5.75);
// vertical tracking wheel. 2" diameter, 0.344" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -0.266);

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
	0, // integral gain (kI)
	50, // derivative gain (kD)
	3, // anti windup
	1, // small error range, in inches
	100, // small error range timeout, in milliseconds
	3, // large error range, in inches
	500, // large error range timeout, in milliseconds
	20 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(
	1.8, // proportional gain (kP)
	0, // integral gain (kI)
	15, // derivative gain (kD)
	2, // anti windup
	0.5, // small error range, in degrees
	200, // small error range timeout, in milliseconds
	1.5, // large error range, in degrees
	500, // large error range timeout, in milliseconds
	0 // maximum acceleration (slew)
);

// sensors for odometry
lemlib::OdomSensors sensors(
	&vertical, // vertical tracking wheel
	nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
	nullptr, // horizontal tracking wheel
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

adlib::Brain::Button brain_button_cfg ("Skills", 0xffff00, 0x000000, 40, 175, 132, 40, 0, true);

/******************************************************************************
 * initialization code
 ******************************************************************************/
void initialize() {
	override_initialize(brain, master, "Skills - Good Luck!");
	brain.print(11, 28, 0x00B0FF, "%s", brain.get_timestamp(__DATE__, __TIME__));

	claw_clip.press();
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
	lemlib::Pose pose = chassis.getPose();
	double x, y, theta;
	int claw_position;
	bool home = true;

	// Set the Pose
	chassis.setPose(0, 0, 0);
	// Reset slides
	reset_slides(false, 300);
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
	// Match Loading + Scoring
	/////////////////////////////////////////////////////////////
	int num_of_pins_on_alliance = 3;

	for(int i=0; i<=num_of_pins_on_alliance; i++) {
		claw_position += 300;

		// Back up from goal
		chassis.moveToPose(chassis.getPose().x-40, -15, -90, 5000, {.forwards = true, .minSpeed = 50});
		chassis.waitUntilDone();
		slides_go_to(0, -70);

		// drive to the wall
		move_to_wall(MOVE_IN_X, 50);
		
		// reset position
		pose = chassis.getPose();
		chassis.setPose(0, pose.y, -90);

		// drive to the loader, and clip the pin and cup
		chassis.moveToPose(5.5, pose.y, -90, 500, {.forwards = false, .minSpeed = 12});
		chassis.turnToHeading(180, 1000, {.minSpeed = 30, .earlyExitRange = 5});
		chassis.moveToPose(6.5, 2, 180, 1000, {.forwards = false, .minSpeed = 50});
		chassis.waitUntilDone();
		move_to_wall(MOVE_IN_Y, 50);

		// indicate that the robot is ready to load a pin
		side_toggle1.move_absolute(90*2.5, 127);
		side_toggle2.move_absolute(90*2.5, 127);

		// loading
		if(i == num_of_pins_on_alliance) {	// load a pin only
			pros::delay(400);
			claw_clip.press();
			pros::delay(1500);		//Alvin: we may reduce this time to 1500
		}
		else {
			pros::delay(450);		//Alvin: we may reduce this time to 500
			claw_clip.press();
			pros::delay(100);
		}

		pose = chassis.getPose();
		chassis.setPose(pose.x, 0, pose.theta);

		// reset the side toggle, and ready to depart
		side_toggle1.move_absolute(0, 127);
		side_toggle2.move_absolute(0, 127);

		if(i == num_of_pins_on_alliance)
			break;

		// going to goal
		chassis.moveToPose(6.5, -12, 180, 1500, {.forwards = true, .minSpeed = 30, .earlyExitRange = 2});
		chassis.turnToHeading(-90, 1000, {.minSpeed = 8});

		slides_go_to(claw_position, 127);
		chassis.moveToPose(38, -12, -90, 1500, {.forwards = false, .minSpeed = 10});
		chassis.waitUntilDone();

		// score the pin + cup on the alliance goal
		score_pin_on_goal(claw_position-500);
	}

	int num_of_pins_on_middle = 3;

	for(int i=0; i<num_of_pins_on_middle; i++) {
		if(i == 0)
			claw_position = 450;
		else
			claw_position += 300;

		if(i != 0) {
			// Back up from goal
			chassis.moveToPose(chassis.getPose().x-40, chassis.getPose().y+40, -45, 5000, {.forwards = true, .minSpeed = 60});
			chassis.waitUntilDone();
			slides_go_to(0, -70);

			chassis.turnToHeading(-90, 400, {.minSpeed = 10});
			chassis.waitUntilDone();
			move_to_wall(MOVE_IN_X, 50);

			// reset position
			pose = chassis.getPose();
			chassis.setPose(0, pose.y, -90);

			// drive to the loader, and clip the pin and cup
			chassis.moveToPose(5.5, pose.y, -90, 1000, {.forwards = false, .minSpeed = 10});
			chassis.turnToHeading(180, 1000, {.minSpeed = 30, .earlyExitRange = 5});
			chassis.moveToPose(6, 2, 180, 1000, {.forwards = false, .minSpeed = 50});
			chassis.waitUntilDone();
			move_to_wall(MOVE_IN_Y, 50);

			// indicate that the robot is ready to load a pin
			side_toggle1.move_absolute(90*2.5, 127);
			side_toggle2.move_absolute(90*2.5, 127);

			// loading
			pros::delay(600);

			claw_clip.press();
			pros::delay(200);
			pose = chassis.getPose();
			chassis.setPose(pose.x, 0, pose.theta);

			// reset the side toggle, and ready to depart
			side_toggle1.move_absolute(0, 127);
			side_toggle2.move_absolute(0, 127);
		}

		chassis.moveToPose(6.5, -13, 180, 1500, {.forwards = true, .minSpeed = 30, .earlyExitRange = 2});
		chassis.turnToHeading(-50, 1000, {.maxSpeed = 70, .minSpeed = 8});
		slides_go_to(claw_position, i == 0? 60 : 127);
		chassis.moveToPose(68, -58, -45, 2500, {.forwards = false, .maxSpeed = 80, .minSpeed = 10});
		chassis.waitUntilDone();

		if(i == 0) {
			chassis.tank(-50, -50);
			slides_move_absolute(370, -70);
			pros::delay(100);
			claw_clip.release();
			pros::delay(300);
			chassis.tank(0, 0);
		}
		else {
			score_pin_on_goal(claw_position-500);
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

	master.button_pressed(adlib::BUTTON_A, []() {
		slides_move_absolute(540, 127);
		move_slides(10);
	});
	master.button_pressed(adlib::BUTTON_X, []() {
		slides_move_absolute(370, -70);
		pros::delay(100);
		claw_clip.release();
	});

	reset_slides(false, 250);
	start_slides_protection();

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
