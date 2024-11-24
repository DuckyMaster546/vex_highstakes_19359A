#include "lemlib/api.hpp"
#include "main.h"

pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::ADIDigitalOut clamp{'A'};
pros::ADIDigitalOut frontintakeLift{'B'};
pros::ADIDigitalOut climbHolder{'D'};
pros::ADIDigitalOut doinker{'E'}; // corner ring scooper
pros::Motor frontIntakeConveyor(11);
pros::Motor conveyorLift(12);
pros::Distance distanceSensor(10);
pros::Imu inertialSensor(1);
int clampStatus = 0;
int frontIntakeLiftStatus = 0;
int conveyorLiftStatus = 0;

int autoIntakeStatus = 0;
int autoIntakeBackStartTime;
int autoIntakeDetectTime;

bool doinkerStatus = false;

const int autoIntakeFlickBackMaxTime = 250; // in driver ctrl for auto intake macro when detected ring of opposite color, how long to jerk backwards for (ms)
const int autoIntakeFlickBackDelay = 35; // how long after detect opp ring to start flick

const int autoIntakeWallStakeMaxTime = 2000;
const int autoIntakeWallStakeDelay = 180;

bool intakeBtnPressed = false;
bool intakeBackBtnPressed = false;

auto drive_gearset = pros::v5::MotorGears::ratio_6_to_1;

// left motor group
pros::MotorGroup left_motor_group({-18, -19, -20}, drive_gearset);
// right motor group
pros::MotorGroup right_motor_group({15, 16, 17}, drive_gearset);

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motor_group,		  // left motor group
							  &right_motor_group,		  // right motor group
							  12.0 + (6.5/16.0),						  // inch track width
							  lemlib::Omniwheel::NEW_275, // using new 2.75" omnis
							  450,						  // drivetrain rpm is 450
							  2							  // horizontal drift is 2 (for now)
);

lemlib::TrackingWheel odomVertical(&pros::Rotation(0), 2, 0, 450); // TODO: change port & distance
lemlib::TrackingWheel odomHorizontal(&pros::Rotation(0), 2, 0, 450); // TODO: change port & distance

lemlib::OdomSensors sensors(&odomVertical,		// vertical tracking wheel 1
							nullptr,			// vertical tracking wheel 2
							&odomHorizontal,	// horizontal tracking wheel 1
							nullptr,			// horizontal tracking wheel 2, set to nullptr as we don't have a second one
							&inertialSensor		// inertial sensor
);

// lateral PID controller
lemlib::ControllerSettings lateral_controller(15,// proportional gain (kP)
											  0,   // integral gain (kI)
											  3,   // derivative gain (kD)
											  3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(5,   // proportional gain (kP)
											  0,   // integral gain (kI)
											  38,  // derivative gain (kD) // 37 is a tiny bit too high, 35 is a tiny bit too low, 36 still undershoots by a tiny bit, so does 36.5 (this comment was added before adjusting the next vars)
											  3,   // anti windup
											  1,   // small error range, in degrees
											  100, // small error range timeout, in milliseconds
											  3,   // large error range, in degrees
											  500, // large error range timeout, in milliseconds
											  20	   // maximum acceleration (slew)
);

lemlib::Chassis chassis(drivetrain,			// drivetrain settings
						lateral_controller, // lateral PID settings
						angular_controller, // angular PID settings
						sensors				// odometry sensors
);

void initialize()
{
	climbHolder.set_value(true);
	conveyorLift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	pros::lcd::initialize(); // initialize brain screen
	// print position to brain screen
	pros::Task screen_task([&]()
						   {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // delay to save resources
            pros::delay(20);
        } });
};

void disabled() {}

void competition_initialize() {}

void auton_init() {
	chassis.calibrate(true);
	conveyorLift.move_relative(90*900.0/360.0, 200);
	frontintakeLift.set_value(true);
}

void auton_positive_red_OLD() {
	// THIS IS THE OLD UNFINISHED ROUTE BEFORE THE GAME MANUAL CHANGE
	int timeoutMultiplier = 4; //testing
	chassis.setPose(-50, -36, 270); // set starting position
	chassis.moveToPoint(-12, -36, 3000*timeoutMultiplier, {.forwards = false});
	chassis.turnToPoint(0, -48, 1000*timeoutMultiplier, {.forwards = false});
	chassis.moveToPoint(-5, -43, 2000*timeoutMultiplier, {.forwards = false}, false);
	// chassis.moveToPose(-5, -43, 130, 2000*timeoutMultiplier, {.forwards = false}, false); // <-- wrote this last meeting but didn't test
	clamp.set_value(true);
	frontIntakeConveyor.move_velocity(-600);
	pros::delay(200*timeoutMultiplier);
	chassis.turnToPoint(-24, -48, 1000*timeoutMultiplier, {.forwards = true, .direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE});
	chassis.moveToPoint(-24, -48, 2000*timeoutMultiplier, {.forwards = true});
	pros::delay(2000*timeoutMultiplier);
	clamp.set_value(false);
	frontIntakeConveyor.move_velocity(0);
	chassis.turnToPoint(-24, -24, 1000*timeoutMultiplier, {.forwards = false, .direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE});
	chassis.moveToPose(-24, -36, 0, 3000*timeoutMultiplier, {.forwards = false}, false);
	clamp.set_value(true);
	chassis.turnToPoint(-48, 0, 1000*timeoutMultiplier, {.forwards = true, .direction = lemlib::AngularDirection::CW_CLOCKWISE});
	frontIntakeConveyor.move_velocity(-600);
	chassis.moveToPoint(-42, -6, 2000*timeoutMultiplier, {.forwards = true}, false);
	pros::delay(2000*timeoutMultiplier);
	chassis.turnToHeading(90, 1000*timeoutMultiplier, {.direction = lemlib::AngularDirection::CW_CLOCKWISE});
	frontIntakeConveyor.move_velocity(0);
	chassis.moveToPoint(-24, 9, 3000*timeoutMultiplier, {.forwards = true}, false);
}

auto dir_ccw = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;
auto dir_cw = lemlib::AngularDirection::CW_CLOCKWISE;

void auton_positive_red() {
	int timeoutMultiplier = 1;
	chassis.setPose(-55, -62.125, 270);
	chassis.moveToPose(-24.465217657, -62.125, 270, 2000*timeoutMultiplier, {.forwards=false, .maxSpeed=80, .minSpeed=60});
	chassis.waitUntilDone();

	chassis.turnToPoint(0, -48, 300*timeoutMultiplier, {.forwards=false, .direction=dir_ccw}); // face the stake in the middle

	// move to first stake
	chassis.moveToPose(-9.09326674 + 0.8660254038, 		-53.25 + 0.5, 		60+180, 1100*timeoutMultiplier, {.forwards=false, .maxSpeed=60});
	chassis.moveToPose(-9.09326674 + 0.8660254038*3.5, 	-53.25 + 0.5*3.5, 	60+180, 600*timeoutMultiplier, {.forwards=false, .maxSpeed=20});
	chassis.waitUntil(18.75 - 0);

	clamp.set_value(true);
	frontIntakeConveyor.move_velocity(-600); // start intake before getting to ring

	chassis.turnToHeading(289.4, 800*timeoutMultiplier, {.direction=dir_cw, .maxSpeed=35}); // face the ring that is at (-24, -48)

	chassis.moveToPose(-21.5, -49, 289.4, 1100*timeoutMultiplier, {.forwards=true, .maxSpeed=90}); // move to rings
	chassis.waitUntil(13.7923392703 - 3.5); // do below line partway through finishing last move

	pros::delay(400*timeoutMultiplier);
	frontintakeLift.set_value(false); // lift the intake so it doesn't collect the blue ring, also prevents jamming

	pros::delay(1200*timeoutMultiplier); // time taken to intake; wait while intaking to let the ring go onto stake
	clamp.set_value(false); // let go of the stake

	chassis.moveToPose(-21.5, -49, 289.4, 200*timeoutMultiplier, {.forwards=true, .maxSpeed=20}); // move to rings TEST AND CHANGE DELAY TIME BECAUSE IT'S ALREADY THERE ...


	pros::delay(500*timeoutMultiplier); // wait for a little
	chassis.turnToHeading(180, 900*timeoutMultiplier, {.direction=dir_ccw, .maxSpeed=90}, false); // face the second stake (which is at -24, -24)

	chassis.setPose(-24, -49, 180);

	chassis.moveToPose(-24, -32, 180, 1000*timeoutMultiplier, {.forwards=false}); // move to second stake ^
	chassis.moveToPose(-24, -28, 180, 700*timeoutMultiplier, {.forwards=false, .maxSpeed=20}); // move to second stake ^
	chassis.waitUntil(16.1941347407 - 1);

	clamp.set_value(true); // grab the stake

	pros::delay(250*timeoutMultiplier);

	// the set pose is not at its actual position but we are "tricking" it due to a motion problem

	chassis.setPose(-24, -19, 180); // update pose due to turning problems that occur otherwise

	chassis.turnToHeading(-38.198685176, 1000*timeoutMultiplier, {.direction=dir_cw, .maxSpeed=80}, false); // face last rings

	frontIntakeConveyor.move_velocity(-600); // start intaking

	chassis.moveToPoint(chassis.getPose().x - 24.0 * 2/3, chassis.getPose().y + 30.5 * 2/3, 950*timeoutMultiplier, {.forwards=true, .maxSpeed=100}, false); // move towards rings that are at (-48, 0)

	chassis.turnToHeading(chassis.getPose().theta - 5, 350*timeoutMultiplier, {.direction=dir_ccw});

	frontintakeLift.set_value(true); // put down intake

	pros::delay(400*timeoutMultiplier);

	chassis.moveToPose(-12, 0, 90, 5000*timeoutMultiplier, {.forwards=true, .minSpeed=127, .earlyExitRange=7.5}); // contact ladder



	// //home

	// pros::delay(6000);

	// clamp.set_value(false);
	// frontintakeLift.set_value(false);
	// chassis.turnToPoint(-55, -62.125, 1000*timeoutMultiplier);
	// chassis.moveToPoint(-55, -62.125, 10000*timeoutMultiplier, {.forwards=true, .maxSpeed=30});
	// chassis.turnToHeading(270, 1000*timeoutMultiplier);
}

void auton_negative_red() {
	int timeoutMultiplier = 1;
	chassis.setPose(-55, 42, -90);

	chassis.turnToHeading(-60, 750*timeoutMultiplier, {.direction=dir_cw, .maxSpeed=70}); // face first stake

	chassis.moveToPose(-35.2141, 								30.5766, 								-60, 1500*timeoutMultiplier, {.forwards=false, .maxSpeed=60}); // move towards stake
	chassis.moveToPose(-35.2141 + 5.5 * cos(30 * M_PI / 180), 	30.5766 - 5.5 * sin(30 * M_PI / 180), 	-60, 600*timeoutMultiplier, {.forwards=false, .maxSpeed=20}, false); // move small distance slower

	// chassis.turnToHeading(chassis.getPose().theta + 10, 1000*timeoutMultiplier, {.maxSpeed=30}, false);

	clamp.set_value(true); // clamp first stake

	pros::delay(250);

	conveyorLift.move_relative(90*900.0/360.0, 200);

	// chassis.turnToHeading(chassis.getPose().theta - 10, 1000*timeoutMultiplier, {.maxSpeed=30}, false);

	frontIntakeConveyor.move_velocity(-600); // start intake

	pros::delay(800);

	chassis.moveToPose(-24 - 2, 24 + 1.1547, -60, 750*timeoutMultiplier, {.forwards=false, .maxSpeed=60});

	chassis.turnToHeading(0, 700*timeoutMultiplier, {.direction=dir_cw}, false); // turn towards first ring stack

	chassis.setPose(-24, 24, 0);

	frontintakeLift.set_value(true);
	chassis.moveToPose(-24, 48-8, 0, 1500*timeoutMultiplier, {.minSpeed=100}, false); // move towards first ring stack

	pros::delay(700*timeoutMultiplier); // delay for getting bottom ring latched on
	frontintakeLift.set_value(false); // lift intake so it doesn't get the other ring
	chassis.moveToPose(-24, 48, 0, 300*timeoutMultiplier, {.minSpeed=100}, false); // move towards first ring stack
	pros::delay(100*timeoutMultiplier); // wait for intake to be done

	// frontIntakeConveyor.move_velocity(0); // stop intake

	chassis.turnToHeading(100, 700*timeoutMultiplier, {.direction=dir_cw, .maxSpeed=90}, false);

	frontintakeLift.set_value(true);

	chassis.setPose(-24, 48, 100);

	frontIntakeConveyor.move_velocity(-600); // start intake


	float a1 = -8;
	float d1 = 11;
	float a2 = 15;
	float d2 = 12;

	// weou weou
	chassis.moveToPose(-24 + cos(a1 * M_PI / 180) * d1, 48 - sin(a1 * M_PI / 180) * d1, a1 + 90, 1000 * timeoutMultiplier, {.maxSpeed=90});
	pros::delay(600);
	chassis.moveToPose(-24, 48, 90 + a1, 800 * timeoutMultiplier, {.forwards=false, .maxSpeed=80});

	// vrrp
	chassis.turnToHeading(90 + a2, 600*timeoutMultiplier, {.direction=dir_cw});

	// weou weou
	chassis.moveToPose(-24 + cos(a2 * M_PI / 180) * d2, 48 - sin(a2 * M_PI / 180) * d2, 90 + a2, 1000 * timeoutMultiplier, {.maxSpeed=90});
	pros::delay(600);

	chassis.moveToPose(-16, 48, 135, 850 * timeoutMultiplier, {.forwards=false, .maxSpeed=80});

	chassis.moveToPose(0, 0, 135, 5000*timeoutMultiplier, {.minSpeed=127}, false);

	pros::delay(1000);

	frontIntakeConveyor.move_velocity(0);

	return;
}


void auton_positive_blue() {
	int timeoutMultiplier = 1;
	chassis.setPose(-(-55), -62.125, -(270));
	chassis.moveToPose(-(-24.465217657), -62.125, -(270), 2000*timeoutMultiplier, {.forwards=false, .maxSpeed=65, .minSpeed=60});
	chassis.waitUntilDone();

	chassis.turnToPoint(-(0), -48, 300*timeoutMultiplier, {.forwards=false, .direction=(dir_cw)}); // face the stake in the middle

	// move to first stake
	chassis.moveToPose(-(-9.09326674 + 0.8660254038), 		-53.25 + 0.5, 		-(60+180), 1100*timeoutMultiplier, {.forwards=false, .maxSpeed=60});
	chassis.moveToPose(-(-9.09326674 + 0.8660254038*3), 	-53.25 + 0.5*3, 	-(60+180), 600*timeoutMultiplier, {.forwards=false, .maxSpeed=20});
	chassis.waitUntil(18.75 - 0);

	clamp.set_value(true);
	frontIntakeConveyor.move_velocity(-600); // start intake before getting to ring

	chassis.turnToHeading(-(289.4), 800*timeoutMultiplier, {.direction=(dir_ccw), .maxSpeed=35}); // face the ring that is at (-24, -48)

	chassis.moveToPose(-(-21.5), -49, -(289.4), 1100*timeoutMultiplier, {.forwards=true, .maxSpeed=90}); // move to rings
	chassis.waitUntil(13.7923392703 - 3.5); // do below line partway through finishing last move

	pros::delay(550*timeoutMultiplier);
	frontintakeLift.set_value(false); // lift the intake so it doesn't collect the blue ring, also prevents jamming

	pros::delay(1000*timeoutMultiplier); // time taken to intake; wait while intaking to let the ring go onto stake
	clamp.set_value(false); // let go of the stake

	chassis.moveToPose(-(-21.5), -49, -(289.4), 200*timeoutMultiplier, {.forwards=true, .maxSpeed=20}); // move to rings TEST AND CHANGE DELAY TIME BECAUSE IT'S ALREADY THERE ...

	chassis.moveToPose(22.5, -49, -(289.4), 200*timeoutMultiplier, {.forwards=true, .maxSpeed=20});


	pros::delay(500*timeoutMultiplier); // wait for a little
	chassis.turnToHeading(-(180), 900*timeoutMultiplier, {.direction=(dir_cw), .maxSpeed=90}, false); // face the second stake (which is at -24, -24)

	chassis.setPose(-(-24), -49, -(180));

	chassis.moveToPose(-(-24), -32, -(180), 900*timeoutMultiplier, {.forwards=false}); // move to second stake ^
	chassis.moveToPose(-(-24), -27/*original -29*/, -(180), 500*timeoutMultiplier, {.forwards=false, .maxSpeed=20}); // move to second stake ^
	chassis.waitUntil(16.1941347407 - 1);

	clamp.set_value(true); // grab the stake

	conveyorLift.move_relative(45*900.0/360.0, 200);

	pros::delay(125*timeoutMultiplier);

	// the set pose is not at its actual position but we are "tricking" it due to a motion problem

	chassis.setPose(-(-24), -18/*original 20*/, -(180)); // update pose due to turning problems that occur otherwise

	chassis.turnToHeading(-(-38.198685176), 850*timeoutMultiplier, {.direction=(dir_ccw), .maxSpeed=80}, false); // face last rings

	frontIntakeConveyor.move_velocity(-600); // start intaking

	chassis.moveToPoint(chassis.getPose().x - (- 24.0 * 2/3), chassis.getPose().y + (30.5 * 2/3), 850*timeoutMultiplier, {.forwards=true, .maxSpeed=100}, false); // move towards rings that are at (-48, 0)

	chassis.turnToHeading(chassis.getPose().theta - 5/*didn't change this from red*/, 350*timeoutMultiplier, {.direction=dir_ccw});

	frontintakeLift.set_value(true); // put down intake

	pros::delay(400*timeoutMultiplier);

	chassis.moveToPose(-(-12), 0, -(90), 5000*timeoutMultiplier, {.forwards=true, .minSpeed=127, .earlyExitRange=7.5}); // contact ladder



	// //home

	// pros::delay(6000);

	// clamp.set_value(false);
	// frontintakeLift.set_value(false);
	// chassis.turnToPoint(-55, -62.125, 1000*timeoutMultiplier);
	// chassis.moveToPoint(-55, -62.125, 10000*timeoutMultiplier, {.forwards=true, .maxSpeed=30});
	// chassis.turnToHeading(270, 1000*timeoutMultiplier);
}

void auton_negative_blue() {
	int timeoutMultiplier = 1;
	chassis.setPose(-(-55), 42, -(-90));

	chassis.turnToHeading(-(-60), 750*timeoutMultiplier, {.direction=(dir_ccw), .maxSpeed=70}); // face first stake

	chassis.moveToPose(-(-35.2141), 								30.5766, 								-(-60), 1500*timeoutMultiplier, {.forwards=false, .maxSpeed=60}); // move towards stake
	chassis.moveToPose(-(-35.2141 + 5.5 * cos(30 * M_PI / 180)), 	30.5766 - 5.5 * sin(30 * M_PI / 180), 	-(-60), 600*timeoutMultiplier, {.forwards=false, .maxSpeed=20}, false); // move small distance slower

	// chassis.turnToHeading(chassis.getPose().theta + 10, 1000*timeoutMultiplier, {.maxSpeed=30}, false);

	clamp.set_value(true); // clamp first stake

	pros::delay(250);

	conveyorLift.move_relative(90*900.0/360.0, 200);

	// chassis.turnToHeading(chassis.getPose().theta - 10, 1000*timeoutMultiplier, {.maxSpeed=30}, false);

	frontIntakeConveyor.move_velocity(-600); // start intake

	pros::delay(800);

	chassis.moveToPose(-(-24 - 2), 24 + 1.1547, -(-60), 750*timeoutMultiplier, {.forwards=false, .maxSpeed=60});

	chassis.turnToHeading(-(0), 700*timeoutMultiplier, {.direction=(dir_ccw)}, false); // turn towards first ring stack

	chassis.setPose(-(-24), 24, -(0));

	frontintakeLift.set_value(true);
	chassis.moveToPose(-(-24), 48-8, -(0), 1500*timeoutMultiplier, {.minSpeed=100}, false); // move towards first ring stack

	pros::delay(900*timeoutMultiplier); // delay for getting bottom ring latched on
	frontintakeLift.set_value(false); // lift intake so it doesn't get the other ring
	chassis.moveToPose(-(-24), 48, -(0), 400*timeoutMultiplier, {.minSpeed=100}, false); // move towards first ring stack
	pros::delay(300*timeoutMultiplier); // wait for intake to be done

	// frontIntakeConveyor.move_velocity(0); // stop intake

	chassis.turnToHeading(-(100), 800*timeoutMultiplier, {.direction=(dir_ccw), .maxSpeed=70}, false);

	frontintakeLift.set_value(true);

	chassis.setPose(-(-24), 48, -(100));

	frontIntakeConveyor.move_velocity(-600); // start intake


	float a1 = -8;
	float d1 = 12;
	float a2 = 18;
	float d2 = 16;

	// weou weou
	chassis.moveToPose(-(-24 + cos(a1 * M_PI / 180) * d1), 48 - sin(a1 * M_PI / 180) * d1, -(a1 + 90), 1000 * timeoutMultiplier, {.maxSpeed=90});
	pros::delay(600);
	chassis.moveToPose(-(-24), 48, -(90 + a1), 800 * timeoutMultiplier, {.forwards=false, .maxSpeed=40});

	// vrrp
	chassis.turnToHeading(-(90 + a2), 600*timeoutMultiplier);

	// weou weou
	chassis.moveToPose(-(-24 + cos(a2 * M_PI / 180) * d2), 48 - sin(a2 * M_PI / 180) * d2, -(90 + a2), 1000 * timeoutMultiplier, {.maxSpeed=90});
	pros::delay(750);

	chassis.moveToPose(-(-16), 48, -(135), 850 * timeoutMultiplier, {.forwards=false, .maxSpeed=40});

	chassis.moveToPose(-(0), 0, -(135), 5000*timeoutMultiplier, {.minSpeed=127}, false);

	pros::delay(1000);

	frontIntakeConveyor.move_velocity(0);

	return;
}

void auton_skills() {
	int timeoutMultiplier = 1;
	chassis.setPose(-62.5, 0, 90);
	chassis.turnToHeading(75, 2000*timeoutMultiplier, {.direction=dir_ccw}, false);

	frontIntakeConveyor.move_velocity(-600); // score onto wall stake
	pros::delay(500); // wait for score

	// 1st Stake

	chassis.turnToHeading(90, 1000*timeoutMultiplier, {.direction=dir_cw});

	chassis.moveToPose(-48, 0, 90, 1000*timeoutMultiplier, {.forwards=true});

	chassis.turnToHeading(180, 2000*timeoutMultiplier, {.direction=dir_cw});

	chassis.moveToPose(-48, 	11, 	180, 2000*timeoutMultiplier, {.forwards=false, .maxSpeed=70}); // moves towards first stake
	chassis.moveToPose(-48, 	15.5, 	180, 2000*timeoutMultiplier, {.forwards=false, .maxSpeed=20}, false); // moves towards first stake slow

	clamp.set_value(true); // clamp first stake
	pros::delay(200);

	chassis.moveToPose(-54.6967, 54.6967, 135, 1000*timeoutMultiplier, {.forwards=false, .minSpeed=127});  // move towards corner 
	clamp.set_value(false); // 1st Stake in Red Negative Corner Done

	// 2nd Stake

	chassis.moveToPose(6.43078, 48, -90, 3000*timeoutMultiplier, {.forwards=false, .minSpeed=100}); // move partway to next stake

	chassis.turnToHeading(-60, 1000*timeoutMultiplier, {.direction=dir_cw});

	chassis.moveToPose(36.74167, 30.5, -60, 2000*timeoutMultiplier, {.forwards=false, .maxSpeed=80}); // moves towards second stake
	chassis.moveToPose(40.6388, 28.25, -60, 1000*timeoutMultiplier, {.forwards=false, .maxSpeed=20}); // moves towards second stake slow

	clamp.set_value(true); // clamp second stake
	pros::delay(200);

}

void autonomous() {
	auton_init();

	// auton_positive_red();
	// auton_negative_red();x    x

	// auton_positive_blue();
	auton_negative_blue();
}

void opcontrol()
{
	chassis.calibrate(false);
	frontintakeLift.set_value(false);
	clamp.set_value(false);
	conveyorLift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

	// loop forever
	while (true)
	{

		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1))
		{
			if (clampStatus == 0)
			{
				clampStatus = 1;
				clamp.set_value(true);
			}
			else if (clampStatus == 1)
			{
				clampStatus = 0;
				clamp.set_value(false);
			};
		};

		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1))
		{
			if (frontIntakeLiftStatus == 0)
			{
				frontIntakeLiftStatus = 1;
				frontintakeLift.set_value(true);
			}
			else if (frontIntakeLiftStatus == 1)
			{
				frontIntakeLiftStatus = 0;
				frontintakeLift.set_value(false);
			};
		}

		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT))
		{
			conveyorLift.move_velocity(100);
		}
		else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN))
		{
			conveyorLift.move_velocity(-100);
		}
		else
		{
			conveyorLift.move_velocity(0);
		}

		bool intakeBtnTemp = (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) || controller.get_digital(pros::E_CONTROLLER_DIGITAL_B));
		if (intakeBtnTemp != intakeBtnPressed) {
			intakeBtnPressed = intakeBtnTemp;
			if (intakeBtnPressed) {
				autoIntakeStatus = 1;
			}
			else {
				autoIntakeStatus = 0;
			}
		}

		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2) != intakeBackBtnPressed) {
			intakeBackBtnPressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
			if (intakeBackBtnPressed) {
				autoIntakeStatus = -1;
			}
			else {
				autoIntakeStatus = 0;
			}
		}

		// DONT USE THE LIGHT! cuz it throws off the color detection
		// if (autoIntakeStatus == 0) {
		// 	opticalSensor.set_led_pwm(0);
		// }
		// else {
		// 	opticalSensor.set_led_pwm(50);
		// }

		// if (autoIntakeStatus != 1) {
		// 	controller.print(0, 0, "not 1");
		// }

		if (autoIntakeStatus == 1) {
			// automatic intake
			// controller.print(0, 0, "1!!!!");
			if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
				frontIntakeConveyor.move_velocity(-125);
			}
			else {
				frontIntakeConveyor.move_velocity(-600);
			}

			double distance = distanceSensor.get_distance(); // detect distance the distance sensor is seeing

			if (distance < 5) {
				if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
					autoIntakeStatus = 4;
				}
			}
		}
		else if (autoIntakeStatus == 0) {
			frontIntakeConveyor.move_velocity(0);
			// // manual intake control
			// if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2))
			// {
			// 	frontIntakeConveyor.move_velocity(-600);
			// }
			// else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
			// {
			// 	frontIntakeConveyor.move_velocity(600);
			// }
			// else
			// {
			// 	frontIntakeConveyor.move_velocity(0);
			// }
		}
		else if (autoIntakeStatus == -1) {
			frontIntakeConveyor.move_velocity(600);
		}
		else if (autoIntakeStatus == 2) {
			int delayMultiplier = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B) ? 7 : 1;
			if (pros::millis() - autoIntakeDetectTime > autoIntakeFlickBackDelay * delayMultiplier) {
				frontIntakeConveyor.move_velocity(600);
				autoIntakeStatus = 3;
				autoIntakeBackStartTime = pros::millis();
			}
		}
		else if (autoIntakeStatus == 3) {
			if (pros::millis() - autoIntakeBackStartTime > autoIntakeFlickBackMaxTime) {
				autoIntakeStatus = 1;
			}
		}
		else if (autoIntakeStatus == 4) {
			frontIntakeConveyor.move_velocity(-75);
			autoIntakeBackStartTime = pros::millis();
			autoIntakeStatus = 5;
		}
		else if (autoIntakeStatus == 5) {
			if (pros::millis() - autoIntakeBackStartTime > autoIntakeWallStakeDelay) {
				autoIntakeBackStartTime = pros::millis();
				autoIntakeStatus = 6;
			}
		}
		else if (autoIntakeStatus == 6) {
			frontIntakeConveyor.move_velocity(200);
			if (pros::millis() - autoIntakeBackStartTime > autoIntakeWallStakeMaxTime) {
				autoIntakeStatus = 1;
			}
		}

		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
			doinkerStatus = !doinkerStatus;
		}
		doinker.set_value(doinkerStatus);

		// get left y and right y positions
		int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

		// move the robot
		chassis.tank(leftY, rightY);

		// delay to save resources
		pros::delay(1);
	}
};