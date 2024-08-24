#include "lemlib/api.hpp"
#include "main.h"

pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::ADIDigitalOut clamp{'A'};
pros::ADIDigitalOut frontintakeLift{'B'};
pros::Motor frontIntakeConveyor(11);
pros::Motor conveyorLift(12);
pros::Distance distanceSensor(10);
pros::Imu inertialSensor(1);
int clampStatus = 0;
int frontIntakeLiftStatus = 0;
int conveyorLiftStatus = 0;
int macroStep = 0;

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

lemlib::OdomSensors sensors(nullptr, // vertical tracking wheel 1, set to null
							nullptr, // vertical tracking wheel 2, set to nullptr as we are using IMEs
							nullptr, // horizontal tracking wheel 1
							nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
							&inertialSensor	 // inertial sensor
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

void autonomous() {
	chassis.calibrate(true);	 // calibrate sensors

	chassis.setPose(0, 0, 0);
	chassis.moveToPose(0, -24, 0, 10000, {.forwards = false}, false);
	clamp.set_value(true);
	pros::delay(1000);
	chassis.moveToPose(0, 24, 0, 10000, {.forwards = true}, false);
	frontIntakeConveyor.move_velocity(600);
}

void opcontrol()
{
	chassis.calibrate(false);	 // calibrate sensors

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

		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2))
		{
			frontIntakeConveyor.move_velocity(-600);
		}
		else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
		{
			frontIntakeConveyor.move_velocity(600);
		}
		else
		{
			frontIntakeConveyor.move_velocity(0);
		};

		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP))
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

		if (macroStep == 0)
		{
			if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A))
			{
				frontIntakeConveyor.move_velocity(-600);
				macroStep++;
			}
		}
		else if (macroStep == 1)
		{
			frontIntakeConveyor.move_velocity(-600);
			int currentDistance = distanceSensor.get();
			if (currentDistance < 50)
			{
				frontIntakeConveyor.move_velocity(0);
				macroStep = 0;
			}
		}

		// get left y and right y positions
		int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

		// move the robot
		chassis.tank(leftY, rightY);

		// delay to save resources
		pros::delay(5);
	}
};