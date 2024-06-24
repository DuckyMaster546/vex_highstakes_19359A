#include "lemlib/api.hpp"
#include "main.h"
#include "const.cpp"

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// drivetrain motors
// TODO: for drive motors (once robot is built) change gearset and fwd/rev mode to fit the actual robot

pros::motor_gearset_e drive_gearset = pros::E_MOTOR_GEARSET_18;

pros::Motor motor_drive_rf(port_motor_drive_rf, drive_gearset, true);
pros::Motor motor_drive_rb(port_motor_drive_rb, drive_gearset, true);
pros::Motor motor_drive_rt(port_motor_drive_rt, drive_gearset, true);
pros::Motor motor_drive_lf(port_motor_drive_lf, drive_gearset, true);
pros::Motor motor_drive_lb(port_motor_drive_lb, drive_gearset, true);
pros::Motor motor_drive_lt(port_motor_drive_lt, drive_gearset, true);

pros::MotorGroup right_motor_group({
	motor_drive_rf,
	motor_drive_rb,
	motor_drive_rt
});
pros::MotorGroup left_motor_group({
	motor_drive_lf,
	motor_drive_lb,
	motor_drive_lt
});

// TODO: for drivetrain (once robot is built) edit this to match robot
lemlib::Drivetrain drivetrain(&left_motor_group, // left motor group
                              &right_motor_group, // right motor group
                              12.5, // track width
                              lemlib::Omniwheel::NEW_275, // using new 2.75" omnis
                              450, // drivetrain rpm
                              2 // horizontal drift
);

// TODO: for other motors (once robot is built) edit these to match the actual robot

pros::Motor motor_intake(port_motor_intake, pros::E_MOTOR_GEARSET_06, false);

pros::Imu inertial(port_inertial); // inertial sensor

pros::ADIDigitalOut clamp{pin_dig_out_clamp}; int clampStatus = 0;
pros::ADIDigitalOut dig_out_chassis_pto_2 {pin_dig_out_chassis_pto_2};
pros::ADIDigitalOut dig_out_stake_grabber_1 {pin_dig_out_stake_grabber_1};
pros::ADIDigitalOut dig_out_stake_grabber_2 {pin_dig_out_stake_grabber_2};

lemlib::OdomSensors sensors (
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    &inertial
);

// PID
lemlib::ControllerSettings linearController(pid_lin_p, // proportional gain (kP)
                                            pid_lin_i, // integral gain (kI)
                                            pid_lin_d, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in inches
                                            500, // large error range timeout, in milliseconds
                                            20 // maximum acceleration (slew)
);

//  0.5
//  kd - 1
// turning PID
lemlib::ControllerSettings angularController(pid_rot_p, // proportional gain (kP)
                                             pid_rot_i, // integral gain (kI)
                                             pid_rot_d, // derivative gain (kD)
                                             3, // anti windup
                                             1, // small error range, in degrees
                                             100, // small error range timeout, in milliseconds
                                             3, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);

lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors);

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize()
{
	pros::lcd::initialize(); // initialize brain screen
	chassis.calibrate();	 // calibrate sensors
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

ASSET(random_test_path_jerryio_txt)

// TODO: plan autonomous strategy, use jerryio to make route, and update txt file
void autonomous() {
	// follow the path in random_test_path_jerryio.txt
	chassis.follow(random_test_path_jerryio_txt, 10, 2000);
}

void opcontrol() {
	pros::Controller master(pros::E_CONTROLLER_MASTER);
	pros::Motor left_mtr(1);
	pros::Motor right_mtr(2);

    // loop forever
	while (true)
	{

		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2))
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

		// get left y and right y positions
		int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

		// move the robot
		chassis.tank(leftY, rightY);

		// delay to save resources
		pros::delay(5);
	}
}
