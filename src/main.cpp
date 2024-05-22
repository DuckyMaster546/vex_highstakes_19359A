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

pros::MotorGroup right_side_motors({
	motor_drive_rf,
	motor_drive_rb,
	motor_drive_rt
});
pros::MotorGroup left_side_motors({
	motor_drive_lf,
	motor_drive_lb,
	motor_drive_lt
});

// TODO: for drivetrain (once robot is built) edit this to match robot
lemlib::Drivetrain drivetrain(&left_side_motors, // left motor group
                              &right_side_motors, // right motor group
                              11, // track width
                              lemlib::Omniwheel::NEW_275, // using new 2.75" omnis
                              257, // drivetrain rpm
                              5 // horizontal drift
);

// TODO: for other motors (once robot is built) edit these to match the actual robot

pros::Motor motor_intake(port_motor_intake, pros::E_MOTOR_GEARSET_06, false);

pros::Imu inertial(port_inertial); // inertial sensor

pros::ADIDigitalOut dig_out_chassis_pto_1 {pin_dig_out_chassis_pto_1};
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
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors

    // the default rate is 50. however, if you need to change the rate, you
    // can do the following.
    // lemlib::bufferedStdout().setRate(...);
    // If you use bluetooth or a wired connection, you will want to have a rate of 10ms

    // for more information on how the formatting for the loggers
    // works, refer to the fmtlib docs

    // thread to for brain screen and position logging
    pros::Task screenTask([&]() {
        lemlib::Pose pose(0, 0, 0);
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // log position telemetry
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            // delay to save resources
            pros::delay(50);
        }
    });
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
ASSET(random_test_path_jerryio_txt)

// TODO: plan autonomous strategy, use jerryio to make route, and update txt file
void autonomous() {
	// follow the path in random_test_path_jerryio.txt
	chassis.follow(random_test_path_jerryio_txt, 10, 2000);
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
	pros::Controller master(pros::E_CONTROLLER_MASTER);
	pros::Motor left_mtr(1);
	pros::Motor right_mtr(2);

	while (true) {
		pros::lcd::print(0, "%d %d %d", (pros::lcd::read_buttons() & LCD_BTN_LEFT) >> 2,
		                 (pros::lcd::read_buttons() & LCD_BTN_CENTER) >> 1,
		                 (pros::lcd::read_buttons() & LCD_BTN_RIGHT) >> 0);
		int left = master.get_analog(ANALOG_LEFT_Y);
		int right = master.get_analog(ANALOG_RIGHT_Y);

		left_mtr = left;
		right_mtr = right;

		pros::delay(20);
	}
}
