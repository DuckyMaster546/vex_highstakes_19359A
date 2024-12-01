#include "lemlib/api.hpp"
#include "main.h"

pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::ADIDigitalOut clamp{'A'};
pros::ADIDigitalOut intakeLift{'B'};
pros::ADIDigitalOut doinker{'C'};
pros::Motor wallStakeMotor(21);
pros::Motor frontIntake(16);
pros::Motor conveyorLift(15);
pros::Imu inertialSensor(4);

// rotation sensors
pros::Rotation horizontal_encoder(17);
pros::Rotation vertical_encoder(14);
pros::Rotation wallStakeRotation(2);

lemlib::PID wallStakePID(1, 0, 186, 0, false);

float wallStakeKP = 0.001;
// double wallStakePositions[] = {0, -135}; // for tuning PID
double wallStakePositions[] = {0, -45, -370}; // actual positions
int wallStakeMaxSpeeds[] = {100, 0, 100};
float wallStakeMinErrors[] = {0, 0, 0};
float wallStakeMinError = 8;
int wallStakeCycle = 0;
float wallStakePIDOutput = 0;
int wallStakeMaxSpeed = 100;
bool wallStakePosReachedZero = false;

int wallStakeCurrentPosition = 0;

int clampStatus = 0;
int intakeLiftStatus = 0;
int doinkerStatus = 0;

double error = 0;

auto drive_gearset = pros::v5::MotorGears::ratio_6_to_1;

// motor groups
pros::MotorGroup left_motor_group({-11, -12, -13}, drive_gearset);
pros::MotorGroup right_motor_group({20, 19, 18}, drive_gearset);

// tracking wheels
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, lemlib::Omniwheel::NEW_2, -4.75);
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, lemlib::Omniwheel::NEW_2, -1.5);

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motor_group,          // left motor group
                              &right_motor_group,         // right motor group
                              12.0 + (6.5 / 16.0),        // inch track width
                              lemlib::Omniwheel::NEW_275, // using new 2.75" omnis
                              450,                        // drivetrain rpm is 450
                              2                           // horizontal drift is 2 (for now)
);

lemlib::OdomSensors sensors(&vertical_tracking_wheel,   // vertical tracking wheel 1
                            nullptr,                    // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            &horizontal_tracking_wheel, // horizontal tracking wheel 1
                            nullptr,                    // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &inertialSensor             // inertial sensor
);

lemlib::ControllerSettings lateral_controller(8,  // proportional gain (kP)
                                              0,   // integral gain (kI)
                                              8,   // derivative gain (kD)
                                              3,   // anti windup
                                              1,   // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3,   // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20   // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(7.5,   // proportional gain (kP)
                                              0,   // integral gain (kI)
                                              75,  // derivative gain (kD)
                                              3,   // anti windup
                                              1,   // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3,   // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              20   // maximum acceleration (slew)
);

lemlib::Chassis chassis(drivetrain,         // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors             // odometry sensors
);

void initialize()
{
    pros::lcd::initialize(); // initialize brain screen
    // print position to brain screen
    pros::Task screen_task([&]()
                           {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            // delay to save resources
            pros::delay(20);
        } });
};

void disabled() {};

void competition_initialize() {};

void auton_init()
{
    chassis.calibrate();
};

auto dir_ccw = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;
auto dir_cw = lemlib::AngularDirection::CW_CLOCKWISE;

void auton_tuning() {
    chassis.calibrate();
    chassis.setPose(0, 0, 0);
    // chassis.moveToPoint(0, 48, 5000);
    chassis.turnToHeading(90, 2000);
};

void auton_red_positive() {
}

void auton_red_negative() {
}

void auton_blue_positive() {
}

void auton_blue_negative() {
}

void auton_skills() {
    chassis.setPose(-60, 0, 90);
    chassis.moveToPoint(-48, 0, 3000);
    chassis.turnToHeading(0, 1000);
    chassis.moveToPose(-48, -12, 0, 3000, {.forwards=false});
    //clamp on
    chassis.moveToPose(-48, -24, 0, 3000, {.forwards=false});
    chassis.turnToPoint(-24, -24, 1000);
    //intake on
    chassis.moveToPoint(-24, -24, 3000);
    chassis.turnToHeading(135, 1000);

    chassis.moveToPose(24, -48, 90, 3000); //move to ring on right bottom

    chassis.moveToPoint(0, -48, 3000, {.forwards=false});
    chassis.turnToHeading(180, 1000);
    chassis.moveToPoint(0, -54, 3000);

    //ladybrown
    //intake off

    chassis.turnToPoint(-24, -48, 1000);

    //intake on
    chassis.moveToPoint(-24, -48, 3000);

    chassis.turnToHeading(-90, 1000);
    chassis.moveToPose(-60, -48, -90, 3000);
    chassis.turnToPoint(-48, -60, 3000);
    chassis.moveToPoint(-48, -60, 3000);
    chassis.turnToHeading(90, 1000);
    chassis.moveToPose(-54, -60, 90, 3000, {.forwards=false}); // move to bottom left corner
    chassis.turnToHeading(60, 1000);

    //clamp off

    chassis.moveToPose(-36, -36, 45, 3000);
    chassis.moveToPoint(0, 0, 3000); // move to center
}

void auton_testing() {
    chassis.setPose(0,0,0);
    chassis.moveToPoint(0, 48, 3000);
    chassis.turnToHeading(180, 3000);
    chassis.moveToPoint(0, 0, 3000);
}

void autonomous()
{
    auton_init();
    // auton_tuning();
    // auton_testing();

    // auton_red_positive(chassis);
    // auton_red_negative(chassis);
    // auton_blue_positive(chassis);
    // auton_blue_negative(chassis);
    auton_skills();
};

void drive_init() {
    chassis.calibrate(false);
    clamp.set_value(false);
    doinker.set_value(false);
    intakeLift.set_value(false);
    wallStakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    wallStakeRotation.set_position(0);
    wallStakeMotor.tare_position();
}

int confine(int a, int min, int max) {
    return (
        a < min ? min : (
            a > max ? max : a
        )
    );
};

void ladyBrownUpdate() {
    if (wallStakePosReachedZero) {
        //slowly move down when in rest position and reached position so that it doesn't obstruct ring scoring
        wallStakeMotor.move_velocity(5);
        wallStakeMotor.tare_position();
        return;
    }
    int target = wallStakePositions[wallStakeCycle];
    int current = wallStakeMotor.get_position() * 360 / 900;

    wallStakeMaxSpeed = wallStakeMaxSpeeds[wallStakeCycle];
    wallStakeMinError = wallStakeMinErrors[wallStakeCycle];

    error = target - current;

    if (abs(error) <= wallStakeMinError) {
        error /= 2;
        if (wallStakeCycle == 0) {
            wallStakePosReachedZero = true;
        }
    }

    wallStakePIDOutput = wallStakePID.update(error);
    if (wallStakeMaxSpeed != 0) {
        wallStakePIDOutput = confine(wallStakePIDOutput, -wallStakeMaxSpeed, wallStakeMaxSpeed);
    }
    wallStakeMotor.move_velocity(wallStakePIDOutput);

    // pros::lcd::print(3, "lb err %f", error);
    // pros::lcd::print(4, "lb tar %f,", target);
    // pros::lcd::print(5, "lb cur %f", current);
    // pros::lcd::print(6, "lb pid %f", wallStakePIDOutput);
}

void opcontrol()
{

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

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
            if (doinkerStatus == 0) {
                doinkerStatus = 1;
                doinker.set_value(true);
            }
            else if (doinkerStatus == 1) {
                doinkerStatus = 0;
                doinker.set_value(false);
            };
        };

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT))
        {
            if (intakeLiftStatus == 0)
            {
                intakeLiftStatus = 1;
                intakeLift.set_value(true);
            }
            else if (intakeLiftStatus == 1)
            {
                intakeLiftStatus = 0;
                intakeLift.set_value(false);
            };
        };

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2))
        {
            frontIntake.move_velocity(600);
            conveyorLift.move_velocity(-600);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
        {
            frontIntake.move_velocity(-600);
            conveyorLift.move_velocity(600);
        }
        else
        {
            frontIntake.move_velocity(0);
            conveyorLift.move_velocity(0);
        };

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN))
        {
            wallStakeCycle = 0;
            controller.print(0, 0, "REST ");

            wallStakeMotor.move_absolute(wallStakePositions[wallStakeCycle] * 900.f / 360.f, 200);
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT))
        {
            wallStakeCycle++;
            wallStakeCycle = wallStakeCycle % (sizeof(wallStakePositions)/sizeof(wallStakePositions[0]));
            wallStakePosReachedZero = false;
            switch (wallStakeCycle)
            {
                case 0:
                    controller.print(0, 0, "REST ");
                    break;
                case 1:
                    controller.print(0, 0, "GRAB ");
                    break;
                case 2:
                    controller.print(0, 0, "SCORE");
                    break;
            }
        }

        ladyBrownUpdate();


        // get left y and right y positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

        // move the robot
        chassis.tank(leftY, rightY);

        // delay to save resources
        pros::delay(1);
    };
}