#include "lemlib/api.hpp"
#include "main.h"

pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::ADIDigitalOut clamp{'A'};
pros::ADIDigitalOut intakeLift{'B'};
pros::ADIDigitalOut doinker{'C'};
// pros::ADIDigitalOut frontintakeLift{'B'};
// pros::ADIDigitalOut climbHolder{'D'};
// pros::ADIDigitalOut doinker{'E'}; // corner ring scooper
pros::Motor wallStake(21);
// pros::Motor frontIntakeConveyor(__);
pros::Motor frontIntake(16);
pros::Motor conveyorLift(15);
// pros::Distance distanceSensor(10);
pros::Imu inertialSensor(4);
int clampStatus = 0;
int intakeLiftStatus = 0;
int doinkerStatus = 0;

int frontIntakeLiftStatus = 0;
int conveyorLiftStatus = 0;

int autoIntakeStatus = 0;
int autoIntakeBackStartTime;
int autoIntakeDetectTime;

bool doinkerStatus = false;

const int autoIntakeFlickBackMaxTime = 250; // in driver ctrl for auto intake macro when detected ring of opposite color, how long to jerk backwards for (ms)
const int autoIntakeFlickBackDelay = 35;    // how long after detect opp ring to start flick

const int autoIntakeWallStakeMaxTime = 2000;
const int autoIntakeWallStakeDelay = 180;

bool intakeBtnPressed = false;
bool intakeBackBtnPressed = false;

auto drive_gearset = pros::v5::MotorGears::ratio_6_to_1;

// left motor group
pros::MotorGroup left_motor_group({-11, -12, -13}, drive_gearset);
// right motor group
pros::MotorGroup right_motor_group({20, 19, 18}, drive_gearset);

// rotations
pros::Rotation horizontal_encoder(17);
pros::Rotation vertical_encoder(14);
// tracking wheels
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, lemlib::Omniwheel::NEW_2, 4.625);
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
                            nullptr,                    // vertical tracking wheel 2
                            &horizontal_tracking_wheel, // horizontal tracking wheel 1
                            nullptr,                    // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &inertialSensor             // inertial sensor
);

lemlib::ControllerSettings lateral_controller(15,  // proportional gain (kP)
                                              0,   // integral gain (kI)
                                              3,   // derivative gain (kD)
                                              3,   // anti windup
                                              1,   // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3,   // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20   // maximum acceleration (slew)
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
            // delay to save resources
            pros::delay(20);
        } });
};

void disabled() {}

void competition_initialize() {}

void auton_init()
{
}

void auton_positive_red_OLD()
{
}

auto dir_ccw = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;
auto dir_cw = lemlib::AngularDirection::CW_CLOCKWISE;

void auton_positive_red()
{
}

void auton_negative_red()
{
}

void auton_positive_blue()
{
}

void auton_negative_blue()
{
}

void auton_skills()
{
}

void autonomous()
{
    auton_init();

    // auton_positive_red();
    // auton_negative_red();x    x

    // auton_positive_blue();
    // auton_negative_blue();
}

void opcontrol()
{
    chassis.calibrate(false);
    clamp.set_value(false);
    doinker.set_value(false);
    intakeLift.set_value(false);
    wallStake.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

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
            if (doinkerStatus = 0) {
                doinkerStatus = 1;
                doinker.set_value(true);
            }
            else if (doinkerStatus = 1) {
                doinkerStatus = 0;
                doinker.set_value(false);
            }
            
        }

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
        }

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN))
        {
            wallStake.move_velocity(-600);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT))
        {
            wallStake.move_velocity(600);
        }
        else
        {
            wallStake.move_velocity(0);
        }

        // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1))
        // {
        //  if (frontIntakeLiftStatus == 0)
        //  {
        //      frontIntakeLiftStatus = 1;
        //      frontintakeLift.set_value(true);
        //  }
        //  else if (frontIntakeLiftStatus == 1)
        //  {
        //      frontIntakeLiftStatus = 0;
        //      frontintakeLift.set_value(false);
        //  };
        // }

        // if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT))
        // {
        //  conveyorLift.move_velocity(100);
        // }
        // else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN))
        // {
        //  conveyorLift.move_velocity(-100);
        // }
        // else
        // {
        //  conveyorLift.move_velocity(0);

        // get left y and right y positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

        // move the robot
        chassis.tank(leftY, rightY);

        // delay to save resources
        pros::delay(1);
    }

    // bool intakeBtnTemp = (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) || controller.get_digital(pros::E_CONTROLLER_DIGITAL_B));
    // if (intakeBtnTemp != intakeBtnPressed)
    // {
    //  intakeBtnPressed = intakeBtnTemp;
    //  if (intakeBtnPressed)
    //  {
    //      autoIntakeStatus = 1;
    //  }
    //  else
    //  {
    //      autoIntakeStatus = 0;
    //  }
    // }

    // if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2) != intakeBackBtnPressed)
    // {
    //  intakeBackBtnPressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
    //  if (intakeBackBtnPressed)
    //  {
    //      autoIntakeStatus = -1;
    //  }
    //  else
    //  {
    //      autoIntakeStatus = 0;
    //  }
    // }

    // DONT USE THE LIGHT! cuz it throws off the color detection
    // if (autoIntakeStatus == 0) {
    // opticalSensor.set_led_pwm(0);
    // }
    // else {
    // opticalSensor.set_led_pwm(50);
    // }

    // if (autoIntakeStatus != 1) {
    // controller.print(0, 0, "not 1");
    // }

    // if (autoIntakeStatus == 1)
    // {
    //  // automatic intake
    //  // controller.print(0, 0, "1!!!!");
    //  if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B))
    //  {
    //      frontIntakeConveyor.move_velocity(-125);
    //  }
    //  else
    //  {
    //      frontIntakeConveyor.move_velocity(-600);
    //  }

    //  double distance = distanceSensor.get_distance(); // detect distance the distance sensor is seeing

    //  if (distance < 5)
    //  {
    //      if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B))
    //      {
    //          autoIntakeStatus = 4;
    //      }
    //  }
    // }
    // else if (autoIntakeStatus == 0)
    // {
    //  frontIntakeConveyor.move_velocity(0);
    //  // // manual intake control
    //  // if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2))
    //  // {
    //  // frontIntakeConveyor.move_velocity(-600);
    //  // }
    //  // else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
    //  // {
    //  // frontIntakeConveyor.move_velocity(600);
    //  // }
    //  // else
    //  // {
    //  // frontIntakeConveyor.move_velocity(0);
    //  // }
    // }
    // else if (autoIntakeStatus == -1)
    // {
    //  frontIntakeConveyor.move_velocity(600);
    // }
    // else if (autoIntakeStatus == 2)
    // {
    //  int delayMultiplier = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B) ? 7 : 1;
    //  if (pros::millis() - autoIntakeDetectTime > autoIntakeFlickBackDelay * delayMultiplier)
    //  {
    //      frontIntakeConveyor.move_velocity(600);
    //      autoIntakeStatus = 3;
    //      autoIntakeBackStartTime = pros::millis();
    //  }
    // }
    // else if (autoIntakeStatus == 3)
    // {
    //  if (pros::millis() - autoIntakeBackStartTime > autoIntakeFlickBackMaxTime)
    //  {
    //      autoIntakeStatus = 1;
    //  }
    // }
    // else if (autoIntakeStatus == 4)
    // {
    //  frontIntakeConveyor.move_velocity(-75);
    //  autoIntakeBackStartTime = pros::millis();
    //  autoIntakeStatus = 5;
    // }
    // else if (autoIntakeStatus == 5)
    // {
    //  if (pros::millis() - autoIntakeBackStartTime > autoIntakeWallStakeDelay)
    //  {
    //      autoIntakeBackStartTime = pros::millis();
    //      autoIntakeStatus = 6;
    //  }
    // }
    // else if (autoIntakeStatus == 6)
    // {
    //  frontIntakeConveyor.move_velocity(200);
    //  if (pros::millis() - autoIntakeBackStartTime > autoIntakeWallStakeMaxTime)
    //  {
    //      autoIntakeStatus = 1;
    //  }
    // }

    // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y))
    // {
    //  doinkerStatus = !doinkerStatus;
    // }
    // doinker.set_value(doinkerStatus);
}
