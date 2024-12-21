#include "lemlib/api.hpp"
#include "main.h"
// #include "brain_screen_images.hpp"

pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::ADIDigitalOut clamp{'A'};
pros::ADIDigitalOut intakeLift{'B'};
pros::ADIDigitalOut doinker{'C'};
pros::ADIDigitalOut wallStakePiston{'D'};
pros::Motor wallStakeMotor(21);
pros::Motor frontIntake(-16);
pros::Motor conveyorLift(15);
pros::Imu inertialSensor(4);

// rotation sensors
pros::Rotation horizontal_encoder(17);
pros::Rotation vertical_encoder(14);
pros::Rotation wallStakeRotation(2);

lemlib::PID wallStakePID(2.8, 0, 150, 0, false);

// double wallStakePositions[] = {0, 45}; // for tuning PID
float wallStakePositions[] = {0, 20, 130}; // actual positions
int wallStakeMaxSpeeds[] = {80, 0, 80};
// int wallStakeMaxSpeeds[] = {0, 0, 0};
float wallStakeMinErrors[] = {0, 0, 0};
float wallStakeMinError = 8;
int wallStakeCycle = 0;
float wallStakePIDOutput = 0;
int wallStakeMaxSpeed = 100;
bool wallStakePosReachedZero = false;
int wallStakeMotorHomeStartTime = 0;
int wallStakeMotorHomeMaxTime = 4000;
float wallStakeSmallErrorMoveFactors[] = {0, 0.05, 0.1};

float wallStakePIDError;
float wallStakePIDCurrent;
float wallStakePIDTarget;

int wallStakeCurrentPosition = 0;

int clampStatus = 0;
int intakeLiftStatus = 0;
int doinkerStatus = 0;

float error = 0;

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
                                              78,  // derivative gain (kD)
                                              1.277 * 1.5,   // anti windup
                                              1,   // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3,   // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              20   // maximum acceleration (slew)
);

/*
ANGULAR ANTI WINDUP MEASURING DATA:
30 - 28.54 =1.46
60 - 58.378 =1.622
90 - 88.511 = 1.489
120 - 118.255 =1.745
150 - 149.587 =0.413
180 - 179.068542 =0.931
(1.46+1.622+1.489+1.745+0.413+0.931)/6=1.277
*/

lemlib::Chassis chassis(drivetrain,         // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors             // odometry sensors
);

#define screen_width 480
#define screen_height 272

bool doLadyBrownInBG = true;

void ladybrownInit() {
    wallStakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    wallStakeMotor.tare_position();
    wallStakeRotation.reset();
    wallStakeRotation.set_data_rate(5);
}

int confine(int a, int min, int max) {
    return (
        a < min ? min : (
            a > max ? max : a
        )
    );
};

void ladyBrownUpdate() {
    switch (wallStakeCycle)
    {
        case 3:
            wallStakePIDTarget = 80;
            break;

        default:
            wallStakePIDTarget = wallStakePositions[wallStakeCycle];
            break;
    }

    // int current = wallStakeMotor.get_position() * 360 / 900; // using motor built-in motor
    wallStakePIDCurrent = wallStakeRotation.get_position() / 100.0;
    if (wallStakePIDCurrent > 180) {
        wallStakePIDCurrent -= 360;
    }

    wallStakeMaxSpeed = wallStakeMaxSpeeds[wallStakeCycle];
    if (wallStakeCycle == 2 && wallStakeCurrentPosition < 65) {
        wallStakeMaxSpeed = 0;
    }
    wallStakeMinError = wallStakeMinErrors[wallStakeCycle];

    error = wallStakePIDTarget - wallStakePIDCurrent;

    if (abs(error) <= wallStakeMinError && wallStakeMinError != 0) {
        error /= 2;
        if (wallStakeCycle == 0) {
            wallStakePosReachedZero = true;
            wallStakeMotorHomeStartTime = pros::millis();
        }
    }

    wallStakePIDOutput = wallStakePID.update(error);
    if (wallStakeMaxSpeed != 0) {
        wallStakePIDOutput = confine(wallStakePIDOutput, -wallStakeMaxSpeed, wallStakeMaxSpeed);
    }

    int moveVel = -wallStakePIDOutput;
    if (wallStakePosReachedZero) {
        moveVel *= wallStakeSmallErrorMoveFactors[wallStakeCycle];
    }

    wallStakeMotor.move_velocity(moveVel);

    if (wallStakeCycle == 2) {
        wallStakePiston.set_value(true);
    }
    else {
        wallStakePiston.set_value(false);
    }

    // pros::lcd::print(3, "lb err %f", error);
    // pros::lcd::print(4, "lb tar %f,", target);
    // pros::lcd::print(5, "lb cur %f", current);
    // pros::lcd::print(6, "lb pid %f", wallStakePIDOutput);
}

void initialize()
{
    // drawMadFace();
    // print position to brain screen
    pros::Task screen_task([&]()
                           {
        while (true) {
            // print robot location to the brain screen
            // pros::lcd::print(0, "X: %f, Y: %f, Theta: %f", chassis.getPose().x, chassis.getPose().y);
            // pros::lcd::print(1, "Theta: %f", chassis.getPose().theta); // heading

            // pros::lcd::print(2, "wscur: %f", wallStakePIDCurrent);
            // pros::lcd::print(3, "wstar: %f", wallStakePIDTarget);
            // pros::lcd::print(4, "wserr: %f", wallStakePIDError);
            // pros::lcd::print(5, "wspid: %f", wallStakePIDOutput);

            pros::screen::erase_rect(0, 0, screen_width, screen_height);
            // pros::screen::set_pen(pros::Color::green);
            // pros::screen::fill_rect(0, 0, screen_width, screen_height);

            // //mouth
            // pros::screen::set_pen(pros::Color::black);
            // pros::screen::fill_circle(177 + 127/2, 39 + 127/2, 127/2);
            // pros::screen::set_pen(pros::Color::green);
            // pros::screen::fill_circle(128 + 225/2, -98 + 225/2, 225/2);

            // //eyes
            // pros::screen::set_pen(pros::Color::white);
            // pros::screen::fill_circle(248 + 40/2, 69 + 40/2, 40/2);
            // pros::screen::fill_circle(197 + 40/2, 69 + 40/2, 40/2);
            // //pupils
            // pros::screen::set_pen(pros::Color::black);
            // pros::screen::fill_circle(258 + 14/2, 82 + 14/2, 14/2);
            // pros::screen::fill_circle(212 + 14/2, 82 + 14/2, 14/2);

            if (doLadyBrownInBG) ladyBrownUpdate();

            // delay to save resources
            pros::delay(1);
        } });
};

void disabled() {};

void competition_initialize() {};

#define clamp_on clamp.set_value(true);
#define clamp_off clamp.set_value(false);

#define ladybrown_down wallStakeCycle = 0;
#define ladybrown_ready wallStakeCycle = 1;
#define ladybrown_up wallStakeCycle = 2;
#define ladybrown_middle wallStakeCycle = 3;

void runIntake(int8_t direction) {
    frontIntake.move_velocity(600 * direction);
    conveyorLift.move_velocity(-600 * direction);
}

#define intakeDown intakeLift.set_value(true);
#define intakeUp intakeLift.set_value(false);

void auton_init()
{
    chassis.calibrate();
    ladybrownInit();
    intakeDown;
};

auto dir_ccw = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;
auto dir_cw = lemlib::AngularDirection::CW_CLOCKWISE;

void auton_tuning() {
    chassis.calibrate();
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 2 * 24, 3000);
    chassis.turnToHeading(180, 3000);
    chassis.moveToPoint(0, 0, 3000);
};

void auton_blue_positive() {
    chassis.setPose(56, -62, 90);


    chassis.moveToPose(22, -62, 90, 1900, {.forwards=false});
    chassis.turnToPoint(0, -48, 700, {.forwards=false, .direction=dir_cw});


    chassis.moveToPoint(4, -52, 1100, {.forwards=false, .maxSpeed=60});

    chassis.turnToHeading(120, 300, {}, false);

    clamp_on;
    ladybrown_up;

    pros::delay(200);

    chassis.turnToHeading(90, 800);
    runIntake(1);
    chassis.moveToPose(24, -48, 90, 2000, {}, false); // first ring
    pros::delay(200);

    chassis.moveToPose(20, -48, 90, 300, {.forwards=false}, false); // first ring
    pros::delay(400);
    clamp_off;
    pros::delay(100);

    chassis.moveToPose(24, -48, 90, 300);


    chassis.turnToHeading(-180, 700, {.maxSpeed=90});


    chassis.moveToPoint(24, -30, 1000, {.forwards=false});
    chassis.moveToPoint(24, -24, 600, {.forwards=false, .maxSpeed=70}, false);


    clamp_on;


    chassis.turnToHeading(40, 1000, {}, false);


    intakeUp;


    chassis.moveToPoint(42, -6, 1100, {}, false);
    // chassis.moveToPoint(-48, 0, 2000, {.maxSpeed=70}, false);
    intakeDown;
    pros::delay(200);

    ladybrown_up;

    chassis.moveToPose(6, -13, -90, 2000, {.minSpeed=127});
}

void auton_blue_negative() {
    chassis.setPose(55, 42, 90);

    chassis.turnToHeading(60, 1000, {.direction=dir_cw, .maxSpeed=70}); // face first stake

    chassis.moveToPose(33, 29, 60, 3000, {.forwards=false, .maxSpeed=20}, false); // move small distance slower

    clamp_on; // clamp first stake
    ladybrown_middle;

    pros::delay(250);

    runIntake(1);

    chassis.moveToPose(24, 24, 60, 1000, {.forwards=false, .maxSpeed=60});

    chassis.turnToHeading(0, 1000, {}, false); // turn towards first ring stack
    chassis.moveToPose(24, 48, 0, 1000); // move towards first ring stack

    pros::delay(500);
    runIntake(0);
    chassis.moveToPose(24, 24, 0, 1000, {.forwards=false});
    chassis.turnToPoint(48, 48, 2000);
    chassis.moveToPose(12, 12, 45, 2000, {.forwards=false});

    ladybrown_down;
}

void auton_red_positive() {
    chassis.setPose(-56, -62, -90);


    chassis.moveToPose(-22, -62, -90, 1900, {.forwards=false});
    chassis.turnToPoint(0, -48, 700, {.forwards=false, .direction=dir_ccw});


    chassis.moveToPoint(-4, -52, 1100, {.forwards=false, .maxSpeed=60});

    chassis.turnToHeading(-120, 300, {}, false);

    clamp_on;
    ladybrown_up;

    pros::delay(200);

    chassis.turnToHeading(-90, 800);
    runIntake(1);
    chassis.moveToPose(-24, -48, -90, 2000, {}, false); // first ring
    pros::delay(200);

    chassis.moveToPose(-20, -48, -90, 300, {.forwards=false}, false); // first ring
    pros::delay(400);
    clamp_off;
    pros::delay(100);

    chassis.moveToPose(-24, -48, -90, 300);


    chassis.turnToHeading(180, 700, {.maxSpeed=90});


    chassis.moveToPoint(-24, -30, 1000, {.forwards=false});
    chassis.moveToPoint(-24, -24, 600, {.forwards=false, .maxSpeed=70}, false);


    clamp_on;


    chassis.turnToHeading(-40, 1000, {}, false);


    intakeUp;


    chassis.moveToPoint(-42, -6, 1100, {}, false);
    // chassis.moveToPoint(-48, 0, 2000, {.maxSpeed=70}, false);
    intakeDown;
    pros::delay(200);

    ladybrown_up;

    chassis.moveToPose(-6, -13, 90, 2000, {.minSpeed=127});
}

void auton_red_negative() {
    chassis.setPose(-55, 42, -90);

    chassis.turnToHeading(-60, 1000, {.direction=dir_cw, .maxSpeed=70}); // face first stake

    chassis.moveToPose(-33, 29, -60, 3000, {.forwards=false, .maxSpeed=20}, false); // move small distance slower

    clamp_on; // clamp first stake
    ladybrown_middle;

    pros::delay(250);

    runIntake(1);

    chassis.moveToPose(-24, 24, -60, 1000, {.forwards=false, .maxSpeed=60});

    chassis.turnToHeading(0, 1000, {}, false); // turn towards first ring stack
    chassis.moveToPose(-24, 48, 0, 1000); // move towards first ring stack

    pros::delay(500);
    runIntake(0);
    chassis.moveToPose(-24, 24, 0, 1000, {.forwards=false});
    chassis.turnToPoint(-48, 48, 2000);
    chassis.moveToPose(-12, 12, -45, 2000, {.forwards=false});

    ladybrown_down;
}


void auton_skills() {
    #define quad1 true
    #define quad2 true
    #define quad3_4 false

    if (quad1) {
        // quadrant BL
        chassis.setPose(-61.375, 0, 90); // black piece edge should be 3+1/4 inches away from wall (before it was 3.5 inches)

        ladybrown_middle;
        pros::delay(700);
        runIntake(1);
        pros::delay(800);

        chassis.moveToPoint(-48, 0, 3000);
        chassis.turnToPoint(-48, 24, 1000);
        chassis.moveToPose(-48, -20, 0, 1800, {.forwards=false, .maxSpeed=100});

        chassis.turnToHeading(0, 1000, {}, false);

        clamp_on;

        chassis.moveToPose(-48, -24, 0, 800, {.forwards=false}, false);
        chassis.turnToPoint(-24, -24, 1200, {}, false);

        chassis.moveToPoint(-32, -24, 4000);
        chassis.moveToPoint(-24, -24, 900, {.maxSpeed=70}, false);
        pros::delay(1000);
        chassis.turnToHeading(180, 600);

        chassis.moveToPose(-24, -48, 180, 1600, {}, false);
        pros::delay(600);
        chassis.turnToPoint(0, -60, 700);
        chassis.moveToPose(0, -60, 90, 3000, {}, false);

        pros::delay(600);

        chassis.moveToPoint(-24, -46, 1000, {.forwards=false});
        chassis.turnToHeading(-90, 1000);

        // corner time
        chassis.moveToPoint(-43, -48, 1000, {}, false);
        pros::delay(1000);
        chassis.moveToPoint(-57, -48, 800, {}, false);
        pros::delay(1000);
        chassis.turnToPoint(-48, -60, 1000);
        chassis.moveToPoint(-51, -57, 900, {}, false);
        chassis.moveToPoint(-54, -54, 700, {}, false);
        pros::delay(700);
        chassis.turnToHeading(45, 900);
        chassis.moveToPoint(-60, -60, 1000, {.forwards=false}); // move backwards

        chassis.turnToHeading(45, 1000, {}, false);

        clamp_off;
        ladybrown_down;

        chassis.moveToPoint(-48, -48, 2000, {.maxSpeed=90}, false);
    }

    chassis.turnToHeading(179, 1000, {.maxSpeed=90}, false);
    // chassis.setPose(-48, -48, 180);
    chassis.moveToPoint(-48, 0, 3300, {.forwards=false, .maxSpeed=80});

    if (quad2) {
        // quadrant TL
        chassis.turnToHeading(180, 500);
        chassis.moveToPoint(-48, 8, 1000, {.forwards=false, .maxSpeed=70});
        chassis.moveToPose(-48, 23, 180, 1000, {.forwards=false, .maxSpeed=70}, false);

        chassis.turnToHeading(180, 1000, {}, false);

        pros::delay(300);

        clamp_on;
        ladybrown_middle;

        chassis.moveToPoint(-48, 24, 3000, {.forwards=false}, false);
        //chassis.setPose(-48, 24, -180);

        runIntake(1);

        chassis.turnToPoint(-24, 24, 900);
        chassis.moveToPoint(-24, 24, 1500, {}, false);

        pros::delay(1500);

        ladybrown_down;

        chassis.turnToPoint(0, 0, 1000);
        chassis.moveToPose(0, 0, 135, 2000, {}, false);

        ladybrown_middle;

        pros::delay(2000);

        chassis.turnToHeading(-45, 1000, {}, false);

        ladybrown_down;

        pros::delay(1000);
        chassis.moveToPoint(-24, 24, 1000, {}, false);

        ladybrown_middle;

        chassis.turnToPoint(-24, 48, 1000);
        chassis.moveToPoint(-24, 48, 2000);

        // corner time
        chassis.turnToHeading(-90, 1000);
        chassis.moveToPoint(-44, 48, 2000);
        pros::delay(1500);

        chassis.moveToPoint(-60, 48, 2000, {}, false);
        pros::delay(1500);

        chassis.turnToPoint(-48, 60, 1000);
        chassis.moveToPoint(-51, 57, 3000, {.maxSpeed=50}, false);
        pros::delay(1000);

        chassis.moveToPoint(-54, 54, 2000, {.forwards=false});
        chassis.turnToHeading(135, 1000);
        chassis.moveToPoint(-63, 63, 2000, {.forwards=false}, false);

        clamp_off;
        ladybrown_down;

        // chassis.moveToPose(-48, 48, 135, 2000, {});

        // chassis.moveToPose(0, 0, 135, 3000, {}, false); // ring below and to right of middle
    }

    // chassis.setPose(0, 0, 135); // delete after done testing quad3_4

    if (quad3_4) {
        runIntake(1);
        chassis.moveToPose(24, -24, 135, 3000, {}, false); // ring below and to right of middle
        pros::delay(300);
        runIntake(0);

        chassis.turnToHeading(-90, 2000);
        chassis.moveToPose(48, -24, -90, 3000, {.forwards=false});

        chassis.turnToHeading(-180, 1000);

        chassis.moveToPose(48, -6, -180, 1000, {.forwards=false, .maxSpeed=70});
        chassis.moveToPose(47.65, -5.65, -180, 1000, {.forwards=false, .maxSpeed=70}, false);

        clamp_on;
        ladybrown_middle;

        chassis.moveToPoint(48, 0, 3000, {.forwards=false}, false);

        runIntake(1);

        chassis.turnToPoint(24, -48, 2000);
        chassis.moveToPoint(24, -48, 4000);
        pros::delay(700);
        chassis.turnToPoint(48, 0, 2500);
        chassis.moveToPoint(48, 0, 4000);
        chassis.turnToHeading(-45, 2000);
        chassis.moveToPoint(24, 24, 2000);
        pros::delay(700);
        chassis.turnToHeading(0, 2000);
        chassis.moveToPoint(24, 48, 3000);
        pros::delay(700);

        chassis.moveToPose(0, 60, -90, 4000);
        pros::delay(700);
        chassis.moveToPose(24, 48, -90, 4000, {.forwards=false});

        chassis.turnToHeading(90, 2000);
        chassis.moveToPoint(48, 48, 3000);
        pros::delay(300);
        chassis.moveToPoint(60, 48, 2500);
        pros::delay(300);

        runIntake(0);

        //corner time
        chassis.turnToHeading(135, 1000);
        chassis.moveToPoint(54, 54, 1000, {.forwards=false});

        chassis.turnToHeading(-135, 1000);
        chassis.moveToPoint(63, 63, 1000, {.forwards=false});

        clamp_off;
    }
}

void auton_testing() {
    chassis.setPose(0, 0, 0);
    chassis.moveToPose(0, 48, 0, 5000);
}

void autonomous()
{
    auton_init();

    // auton_red_positive();    // 1 red+
    // auton_red_negative();    // 2 red-
    // auton_blue_positive();   // 3 blu+
    // auton_blue_negative();   // 4 blu-
    auton_skills();          // 5 skills_
    //                          // 6 - empty
    // auton_tuning();          // 7 tune_
    // auton_testing();         // 8 test_


};

void drive_init() {
    chassis.calibrate(false);
    clamp.set_value(false);
    doinker.set_value(false);
    intakeLift.set_value(false);

    doLadyBrownInBG = false;
}

void opcontrol()
{
    drive_init();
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

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT))
        {
            wallStakeCycle = 0;
            controller.print(0, 0, "REST ");

            wallStakeMotor.move_absolute(wallStakePositions[wallStakeCycle] * 900.f / 360.f, 200);
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN))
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

        // pros::lcd::print(3, "t%f", pros::millis());
        // pros::lcd::print(4, "wst%f", wallStakeMotorHomeStartTime);


        // get left y and right y positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

        // move the robot
        chassis.tank(leftY, rightY);

        // delay to save resources
        pros::delay(1);
    };
}