#include "lemlib/api.hpp"
#include "pros/misc.h"
#include "main.h"

pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::adi::DigitalOut clamp{'A'};
pros::adi::DigitalOut intakeLift{'D'};
pros::adi::DigitalOut doinkerArm{'B'};
pros::adi::DigitalOut doinkerClawClose{'E'};
pros::adi::DigitalOut doinkerClawOpen{'C'};
pros::Motor wallStakeMotor(6);
pros::Motor frontIntake(9);
pros::Motor conveyorLift(10);
pros::Imu inertialSensor(7);

// rotation sensors
pros::Rotation horizontal_encoder(-19);
pros::Rotation vertical_encoder(20);
pros::Rotation wallStakeRotation(8);

pros::Optical intakeOpticalSensor(11);
pros::Distance intakeDistanceSensor(12);

int wallStakeCurrentStage = 0;  // Start at first stage
int wallStakePositions[] = {270, 222, 211, 115, 24, 170};
const int wallStakePosCount = sizeof(wallStakePositions) / sizeof(wallStakePositions[0]);
double wallStakePCoeff = 2;
double wallStakeDCoeff = 100;
int wallStakeTargetPosition;

bool clampStatus = false;
bool intakeLiftStatus = false;
bool doinkerArmStatus = false;
bool doinkerClawStatus = false;


auto drive_gearset = pros::v5::MotorGears::ratio_6_to_1;

// motor groups
pros::MotorGroup left_motor_group({-5, 3, -4}, drive_gearset);
pros::MotorGroup right_motor_group({-21, 1, 2}, drive_gearset);

// tracking wheels
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, lemlib::Omniwheel::NEW_2, 1.0+5.0/8.0);
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, lemlib::Omniwheel::NEW_2, 9.0/16.0);

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motor_group,          // left motor group
                              &right_motor_group,         // right motor group
                              12.5,        // inch track width
                              lemlib::Omniwheel::NEW_325, // using new 2.75" omnis
                              450,                        // drivetrain rpm is 450
                              2                           // horizontal drift is 2 (for now)
);

lemlib::OdomSensors sensors(&vertical_tracking_wheel,   // vertical tracking wheel 1
                            nullptr,                    // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            &horizontal_tracking_wheel, // horizontal tracking wheel 1
                            nullptr,                    // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &inertialSensor             // inertial sensor
);

lemlib::ControllerSettings lateral_controller(9, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              20, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(2.7, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              17.5, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

lemlib::Chassis chassis(drivetrain,         // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors             // odometry sensors
);

double err = 0;
double previousPosition = 0;

void wallStakeLoop() {
    wallStakeTargetPosition = wallStakePositions[wallStakeCurrentStage];
    // Get current position from the rotational sensor
    float angle_in_centidegrees = wallStakeRotation.get_angle();
    float angle_in_degrees = angle_in_centidegrees / 100.0;
    double current_position = angle_in_degrees;
    if (current_position > 340) current_position -= 360;
    double derivative;
    if (previousPosition != 0) {
        derivative = current_position - previousPosition;
    }
    // PID variables
    double error = current_position - wallStakeTargetPosition;
    double velocity = wallStakePCoeff * error + wallStakeDCoeff * derivative;
    // Apply motor power
    wallStakeMotor.move(velocity);

    err = error;
};

#pragma region quick_type

void doinkerClawSet(bool set) {
    doinkerClawClose.set_value(set);
    doinkerClawOpen.set_value(!set);
}

#define clamp_on clamp.set_value(true);
#define clamp_off clamp.set_value(false);
#define doinker_down doinkerArm.set_value(true);
#define doinker_up doinkerArm.set_value(false);
#define doinker_open doinkerClawSet(false);
#define doinker_close doinkerClawSet(true);


void runIntake(float direction) {
    frontIntake.move_velocity(200 * direction);
    conveyorLift.move_velocity(-200 * direction);
}

#define INTAKE_FRONT 1
#define INTAKE_CONVEYOR 2

void runIntakeSolo(int8_t direction, int8_t which) {
    if (which == INTAKE_FRONT) {
        frontIntake.move_velocity(600 * direction);
        conveyorLift.move_velocity(0);
    }
    else if (which == INTAKE_CONVEYOR) {
        frontIntake.move_velocity(0);
        conveyorLift.move_velocity(-600 * direction);
    }
}

#define intake_down intakeLift.set_value(false);
#define intake_up intakeLift.set_value(true);

auto dir_ccw = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;
auto dir_cw = lemlib::AngularDirection::CW_CLOCKWISE;

void ladybrownSetWait(int cycle = 0, uint32_t timeout = 3000, bool reset_velocity = true, uint32_t loopWaitTime = 1) {
    wallStakeCurrentStage = cycle;
    uint32_t start = pros::millis();
    while ((pros::millis() - start) < timeout) {
        wallStakeLoop();
        pros::delay(loopWaitTime);
    }
    if (reset_velocity) {
        wallStakeMotor.move(0);
    }
}

#pragma endregion quick_type

bool opp_is_blue = true; //!<-- CHANGE ON UPLOAD
int oppHueRange[2];

const int8_t INTAKE_RUNNING=0, INTAKE_FLICK_WAIT_DISTANCE=1, INTAKE_FLICK_AFTER_DISTANCE=2, INTAKE_FLICK_BACKWARDS=3;
int8_t intakeColorSortState;
uint32_t intakeLastChangeTime;

bool intakeOppDetected() {
    return (intakeOpticalSensor.get_hue() > oppHueRange[0]) && (intakeOpticalSensor.get_hue() < oppHueRange[1]);
}

double distprt = 0;

void intakeColorSortLoop() {
    double hue = intakeOpticalSensor.get_hue();
    double brightness = intakeOpticalSensor.get_brightness();
    double distance = intakeDistanceSensor.get();

    pros::screen::print(pros::text_format_e_t::E_TEXT_LARGE, 0, "dist %f", distprt);

    switch (intakeColorSortState) {
        case INTAKE_RUNNING:
            runIntake(0.8);
            if (intakeOppDetected()) {
                intakeColorSortState = INTAKE_FLICK_WAIT_DISTANCE;
                intakeLastChangeTime = pros::millis();
            }
            break;
        case INTAKE_FLICK_WAIT_DISTANCE:
            runIntake(1);
            distprt = distance;
            if (distance < 130) { //* <-- distance at which the ring turns around the top
                intakeColorSortState = INTAKE_FLICK_AFTER_DISTANCE;
                intakeLastChangeTime = pros::millis();
            }
            break;
        case INTAKE_FLICK_AFTER_DISTANCE:
            runIntake(1);
            if (pros::millis() - intakeLastChangeTime >= 50) { //* <-- delay (ms) for waiting to start moving backwards
                intakeColorSortState = INTAKE_FLICK_BACKWARDS;
                intakeLastChangeTime = pros::millis();
            }
            break;
        case INTAKE_FLICK_BACKWARDS:
            runIntake(-0.5);
             if (pros::millis() - intakeLastChangeTime >= 300) { //* <-- amount of time (ms) it moves backwards for
                intakeColorSortState = INTAKE_RUNNING;
                intakeLastChangeTime = pros::millis();
            }
            break;
        default:
            runIntake(1);
            break;
    }
}

//-------------

void initialize() {
    if (opp_is_blue) {
        oppHueRange[0] = 200;
        oppHueRange[1] = 230;
    } else {
        oppHueRange[0] = 355;
        oppHueRange[1] = 40;
    }
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    wallStakeMotor.set_brake_mode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);
    // print position to brain screen
    pros::Task screen_task([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading;
            pros::lcd::print(3, "ldbrwn err %f", err); // wall stake error
            pros::lcd::print(4, "ring %s h %f", intakeOppDetected()?"opp":"---", intakeOpticalSensor.get_hue());
            pros::lcd::print(5, "Rotation Sensor Horizontal: %i", horizontal_encoder.get_position());
            pros::lcd::print(6, "Rotation Sensor Vertical: %i", vertical_encoder.get_position());

            pros::delay(1);
        }
    });
}

void disabled() {};

void competition_initialize() {};

void auton_init()
{
    // initiatlize ladybrown
    intake_down;
    doinkerClawSet(false);
};

void auton_pid_tuning_angular() {
    chassis.setPose(0, 0, 0);
    chassis.turnToHeading(90, 100000000);
}

void auton_pid_tuning_lateral() {
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 24, 10000);
}

void auton_red_positive_new() {
    chassis.setPose(-55.125, -38, 90);
    chassis.moveToPose(-25, -38, 90, 1400, {.minSpeed=90, .earlyExitRange=2}); // initial go
    // chassis.turnToPoint(-17.5, -39, 300); // turn to face stake
    pros::delay(300);
    doinker_down;
    pros::delay(200);
    chassis.moveToPoint(-17.5, -39, 700, {}); // move to adjust
    pros::delay(400);
    doinker_close; // grab
    pros::delay(200);
    chassis.turnToHeading(90, 300);
    chassis.moveToPose(-58, -38, 90, 2000, { .forwards=false});
    chassis.turnToHeading(70, 500, {}, false);

    pros::delay(100);
    doinker_open;
    pros::delay(200);

    chassis.turnToHeading(100, 400, {}, false);
    doinker_up;

    chassis.turnToHeading(-90, 800, {.direction=dir_cw});
    chassis.moveToPose(-36, -38, -90, 800, {.forwards=false}, false);
    pros::delay(200);
    clamp_on;
    pros::delay(200);
    runIntake(1);
    chassis.moveToPoint(-60, -38, 800);
    chassis.turnToHeading(0, 800, {}, false);
    pros::delay(400);
    clamp_off;

    chassis.turnToPoint(-24, -53, 500);

    chassis.moveToPoint(-24, -53, 1500); // to ring stack
    pros::delay(350);
    runIntake(1);
    chassis.turnToHeading(180, 600);

    pros::delay(300);
    runIntakeSolo(1, INTAKE_FRONT);

    chassis.moveToPose(-24, -30, 180, 1200, {.forwards=false}, false);
    pros::delay(200);
    clamp_on;
    // we have clamped the second stake and are about to score
    chassis.moveToPose(-24, -24, 180, 800, {.forwards=false});
    pros::delay(100);
    runIntake(1);
    chassis.turnToHeading(-45, 800, {.direction=dir_cw});
    pros::delay(600);


    // for move to ladder
    chassis.moveToPose(0, 0, -135, 1000, {.forwards=false}, false);
    ladybrownSetWait(3, 10000, true);
    return;


    // clamp_off;
    runIntake(-1);
    intake_up;
    chassis.moveToPose(-39, -18, -45, 1400, {.maxSpeed=110}, false);
    runIntake(1);
    chassis.moveToPose(-46, -15, -45, 1400, {.maxSpeed=60});
    pros::delay(300);
    intake_down;
    pros::delay(100);
    chassis.moveToPose(-40, -18, -45, 500, {.forwards=false, .maxSpeed=110});
    chassis.moveToPose(-6, -16, 90, 5000, {.forwards=false, .minSpeed=127});
    ladybrownSetWait(4, 1400, false);
    runIntakeSolo(1, INTAKE_CONVEYOR);
}

void auton_red_positive() {
    chassis.setPose(-55.125, -38, 90);
    chassis.moveToPose(-25, -38, 90, 1400, {.minSpeed=90, .earlyExitRange=2}); // initial go
    // chassis.turnToPoint(-17.5, -39, 300); // turn to face stake
    pros::delay(300);
    doinker_down;
    pros::delay(200);
    chassis.moveToPoint(-17.5, -39, 700, {}); // move to adjust
    pros::delay(400);
    doinker_close; // grab
    pros::delay(200);
    chassis.moveToPoint(-14, -39.8, 700, {.minSpeed=80}); // move so doesn't hit rings
    chassis.turnToHeading(160, 700, {.minSpeed=90}, false); // prepare to drop stake

    pros::delay(100);
    doinker_open;
    pros::delay(200);

    chassis.turnToPoint(-12, -72, 400, {}, false);
    doinker_up;
    chassis.moveToPose(-12, -36, 180, 900, {.forwards=false});
    // at this point, we have placed the first stake in position to clamp
    chassis.turnToPoint(-12, 0, 900);
    chassis.moveToPoint(-12, -58, 700, {.forwards=false}, false);
    pros::delay(100);
    clamp_on;
    runIntake(1);
    // we have clamped the first stake and are about to score

    chassis.turnToPoint(-24, -48, 500);
    pros::delay(400);
    runIntakeSolo(1, INTAKE_FRONT);
    chassis.moveToPoint(-24, -48, 900); // to ring stack
    pros::delay(350);
    clamp_off;
    runIntake(1);
    chassis.turnToHeading(180, 600, {.direction=dir_ccw});

    pros::delay(300);
    runIntakeSolo(1, INTAKE_FRONT);

    chassis.moveToPose(-24, -30, 180, 1200, {.forwards=false}, false);
    pros::delay(200);
    clamp_on;
    // we have clamped the second stake and are about to score
    chassis.moveToPose(-24, -24, 180, 800, {.forwards=false, .minSpeed=100});
    pros::delay(100);
    runIntake(1);
    chassis.turnToHeading(-45, 800, {.direction=dir_cw});
    pros::delay(600);


    // for move to ladder
    chassis.moveToPose(0, 0, -135, 1000, {.forwards=false}, false);
    ladybrownSetWait(3, 10000, true);
    return;


    // clamp_off;
    runIntake(-1);
    intake_up;
    chassis.moveToPose(-39, -18, -45, 1400, {.maxSpeed=110}, false);
    runIntake(1);
    chassis.moveToPose(-46, -15, -45, 1400, {.maxSpeed=60});
    pros::delay(300);
    intake_down;
    pros::delay(100);
    chassis.moveToPose(-40, -18, -45, 500, {.forwards=false, .maxSpeed=110});
    chassis.moveToPose(-6, -16, 90, 5000, {.forwards=false, .minSpeed=127});
    ladybrownSetWait(4, 1400, false);
    runIntakeSolo(1, INTAKE_CONVEYOR);
};

void autonomous()
{
    auton_init();
    // auton_pid_tuning_angular();
    // auton_pid_tuning_lateral();

    // auton_red_positive();
    auton_red_positive_new();
};

void drive_init() {
    clamp.set_value(false);
    doinkerArm.set_value(false);
    intakeLift.set_value(false);
    doinkerClawClose.set_value(false);
    wallStakeCurrentStage = 0;  // Start at first stage
}

void opcontrol()
{
    drive_init();
    // loop forever
    while (true)
    {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
            clampStatus = !clampStatus;
            clamp.set_value(clampStatus);
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
            doinkerArmStatus = !doinkerArmStatus;
            doinkerArm.set_value(doinkerArmStatus);
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            doinkerClawStatus = !doinkerClawStatus;
            doinkerClawSet(doinkerClawStatus);
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
            intakeLiftStatus = !intakeLiftStatus;
            intakeLift.set_value(intakeLiftStatus);
        }
        if (!controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            intakeColorSortState = INTAKE_RUNNING;
        }
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2))
        {
            // intakeColorSortLoop();
            runIntake(1);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            runIntake(-1);
        } else {
            runIntake(0);
        };

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            wallStakeCurrentStage = wallStakeCurrentStage == 1 ? 2 : 1;
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            wallStakeCurrentStage = 0;  // Instantly reset to first stage
        }

         if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            wallStakeCurrentStage = 4;  // Instantly reset to first stage
        }

         if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
            wallStakeCurrentStage = wallStakeCurrentStage == 3 ? 5 : 3;
        }

        // get left y and right y positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

        // move the robot
        chassis.tank(leftY, rightY);

        // delay to save resources
        wallStakeLoop();

        pros::delay(1);
    };
}


/*

* note
16.875
9.875

bot size for visualizer: w-14.5 h-16

*/