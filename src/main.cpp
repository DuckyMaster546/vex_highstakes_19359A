#include "lemlib/api.hpp"
#include "pros/misc.h"
#include "main.h"

pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::adi::DigitalOut clamp{'A'};
pros::adi::DigitalOut intakeLift{'B'};
pros::adi::DigitalOut doinker{'C'};
pros::adi::DigitalOut wallStakePiston{'D'};
pros::Motor wallStakeMotor(21);
pros::Motor frontIntake(12);
pros::Motor conveyorLift(11);
pros::Imu inertialSensor(4);

// rotation sensors
pros::Rotation horizontal_encoder(17);
pros::Rotation vertical_encoder(14);
pros::Rotation wallStakeRotation(2);

enum MovementStage { STAGE_1, STAGE_2, STAGE_3, STAGE_4 };
MovementStage currentStage = STAGE_1;  // Start at first stage
bool isMoving = false;  // Flag to check if movement is in progress
int targetPosition;

bool clampStatus = false;
bool intakeLiftStatus = false;
bool doinkerStatus = false;

auto drive_gearset = pros::v5::MotorGears::ratio_6_to_1;

// motor groups
pros::MotorGroup left_motor_group({-5, 6, -7}, drive_gearset);
pros::MotorGroup right_motor_group({-8, 9, 10}, drive_gearset);

// tracking wheels
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, lemlib::Omniwheel::NEW_2, 0);
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, lemlib::Omniwheel::NEW_2, 0);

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

lemlib::Chassis chassis(drivetrain,         // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors             // odometry sensors
);


void runMovement() {
        double kP = 0.85;
        // Get current position from the rotational sensor
        float angle_in_centidegrees = wallStakeRotation.get_angle();
        float angle_in_degrees = angle_in_centidegrees / 100.0;
        double current_position = angle_in_degrees;
        // PID variables
        double error = current_position - targetPosition;
        double velocity = kP * error;
        // Apply motor power
        wallStakeMotor.move(velocity);
};

void updateMovement() {

    if (isMoving) return;  // Ignore new requests if movement is still ongoing

    isMoving = true;  // Set flag to indicate movement has started

    switch (currentStage) {
        case STAGE_1:
            targetPosition = 100;  // Example position
            break;
        case STAGE_2:
            targetPosition = 200;
            break;
        case STAGE_3:
            targetPosition = 300;
            break;
        case STAGE_4:
            targetPosition = 400;
            break;
    };
    runMovement();  // Execute movement based on targetPosition
    isMoving = false;  // Reset flag once movement completes

};

void initialize()
{
    chassis.calibrate();
    // drawMadFace();
    // print position to brain screen

    pros::lcd::initialize();

    pros::Task screen_task([&]()
                           {
        while (true) {
            pros::delay(1);
        } });
};

void disabled() {};

void competition_initialize() {};

#pragma region auton_quick_types

#define clamp_on clamp.set_value(true);
#define clamp_off clamp.set_value(false);

void runIntake(int8_t direction) {
    frontIntake.move_velocity(600 * direction);
    conveyorLift.move_velocity(-600 * direction);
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

#define intakeDown intakeLift.set_value(true);
#define intakeUp intakeLift.set_value(false);

auto dir_ccw = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;
auto dir_cw = lemlib::AngularDirection::CW_CLOCKWISE;

#pragma endregion auton_quick_types

void auton_init()
{
    // initiatlize ladybrown
    intakeDown;
};

void autonomous()
{


};

void drive_init() {
    chassis.calibrate(false);
    clamp.set_value(false);
    doinker.set_value(false);
    intakeLift.set_value(false);
    currentStage = STAGE_1;  // Start at first stage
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
            doinkerStatus = !doinkerStatus;
            doinker.set_value(doinkerStatus);
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
            intakeLiftStatus = !intakeLiftStatus;
            intakeLift.set_value(intakeLiftStatus);
        }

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

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT) && !isMoving) {
            currentStage = static_cast<MovementStage>((currentStage + 1) % 4); // Cycle through 4 stages
            updateMovement();
        }
        
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            currentStage = STAGE_1;  // Instantly reset to first stage
            isMoving = false;
            updateMovement();
        }

        // get left y and right y positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

        // move the robot
        chassis.tank(leftY, rightY);

        // delay to save resources
        pros::delay(1);
    };
}
