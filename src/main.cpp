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
pros::Rotation horizontal_encoder(19);
pros::Rotation vertical_encoder(20);
pros::Rotation wallStakeRotation(8);

pros::Optical intakeOpticalSensor(11);
pros::Distance intakeDistanceSensor(12);
pros::Distance autonResetDistanceSensorRight(17);
pros::Distance autonResetDistanceSensorLeft(16);

int wallStakeCurrentStage = 0; // Start at first stage
int wallStakePositions[] = {
    265,    // rest
    233,    // ready 1
    124,     // score main
    46,     // forward
    180     // score pre
};
#define LB_REST         0
#define LB_READY_1      1
#define LB_SCORE_MAIN   2
#define LB_FORWARD      3
#define LB_SCORE_PRE    4

const int wallStakePosCount = sizeof(wallStakePositions) / sizeof(wallStakePositions[0]);
double wallStakePCoeff = 1.5;
double wallStakeICoeff = 0;
double wallStakeDCoeff = 5;
int wallStakeTargetPosition;
int wallStakeTestHold = -1;

lemlib::PID wallStakePID(wallStakePCoeff, wallStakeICoeff, wallStakeDCoeff, 0, true);

bool clampStatus = false;
bool intakeLiftStatus = false;
bool doinkerArmStatus = false;
bool doinkerClawStatus = false;

int driveIntakeReverseStartTime = -1000;
int driveIntakeReverseTimeout = 300;

auto drive_gearset = pros::v5::MotorGears::ratio_6_to_1;

// motor groups
pros::MotorGroup left_motor_group({-5, 3, -4}, drive_gearset);
pros::MotorGroup right_motor_group({-21, 1, 2}, drive_gearset);

// tracking wheels
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, 2.0 * 96.0 / 95.15, 1.5);
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, 2.0 * 96.0 / 95.35, 0.5);

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motor_group,          // left motor group
                              &right_motor_group,         // right motor group
                              12.5,                       // inch track width
                              lemlib::Omniwheel::NEW_325, // omniwheel size
                              450,                        // drivetrain rpm is 450
                              2                           // horizontal drift is 2 (for now)
);

lemlib::OdomSensors sensors(&vertical_tracking_wheel,   // vertical tracking wheel 1
                            nullptr,                    // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            &horizontal_tracking_wheel, // horizontal tracking wheel 1
                            nullptr,                    // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &inertialSensor             // inertial sensor
);

#pragma region PID chassis

lemlib::ControllerSettings lateral_controller(10,    // proportional gain (kP)
                                              0,    // integral gain (kI)
                                              30, // derivative gain (kD)
                                              3,    // anti windup
                                              1,    // small error range, in inches
                                              100,  // small error range timeout, in milliseconds
                                              3,    // large error range, in inches
                                              500,  // large error range timeout, in milliseconds
                                              20    // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(2.77,             // proportional gain (kP)
                                              0,                // integral gain (kI)
                                              20,             // derivative gain (kD)
                                              2.71166666666667, // anti windup
                                              1,                // small error range, in inches
                                              100,              // small error range timeout, in milliseconds
                                              3,                // large error range, in inches
                                              500,              // large error range timeout, in milliseconds
                                              0                 // maximum acceleration (slew)
);

#pragma endregion PID chassis

lemlib::Chassis chassis(drivetrain,         // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors             // odometry sensors
);

double err = 0;
double previousPosition = 0;

void wallStakeLoop(float speedMultiplier = 1)
{
    wallStakeTargetPosition = wallStakePositions[wallStakeCurrentStage];
    // if (wallStakeTestHold != -1) {
    //     wallStakeTargetPosition = wallStakeTestHold;
    // }
    // Get current position from the rotational sensor
    float angle_in_centidegrees = wallStakeRotation.get_angle();
    float angle_in_degrees = angle_in_centidegrees / 100.0;
    double current_position = angle_in_degrees;
    if (current_position > 340)
        current_position -= 360;
    // double derivative;
    // if (previousPosition != 0)
    // {
    //     derivative = current_position - previousPosition;
    // }
    // PID variables
    double error = current_position - wallStakeTargetPosition;

    double velocity = wallStakePID.update(error);

    // double velocity = wallStakePCoeff * error + wallStakeDCoeff * derivative;
    // Apply motor power
    wallStakeMotor.move(velocity * speedMultiplier);

    err = error;
};

#pragma region quick_type

void doinkerClawSet(bool set)
{
    doinkerClawClose.set_value(set);
    doinkerClawOpen.set_value(!set);
}

#define clamp_on clamp.set_value(true);
#define clamp_off clamp.set_value(false);
#define doinker_down doinkerArm.set_value(true);
#define doinker_up doinkerArm.set_value(false);
#define doinker_open doinkerClawSet(false);
#define doinker_close doinkerClawSet(true);

void runIntake(float direction)
{
    frontIntake.move_velocity(200 * direction);
    conveyorLift.move_velocity(-200 * direction);
}

#define INTAKE_FRONT 1
#define INTAKE_CONVEYOR 2

void runIntakeSolo(float direction, int8_t which)
{
    if (which == INTAKE_FRONT)
    {
        frontIntake.move_velocity(200 * direction);
        conveyorLift.move_velocity(0);
    }
    else if (which == INTAKE_CONVEYOR)
    {
        frontIntake.move_velocity(0);
        conveyorLift.move_velocity(-200 * direction);
    }
}

void runIntakeDiffSpeed(float front_direction, float conveyor_direction) {
    frontIntake.move_velocity(200 * front_direction);
    conveyorLift.move_velocity(-200 * conveyor_direction);
}

#define intakeDown intakeLift.set_value(false);
#define intakeUp intakeLift.set_value(true);

auto dir_ccw = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;
auto dir_cw = lemlib::AngularDirection::CW_CLOCKWISE;

void ladybrownSetWait(int cycle = 0, uint32_t timeout = 3000, bool reset_velocity = true, uint32_t loopWaitTime = 1, float speedMultiplier = 1)
{
    wallStakeCurrentStage = cycle;
    uint32_t start = pros::millis();
    while ((pros::millis() - start) < timeout)
    {
        wallStakeLoop(speedMultiplier);
        pros::delay(loopWaitTime);
    }
    if (reset_velocity)
    {
        wallStakeMotor.move(0);
    }
}

#define RESET_OFFSET_RIGHT_SENSOR 5.875
#define RESET_OFFSET_LEFT_SENSOR 5.75

#define RESET_POSITIVE_COORD 1
#define RESET_NEGATIVE_COORD -1

void resetAutonPositionWithDistance(bool rightSensor=true) {
    lemlib::Pose pose = chassis.getPose();
    float offsetFromCenter;
    float dist;

    if (rightSensor) {
        dist = autonResetDistanceSensorRight.get() / 25.4;
        offsetFromCenter = RESET_OFFSET_RIGHT_SENSOR;
    }
    else {
        dist = autonResetDistanceSensorLeft.get() / 25.4;
        offsetFromCenter = RESET_OFFSET_LEFT_SENSOR;
    }

    float offset = dist + offsetFromCenter;

    if ((pose.theta < 45 && pose.theta > 0) || (pose.theta > 315 && pose.theta < 360)) { // facing up
        chassis.setPose(rightSensor ? (72 - offset) : (-72 + offset), pose.y, pose.theta);
    }
    else if ((pose.theta > 135 && pose.theta < 225)) { // facing down
        chassis.setPose((!rightSensor) ? (72 - offset) : (-72 + offset), pose.y, pose.theta);
    }
    else if ((pose.theta > 45 && pose.theta < 135)) { // facing right
        chassis.setPose(pose.x, rightSensor ? (-72 + offset) : (72 - offset), pose.theta);
    }
    else if ((pose.theta > 225 && pose.theta < 315)) { // facing left
        chassis.setPose(pose.x, (!rightSensor) ? (-72 + offset) : (72 - offset), pose.theta);
    }

    // if (x) {
    //     if ((pose.x < 0 || coordSide == RESET_NEGATIVE_COORD) && coordSide != RESET_POSITIVE_COORD) {
    //         chassis.setPose(-72 + offset, pose.y, pose.theta);
    //     }
    //     else {
    //         chassis.setPose(72 - offset, pose.y, pose.theta);
    //     }
    // }
    // else {
    //     if ((pose.x < 0 || coordSide == RESET_NEGATIVE_COORD) && coordSide != RESET_POSITIVE_COORD) {
    //         chassis.setPose(pose.x, -72 + offset, pose.theta);
    //     }
    //     else {
    //         chassis.setPose(pose.x, 72 - offset, pose.theta);
    //     }
    // }

    controller.rumble(".");
}

void autonRobotShake(
    float angleAmplitude = 3,
    int timeout = 200,
    size_t phaseCount = 1,
    int ladybrownCycle = -1,
    int baseAngle = 0,
    bool useBaseAngle = false,
    bool reset = true,
    int resetTimeout = 200,
    lemlib::TurnToHeadingParams params = {},
    lemlib::TurnToHeadingParams resetParams = {},
    bool resetAsync = true
) {
    float _baseAngle = useBaseAngle ? baseAngle : chassis.getPose().theta;
    for (size_t i = 0; i < phaseCount; i++)
    {
        chassis.turnToHeading(_baseAngle + angleAmplitude, timeout, params);
        if (ladybrownCycle != -1) ladybrownSetWait(ladybrownCycle, timeout);
        chassis.turnToHeading(_baseAngle - angleAmplitude, timeout, params);
        if (ladybrownCycle != -1) ladybrownSetWait(ladybrownCycle, timeout);
    }
    chassis.turnToHeading(_baseAngle, resetTimeout, params, resetAsync);
    if (ladybrownCycle != -1) ladybrownSetWait(ladybrownCycle, timeout);
}

#pragma endregion quick_type

bool opp_is_blue = true; //!<-- CHANGE ON UPLOAD
int oppHueRange[2] = {190, 220}; // Example range for blue hue

const int8_t INTAKE_RUNNING = 0, INTAKE_FLICK_WAIT_DISTANCE = 1, INTAKE_FLICK_AFTER_DISTANCE = 2, INTAKE_FLICK_BACKWARDS = 3;
int8_t intakeColorSortState;
uint32_t intakeLastChangeTime;

bool intakeOppDetected()
{
    double hue = intakeOpticalSensor.get_hue();
    return (hue > oppHueRange[0]) && (hue < oppHueRange[1]);
}

double distprt = 0;

void intakeColorSortLoop()
{
    double hue = intakeOpticalSensor.get_hue();
    double brightness = intakeOpticalSensor.get_brightness();
    double distance = intakeDistanceSensor.get();

    switch (intakeColorSortState)
    {
    case INTAKE_RUNNING:
        runIntake(0.8); // Run intake at default speed
        if (intakeOppDetected() && distance < 200)
        {
            intakeColorSortState = INTAKE_FLICK_WAIT_DISTANCE;
            intakeLastChangeTime = pros::millis();
        }
        break;

    case INTAKE_FLICK_WAIT_DISTANCE:
        runIntake(1); // Run intake at full speed
        if (distance < 164)
        {
            intakeColorSortState = INTAKE_FLICK_BACKWARDS;
            intakeLastChangeTime = pros::millis();
        }
        break;

    case INTAKE_FLICK_BACKWARDS:
        runIntake(-0.9); // Reverse intake to flick ring
        if (pros::millis() - intakeLastChangeTime >= 100)
        {
            intakeColorSortState = INTAKE_RUNNING; // Return to running state
            intakeLastChangeTime = pros::millis();
            controller.set_text(0, 0, "Ring sorted");
        }
        break;

    default:
        runIntake(1); // Failsafe: keep intake running
        controller.set_text(0, 0, "Idle");
        break;
    }
}

void autonColorSortRunForTime(uint32_t timeout = 3000, uint32_t loopWaitTime = 1, bool reset_velocity = false) {
    uint32_t start = pros::millis();
    while ((pros::millis() - start) < timeout)
    {
        intakeColorSortLoop();
        pros::delay(loopWaitTime);
    }
    if (reset_velocity) {
        runIntake(0);
    }
}

void initialize()
{
    intakeUp;
    if (opp_is_blue)
    {
        oppHueRange[0] = 190;
        oppHueRange[1] = 220;
    }
    else
    {
        oppHueRange[0] = 0;
        oppHueRange[1] = 20;
    }
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate();     // calibrate sensors
    wallStakeMotor.set_brake_mode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);
    // print position to brain screen
    pros::Task screen_task([&]()
                           {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading;
            pros::lcd::print(3, "ldbrwn err %f", err); // wall stake error
            // pros::lcd::print(4, "ring %s h %f", intakeOppDetected()?"opp":"---", intakeOpticalSensor.get_hue());
            // pros::lcd::print(4, "Hor Enc: %i", horizontal_encoder.get_position());
            // pros::lcd::print(5, "Ver Enc: %i", vertical_encoder.get_position());

            pros::delay(20);
        } });
}

void disabled() {};

void competition_initialize() {};

#pragma region autonomous

void auton_init()
{
    intakeDown;
}

void auton_pid_tuning_lateral()
{
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 24, 10000);
}

void blue_negative()
{
    intakeLift.set_value(true);
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    runIntakeSolo(1,INTAKE_FRONT);
    chassis.setPose(0, 0, 0);  
    chassis.swingToHeading(-66,DriveSide::LEFT, 800, {.maxSpeed = 127}, true); // 
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    chassis.moveToPoint(-3.85, 10.73, 200, {.forwards = true, .maxSpeed = 127}, true); // move to ring 1
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    intakeLift.set_value(false);
    chassis.moveToPose(-10.5, -5, 0, 2000, {.forwards = false, .maxSpeed = 127}, true); //go to alliance stake
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    pros::delay(1000);
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    runIntake(1); //run intake convyer
    pros::delay(1000); //delay before leaving alliance stake
    chassis.moveToPoint(1.36, 19.37, 1300, {.forwards = true, .maxSpeed = 127}, true); // move near stake 1
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    chassis.turnToHeading(203.6, 500);                                            //turn toward mogo
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    chassis.moveToPoint(11,35, 1800, {.forwards = false, .maxSpeed = 127}, true); // move to stake 1 grabbing position
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    pros::delay(450); //delay before grabbing stake 1
    clamp_on;

    runIntake(0);
    conveyorLift.move_velocity(200*0.75);
    pros::delay(100);                 //ANTIJAM
    frontIntake.move_velocity(200);
    conveyorLift.move_velocity(-200*0.75);

    chassis.turnToHeading(90,500);                                            //turn toward ring 2
    chassis.moveToPoint(30,38, 700, {.forwards = true, .maxSpeed = 127,.minSpeed=100}, true);  //move to ring 2
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    chassis.turnToHeading(0,500);                                            //turn toward ring 3
    chassis.moveToPoint(32,54, 700, {.forwards = true, .maxSpeed = 127}, true);  //grab ring 3
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    chassis.moveToPoint(30,38, 700, {.forwards = false, .maxSpeed = 127,.minSpeed=100}, true);  //move back from ring 3
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    chassis.moveToPose(41, 57, 30, 1000, {.forwards = true, .maxSpeed = 127}, true); //grab ring 4
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    pros::delay(1000);
    frontIntake.move_velocity(0);
    conveyorLift.move_velocity(-200*0.75);
    ladybrownSetWait(5, 500);  //do this after each chassis movement to keep it up
    chassis.moveToPose(53, 58, 46, 2000, {.forwards = true, .maxSpeed = 127}, true); //move to wallstake
    pros::delay(2000);
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    chassis.moveToPoint(3, 52, 1200, {.forwards = false, .maxSpeed = 127,.minSpeed=127}, true);  //bar touch
    pros::delay(200);
    ladybrownSetWait(3, 500);  //rape position

}

void red_negative()
{
    intakeColorSortLoop();
    intakeLift.set_value(true);
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    runIntakeSolo(1,INTAKE_FRONT);
    chassis.setPose(0, 0, 0);  
    chassis.swingToHeading(66,DriveSide::RIGHT, 800, {.maxSpeed = 127}, true); // switched to reflect
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    chassis.moveToPoint(3.85, 10.73, 200, {.forwards = true, .maxSpeed = 127}, true); // move to ring 1  reflected
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    intakeLift.set_value(false);
    conveyorLift.move_velocity(-25);
    chassis.moveToPose(13, -4.5, 0, 2000, {.forwards = false, .maxSpeed = 127}, true); //go to alliance stake reflected
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    pros::delay(1000);
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    // runIntake(1); //run intake convyer

    intakeColorSortLoop();

    pros::delay(800); //delay before leaving alliance stake
    chassis.moveToPoint(-1.36, 13.37, 1100, {.forwards = true, .maxSpeed = 127}, true); // move near stake 1 reflected
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    chassis.turnToHeading(-203.6, 500);                                            //turn toward mogo switched to reflect
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    chassis.moveToPoint(-11,35, 1650, {.forwards = false, .maxSpeed = 127}, true); // move to stake 1 grabbing position reflected
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    pros::delay(450); //delay before grabbing stake 1
    clamp_on;

    runIntake(0);
    conveyorLift.move_velocity(200*0.75);
    pros::delay(100);                 //ANTIJAM
    frontIntake.move_velocity(200);
    conveyorLift.move_velocity(-200*0.55);

    chassis.turnToHeading(-90,500);  //switched                                          //turn toward ring 2
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    chassis.moveToPoint(-40,38, 800, {.forwards = true, .maxSpeed = 127,.minSpeed=100}, true);  //move to ring 2 - switched
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    chassis.turnToHeading(0,500);  //switched                                          //turn toward ring 2
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    chassis.moveToPoint(-52.614, 47.3, 1000, {.forwards = true, .maxSpeed = 127}, true); //go to ladybrown position
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    chassis.swingToHeading(-46.5,DriveSide::LEFT, 800, {.maxSpeed = 127}, true); // switched to reflect
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    pros::delay(300);
    ladybrownSetWait(3, 500);  //do this after each chassis movement to keep it up
    pros::delay(200);
    chassis.moveToPoint(-48, 40, 1000, {.forwards = false, .maxSpeed = 127}, true); //go back after ladybrown
    chassis.moveToPoint(-47, 45.5, 1000, {.forwards = true, .maxSpeed = 127}, true); //go to ring 3
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    chassis.swingToHeading(66,DriveSide::RIGHT, 500, {.maxSpeed = 127}, true); // switched to reflec    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    chassis.moveToPoint(-7, 43, 700, {.forwards = true, .maxSpeed = 127, .minSpeed = 127}, true); //go to ring 4 and bar touch
    ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    chassis.turnToHeading(53,500);  //switched                                          //turn toward ring 2
    pros::delay(800);
    ladybrownSetWait(3, 500);  //do this after each chassis movement to keep it up

    // ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    // chassis.moveToPose(-53, 58, -46, 2000, {.forwards = true, .maxSpeed = 127}, true); //move to wallstake - switched angle as well
    // pros::delay(2000);
    // ladybrownSetWait(4, 500);  //do this after each chassis movement to keep it up
    // chassis.moveToPoint(-3, 52, 1200, {.forwards = false, .maxSpeed = 127,.minSpeed=127}, true);  //bar touch - switched
    // pros::delay(200);
    // ladybrownSetWait(4, 500);  //rape position
}

void red_pos()
{
    doinker_down;
    doinker_open;
    chassis.setPose(0, 0, -25.52);                                                     // reset odometry
    runIntakeSolo(1,INTAKE_FRONT);
    doinkerClawOpen.set_value(true);                                              // open doinker claw at start
    chassis.moveToPoint(-11.096, 24.047, 750, {.forwards = true, .maxSpeed = 127,.minSpeed=127}, true); // move to goal rush
    ladybrownSetWait(4,750);
    pros::delay(400);
    doinker_close;
    chassis.moveToPoint(-10, 12,900, {.forwards = false, .maxSpeed = 127,.minSpeed=127}, true); // move back with mogo
    ladybrownSetWait(4,1000);
    doinker_open;
    pros::delay(500);
    chassis.moveToPoint(-10, 10, 500, {.forwards = false, .maxSpeed = 127,.minSpeed=127}, true); // moce back to realse goal
    ladybrownSetWait(4,500);
    doinker_up;
    pros::delay(150);
    chassis.turnToHeading(180,500);  //switched                                          //turn toward ring 2
    chassis.moveToPoint(-4, 22,600, {.forwards = false, .maxSpeed = 127,.minSpeed=90}, true); // moce back to realse goal
    ladybrownSetWait(4,1000);
    pros::delay(500);
    clamp_on;
    ladybrownSetWait(4,1000);
    runIntake(1);
    conveyorLift.move_velocity(-200*0.8);
    ladybrownSetWait(4,1000);
    // pros::delay(100);                 //ANTIJAM
    // frontIntake.move_velocity(200);
    // conveyorLift.move_velocity(-200*0.8);


    // pros::delay(500);
    // runIntake(1);
    chassis.moveToPoint(-2, 22,800, {.forwards = true, .maxSpeed = 127,.minSpeed=100}, true); // moce back to realse goal
    ladybrownSetWait(4,800);
    chassis.turnToHeading(0,500,{.direction=dir_ccw});
    ladybrownSetWait(4,500);
    clamp_off;
    chassis.moveToPoint(-1.75, 24.5,1500, {.forwards = true, .maxSpeed = 127,.minSpeed=100}, true); // moce back to realse goal
    ladybrownSetWait(4,1500);
    chassis.swingToHeading(50.97,lemlib::DriveSide::RIGHT,700);
    pros::delay(500);
    ladybrownSetWait(3,700);
};

#pragma region auton_skill_part_defines

// positive side
#define part1 true
#define part2 true
#define part3 true
// negative side
#define part4 true
#define part5 true
#define part6 true
// to right
#define part7 true // from tl corner to stake at 48,0
#define part8 false
#define part9 false // last corner placement
#define part10 false // final alliance stake blue score

#pragma endregion auton_skill_part_defines

void auton_skills()
{
    if (part1)
    {
        chassis.setPose(-62.5, 0, 90);
        runIntake(1);
        pros::delay(400);
        runIntake(0);
        chassis.moveToPose(-54, 0, 0, 700, {.lead=0, .minSpeed=80});
        chassis.turnToHeading(0, 200, {.minSpeed=100, .earlyExitRange=5});
        chassis.moveToPose(-48, -8, 0, 600, {.forwards=false, .lead=0, .minSpeed=127, .earlyExitRange=4}, false);
        resetAutonPositionWithDistance(false);
        chassis.moveToPose(-48, -28, 0, 900, {.forwards=false, .lead=0, .minSpeed=40});
        chassis.waitUntil(12);
        clamp_on;
        pros::delay(150);
        runIntake(1);
        chassis.moveToPose(-35.89, -23, 118, 800, {.lead=0, .minSpeed=127, .earlyExitRange=3});
        chassis.moveToPose(-1.52, -41.73, 104, 800, {.lead=0.2, .earlyExitRange=6});
        chassis.moveToPose(12.81, -46.3, 92, 400, {.lead=0, .minSpeed=127, .earlyExitRange=3}, false);
        chassis.turnToHeading(90, 400);

        chassis.moveToPose(36, -48, 90, 600, {.lead=0, .minSpeed=127, .earlyExitRange=2});
        chassis.moveToPose(41, -48, 90, 600, {.lead=0});
    }
    if (part2)
    {
        if (!part1)
        { // 1 is scored, 1 is being put into ladybrown grip
            chassis.setPose(24, -48, 90);
            clamp_on;
            ladybrownSetWait(LB_READY_1, 2000);
            chassis.turnToHeading(97, 1000);
            runIntake(1);
        }
        //*LADYBROWN

        // back to middle to align with ladybrown
        // chassis.moveToPose(12, -42, 180, 1000, {.forwards=false, .lead=0.1, .minSpeed=127});
        chassis.moveToPose(0, -42, 180, 1500, {.forwards=false, .lead=0, .minSpeed=70});
        runIntakeDiffSpeed(1, -0.1);
        runIntakeSolo(1, INTAKE_FRONT);
        ladybrownSetWait(LB_READY_1, 1200);

        chassis.turnToHeading(180, 600);
        runIntake(1);
        ladybrownSetWait(LB_READY_1, 600);
        resetAutonPositionWithDistance(true);

        // score first
        chassis.moveToPose(0, -64, 180, 1000, {.minSpeed=40, .earlyExitRange=1});
        chassis.waitUntil(18);
        // chassis.turnToHeading(180, 1000);
        runIntake(-0.5);
        chassis.turnToHeading(180, 400);
        runIntake(0.1);
        autonRobotShake(20, 250, 2, LB_FORWARD, 180, true);

        // ready next
        chassis.moveToPose(0, -61, 180, 1000, {.forwards=false, .lead=0, .minSpeed=40, .earlyExitRange=1});
        ladybrownSetWait(LB_READY_1, 400);
        runIntake(1);
        ladybrownSetWait(LB_READY_1, 400); // <-- time to wait for ring to get in

        // score next
        chassis.moveToPose(0, -64, 180, 1000, {.minSpeed=40, .earlyExitRange=1});
        chassis.waitUntilDone();
        runIntake(-0.1);
        autonRobotShake(20, 250, 2, LB_FORWARD, 180, true);

        //*BL CORNER SCORING

        // back up for next part, BL corner
        runIntake(1);
        chassis.moveToPose(0, -48, -90, 1000, {.forwards=false, .lead=0, .minSpeed=40, .earlyExitRange=1});
        ladybrownSetWait(LB_REST, 1000);
    }
    if (part3)
    {
        if (!part2)
        {
            chassis.setPose(0, -48, 180);
            clamp_on;
            runIntake(1);
        }
        chassis.moveToPose(-16, -48, -90, 800, {.lead=0, .minSpeed=70, .earlyExitRange=3});
        chassis.moveToPose(-44, -48, -90, 800, {.lead=0, .minSpeed=70});
        chassis.moveToPose(-56, -48, -90, 800, {.lead=0, .minSpeed=70}, false);
        runIntake(0);
        chassis.moveToPose(-44, -58, 135, 500, {.lead=0, .minSpeed=90, .earlyExitRange=1}, false);
        runIntake(1);
        chassis.moveToPose(-30, -68, 90, 600, {.lead=0.2, .minSpeed=127});

        chassis.turnToHeading(90, 200, {}, false);

        resetAutonPositionWithDistance();
        pros::delay(500);

        chassis.moveToPose(-57, -64, 90, 800, {.forwards=false, .lead=0, .minSpeed=127}, false);
        clamp_off;
        runIntake(-0.5);
        chassis.moveToPose(-48, -40, 180, 1000, {.lead=0, .minSpeed=120});
        chassis.turnToHeading(180, 1000, {}, false);

        resetAutonPositionWithDistance(true);
    }

    if (part4) { // part 1 mirror across x axis
        if (!part3) {
            chassis.setPose(-48, 0, 180);
        }
        chassis.moveToPose(-48, 0, 180, 1000, {.forwards=false, .lead=0, .minSpeed=127, .earlyExitRange=4}, false);
        resetAutonPositionWithDistance(true);
        chassis.moveToPose(-48, 28, 180, 900, {.forwards=false, .lead=0, .minSpeed=40});
        chassis.waitUntil(12);
        clamp_on;
        pros::delay(150);
        runIntake(1);
        chassis.moveToPose(-35.89, 23, 62, 800, {.lead=0, .minSpeed=127, .earlyExitRange=3});

        chassis.moveToPose(-8, 44, 90, 700, {.lead=0, .minSpeed=50, .earlyExitRange=3}, false);
        chassis.turnToHeading(90, 400, {}, false);
        resetAutonPositionWithDistance(false);

        chassis.moveToPose(12.81, 46.3, 88, 400, {.lead=0, .minSpeed=127, .earlyExitRange=3}, false);

        chassis.moveToPose(36, 48, 90, 600, {.lead=0, .minSpeed=127, .earlyExitRange=2});
        chassis.moveToPose(41, 48, 90, 600, {.lead=0}, false);
        chassis.turnToHeading(90, 300);
        resetAutonPositionWithDistance(false);
    }
    if (part5) // part 2 mirror across x axis
    {
        if (!part4)
        { // 1 is scored, 1 is being put into ladybrown grip
            chassis.setPose(24, 48, 90);
            clamp_on;
            ladybrownSetWait(LB_READY_1, 2000);
            chassis.turnToHeading(83, 1000);
            runIntake(1);
        }
        //*LADYBROWN

        // back to middle to align with ladybrown
        // chassis.moveToPose(12, -42, 180, 1000, {.forwards=false, .lead=0.1, .minSpeed=127});
        chassis.moveToPose(0, 42, 0, 1500, {.forwards=false, .lead=0, .minSpeed=70});
        runIntakeDiffSpeed(1, -0.1);
        runIntakeSolo(1, INTAKE_FRONT);
        ladybrownSetWait(LB_READY_1, 1200);

        chassis.turnToHeading(0, 600);
        runIntake(1);
        ladybrownSetWait(LB_READY_1, 600);
        resetAutonPositionWithDistance(false);

        // score first
        chassis.moveToPose(0, 64, 0, 1000, {.minSpeed=40, .earlyExitRange=1});
        chassis.waitUntil(18);
        // chassis.turnToHeading(180, 1000);
        runIntake(-0.5);
        pros::delay(400);
        runIntake(0.1);
        autonRobotShake(20, 250, 2, LB_FORWARD, 0, true);

        // ready next
        chassis.moveToPose(0, 61, 0, 1000, {.forwards=false, .lead=0, .minSpeed=40, .earlyExitRange=1});
        ladybrownSetWait(LB_READY_1, 400);
        runIntake(1);
        ladybrownSetWait(LB_READY_1, 400); // <-- time to wait for ring to get in

        // score next
        chassis.moveToPose(0, 64, 0, 1000, {.minSpeed=40, .earlyExitRange=1});
        chassis.waitUntilDone();
        runIntake(-0.1);
        autonRobotShake(20, 250, 2, LB_FORWARD, 0, true);

        //*BL CORNER SCORING

        // back up for next part, BL corner
        runIntake(1);
        chassis.moveToPose(0, 48, 270, 1000, {.forwards=false, .lead=0, .minSpeed=40, .earlyExitRange=1});
        ladybrownSetWait(LB_REST, 1000);
    }
    if (part6) { // part 3 mirror across x axis
        if (!part2)
        {
            chassis.setPose(0, 48, 0);
            clamp_on;
            runIntake(1);
        }
        chassis.moveToPose(-16, 48, 270, 800, {.lead=0, .minSpeed=70, .earlyExitRange=3});
        chassis.moveToPose(-44, 48, 270, 1700, {.lead=0, .minSpeed=70});
        chassis.moveToPose(-56, 48, 270, 800, {.lead=0, .minSpeed=70}, false);
        runIntake(0);
        chassis.moveToPose(-44, 238, 45, 500, {.lead=0, .minSpeed=90, .earlyExitRange=1}, false);
        runIntake(1);
        chassis.moveToPose(-30, 68, 90, 600, {.lead=0.2, .minSpeed=127});

        chassis.turnToHeading(90, 200, {}, false);

        resetAutonPositionWithDistance(true);
        pros::delay(500);

        chassis.moveToPose(-57, 64, 90, 800, {.forwards=false, .lead=0, .minSpeed=127}, false);
        clamp_off;
        runIntake(-0.5);
        chassis.moveToPose(-48, 48, 180, 900, {.lead=0, .minSpeed=120});
        chassis.turnToHeading(180, 300, {}, false);

        resetAutonPositionWithDistance(false);
    }
    if (part7) {
        if (!part6) {
            chassis.setPose(-48, 48, 135);
        }
        runIntake(1);
        chassis.moveToPose(0, 0, 135, 1400, {.lead=0, .minSpeed=100, .earlyExitRange=3});
        chassis.moveToPose(20, -20, 135, 700, {.lead=0, .minSpeed=100, .earlyExitRange=3});
        pros::delay(300);
        runIntakeSolo(1, INTAKE_FRONT);
        chassis.moveToPose(24, -24, 135, 1000, {.lead=0, .minSpeed=40});
        chassis.turnToHeading(180, 500, {}, false);
        resetAutonPositionWithDistance(false);
        chassis.moveToPose(38, -10, -135, 1000, {.forwards=false, .minSpeed=127, .earlyExitRange=2});
        chassis.moveToPoint(52, 0, 400, {.forwards=false}, false);
        clamp_on;
        runIntake(1);
        chassis.moveToPose(45, -3, -135, 1000, {.minSpeed=40});
    }
    if (part8) {
        if (!part7) {
            chassis.setPose(48, 0, -135);
        }
        if (part7) {
            chassis.waitUntilDone();
            clamp_off;
        }
        pros::delay(800);
        runIntake(0);

        chassis.moveToPose(40, -12, -60, 900, {.lead=0, .minSpeed=127, .earlyExitRange=4});
        chassis.moveToPose(56, -22, -60, 600, {.forwards=false, .lead=0, .minSpeed=110, .earlyExitRange=3});
        ladybrownSetWait(LB_READY_1, 700);
        clamp_on;
        pros::delay(100);

        runIntake(1);
        chassis.turnToHeading(180, 700, {.minSpeed=70, .earlyExitRange=3});
        ladybrownSetWait(LB_READY_1, 700);
        chassis.moveToPose(59, -44, 170, 1000, {.lead=0, .minSpeed=100}); // get first red ring
        ladybrownSetWait(LB_READY_1, 1000);
        chassis.moveToPose(48, -59, -90, 700, {.lead=0, .minSpeed=100, .earlyExitRange=2}); // get next red ring
        ladybrownSetWait(LB_READY_1, 700);
        chassis.moveToPose(58, -59, 0, 1000, {.forwards=false, .lead=0.3, .minSpeed=100, .earlyExitRange=2});
        ladybrownSetWait(LB_READY_1, 700);

        clamp_off;

        chassis.moveToPose(57, -56, 0, 800, {}, false);
        resetAutonPositionWithDistance();
        pros::delay(300);

        chassis.turnToHeading(180, 600, {.minSpeed=127, .earlyExitRange=1});

        // move back up to mogo
        chassis.moveToPose(57, -8, -180, 1200, {.forwards=false, .lead=0.1, .minSpeed=127, .earlyExitRange=6});
        ladybrownSetWait(LB_READY_1, 1200);
        chassis.moveToPose(57, 3, 180, 500, {.forwards=false, .lead=0, .minSpeed=40, .earlyExitRange=1});
        ladybrownSetWait(LB_READY_1, 500);

        clamp_on;

        chassis.moveToPose(53, 0, 90, 1200, {.forwards=false, .lead=0}, false);
        runIntake(-0.1);
        ladybrownSetWait(LB_FORWARD, 1200);
        runIntake(1);
    }
    if (part9) {
        if (!part8) {
            chassis.setPose(48, 0, 90);
            clamp_on;
        }

        chassis.moveToPose(53, 12, 0, 1000, {.lead=0}, false);
        resetAutonPositionWithDistance();

        chassis.turnToHeading(-45, 800, {.minSpeed=127, .earlyExitRange=10});
        chassis.moveToPose(27, 24, -30, 1000, {.lead=0.1, .minSpeed=127, .earlyExitRange=3});
        // autonColorSortRunForTime(1000);
        runIntake(1);

        chassis.moveToPose(35, 60, 90, 800, {.lead=0, .minSpeed=127, .earlyExitRange=2}); // align with first ring
        chassis.moveToPose(40, 60, 90, 400, {.lead=0, .minSpeed=127, .earlyExitRange=2}); // first ring
        chassis.turnToHeading(90, 300, {}, false);
        resetAutonPositionWithDistance(false);

        chassis.moveToPose(60, 48, 180, 1000, {.lead=0, .minSpeed=127, .earlyExitRange=2}); // second ring
        // autonColorSortRunForTime(1000);

        chassis.moveToPose(60, 36, 180, 1000, {.lead=0, .minSpeed=127}, false); // go further in case
        // autonColorSortRunForTime(1500);
        resetAutonPositionWithDistance(false);

        chassis.moveToPose(66, 60, 180, 700, {.forwards=false, .lead=0.2, .minSpeed=127, .earlyExitRange=2});
        autonColorSortRunForTime(500);

        clamp_off;
        runIntake(-1);
    }
    if (part10) {
        if (!part9) return; // need part 9 to run for this to run due to the uncertainty of ring positions

        intakeUp;

        chassis.moveToPose(63, 48, 180, 600, {.lead=0, .minSpeed=127, .earlyExitRange=2});
        chassis.moveToPose(63, 24, 180, 500, {.lead=0, .minSpeed=127, .earlyExitRange=2});
        intakeDown;
        runIntake(1);
        ladybrownSetWait(LB_READY_1, 500);
        chassis.moveToPose(60, -12, 180, 1500, {.minSpeed=127, .earlyExitRange=2});
        ladybrownSetWait(LB_READY_1, 1500);
        chassis.turnToHeading(180, 500);
        ladybrownSetWait(LB_READY_1, 500);
        resetAutonPositionWithDistance(false);

        chassis.moveToPose(40, 0, 90, 600, {.forwards=false, .lead=0, .minSpeed=127, .earlyExitRange=2});
        chassis.turnToHeading(90, 600, {}, false);
        resetAutonPositionWithDistance();
        chassis.moveToPose(52, 0, 90, 1000, {.lead=0}, false);
        runIntake(-0.1);
        chassis.turnToHeading(90, 2000);
        ladybrownSetWait(LB_FORWARD, 2000);
        chassis.moveToPose(53, 0, 90, 200, {.lead=0});

        chassis.moveToPose(48, 0, 90, 800, {.forwards=false, .lead=0});
        ladybrownSetWait(LB_REST, 800);
    }
}

void auton_curve_test()
{
    chassis.setPose(0, 0, 0);
    chassis.moveToPose(-24, 48, -90, 4000, {.lead = 0});
}

void auton_tuning_angular()
{
    chassis.setPose(0, 0, 0);
    chassis.turnToHeading(90, 10000);
}

void auton_tuning_angular_steady_state_error()
{
    for (float i = 100; i <= 180; i += 10)
    {
        chassis.setPose(0, 0, 0);
        chassis.turnToHeading(i, 2000, {}, false);
        pros::delay(5000);
    }
}

void auton_tuning_lateral()
{
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 48, 100000);
}

void auton_ladybrown_move_test() {
    chassis.setPose(0, 0, 0);
    chassis.moveToPose(0, 48, 0, 2000, {});
    chassis.moveToPose(0, 96, 0, 2000, {});
    ladybrownSetWait(2, 2000);
    chassis.moveToPose(0, 48, 0, 2000, {.forwards=false});
    ladybrownSetWait(5, 2000);
    chassis.moveToPose(0, 0, 0, 2000, {.forwards=false});
    ladybrownSetWait(2, 2000);
    ladybrownSetWait(5, 2000);
}

void auton_skills_test() {
    chassis.setPose(-63, 0, 90);
    runIntake(1);
    pros::delay(400);
    runIntake(-0.25);
    chassis.moveToPose(-56.25, 3.25, 45, 300, {.minSpeed=127, .earlyExitRange=3});
    chassis.moveToPose(-48, -18, 0, 400, {.forwards=false, .lead=0, .minSpeed=127, .earlyExitRange=4});
    chassis.moveToPose(-48, -27, 0, 1000, {.forwards=false, .lead=0, .minSpeed=40}, false);
    clamp_on;
    runIntake(1);
    chassis.moveToPose(-35.89, -23, 118, 800, {.lead=0, .minSpeed=127, .earlyExitRange=3});
    chassis.moveToPose(-1.52, -41.73, 104, 800, {.lead=0.2, .minSpeed=127, .earlyExitRange=6});
    chassis.moveToPose(12.81, -46.3, 92, 400, {.lead=0, .minSpeed=127, .earlyExitRange=3});

    chassis.moveToPose(36, -48, 90, 600, {.lead=0, .minSpeed=127, .earlyExitRange=2});
    chassis.moveToPose(41, -48, 90, 600, {.lead=0});

    //*LADYBROWN

    // back to middle to align with ladybrown
    // chassis.moveToPose(12, -42, 180, 1000, {.forwards=false, .lead=0.1, .minSpeed=127});
    chassis.moveToPose(0, -42, 180, 1500, {.forwards=false, .lead=0, .minSpeed=70});
    runIntakeSolo(1, INTAKE_FRONT);
    pros::delay(300);
    ladybrownSetWait(LB_READY_1, 1200);

    chassis.turnToHeading(180, 600);
    runIntake(1);
    ladybrownSetWait(LB_READY_1, 600);
    resetAutonPositionWithDistance(true);

    // score first
    chassis.moveToPose(0, -64, 180, 1000, {.minSpeed=40, .earlyExitRange=1});
    chassis.waitUntil(18);
    // chassis.turnToHeading(180, 1000);
    runIntake(-0.5);
    wallStakeMotor.move(127);
    pros::delay(300);
    runIntake(0.2);
    autonRobotShake(10, 100, 2, LB_FORWARD, 180, true);

    // ready next
    chassis.moveToPose(0, -61, 180, 1000, {.forwards=false, .lead=0, .minSpeed=40, .earlyExitRange=1});
    ladybrownSetWait(LB_READY_1, 600);
    runIntake(1);
    ladybrownSetWait(LB_READY_1, 300); // <-- time to wait for ring to get in

    // score next
    chassis.moveToPose(0, -64, 180, 1000, {.minSpeed=40, .earlyExitRange=1});
    // chassis.turnToHeading(180, 1000);
    runIntake(-0.5);
    wallStakeMotor.move(127);
    pros::delay(300);
    // ladybrownSetWait(LB_FORWARD, 700);
    autonRobotShake(10, 100, 2, LB_FORWARD, 180, true);

    //*BL CORNER SCORING

    // back up for next part, BL corner
    runIntake(1);
    chassis.moveToPose(0, -48, -90, 1000, {.forwards=false, .lead=0, .minSpeed=40, .earlyExitRange=1});
    ladybrownSetWait(LB_REST, 1000);

    chassis.moveToPose(-24, -48, -90, 400, {.lead=0, .minSpeed=127, .earlyExitRange=3});
    chassis.moveToPose(-36, -48, -90, 300, {.lead=0, .minSpeed=127, .earlyExitRange=3}, false);
    resetAutonPositionWithDistance(false);
    chassis.moveToPose(-42, -48, -90, 300, {.lead=0, .minSpeed=127, .earlyExitRange=3}, false);
    pros::delay(200);
    chassis.moveToPose(-54, -48, -90, 300, {.lead=0, .minSpeed=127, .earlyExitRange=3}, false);
    pros::delay(200);

    chassis.moveToPose(-48, -60, 135, 600, {.lead=0, .minSpeed=127, .earlyExitRange=3});
    chassis.moveToPose(-36, -60, 90, 800, {.lead=0, .minSpeed=80, .earlyExitRange=2});

    chassis.moveToPose(-62, -62, 60, 500, {.forwards=false, .lead=0, .minSpeed=127, .earlyExitRange=1}, false);
    clamp_off;
}

void autonomous()
{
    auton_init();

    // auton_tuning_angular();
    // auton_tuning_angular_steady_state_error();
    // auton_tuning_lateral();
    // auton_curve_test();
    // auton_ladybrown_move_test();
    // red_pos();
    // red_negative();
    auton_skills();
    // auton_skills_test();
};

#pragma endregion autonomous

void drive_init()
{
    clamp.set_value(false);
    doinkerArm.set_value(false);
    doinkerClawOpen.set_value(true);
    intakeLift.set_value(false);
    wallStakeCurrentStage = 0; // Start at first stage
}

void opcontrol()
{
    drive_init();
    // loop forever
    while (true)
    {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1))
        {
            clampStatus = !clampStatus;
            clamp.set_value(clampStatus);
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1))
        {
            doinkerArmStatus = !doinkerArmStatus;
            doinkerArm.set_value(doinkerArmStatus);
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B))
        {
            doinkerClawStatus = !doinkerClawStatus;
            if(doinkerClawStatus){
                doinkerClawClose.set_value(false);
                doinkerClawOpen.set_value(true);
            }
            else {
                doinkerClawOpen.set_value(false);
                doinkerClawClose.set_value(true);
            }
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y))
        {
            intakeLiftStatus = !intakeLiftStatus;
            intakeLift.set_value(intakeLiftStatus);
        }
        if (!controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2))
        {
            intakeColorSortState = INTAKE_RUNNING;
        }
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2))
        {
            intakeColorSortLoop(); // uncomment if enabling color sort
            // runIntake(1); // comment if enabling color sort
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
        {
            runIntake(-1);
        }
        else if (driveIntakeReverseStartTime + driveIntakeReverseTimeout > (int)pros::millis()) {
            runIntakeSolo(-0.1,INTAKE_CONVEYOR);
        }
        else
        {
            runIntake(0);
        }


        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT))
        {
            wallStakeCurrentStage = LB_READY_1;
            driveIntakeReverseStartTime = pros::millis();
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN))
        {
            wallStakeCurrentStage = LB_REST; // Instantly reset to first stage
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT))
        {
            wallStakeCurrentStage = LB_FORWARD; // Instantly reset to first stage
            driveIntakeReverseStartTime = pros::millis();
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP))
        {
            wallStakeCurrentStage = wallStakeCurrentStage == LB_SCORE_MAIN ? LB_SCORE_PRE : LB_SCORE_MAIN;
            driveIntakeReverseStartTime = pros::millis();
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