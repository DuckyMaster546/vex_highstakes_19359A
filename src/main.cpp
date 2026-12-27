/**
 * Team 19359A - VEX V5 Robotics Competition 2024-2025: High Stakes
 *
 * Single-file robot program built on PROS 4.1.1 and LemLib 0.5.5.
 *
 * Layout of this file:
 *   - Hardware declarations: pneumatics, drive/mechanism motors, IMU, rotation,
 *     optical and distance sensors
 *   - LemLib chassis: tracking wheels, drivetrain, odometry sensors, lateral and
 *     angular PID controller settings
 *   - Lady Brown (wall stake) position PID and mechanism helper macros
 *   - Distance-sensor odometry reset and intake colour-sort state machine
 *   - Brain-screen autonomous selector and match autonomous routines
 *   - Programming skills routine (auton_skills) and tuning routines
 *   - Driver control (opcontrol)
 *
 * See docs/hardware-map.md and docs/auton-routes.md for the port map,
 * controller bindings and autonomous route breakdown.
 */

#include "fmt/format.h"
#include "lemlib/api.hpp"
#include "liblvgl/llemu.hpp"
#include "pros/misc.h"
#include "pros/rtos.h"
#include "main.h"

pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::adi::DigitalOut clamp{'A'};
pros::adi::DigitalOut intakeLift{'D'};
pros::adi::DigitalOut doinkerArm{'B'};
pros::adi::DigitalOut doinkerClawClose{'E'};
pros::adi::DigitalOut doinkerClawOpen{'C'};
pros::adi::DigitalOut tipper{'F'};


pros::Motor leftMotor1(5);
pros::Motor leftMotor2(3);
pros::Motor leftMotor3(4);

pros::Motor rightMotor1(21);
pros::Motor rightMotor2(1);
pros::Motor rightMotor3(2);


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
    180,     // score pre
    90      //skills ladybrown
};
#define LB_REST         0
#define LB_READY_1      1
#define LB_SCORE_MAIN   2
#define LB_FORWARD      3
#define LB_SCORE_PRE    4
#define LB_SKILLS       5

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
bool tipperStatus = false;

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
int oppHueRange[4] = {170, 250,0,0}; // Example range for blue hue

const int8_t INTAKE_RUNNING = 0, INTAKE_FLICK_WAIT_DISTANCE = 1, INTAKE_FLICK_AFTER_DISTANCE = 2, INTAKE_FLICK_BACKWARDS = 3;
int8_t intakeColorSortState;
uint32_t intakeLastChangeTime;

bool intakeOppDetected()
{
    double hue = intakeOpticalSensor.get_hue();
    if (opp_is_blue)
    {
        oppHueRange[0] = 170;
        oppHueRange[1] = 250;
        
    }
    else
    {
        oppHueRange[0] = 0;
        oppHueRange[1] = 40;
        oppHueRange[2] = 300;
        oppHueRange[3] = 360;
        return ((hue > oppHueRange[0]) && (hue < oppHueRange[1]) || (hue > oppHueRange[2]) && (hue < oppHueRange[3]));

    }
    return (hue > oppHueRange[0]) && (hue < oppHueRange[1]);
}



bool correctIntakeDetected()
{
    double hue = intakeOpticalSensor.get_hue();
    if (opp_is_blue)
    {
        oppHueRange[0] = 0;
        oppHueRange[1] = 40;
        return ((hue > oppHueRange[0]) && (hue < oppHueRange[1]));
        
    }
    else
    {
        oppHueRange[0] = 170;
        oppHueRange[1] = 250;
        
    }
    return (hue > oppHueRange[0]) && (hue < oppHueRange[1]);
}

double distprt = 0;


int intakeColorSortLoop(bool yay) {
    double hue = intakeOpticalSensor.get_hue();
    double brightness = intakeOpticalSensor.get_brightness();
    double distance = intakeDistanceSensor.get();

    switch (intakeColorSortState) {
    case INTAKE_RUNNING:
        runIntake(0.8); // Run intake at default speed
        if (intakeOppDetected() && distance < 200) {
            intakeColorSortState = INTAKE_FLICK_WAIT_DISTANCE;
            intakeLastChangeTime = pros::millis();
        }
        // if(correctIntakeDetected()){
        //     runIntake(0);
        //     // pros::c::delay(5000);
        //     return static_cast<int>(1);
        //     break;
            
        // }
        
        break;

    case INTAKE_FLICK_WAIT_DISTANCE:
        runIntake(1); // Run intake at full speed
        if (distance < 194) {
            intakeColorSortState = INTAKE_FLICK_BACKWARDS;
            intakeLastChangeTime = pros::millis();
        }
        break;

    case INTAKE_FLICK_BACKWARDS:
        runIntake(-0.9); // Reverse intake to flick ring
        if (pros::millis() - intakeLastChangeTime >= 80) {
            intakeColorSortState = INTAKE_RUNNING; // Return to running state
            intakeLastChangeTime = pros::millis();
            // controller.set_text(0, 0, "Ring sorted");
            return static_cast<int>(hue); // Return sorted hue value
        }
        break;

    default:
        runIntake(1); // Failsafe: keep intake running
        // controller.set_text(0, 0, "Idle");
        break;
    }

    return -1; // Return -1 if no color has been sorted yet
}



int intakeColorSortLoopHOLD(bool yay) {
    double hue = intakeOpticalSensor.get_hue();
    double brightness = intakeOpticalSensor.get_brightness();
    double distance = intakeDistanceSensor.get();

    switch (intakeColorSortState) {
    case INTAKE_RUNNING:
        runIntake(0.4); // Run intake at default speed
        if (intakeOppDetected() && distance < 200) {
            intakeColorSortState = INTAKE_FLICK_WAIT_DISTANCE;
            intakeLastChangeTime = pros::millis();
        }
        if(correctIntakeDetected()){
            runIntake(0);
            // pros::c::delay(5000);
            return static_cast<int>(1);
            break;
            
        }
        
        break;

    case INTAKE_FLICK_WAIT_DISTANCE:
        runIntake(0.4); // Run intake at full speed
        if (distance < 194) {
            intakeColorSortState = INTAKE_FLICK_BACKWARDS;
            intakeLastChangeTime = pros::millis();
        }
        break;

    case INTAKE_FLICK_BACKWARDS:
        runIntake(-0.9); // Reverse intake to flick ring
        if (pros::millis() - intakeLastChangeTime >= 80) {
            intakeColorSortState = INTAKE_RUNNING; // Return to running state
            intakeLastChangeTime = pros::millis();
            // controller.set_text(0, 0, "Ring sorted");
            return static_cast<int>(hue); // Return sorted hue value
        }
        break;

    default:
        runIntake(0.4); // Failsafe: keep intake running
        // controller.set_text(0, 0, "Idle");
        break;
    }

    return -1; // Return -1 if no color has been sorted yet
}

pros::Task autonIntakeColorSortTask([] {
    while (true) {
        int weetad = intakeColorSortLoop(false);
        if(weetad==1){
            break;
        }
        // controller.set_text(0, 0, "Ring sorted");
        pros::delay(1);
    }
});



pros::Task autonIntakeColorSortTaskHOLD([] {
    while (true) {
        int weetad1 = intakeColorSortLoopHOLD(false);
        if(weetad1==1){
            break;
        }
        // controller.set_text(0, 0, "Ring sorted");
        pros::delay(1);
    }
});
 



void autonColorSortRunForTime(uint32_t timeout = 3000, uint32_t loopWaitTime = 1, bool reset_velocity = false) {
    uint32_t start = pros::millis();
    while ((pros::millis() - start) < timeout)
    {
        intakeColorSortLoop(false);
        pros::delay(loopWaitTime);
    }
    if (reset_velocity) {
        runIntake(0);
    }
}


bool zeroPressed = false;
bool onePressed = false;
bool twoPressed = false;
int auton = 0;
#include <functional>
std::function<void()> selectedAuton = nullptr;

void zero_center_button() {
	// zeroPressed = false;
	zeroPressed = !zeroPressed;
	
}
void one_center_button() {
	// onePressed = false;
	onePressed = !onePressed;
	
}
void two_center_button() {
	// onePressed = false;
	twoPressed = !twoPressed;	
}

void blue_pos(){

}

void blue_awp(){

}

void red_awp(){
    autonIntakeColorSortTask.suspend();
    autonIntakeColorSortTaskHOLD.suspend();
    chassis.setPose(-62.5, 12, -90);     //defines starting position
    runIntake(1);                       //scores preload on alliance stake
    pros::delay(400);                //delay before leaving alliance stake
    runIntake(0);     
    chassis.moveToPose(-58, 15, 220, 1000, {.forwards=false, .lead=.6, .minSpeed=50});     
    ladybrownSetWait(LB_FORWARD, 1100);
    pros::delay(500);
    chassis.moveToPose(-26, 23, -110, 1000, {.forwards=false, .lead=.6, .minSpeed=90});
    pros::delay(500);
    clamp_on;
    chassis.turnToHeading(0, 500, {}, false);
    chassis.moveToPose(-25, 42, 0, 1000, {.forwards=false, .lead=.6, .minSpeed=90});
    pros::delay(500);

    autonIntakeColorSortTask.resume();




}

void blue_negative()
{
    intakeLift.set_value(true);
    chassis.setPose(0,0,0); //-1,2
    ladybrownSetWait(LB_SKILLS,700);
    pros::c::delay(200);
    chassis.moveToPose(0,-15 ,0,1500,{.forwards = false,.minSpeed=90});
    chassis.moveToPose(30, -20, -120, 1000, {.forwards=false, .lead=.2, .minSpeed=60});
    pros::c::delay(1200);
    clamp_on;
    pros::delay(1000);
    autonIntakeColorSortTask.resume();
    autonIntakeColorSortTaskHOLD.suspend();
    chassis.turnToHeading(-135,500);  //switched                                          //turn toward ring 2
    chassis.moveToPoint(17, -41, 750, {.forwards = true, .maxSpeed = 50}, false); // move to goal rush
    ladybrownSetWait(LB_REST,1000);
    chassis.turnToHeading(-220,500);  //switched                                          //turn toward ring 2
    chassis.moveToPoint(34.94, -47.68, 750, {.forwards = true, .maxSpeed = 50}, false); // move to goal rush
    chassis.moveToPoint(22, -35, 750, {.forwards = false, .maxSpeed = 50}, false); // move to goal rush
    chassis.turnToHeading(-217,500);  //switched                                          //turn toward ring 2
    chassis.moveToPoint(30, -50, 750, {.forwards = true, .maxSpeed = 90}, false); // move to goal rush
    chassis.moveToPoint(19, -34, 750, {.forwards = false, .maxSpeed = 90}, false); // move to goal rush
    chassis.turnToHeading(354,500);  //switched                                          //turn toward ring 2
    chassis.moveToPoint(20.27, 22.71, 2000, {.forwards = true, .maxSpeed = 90}, false); // move to goal rush
    chassis.turnToHeading(-229,500);  //switched                                          //turn toward ring 2
    chassis.moveToPoint(31.3, 7.6, 750, {.forwards = true, .maxSpeed = 90}, false); // move to goal rush
    chassis.turnToHeading(-243,500);  //switched                                          //turn toward ring 2
    ladybrownSetWait(LB_SKILLS,1000);

}

void red_negative()
{

    intakeLift.set_value(false);
    chassis.setPose(0,0,0); //-1,2
    ladybrownSetWait(LB_SKILLS,700);
    pros::c::delay(200);
    chassis.moveToPose(-0,-15 ,0,2000,{.forwards = false,.minSpeed=90});
    chassis.moveToPoint(-31,-21 ,2000,{.forwards = false,.maxSpeed=50});
    pros::c::delay(2000);
    clamp_on;
    pros::delay(1000);
    autonIntakeColorSortTask.resume();
    autonIntakeColorSortTaskHOLD.suspend();
    chassis.turnToHeading(135,500);  //switched                                          //turn toward ring 2
    chassis.moveToPoint(-20.8, -38.857, 750, {.forwards = true, .maxSpeed = 50}, false); // move to goal rush
    ladybrownSetWait(LB_REST,1000);
    chassis.turnToHeading(220,500);  //switched                                          //turn toward ring 2
    chassis.moveToPoint(-34.64, -46.18, 750, {.forwards = true, .maxSpeed = 50}, false); // move to goal rush
    chassis.moveToPoint(-22, -35, 750, {.forwards = false, .maxSpeed = 50}, false); // move to goal rush
    chassis.turnToHeading(217,500);  //switched                                          //turn toward ring 2
    chassis.moveToPoint(-30, -50, 750, {.forwards = true, .maxSpeed = 90}, false); // move to goal rush
    chassis.moveToPoint(-19, -34, 750, {.forwards = false, .maxSpeed = 90}, false); // move to goal rush
    chassis.turnToHeading(-354,500);  //switched                                          //turn toward ring 2
    chassis.moveToPoint(-20.27, 22.71, 2000, {.forwards = true, .maxSpeed = 90}, false); // move to goal rush
    chassis.turnToHeading(229,500);  //switched                                          //turn toward ring 2
    chassis.moveToPoint(-31.3, 7.6, 750, {.forwards = true, .maxSpeed = 90}, false); // move to goal rush
    chassis.turnToHeading(243,500);  //switched                                          //turn toward ring 2
    ladybrownSetWait(LB_SKILLS,1000);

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


void screenSetup() {
    if (zeroPressed && onePressed && !twoPressed) {
        pros::lcd::set_text(4, "BLUE POS");
        selectedAuton = blue_pos;
    } else if (zeroPressed && !onePressed && !twoPressed) {
        pros::lcd::set_text(4, "BLUE NEG");
        selectedAuton = blue_negative;
    } else if (!zeroPressed && onePressed && !twoPressed) {
        pros::lcd::set_text(4, "RED POS");
        selectedAuton = red_pos;
    } else if (!zeroPressed && !onePressed && !twoPressed) {
        pros::lcd::set_text(4, "RED NEG");
        selectedAuton = red_negative;
    } else if (zeroPressed && twoPressed) {
        pros::lcd::set_text(4, "BLUE AWP NEG");
        selectedAuton = blue_awp;
    } else if (!zeroPressed && twoPressed) {
        pros::lcd::set_text(4, "RED AWP NEG");
        selectedAuton = red_awp;
    } else {
        pros::lcd::set_text(4, "No autonomous selected");
        selectedAuton = nullptr;
    }
}




void initialize()
{
    intakeOpticalSensor.set_led_pwm(100);
    runIntake(0);
    autonIntakeColorSortTask.suspend();
    autonIntakeColorSortTaskHOLD.suspend();
    pros::lcd::initialize();
    pros::lcd::register_btn0_cb(zero_center_button);
    pros::lcd::register_btn1_cb(one_center_button);
    pros::lcd::register_btn2_cb(two_center_button);
    
    intakeUp;
    if (opp_is_blue)
    {
        oppHueRange[0] = 170;
        oppHueRange[1] = 250;
    }
    else
    {
        oppHueRange[0] = 0;
        oppHueRange[1] = 20;
        oppHueRange[2] = 334;
        oppHueRange[3] = 360;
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
            // pros::lcd::print(3, "ldbrwn err %f", err); // wall stake error
            pros::lcd::print(3, "ve;", conveyorLift.get_actual_velocity_all()); // wall stake error
            pros::lcd::print(5, "auton state:", auton); // wall stake error
            screenSetup();
            // pros::lcd::print(4, "ring %s h %f", intakeOppDetected()?"opp":"---", intakeOpticalSensor.get_hue());
            // pros::lcd::print(4, "Hor Enc: %i", horizontal_encoder.get_position());
            // pros::lcd::print(5, "Ver Enc: %i", vertical_encoder.get_position());

            // 0 means safe HOWEVER -> 1 means dangerous -built in method from pros, thank you pros, we love you-
            // pros::lcd::print(4, "frontintake temp %d", frontIntake.is_over_temp());
            // pros::lcd::print(5, "conveyor temp %d", conveyorLift.is_over_temp());
            // pros::lcd::print(6, "leftgroup temp %d", left_motor_group.is_over_temp());
            // pros::lcd::print(7, "rightgroup temp %d", right_motor_group.is_over_temp());

            pros::delay(20);
        } });
}

void disabled() {};

void competition_initialize() {
    autonIntakeColorSortTask.suspend();
    autonIntakeColorSortTaskHOLD.suspend();
    intakeUp
};

#pragma region autonomous

void auton_init()
{
    autonIntakeColorSortTask.suspend();
    autonIntakeColorSortTaskHOLD.suspend();
    intakeDown;
}

void auton_pid_tuning_lateral()
{
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 24, 10000);
}

#pragma region auton_skill_part_defines

// positive side
#define part1 true  //grabs mogo, puts 2 rings on mogo, and gets one ring into ladybrown
#define part2 true  //moves to wallstake, scores 2 rings on wallstake
#define part3 true  //moves toward corner 1, scores 4 more rings onto stake
// negative side
#define part4 true  //grabs mogo, puts 2 rings on mogo, and puts one ring into ladybrown
#define part5 true  //moves to wallstake, scores 2 rings onto wallstake
#define part6 true  //moves toward corner 2, scores 4 more rings onto stakes, gets ready to go to corner 3  
// to right
#define part7 true // from tl corner to stake at 48,0 

#define part8 true

#define part9 true

#pragma endregion auton_skill_part_defines

void auton_skills()
{
    // autonIntakeColorSortTask.suspend();
    // autonIntakeColorSortTaskHOLD.suspend();
    lemlib::Pose pose = chassis.getPose();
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
        chassis.waitUntil(14);
        clamp_on;

        pros::delay(100); //delay before antijam
        runIntake(0);
        conveyorLift.move_velocity(200*0.75);
        pros::delay(150);                 //ANTIJAM
        runIntake(1);

        chassis.moveToPose(-35.89, -23, 118, 800, {.lead=0, .minSpeed=90, .earlyExitRange=3});
        chassis.moveToPose(-3.52, -38.73, 104, 700, {.lead=0.2, .earlyExitRange=6});
        chassis.moveToPose(19.81, -48.75, 92, 900, {.lead=0, .minSpeed=90, .earlyExitRange=3}, false); //grab rings past wallstake
        // chassis.turnToHeading(90, 400);

        // chassis.moveToPose(36, -48.75, 90, 600, {.lead=0, .minSpeed=90, .earlyExitRange=2});
        // chassis.moveToPose(39, -48.75, 90, 600, {.lead=0}); //grab ring for ladybrown
    }
    if (part2)
    {
        if (!part1)
        { // 1 is scored, 1 is being put into ladybrown grip
            chassis.setPose(24, -48, 90);
            clamp_on;
            pros::delay(1000);
            ladybrownSetWait(LB_READY_1, 2000);
            chassis.turnToHeading(97, 1000);
            runIntake(1);
        }
        //*LADYBROWN

        // back to middle to align with ladybrown
        chassis.moveToPose(3, -42, 180, 1000, {.forwards=false, .lead=0, .minSpeed=90});
        runIntake(1);
        runIntakeSolo(1, INTAKE_FRONT); //to intake second ring for wallstake
        ladybrownSetWait(LB_READY_1, 400);

        chassis.turnToHeading(180, 400);
        runIntake(1);
        ladybrownSetWait(LB_READY_1, 100); //puts ring 1 into ladybrown
        ladybrownSetWait(LB_READY_1, 100); //puts ring 1 into ladybrown
        ladybrownSetWait(LB_READY_1, 100); //puts ring 1 into ladybrown
        ladybrownSetWait(LB_READY_1, 100); //puts ring 1 into ladybrown
        ladybrownSetWait(LB_READY_1, 100); //puts ring 1 into ladybrown


        resetAutonPositionWithDistance(true);

        // score first
        chassis.moveToPoint(0, -67, 1500, {.maxSpeed=45, .earlyExitRange=1},true);
        pros::delay(500);
        conveyorLift.move_velocity(20);   
        pros::delay(200);
        ladybrownSetWait(LB_SKILLS, 1100);
        chassis.turnToHeading(180, 200, {}, false);

        chassis.setPose(0, -59, chassis.getPose().theta);
        resetAutonPositionWithDistance(true);

        chassis.moveToPose(0, -48, 180, 1000, {.forwards = false,.minSpeed=90, .earlyExitRange=1}, false);
        pros::delay(500);

        // ready next
        // chassis.moveToPose(0, -61, 180, 1000, {.forwards=false, .lead=0, .minSpeed=40, .earlyExitRange=1});
        // runIntake(1);
        // ladybrownSetWait(LB_READY_1, 400); // <-- time to wait for ring to get in                          
        // ladybrownSetWait(LB_READY_1, 400); // <-- time to wait for ring to get in                                 queue second ring


        // // score next
        // chassis.moveToPoint(0.25, -66, 800, {.maxSpeed=70, .earlyExitRange=1},true);    //score ring 2
        // chassis.waitUntilDone();
        // conveyorLift.move_velocity(20);
        // pros::delay(100);
        // ladybrownSetWait(LB_SKILLS, 1100);
        // chassis.moveToPose(-4, -53, 180, 500, {.forwards = false,.minSpeed=90, .earlyExitRange=1}, false);


        //*BL CORNER SCORING
        ladybrownSetWait(LB_REST, 500);                                    
        // back up for next part, BL corner
    }
    if (part3)
    {
        if (!part2)
        {
            chassis.setPose(0, -48, 180);
            clamp_on;
            runIntake(1);
        }
        runIntake(1);
        chassis.moveToPose(-16, -48, -90, 650, {.lead=0, .maxSpeed=50, .earlyExitRange=3});
        chassis.moveToPose(-44, -48, -90, 1000, {.lead=0, .maxSpeed=55});
        chassis.moveToPose(-56, -48, -90, 1000, {.lead=0, .maxSpeed=60}, false);
        runIntakeSolo(1, INTAKE_FRONT);
        pros::delay(500);   
        chassis.turnToHeading(180, 400, {}, false);
        runIntake(1);
        chassis.moveToPose(-47, -57, 135, 500, {.lead=.4, .minSpeed=80, .earlyExitRange=1}, false);
        chassis.moveToPose(-28, -63, 90, 800, {.lead=0.2, .maxSpeed=90});
        pros::delay(500);

        chassis.turnToHeading(90, 200, {}, false);

        // resetAutonPositionWithDistance();
        pros::delay(500);

        chassis.moveToPose(-57, -64, 90, 900, {.forwards=false, .lead=0, .minSpeed=50}, false);
        pros::delay(100);
        clamp_off; 
        runIntake(-0.5);                                                                            //move to corner 1 and drop off mogo
        chassis.moveToPose(-48, -40, 180, 1000, {.lead=0, .minSpeed=90});                          //get ready to go to mogo 2
        chassis.turnToHeading(180, 1000, {}, false);

    }

    if (part4) { // part 1 mirror across x axis
        if (!part3) {
            chassis.setPose(-48, 0, 180);
        }
        chassis.moveToPose(-48, 0, 180, 1000, {.forwards=false, .lead=0, .minSpeed=90, .earlyExitRange=4}, false);
        chassis.turnToHeading(165, 400, {}, false);
        chassis.moveToPoint(-51, 25, 1000, {.forwards=false, .maxSpeed=60});                                    //grab mogo 2
        chassis.waitUntil(12);
        pros::delay(190);
        clamp_on;

    
        pros::delay(100);
        runIntake(0);
        conveyorLift.move_velocity(200*0.75);
        pros::delay(150);                 //ANTIJAM
        runIntake(1);
        
        chassis.moveToPose(-35.89, 22, 62, 800, {.lead=0, .minSpeed=90, .earlyExitRange=3});
        chassis.moveToPose(-3.52, 38.73, 76, 700, {.lead=0.2, .earlyExitRange=6});
        chassis.moveToPose(24.5, 44.25, 88, 900, {.lead=0, .minSpeed=90, .earlyExitRange=3}, false);               //put 2 rings into mogo 
        pros::delay(150);
        // chassis.turnToHeading(90, 400);

        // chassis.moveToPose(36, 42, 90, 600, {.lead=0, .minSpeed=90, .earlyExitRange=2});
        // chassis.moveToPose(38, 42, 90, 800, {.lead=0});                                                            //grab ring for ladybrown 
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
        chassis.moveToPose(0, 34.5, 0, 1000, {.forwards=false, .lead=0, .minSpeed=90});   //move in front of wallstake
        runIntakeSolo(1, INTAKE_FRONT); //to intake second ring for wallstake
        ladybrownSetWait(LB_READY_1, 400);


        chassis.turnToHeading(0, 400);
        runIntake(1);
        ladybrownSetWait(LB_READY_1, 100); //puts ring 1 into ladybrown
        ladybrownSetWait(LB_READY_1, 100); //puts ring 1 into ladybrown
        ladybrownSetWait(LB_READY_1, 100); //puts ring 1 into ladybrown
        ladybrownSetWait(LB_READY_1, 100); //puts ring 1 into ladybrown
        ladybrownSetWait(LB_READY_1, 100); //puts ring 1 into ladybrown

        resetAutonPositionWithDistance(false);

        // score first
        chassis.moveToPoint(0, 68, 1500, {.maxSpeed=47},true);
        runIntake(1);
        ladybrownSetWait(LB_READY_1, 1400); //puts ring 1 into ladybrown
        runIntake(1);
        conveyorLift.move_velocity(20);
        pros::delay(200);                                                                      //score ring 1
        // ladybrownSetWait(LB_SKILLS, 1100);
        ladybrownSetWait(LB_FORWARD, 1200);

        chassis.turnToHeading(0, 200, {}, false);

        chassis.setPose(0, 59, chassis.getPose().theta);
        resetAutonPositionWithDistance(false);

        //reset
        // chassis.setPose(0,55,pose.theta);
        pros::delay(500);
        chassis.moveToPoint(0, 53, 700, {.forwards = false,.minSpeed=90, .earlyExitRange=3}, false);


        // // ready next
        // // chassis.moveToPose(0, -61, 180, 1000, {.forwards=false, .lead=0, .minSpeed=40, .earlyExitRange=1});
        // ladybrownSetWait(LB_READY_1, 400); // <-- time to wait for ring to get in                                       //queue second ring
        // // pros::c::delay(400);
        // runIntake(1);
        // ladybrownSetWait(LB_READY_1, 400); // <-- time to wait for ring to get in

        // // score next
        // chassis.moveToPoint(1, 66, 300, {.maxSpeed=40, .earlyExitRange=1});
        // conveyorLift.move_velocity(20);
        // pros::delay(100);
        // ladybrownSetWait(LB_SKILLS, 1000);
        // chassis.moveToPoint(-2, 53, 800, {.forwards = false,.minSpeed=90, .earlyExitRange=1}, true);


        //*BL CORNER SCORING

        // back up for next part, BL corner
        ladybrownSetWait(LB_REST, 1000);
        // chassis.moveToPose(0, 45, 270, 1000, {.forwards=false, .lead=0, .minSpeed=40, .earlyExitRange=1});    //get ready to move toward corner 2
        }
    if (part6) { // part 3 mirror across x axis
        if (!part5)
        {
            chassis.setPose(0, 48, 0);
            clamp_on;
            runIntake(1);
        }
        runIntake(1);
        chassis.moveToPose(-16, 48, -90, 800, {.lead=0, .maxSpeed=50, .earlyExitRange=3});
        chassis.moveToPose(-44, 48, -90, 1000, {.lead=0, .maxSpeed=55});
        chassis.moveToPose(-56, 48, -90, 1000, {.lead=0, .maxSpeed=60}, false);
        runIntakeSolo(1, INTAKE_FRONT);
        pros::delay(500);
        chassis.turnToHeading(0, 400, {}, false);
        runIntake(1);
        chassis.moveToPose(-50, 58, 45, 500, {.lead=0, .minSpeed=35, .earlyExitRange=1}, false);                //intake all corner rings
        chassis.moveToPose(-22, 68, 90, 600, {.lead=0.2, .minSpeed=90});

        chassis.turnToHeading(90, 200, {}, false);                      //angle mogo toward corner 2 

        pros::delay(500);

        chassis.moveToPose(-57, 64, 90, 800, {.forwards=false, .lead=0, .minSpeed=90}, false);             //move, drop off mogo into corner 2
        clamp_off;
        runIntake(-0.5);
        chassis.moveToPose(-40, 45, 90, 1000, {.lead=0, .minSpeed=90});                       //get ready for part 7, aligns to go to corner 3 through truss

        chassis.turnToHeading(90, 400, {}, false);
        resetAutonPositionWithDistance(false);
    }
    if (part7) {
        if (!part6) {
            chassis.setPose(0, 45, 90);
        }
        runIntakeSolo(1,INTAKE_FRONT);
        chassis.moveToPose(0, 45, 90, 800, {.lead=0, .minSpeed=110, .earlyExitRange=4},true);
        // chassis.turnToHeading(135, 500, {}, false);
        chassis.moveToPose(24, 24, 135, 700, {.lead=0.2, .minSpeed=90});
        chassis.turnToHeading(-90, 800, {}, false);
        chassis.moveToPose(45, 16, 0, 700, {.forwards=false, .lead=0, .minSpeed=50});
        chassis.moveToPose(45, -10, 0, 600, {.forwards=false, .lead=0, .minSpeed=90});

        chassis.moveToPose(45, 0, 270, 800, {.lead=0});
        chassis.turnToHeading(270, 500, {}, false);

        chassis.moveToPoint(70, 0, 800, {.forwards=false, .maxSpeed=60}, false);
        runIntake(1);
        chassis.turnToHeading(270, 1000, {}, false);

        // TL corner maneuver
        chassis.moveToPose(60, 0, 270, 1000, {.forwards=true, .lead=.6, .minSpeed=40});
        chassis.turnToHeading(180, 800, {}, false);
        chassis.moveToPose(65, 57, 190, 2000, {.forwards=false, .lead=.6, .minSpeed=90});

        runIntakeDiffSpeed(1,0.2);

        chassis.moveToPose(53, 58, 40, 1000, {.forwards=true, .lead=.6, .minSpeed=90});
        pros::delay(1000);
        runIntakeSolo(1, INTAKE_FRONT);
        // end TL corner maneuver

        chassis.moveToPose(49, -0, 0, 1800, {.forwards=false, .lead=0.6, .minSpeed=90, .earlyExitRange=6});
        chassis.moveToPose(49, -16, 0, 500, {.forwards=false, .lead=0});   //align to mogo

        pros::delay(400);
        clamp_on;
    }
    if (part8) {
        chassis.turnToHeading(0, 200, {}, false);
        resetAutonPositionWithDistance(true);

        chassis.moveToPose(24, -24, -45, 1200, {.forwards=true, .lead=0, .minSpeed=90});

        pros::delay(1000);

        autonIntakeColorSortTask.resume();
        chassis.moveToPose(20, -20, 320, 1000, {.forwards=false, .lead=.2, .minSpeed=90}); 
        chassis.moveToPose(48, -30, 180, 2000, {.forwards=false, .lead=.2, .minSpeed=90});
        pros::c::delay(1000);
        chassis.moveToPose(48, -60, 180, 2000, {.forwards=true, .lead=.2, .minSpeed=90});
        chassis.moveToPose(48, -45, 180, 2000, {.forwards=false, .lead=.2, .minSpeed=90});
        chassis.turnToHeading(90, 800, {}, false);
        chassis.moveToPose(58, -48, 90, 2000, {.forwards=true, .lead=.2, .minSpeed=90});
        autonIntakeColorSortTask.suspend();
        // //end color sort here
    }
    if (part9) {
        chassis.moveToPose(24, -24, -45, 1500, {.lead=0, .minSpeed=80});
        ladybrownSetWait(LB_SKILLS, 1500);
        chassis.moveToPose(0, 0, -45, 3000, {.lead=0, .maxSpeed=60, .minSpeed=30});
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
    chassis.moveToPoint(0, 24, 100000);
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
    // chassis.moveToPose(0, -65, 180, 1000, {.minSpeed=40, .earlyExitRange=1});
    chassis.waitUntil(18);
    // chassis.turnToHeading(180, 1000);
    runIntake(-0.5);
    chassis.turnToHeading(180, 400);
    runIntake(0);
    conveyorLift.move_velocity(200);
    pros::delay(500);
    ladybrownSetWait(3, 1000);
    pros::delay(500);

    // ready next
    conveyorLift.move_velocity(-200);
    // chassis.moveToPose(0, -61, 180, 1000, {.forwards=false, .lead=0, .minSpeed=40, .earlyExitRange=1});
    ladybrownSetWait(LB_READY_1, 400);
    ladybrownSetWait(LB_READY_1, 400); // <-- time to wait for ring to get in

    // score next
    // chassis.moveToPose(0, -65, 180, 1000, {.minSpeed=40, .earlyExitRange=1});
    chassis.waitUntilDone();
    chassis.turnToHeading(180, 400);
    conveyorLift.move_velocity(200);
    pros::delay(500);
    ladybrownSetWait(3, 1000);
}

void thing(){
    // intake testing
    // place this line where u wna to start your task :) pros::Task autonIntakeColorSortTask(intakeColorSortTask, &myParam);
    // to stop the task autonIntakeColorSortTask.remove();
    // to start again: autonIntakeColorSortTask = pros::Task(intakeColorSortTask, &myParam); 
    clamp_on;
    autonIntakeColorSortTask.suspend();
    autonIntakeColorSortTaskHOLD.resume();
    chassis.moveToPose(48, 58, 0, 1000, {.forwards=true, .lead=.6, .minSpeed=90}); 
    pros::delay(500);
    autonIntakeColorSortTaskHOLD.suspend();

    
}

void auton_move_fwd_only() {
    chassis.setPose(0, 0, 0);
    chassis.moveToPose(0, 10, 0, 2000);
}

void autonomous()
{
    auton_init();

    // AUTON SKILLS
    auton_skills();
    // thing();

    // AUTON
    // screenSetup();

    // // Execute the selected autonomous function if assigned
    // if (selectedAuton) {
    //     selectedAuton();
    // } else {
    //     // Handle the case where no autonomous routine is selected
    //     pros::lcd::set_text(4, "No autonomous function assigned.");
    // }
    // blue_negative();
    // red_negative();

    // auton_move_fwd_only();
};

#pragma endregion autonomous

#define INTAKE_REV_LIFT_NONE 0
#define INTAKE_REV_LIFT_START 1
#define INTAKE_REV_LIFT_LIFTING 2
#define INTAKE_REV_LIFT_DONE 3

int intakeReverseLiftStartTimeout = 400;
int intakeReverseLiftLiftingTimeout = 300;
int intakeReverseLiftStartTime = -100000;

void intakeReverseLiftUpdate() {
    int deltaT = pros::millis() - intakeReverseLiftStartTime;
    if (deltaT < intakeReverseLiftStartTimeout) {
        intakeDown;
    }
    else if (deltaT < intakeReverseLiftStartTimeout + intakeReverseLiftLiftingTimeout) {
        intakeUp;
    }
    else {
        intakeDown;
    }
}

void drive_init()
{
    runIntake(0);
    autonIntakeColorSortTask.suspend();
    autonIntakeColorSortTaskHOLD.suspend();
    doinkerArm.set_value(false);
    doinkerClawOpen.set_value(true);
    intakeDown;
    wallStakeCurrentStage = 0; // Start at first stage
}
void opcontrol()
{
    drive_init();
    bool tempDisplayEnabled = false; // Tracks whether temperature display is on
    int tempPage = 0; // Tracks which motor page is displayed
    const int totalPages = 9; // Change this to the actual number of motors

    
    while (true)
    {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1))
        {
            clampStatus = !clampStatus;
            clamp.set_value(clampStatus);
            controller.clear();
            controller.clear_line(0);
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1))
        {
            doinkerArmStatus = !doinkerArmStatus;
            doinkerArm.set_value(doinkerArmStatus);
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B))
        {
            doinkerClawStatus = !doinkerClawStatus;
            if (doinkerClawStatus)
            {
                doinkerClawClose.set_value(false);
                doinkerClawOpen.set_value(true);
            }
            else
            {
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
            // intakeColorSortLoop(false);
            runIntake(1);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
        {
            runIntake(-1);
            intakeReverseLiftUpdate();
        }
        else if (driveIntakeReverseStartTime + driveIntakeReverseTimeout > (int)pros::millis())
        {
            runIntakeSolo(-0.1, INTAKE_CONVEYOR);
        }
        else
        {
            runIntake(0);
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
            intakeReverseLiftStartTime = pros::millis();
        }

        if (!controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            intakeReverseLiftStartTime = -100000;
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT))
        {
            wallStakeCurrentStage = LB_READY_1;
            driveIntakeReverseStartTime = pros::millis();
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN))
        {
            wallStakeCurrentStage = LB_REST;
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT))
        {
            tipperStatus = !tipperStatus;
            tipper.set_value(tipperStatus);
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP))
        {
            wallStakeCurrentStage = wallStakeCurrentStage == LB_SCORE_MAIN ? LB_SCORE_PRE : LB_SCORE_MAIN;
            driveIntakeReverseStartTime = pros::millis();
        }

        // Toggle temperature display on/off with A button
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A))
        {
            controller.clear_line(0);
            controller.clear();
            tempDisplayEnabled = !tempDisplayEnabled; // Toggle display
            controller.clear();
            controller.clear_line(0);
        }
        
        // Scroll through temperature pages with X button if display is enabled
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X) && tempDisplayEnabled)
        {
            tempPage = (tempPage + 1) % totalPages; // Cycle through pages
            controller.clear();
            controller.clear_line(0);
        }
        
        // Display temperature if enabled
        if (!tempDisplayEnabled)
        {   
            
            if(clampStatus){
                controller.print(0,0,"CLAMPED DOWN     ");
            }
            else{
                controller.print(0,0,"CLAMPED UP       ");

            }
        }
        

        if (tempDisplayEnabled)
        {
            if (tempPage == 0)
            {
                controller.print(0, 0, "Left 1: %.0f      ", leftMotor1.get_temperature());
            }
            else if (tempPage == 1)
            {
                controller.print(0, 0, "Left 2: %.0f     ", leftMotor2.get_temperature());
            }
            else if (tempPage == 2)
            {
                controller.print(0, 0, "Left 3: %.0f     ", leftMotor3.get_temperature());
            }
            else if (tempPage == 3)
            {
                controller.print(0, 0, "Right 1: %.0f    ", rightMotor1.get_temperature());
            }
            else if (tempPage == 4)
            {
                controller.print(0, 0, "Right 2: %.0f    ", rightMotor2.get_temperature());
            }
            else if (tempPage == 5)
            {
                controller.print(0, 0, "Right 3: %.0f     ", rightMotor3.get_temperature());
            }
            else if (tempPage == 6)
            {
                controller.print(0, 0, "Lady brown: %.0f    ", wallStakeMotor.get_temperature());
            }
            else if (tempPage == 7)
            {
                controller.print(0, 0, "Intake: %.0f     ", frontIntake.get_temperature());
            }
            else if (tempPage == 8)
            {
                controller.print(0, 0, "Converyor : %.0f    ", conveyorLift.get_temperature());
            }
        }

        // get left y and right y positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
        // move the robot
        chassis.tank(leftY, rightY);

        // Delay to save resources
        wallStakeLoop();

        pros::delay(1);
    };
}