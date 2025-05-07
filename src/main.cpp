#include "lemlib/api.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "pros/llemu.hpp"
#include "pros/misc.h"
#include "pros/rtos.h"
#include "main.h"








// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);


// motor groups
pros::MotorGroup leftMotors({-19, 18, -20},pros::MotorGearset::blue); // left motor group - 19(bottom stack), 18(top stack), 20
pros::MotorGroup rightMotors({17,-16, 21}, pros::MotorGearset::blue); // right motor group - 17(bottom stack), 16(top stack), 21


// motors
pros::Motor lb(-14);
pros::Motor intakeMotor(-15);


// Pneumatics
pros::adi::DigitalOut clamp{'F'};


pros::adi::DigitalOut doinkerOpenRight{'H'};
pros::adi::DigitalOut doinkerCloseRight{'G'};


pros::adi::DigitalOut doinkerOpenLeft{'A'};
pros::adi::DigitalOut doinkerCloseLeft{'B'};


// rotation sensors
pros::Rotation horizontal_encoder(13); // horizontal encoder on port 12
pros::Rotation vertical_encoder(-12); // vertical encoder on port 12
pros::Rotation rotationSensor(11); // wall stake encoder on port 11


// Inertial Sensor on port 10
pros::Imu imu(9); // Inertial sensor on port 9


// tracking wheels
lemlib::TrackingWheel horizontal(&horizontal_encoder, lemlib::Omniwheel::NEW_275, -2.34375);
lemlib::TrackingWheel vertical(&vertical_encoder, lemlib::Omniwheel::NEW_275, -0.625);


// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, &rightMotors, 10.28125, lemlib::Omniwheel::NEW_275, 600, 2);


// lateral motion controller
lemlib::ControllerSettings linearController(8.0, // proportional gain (kP)
                                           0.2, // integral gain (kI)
                                           60, // derivative gain (kD)
                                           3, // anti windup
                                           1, // small error range, in inches
                                           100, // small error range timeout, in milliseconds
                                           3, // large error range, in inches
                                           500, // large error range timeout, in milliseconds
                                           127 // maximum acceleration (slew)
);


// angular motion controller
lemlib::ControllerSettings angularController(2.72, // proportional gain (kP)
                                           0.05, // integral gain (kI)
                                           20, // derivative gain (kD)
                                           3, // anti windup
                                           1, // small error range, in degrees
                                           100, // small error range timeout, in milliseconds
                                           0, // large error range, in degrees
                                           500, // large error range timeout, in milliseconds
                                           15 // maximum acceleration (slew)
);


// sensors for odometry
lemlib::OdomSensors sensors(&vertical, nullptr, &horizontal, nullptr, &imu);


// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, 10, 1.019);


// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, 10, 1.019);


// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);


const int numStates = 7;
int states[numStates] = {265, 243, 166, 130, 113, 88, 40};
#define REST 0
#define GRAB 1
#define QUEUE 2
#define SCORE 3
#define DESCORE 4
#define PREGRAPE 5
#define GRAPE 6


int currState = 0;
int target = states[REST];


void nextState() {
   currState += 1;
   if (currState == numStates) {
       currState = 0;
   }
   target = states[currState];
}

void runLadyBrown(float intakeSpeed)
{
   lb.move_velocity(intakeSpeed*100);
}


void setDoinker(int side,int state){
   if(side == 0){
       // left side
       if(state == 0){
           doinkerOpenLeft.set_value(false);
           doinkerCloseLeft.set_value(true);
       }
       else if(state == 1){
           doinkerOpenLeft.set_value(true);
           doinkerCloseLeft.set_value(false);
       }
       else if(state == 2){
           doinkerOpenLeft.set_value(false);
           doinkerCloseLeft.set_value(false);
       }
   }
   else if(side == 1){
       // right side
       if(state == 0){
           doinkerOpenRight.set_value(false);
           doinkerCloseRight.set_value(true);
       }
       else if(state == 1){
           doinkerOpenRight.set_value(true);
           doinkerCloseRight.set_value(false);
       }
       else if(state == 2){
           doinkerOpenRight.set_value(false);
           doinkerCloseRight.set_value(false);
       }
   }
}


#define DOINKER_RIGHT 0
#define DOINKER_LEFT 1


#define DOINKER_OPEN 0
#define DOINKER_CLOSE 1
#define DOINKER_NEUTRAL 2

double wallStakePCoeff = 1.8;
double wallStakeICoeff = 0;
double wallStakeDCoeff = 7;

lemlib::PID wallStakePID(wallStakePCoeff, wallStakeICoeff, wallStakeDCoeff, 0, true);

bool doinkerRightStatus = false;
bool doinkerLeftStatus = false;
bool clampStatus = false;

int lastPosLadybrown = 0;

void liftControl(float speedMultiplier = 1)
{
    float current_position = rotationSensor.get_angle() / 100.0;
    float error = current_position - target;
    double velocity = wallStakePID.update(error);
    lb.move_velocity(velocity * speedMultiplier);

    // pros::lcd::print(6, "lb pos %f err %f", current_position, error);
};

// Add after motor declarations
pros::Optical intakeOpticalSensor(1);    // Optical sensor for color detection
bool opp_is_blue = false;  // Set to true for blue alliance, false for red alliance

pros::Distance intakeDistanceSensor(8);
pros::Distance intakeTopDistanceSensor(2);

// Function declarations


void runIntake(float intakeSpeed)
{
   pros::lcd::print(7, "Intake Speed: %.1f", intakeSpeed);
   intakeMotor.move_velocity(intakeSpeed*600);
}


void runLadyBrown(float intakeSpeed);
void setDoinker(int side, int state);



bool shouldPrintPoseInfo = true;




// Add these variables at the top with other global variables
bool shouldColorSort = false;
pros::Task* colorSortTaskAuton = nullptr;
pros::Task* colorSortTask = nullptr;

/**
 * @brief checks if opponent ring is detected
 *
 * @return returns hue if detected and -1 if not
 */
double opp_ring_detected() {
    intakeOpticalSensor.set_led_pwm(100); // Set LED to 100% brightness
    double hue = intakeOpticalSensor.get_hue();
    double brightness = intakeOpticalSensor.get_brightness();
    int proximity = intakeOpticalSensor.get_proximity();
    int distance = intakeDistanceSensor.get();

    // Debug prints for sensor values
    pros::lcd::print(0, "Hue, Bright: %.1f %.1f", hue, brightness);
    pros::lcd::print(1, "Proximity: %d", proximity);
    pros::lcd::print(2, "Distance: %d", distance);

    pros::lcd::print(5, opp_is_blue ? "team red" : "team blue", distance);

    // Check if the detected color is the opponent's color
    bool isOpponentColor = false;
    if (opp_is_blue) {
        // Red alliance: detect blue rings
        isOpponentColor = (hue > 180 && hue < 260);
        pros::lcd::print(3, "Red Alliance - Detected: %d", isOpponentColor);
    } else {
        // Blue alliance: detect red rings
        isOpponentColor = (hue < 10) || (hue > 340);
        pros::lcd::print(3, "Blue Alliance - Detected: %d", isOpponentColor);
    }

    bool detected = (isOpponentColor && proximity >= 10 && distance < 40);

    if (detected) {
        return hue;
    }
    else {
        return -1;
    }
}

void colorSortTick() {
    double hue = opp_ring_detected();

    if (hue != -1) {
        shouldPrintPoseInfo = false;
        pros::lcd::print(4, "Flicking! hue: %.1f", hue);

        intakeMotor.move_velocity(600); // fwd some time
        pros::delay(150);
        intakeMotor.move_velocity(-600); // go backwards
        pros::delay(500);
        intakeMotor.move_velocity(600); // continue on normal speed
        shouldPrintPoseInfo = true;
    } else {
        pros::lcd::print(4, "No flick. hue: %.1f", hue);
        intakeMotor.move_velocity(600);  // Keep running forwards
    }
}

bool ringDetected() { // detects a ring, regardless of color, and returns true or false based on it
    int proximity = intakeOpticalSensor.get_proximity();
    int distance = intakeDistanceSensor.get();

    return (proximity >= 10 && distance < 40);
}

void runIntakeUntilRingDetected(int timeoutMillis = -1, int intakeSpeed = 600) {
    intakeMotor.move_velocity(intakeSpeed); // Start the intake motor
    int start = pros::millis();
    while (true || (timeoutMillis != -1 && pros::millis() - start < timeoutMillis)) {
        if (ringDetected()) {
            intakeMotor.move_velocity(0); // Stop the intake motor when a ring is detected
            break;
        }
        pros::delay(10);
    }
}

void colorSortTaskFn(void* param) {
   while (true) {
       if (shouldColorSort) {
           colorSortTick();
       } else {
        //    intakeMotor.move_velocity(0);  // Stop intake when not sorting
       }
       pros::delay(10);
   }
}

void runColorSortFor(int ms) {
    uint32_t start = pros::millis();
    while (pros::millis() - start < ms) {
        colorSortTick();
        pros::delay(10);
    }
}

void initialize() {
   pros::lcd::initialize(); // initialize brain screen
   chassis.calibrate(); // calibrate sensorsh


   // Turn on optical sensor LED
   intakeOpticalSensor.set_led_pwm(100); // Set LED to 100% brightness

   lb.set_brake_mode(pros::motor_brake_mode_e_t::E_MOTOR_BRAKE_BRAKE);


//    // Run lift motor negative for 1 second at startup
//    lb.move_velocity(100);
//    pros::delay(500);
//    lb.move_velocity(0);


    // thread to for brain screen and position logging
    pros::Task screenTask([]() {
        while (true) {
            // log position telemetry
            // print robot location to the brain screen
            if (shouldPrintPoseInfo) {
                pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
                pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
                pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            }
            // log position telemetry
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            // delay to save resources
            pros::delay(50);
        }
   });
}


void disabled() {}


void competition_initialize() {}

void auton_init()
{
    intakeOpticalSensor.set_led_pwm(100); // Set LED to 100% brightness
}


void auton_tuning_lateral()
{
   // chassis.calibrate();
   chassis.setPose(0, 0, 0);
   chassis.moveToPose(0, 48, 0, 10000);
}


void auton_tuning_angular()
{
   // chassis.calibrate();
   chassis.setPose(0, 0, 0);
   chassis.turnToHeading(90, 10000);
}

void red_pos()
{
    chassis.moveToPose(-10, 51, -15, 1000, {.lead=0},true); //move to goal
    setDoinker(DOINKER_RIGHT,true); //doinker up
    intakeMotor.move_velocity(600);
    setDoinker(DOINKER_LEFT,true); //doinker down
    pros::delay(950);
    setDoinker(DOINKER_LEFT,false);
    pros::delay(100);
    intakeMotor.move_velocity(15); //stop intake after grab
    chassis.moveToPose(-5, 25, -10, 800, {.forwards = false, .lead=0,},false);
    setDoinker(DOINKER_LEFT,true);
    pros::delay(50);
    chassis.moveToPose(0, 17, -10, 400, {.forwards = false, .lead=0,},false);
    setDoinker(DOINKER_LEFT,false);
    chassis.turnToHeading(190, 700);
    chassis.moveToPose(-2, 53, 190, 400, {.forwards = false, .lead=0, .earlyExitRange=10},false);
    chassis.moveToPose(-2, 59, 190, 1250, {.forwards = false, .lead=0, .maxSpeed = 40},true);
    pros::delay(800);
    clamp.set_value(true); //grab first mogo
    pros::delay(200);
    intakeMotor.move_velocity(600);

    chassis.moveToPose(0, 0, -170, 1200, {.forwards = true, .lead=0},false);
    pros::delay(500);
    chassis.moveToPose(2, 20, -170, 1400, {.forwards = false, .lead=0},false);
    clamp.set_value(false); //let go of first mogo
    intakeMotor.move_velocity(-100);
    chassis.swingToHeading(-50, lemlib::DriveSide::RIGHT, 600);
    chassis.moveToPose(-40, 40, 130, 700, {.forwards = false, .lead=0},false);
    chassis.moveToPose(-48, 52, 130, 1100, {.forwards = false, .lead=0, .maxSpeed=60},false);
    intakeMotor.move_velocity(0);
    pros::delay(500);
    clamp.set_value(true); //grab second moo
    runColorSortFor(1000);
    chassis.moveToPose(5, -25, 130, 1000, {.forwards = true, .lead=0},true);
    runColorSortFor(1000);
    chassis.moveToPose(-20, -5, 130, 1000, {.forwards = false, .lead=0},true);
    runColorSortFor(1000);
    chassis.moveToPose(5, -25, 130, 500, {.forwards = true, .lead=0},true);
    runColorSortFor(1000);
    chassis.moveToPose(-20, -5, 130, 1000, {.forwards = false, .lead=0},true);
    runColorSortFor(1000);
    chassis.moveToPose(5, -25, 130, 500, {.forwards = true, .lead=0},true);



    // pros::delay(300);
    // chassis.turnToHeading(-20, 600);
    // chassis.moveToPose(-45, 67, -410, 1200, {.forwards = true, .lead=0, .maxSpeed=60},false);
    // setDoinker(DOINKER_LEFT,true);
    // chassis.turnToHeading(-430, 200);
    // pros::delay(300);
    // chassis.moveToPose(-40, 40, -425, 1200, {.forwards = false, .lead=0},false);
    // chassis.turnToHeading(160, 600);
    // pros::delay(500);
    // setDoinker(DOINKER_LEFT,false);




}

void red_neg() {
    setDoinker(DOINKER_LEFT,false);
	setDoinker(DOINKER_RIGHT,true);
	lb.move_velocity(600);
	pros::delay(600);

	chassis.moveToPose(0, -10, 0, 400, {.forwards= false, .lead = 0}, false);
	lb.move_velocity(-600);
	pros::delay(600);
	lb.move_velocity(0);
	chassis.moveToPose(-38.1, -34.5, 60, 400, {.forwards= false, .lead = 0}, false);
    chassis.moveToPose(-38.1, -34.5, 60, 900, {.forwards= false, .lead = 0, .maxSpeed=60}, false);

	pros::delay(300);
	clamp.set_value(true); //grab second moo
	pros::delay(200);
    intakeMotor.move_velocity(600); //stop intake after grab
	chassis.turnToHeading(186, 500);
	chassis.moveToPose(-44, -64, 186, 1200, {.forwards= true, .lead = .2}, false);
    chassis.swingToHeading(150, lemlib::DriveSide::LEFT, 600);
	chassis.moveToPose(-39, -80, 150, 400, {.forwards= true, .lead = .2}, false);
	chassis.moveToPose(-38.1, -34.5, 194, 1000, {.forwards= false, .lead = .3}, false);
    pros::delay(200);
	chassis.moveToPose(-23, -56, 152, 1000, {.forwards= true, .lead = .3}, false);
    pros::delay(200);
    chassis.swingToHeading(92, lemlib::DriveSide::LEFT, 600);
	chassis.moveToPose(30.6, -60, 92, 1500, {.forwards= true, .lead = 0.3}, false);
    chassis.moveToPose(20.6, -40, 92, 500, {.forwards= false, .lead = 0}, false);
    chassis.turnToHeading(157.7, 500);
	chassis.moveToPose(-62.27, -22.3, 115, 2000, {.forwards= true, .lead = 0}, false);













	

}

void blue_neg() {
    setDoinker(DOINKER_LEFT,false);
	setDoinker(DOINKER_RIGHT,true);
	lb.move_velocity(600);
	pros::delay(600);

	chassis.moveToPose(-0, -10, 0, 400, {.forwards= false, .lead = 0}, false);
	lb.move_velocity(-600);
	pros::delay(600);
	lb.move_velocity(0);
	chassis.moveToPose(28.6, -34.5, -55.4, 400, {.forwards= false, .lead = 0}, false);
    chassis.moveToPose(28.6, -34.5, -55.4, 900, {.forwards= false, .lead = 0, .maxSpeed=60}, false);

	pros::delay(300);
	clamp.set_value(true); //grab second moo
	pros::delay(200);
    intakeMotor.move_velocity(600); //stop intake after grab
	chassis.turnToHeading(-204, 500);
	chassis.moveToPose(36.3, -65.5, -204, 1200, {.forwards= true, .lead = .2}, false);
    chassis.swingToHeading(147, lemlib::DriveSide::RIGHT, 600);
	chassis.moveToPose(37.7, -74, 147, 400, {.forwards= true, .lead = .2}, false);
	chassis.moveToPose(28.6, -34.5, -148, 1000, {.forwards= false, .lead = .3}, false);
    pros::delay(200);
	chassis.moveToPose(19.7, -62, -148, 1000, {.forwards= true, .lead = .3}, false);
    pros::delay(200);
    chassis.swingToHeading(-56, lemlib::DriveSide::RIGHT, 600);
	chassis.moveToPose(-35, -56, -106, 1500, {.forwards= true, .lead = 0.3}, false);
    chassis.moveToPose(-60.2, -50.5, -104, 500, {.forwards= false, .lead = 0}, false);
    chassis.turnToHeading(-280, 500);
	chassis.moveToPose(47, -40, 280, 2000, {.forwards= true, .lead = 0}, false);

}

void auton_color_sort_test() {
    chassis.setPose(0, 0, 0);
    // shouldColorSort = true;
    // chassis.moveToPose(0, 192, 0, 20000, {.maxSpeed=20});
    runColorSortFor(20000);
}

void auton_ring_hold_test() {
	runIntakeUntilRingDetected();
}

void autonomous() {
    // auton_init();

    // red_neg();

    blue_neg();

	// auton_ring_hold_test();

    // auton_color_sort_test();
}


void drive_init()
{
    // Start color sort task
   colorSortTask = new pros::Task(colorSortTaskFn, nullptr, "Color Sort Task");

   pros::Task liftControlTask([]{
       while (true) {
           liftControl();
           pros::delay(10);
       }
   });
}


void opcontrol() {
   drive_init();
   while (true) {
       // intake code
       if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
       {
        //    shouldColorSort = false;
           runIntake(-1);
       }
       else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2))
       {
           shouldColorSort = true;  // Enable color sorting
        // runIntake(1);

       }
       else{
           shouldColorSort = false;
           runIntake(0);
       }


       // clamp code
       if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B))
       {
           clampStatus = !clampStatus;
           clamp.set_value(clampStatus);
           controller.rumble("."); // Short rumble when clamp is toggled
       }


       // doinker code
       if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1))
       {
           doinkerRightStatus = !doinkerRightStatus;
           setDoinker(DOINKER_RIGHT, doinkerRightStatus ? DOINKER_OPEN : DOINKER_CLOSE);
       }
      
       if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1))
       {
           doinkerLeftStatus = !doinkerLeftStatus;
           setDoinker(DOINKER_LEFT, doinkerLeftStatus ? DOINKER_OPEN : DOINKER_CLOSE);
       }


       // lift code
       if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
           target = states[REST];
       }


       if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
           target = (target == states[GRAB]) ? states[QUEUE] : states[GRAB];
       }


       if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
           target = (target == states[SCORE]) ? states[DESCORE] : states[SCORE];
       }


       if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
           target = (target == states[PREGRAPE]) ? states[GRAPE] : states[PREGRAPE];
       }


       // get joystick positions
       int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
       int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
       // move the chassis with curvature drive
       chassis.tank(leftY, rightY);
       // delay to save resources
       pros::delay(10);
   }
}