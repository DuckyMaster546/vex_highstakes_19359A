/*
Constants such as the motor ports, digital pins, and PID tuning constants

This is so we don't need to search through the code to modify values
that don't change during runtime, and so we have everthing in 1 place.
*/

/*
r=right
l=left
f=front
b=back
t=top
*/

// Ports - Motors - Drivetrain
#define port_motor_drive_rf 1
#define port_motor_drive_rb 2
#define port_motor_drive_rt 3

#define port_motor_drive_lf 4
#define port_motor_drive_lb 5
#define port_motor_drive_lt 6

// Ports - Motors - Other
#define port_motor_intake 7
#define port_motor_climb 8

// Ports - Other
#define port_inertial 9

// Digital - Pneumatics
#define pin_dig_out_chassis_pto_1 'A'
#define pin_dig_out_chassis_pto_2 'B'
#define pin_dig_out_stake_grabber_1 'C'
#define pin_dig_out_stake_grabber_2 'D'


// PID Tuning - Linear
#define pid_lin_p 25
#define pid_lin_i 0
#define pid_lin_d 28

// PID Tuning - Angular
#define pid_rot_p 5.5
#define pid_rot_i 0
#define pid_rot_d 58