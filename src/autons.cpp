#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 110;
const int TURN_SPEED = 90;
const int SWING_SPEED = 110;

///
// Constants
/// 

void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(20.0, 0.0, 100.0);         // Fwd/rev constants, used for odom and non odom motions
  chassis.pid_heading_constants_set(11.0, 0.0, 20.0);        // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(3.0, 0.05, 20.0, 15.0);     // Turn in place constants
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  // Slew constants
  chassis.slew_turn_constants_set(3_deg, 70);
  chassis.slew_drive_constants_set(3_in, 70);
  chassis.slew_swing_constants_set(3_in, 80);

  // The amount that turns are prioritized over driving in odom motions
  // - if you have tracking wheels, you can run this higher.  1.0 is the max
  chassis.odom_turn_bias_set(0.9);

  chassis.odom_look_ahead_set(7_in);           // This is how far ahead in the path the robot looks at
  chassis.odom_boomerang_distance_set(16_in);  // This sets the maximum distance away from target that the carrot point can be
  chassis.odom_boomerang_dlead_set(0.625);     // This handles how aggressive the end of boomerang motions are

  chassis.pid_angle_behavior_set(ez::shortest);  // Changes the default behavior for turning, this defaults it to the shortest path there
}

///
// Drive Example
///
void drive_example() {
  // The first parameter is target inches
  // The second parameter is max speed the robot will drive at
  // The third parameter is a boolean (true or false) for enabling/disabling a slew at the start of drive motions
  // for slew, only enable it when the drive distance is greater than the slew distance + a few inches

  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Turn Example
///
void turn_example() {
  // The first parameter is the target in degrees
  // The second parameter is max speed the robot will drive at

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Combining Turn + Drive
///
void drive_and_turn() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Wait Until and Changing Max Speed
///
void wait_until_change_speed() {
  // pid_wait_until will wait until the robot gets to a desired position

  // When the robot gets to 6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(24_in, 30, true);
  chassis.pid_wait_until(6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // When the robot gets to -6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(-24_in, 30, true);
  chassis.pid_wait_until(-6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();
}

///
// Swing Example
///
void swing_example() {
  // The first parameter is ez::LEFT_SWING or ez::RIGHT_SWING
  // The second parameter is the target in degrees
  // The third parameter is the speed of the moving side of the drive
  // The fourth parameter is the speed of the still side of the drive, this allows for wider arcs

  chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::LEFT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();
}

///
// Motion Chaining
///
void motion_chaining() {
  // Motion chaining is where motions all try to blend together instead of individual movements.
  // This works by exiting while the robot is still moving a little bit.
  // To use this, replace pid_wait with pid_wait_quick_chain.
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // Your final motion should still be a normal pid_wait
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Auto that tests everything
///
void combining_movements() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, -45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Interference example
///
void tug(int attempts) {
  for (int i = 0; i < attempts - 1; i++) {
    // Attempt to drive backward
    printf("i - %i", i);
    chassis.pid_drive_set(-12_in, 127);
    chassis.pid_wait();

    // If failsafed...
    if (chassis.interfered) {
      chassis.drive_sensor_reset();
      chassis.pid_drive_set(-2_in, 20);
      pros::delay(1000);
    }
    // If the robot successfully drove back, return
    else {
      return;
    }
  }
}

// If there is no interference, the robot will drive forward and turn 90 degrees.
// If interfered, the robot will drive forward and then attempt to drive backward.
void interfered_example() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  if (chassis.interfered) {
    tug(3);
    return;
  }

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Odom Drive PID
///
void odom_drive_example() {
  // This works the same as pid_drive_set, but it uses odom instead!
  // You can replace pid_drive_set with pid_odom_set and your robot will
  // have better error correction.

  chassis.pid_odom_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit
///
void odom_pure_pursuit_example() {
  // Drive to 0, 30 and pass through 6, 10 and 0, 20 on the way, with slew
  chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
                        {{0_in, 20_in}, fwd, DRIVE_SPEED},
                        {{0_in, 30_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  // Drive to 0, 0 backwards
  chassis.pid_odom_set({{0_in, 0_in}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit Wait Until
///
void odom_pure_pursuit_wait_until_example() {
  chassis.pid_odom_set({{{0_in, 24_in}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait_until_index(1);  // Waits until the robot passes 12, 24
  // Intake.move(127);  // Set your intake to start moving once it passes through the second point in the index
  chassis.pid_wait();
  // Intake.move(0);  // Turn the intake off
}

///
// Odom Boomerang
///
void odom_boomerang_example() {
  chassis.pid_odom_set({{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Boomerang Injected Pure Pursuit
///
void odom_boomerang_injected_pure_pursuit_example() {
  chassis.pid_odom_set({{{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Calculate the offsets of your tracking wheels
///
void measure_offsets() {
  // Number of times to test
  int iterations = 10;

  // Our final offsets
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  // Reset all trackers if they exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();
  
  for (int i = 0; i < iterations; i++) {
    // Reset pid targets and get ready for running an auton
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;  // Switch the turn target every run from 270 to 90

    // Turn to target at half power
    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    // Calculate delta in angle
    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    // Calculate delta in sensor values that exist
    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    // Calculate the radius that the robot traveled
    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  // Average all offsets
  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  // Set new offsets to trackers that exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);
}

// . . .
// Make your own autonomous functions here!
// . . .

/*void left_backup() {

lift.move(127);
  pros::delay(600);

 /* lift.move(-100);
  pros::delay(580);
  
  lift.move(127);
  pros::delay(600);
  
  lift.move(-10); //ratio 2/5 move fist then delay
  pros::delay(850);

  chassis.pid_drive_set(-10.5_in, 50, true); //7.6, //7.8, //8.5, //9 //10 //50//10.5//70//-10
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-90, 50); 
  chassis.pid_wait();
  
  lift.move(150);//110
  pros::delay(180);//200//170
  lift.move(0);

  pros::delay(100);

  clawturn.move(-64);
  pros::delay(105);//110//100//90
  clawturn.move(0);

  clawlift.move(-127); // makes claw go down parallel to the ground
  pros::delay(99);//88
  clawlift.move(0);

  chassis.pid_drive_set(12.5_in, 50, true); //12.5 //inch ////8//14//13//12
  chassis.pid_wait();

  lift.move(-60);//110//100//80
  pros::delay(320);//200//230//255//355//325//300
  lift.move(0);


  
  matchload.set(!matchload.get());
  pros::delay(200); 

  pros::delay(100);

  chassis.pid_drive_set(-12.3_in, 50, true); //12 //10in//-12in
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_relative_set(65, 50); //55//60
  chassis.pid_wait(); 
  
  chassis.pid_drive_set(6.5_in, 80, true);//50//10in//5in, //5.5
  chassis.pid_wait();

  pros::delay(100);
//not here before bottom two commands
  chassis.pid_turn_relative_set(-28, 50); //33 degrees
  chassis.pid_wait(); 

  chassis.pid_drive_set(9.3_in, 80, true);//50//10in//9in
  chassis.pid_wait();

  pros::delay(100);


 // going for yellow pin standing closet to the match load
 // right or left side for auton is shown by facing the opposite color diagnal from the match load and right of you is right side etc
  chassis.pid_turn_relative_set(-38, 50); //turn to drive straight between goal and wall//42 degrees
  chassis.pid_wait_quick_chain();

  pros::delay(100);

  chassis.pid_drive_set(20_in, 100, true);//70
  chassis.pid_wait_quick_chain();

  pros::delay(200);

  chassis.pid_turn_relative_set(-37, 70); // turn to face standing pin //27 degrees, //34
  chassis.pid_wait();

  pros::delay(100);
  
  /*chassis.pid_drive_set(14_in, 70, true);
  chassis.pid_wait();

  pros::delay(100);

  chassis.pid_drive_set(3_in, 80, true);//12in//70sp//60sp//10.1//9.2//9//8.5//8//7//6.5//5.7//40sp//6in //40sp
  chassis.pid_wait_until(11_in);
  chassis.pid_speed_max_set(30);  // After driving blank inches at blank speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_drive_set(4_in, 40, true);//12in//70sp//60sp//10.1//9.2//9//8.5//8//7//6.5//5.7//40sp//6in //40sp//3in
  chassis.pid_wait_until(11_in);
  chassis.pid_speed_max_set(30);  // After driving blank inches at blank speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();


  matchload.set(!matchload.get());
  pros::delay(100);

  clawlift.move(70); 
  pros::delay(120);
  clawlift.move(0);

  pros::delay(200);

  lift.move(270);
  pros::delay(600);
  lift.move(0);
  //clawlift.move(0);
  
  //chassis.pid_drive_set(2_in, 70, true);
  //chassis.pid_wait();

  //pros::delay(100);

  chassis.pid_turn_relative_set(-130, 70); //turn to score//-130//-125//-132//-138//130//-135
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(3_in, 70, true); //drive forward a bit to score//5//4.6 //5.4//5
  chassis.pid_wait();
  
  lift.move(-20);//-60//-40
  pros::delay(700);//600//650
  lift.move(0);
  //clawlift.move(-40); //adjust once replace wiring 
  //pros::delay(50);
  //clawlift.move(0);

  matchload.set(!matchload.get());
  pros::delay(100);

  chassis.pid_drive_set(-6.4_in, 70, true); //drive forward a bit to score//5//4.6
  chassis.pid_wait();

}*/

void Do_Nothing() { //REMEMBER TO TAKE ALL TEST CODE OUT AND UNCOMMA CHASSIS.PID_DRIVE SET FOR AWP IF ALLIANCE SAYS SO
  //chassis.pid_drive_set(2_in, 90, true);
  //chassis.pid_wait();
 lift.move(127);
  pros::delay(620);//600

 /* lift.move(-100);
  pros::delay(580);
  
  lift.move(127);
  pros::delay(600);*/
  
  lift.move(-10); //ratio 2/5 move fist then delay
  pros::delay(870);//850
}

// positive turns right negative turns left 
// positive lifts the claw up negative makes it go down

void Right_Blue() {

lift.move(127);
pros::delay(250);
lift.move(0);

chassis.pid_drive_set(8.6_in, 127); //8.3//8/7.5//7//true//6.5//8//8.5//8.1
pros::delay(10);

up.set(!up.get());
pros::delay(100);

lift.move(-70);//127//-70//-40//-20//40//100
pros::delay(1360);//1050//1250//1750//2000//1400//1320//1340//1500
//lift.move(0);

matchload.set(!matchload.get());
pros::delay(400);//500//300//500

lift.move(100);//127
pros::delay(300);//250
lift.move(0);

chassis.pid_drive_set(-3.9_in, 80); //8.3//true//80//100//-3.4//-2.8//3.3
chassis.pid_wait(); //quick chain

chassis.pid_turn_set(-72_deg, 80);//80//75//60//80//100//68//70
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(2.5_in, 70, true); //8.3//80//70//20//2//1.5//20//2.3//2.5//2.3//2.035//2.35//3.2//25//4.1//2.5//2.05//1.8//2.3
chassis.pid_wait_quick_chain();// chassis.pid_wait_quick_chain();

chassis.pid_turn_relative_set(-35_deg, 115);//80//60//20//110//117//110//30//120//10//135//127//7//15//20//117//100//117//110//24//35
chassis.pid_wait();//quick chain

chassis.pid_drive_set(-1_in, 100); //8.3//80//70//20//30//1//2.5//true//0.5//50//80//0.8//1.5//3//3.5//-4.2//-4
chassis.pid_wait();// chassis.pid_wait_quick_chain();

//chassis.pid_turn_relative_set(8, 127); //12//14//50//100//12//17//17//84//5//3//-20//-15//-16
//chassis.pid_wait(); 

lift.move(-127);
pros::delay(430);//400/550//400//450
lift.move(0);

chassis.pid_drive_set(4_in, 127, true); //8.3//4//2//20//5//7.2//20//30//8.2//7.7//7.1//6.5//4//2/3.3//3.7
chassis.pid_wait(); //quick chain

matchload.set(false);

lift.move(120); //127
pros::delay(450); //50//350
lift.move(0);

chassis.pid_turn_relative_set(10, 100); //12//100//45//80//100//49//50/8//115
chassis.pid_wait_quick_chain();//chassis.pid_wait();

/*lift.move(120); //127
pros::delay(350); //50
lift.move(0);*/




/*chassis.pid_drive_set(-2.1_in, 127); //8.3//true//80//100
chassis.pid_wait_quick_chain();

lift.move(120);
pros::delay(300);
lift.move(0);*/

chassis.pid_drive_set(-10_in, 115); //8.3//100//true//8.1//80//8.6//9.1//100//8.8//8.5//8//10//12//12.8//13.4//13//8.7//8//7.3//12.3//10.5
chassis.pid_wait_quick_chain();

chassis.pid_turn_relative_set(50, 115); //12//100//45//80//100//49//50//58//61//66//58//53
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(5.2_in, 127, true); //8.3//80//20//3.1//10//3.7//3.5//30//4.5//100//5.8//6.3//6.7//6.4//5.8//4.8
chassis.pid_wait(); //chassis.pid_wait_quick_chain();

lift.move(-90);//127
pros::delay(300);//100
lift.move(0);

matchload.set(true);/*(!matchload.get());
pros::delay(1);*/

chassis.pid_drive_set(-11.1_in, 127); //8.3//true//9.1
chassis.pid_wait(); //quick chain

chassis.pid_turn_relative_set(-100, 110); //12//100//45//-90//80
chassis.pid_wait_quick_chain();//chassis.pid_wait();

up.set(!up.get());
pros::delay(1);

chassis.pid_drive_set(13.5_in,127); //8.3//true//17.1//14.1//9.1//10.5//12.5
chassis.pid_wait_quick_chain();//chassis.pid_wait(); 


chassis.pid_drive_set(-4.1_in,127); //8.3//true//6.1
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(9.6_in,127); //8.3//true//10.1//6.1//6.8//7.6
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(-6.1_in,127); //8.3//true
chassis.pid_wait(); 

  /*chassis.pid_drive_set(4_in, 40, true); //8.3
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(3_in, 100, true); //8.3
  chassis.pid_wait_quick_chain();

  matchload.set(!matchload.get());
  pros::delay(500);

   lift.move(127);
pros::delay(150);
lift.move(0);

chassis.pid_drive_set(-4.5_in, 80, true); //8.3
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, 60);
  chassis.pid_wait_quick_chain();

    lift.move(127);
pros::delay(350);
lift.move(0);

  chassis.pid_drive_set(4_in, 100, true); //8.3
  chassis.pid_wait_quick_chain();

  lift.move(-127);
pros::delay(250);
lift.move(0);

matchload.set(!matchload.get());
  pros::delay(500);


*/

/*chassis.pid_drive_set(7.3_in, 127, true); 
  chassis.pid_wait_quick_chain();

chassis.pid_turn_set(180_deg, 127);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(4.3_in, 120, true); 
  chassis.pid_wait_quick_chain();

  lift.move(300);//-60//-40
  pros::delay(650);//600//650//700
  lift.move(0);

  chassis.pid_drive_set(9.3_in, 70, true); 
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-7.3_in, 100, true); 
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(15.3_in, 127, true); 
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-6_in, 70, true); //4
  chassis.pid_wait_quick_chain();

  lift.move(-80);//-60//-40
  pros::delay(160);//600//650//700
  lift.move(0);

  up.set(!up.get());
  pros::delay(500);

  chassis.pid_drive_set(-3.6_in, 70, true); //6.6
  chassis.pid_wait_quick_chain();


  chassis.pid_turn_set(-90_deg, 50);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(15_in, 80, true); 
  chassis.pid_wait_quick_chain();

  lift.move(-60);//-60//-40
  pros::delay(910);//600//650//700
  lift.move(0);

   matchload.set(!matchload.get());
  pros::delay(500);
  chassis.pid_drive_set(-6_in, 70, true); 
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-50_deg, 50);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(8_in, 70, true); 
  chassis.pid_wait_quick_chain();

   matchload.set(!matchload.get());
  pros::delay(500);

  lift.move(60);//-60//-40
  pros::delay(910);//600//650//700
  lift.move(0);

  chassis.pid_drive_set(-8_in, 70, true); 
  chassis.pid_wait_quick_chain();

  lift.move(60);//-60//-40
  pros::delay(910);//600//650//700
  lift.move(0);


  chassis.pid_turn_set(-90_deg, 50);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(8_in, 70, true); 
  chassis.pid_wait_quick_chain();

   lift.move(-40);//-60//-40
  pros::delay(910);//600//650//700
  lift.move(0);

   matchload.set(!matchload.get());
  pros::delay(500);

  chassis.pid_drive_set(-8_in, 70, true); 
  chassis.pid_wait_quick_chain();

 /* lift.move(-100);
  pros::delay(580);
  
  lift.move(127);
  pros::delay(600);
  
  lift.move(-10); //ratio 2/5 move fist then delay
  pros::delay(870);//850

  chassis.pid_drive_set(-7.6_in, 127, true);//-7.8//-8.1//-7.4//-8
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(90, 50); 
  chassis.pid_wait();
  
  lift.move(150);//110
  pros::delay(180);//200//170
  lift.move(0);

  pros::delay(100);

  clawturn.move(-64);
  pros::delay(105);//110//100//90//105
  clawturn.move(0);

  clawlift.move(-127); // makes claw go down parallel to the ground
  pros::delay(99);//88
  clawlift.move(0);

  chassis.pid_drive_set(11.8_in, 50, true); //12.5 //inch ////8//12//12.5//12.8//12.2//
  chassis.pid_wait();

  lift.move(-50);//110
  pros::delay(555);//200//230
  lift.move(0);


  
  matchload.set(!matchload.get());
  pros::delay(400); 

  pros::delay(100);

  chassis.pid_drive_set(-12_in, 50, true); //12 //10in
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_relative_set(-65, 50); //55//60
  chassis.pid_wait(); 

  chassis.pid_swing_relative_set(ez::RIGHT_SWING, 90_deg, 110);

  //left swing = left side moves forward depending on deg opposite than right moving back to the same direction
  
  chassis.pid_drive_set(5.5_in, 80, true);//50//10in//5in
  chassis.pid_wait();

  pros::delay(100);
//not here before bottom two commands
  chassis.pid_turn_relative_set(28, 50); //33 degrees
  chassis.pid_wait(); 

  chassis.pid_drive_set(9_in, 80, true);//50//10in
  chassis.pid_wait();

  pros::delay(100);


 // going for yellow pin standing closet to the match load
 // right or left side for auton is shown by facing the opposit color diagnal from the match load and right of you is right side etc
  chassis.pid_turn_relative_set(38, 50); //turn to drive straight between goal and wall//42 degrees
  chassis.pid_wait_quick_chain();

  pros::delay(100);

  chassis.pid_drive_set(20_in, 100, true);//70
  chassis.pid_wait_quick_chain();

  pros::delay(200);

  chassis.pid_turn_relative_set(45, 70); // turn to face standing pin//35degrees//28deg
  chassis.pid_wait();

  pros::delay(100);
  
  /*chassis.pid_drive_set(14_in, 70, true);
  chassis.pid_wait();

  pros::delay(100);
  lift.move(70);
  pros::delay(60);//45
  lift.move(0);

  chassis.pid_drive_set(10_in, 35 , true);//12in//70sp//60sp//10.1in//10.8//10.3//40
  chassis.pid_wait_until(11_in);
  chassis.pid_speed_max_set(30);  // After driving blank inches at blank speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  matchload.set(!matchload.get());
  pros::delay(100);

  clawlift.move(70); 
  pros::delay(110);
  clawlift.move(0);

  pros::delay(200);

  lift.move(270);
  pros::delay(600);
  lift.move(0);
  //clawlift.move(0);
  
  //chassis.pid_drive_set(2_in, 70, true);
  //chassis.pid_wait();

  //pros::delay(100);

  chassis.pid_turn_relative_set(130, 70); //turn to score//130//135
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(5_in, 70, true); //drive forward a bit to score//5//4.6//5.4
  chassis.pid_wait();
  
  lift.move(-40);
  pros::delay(650);
  lift.move(0);
  //clawlift.move(-40); //adjust once replace wiring 
  //pros::delay(50);
  //clawlift.move(0);

  matchload.set(!matchload.get());
  pros::delay(100);

  chassis.pid_drive_set(-5.4_in, 70, true); //drive forward a bit to score//5//4.6
  chassis.pid_wait();*/

}

void Left_Blue(){
 lift.move(127);
pros::delay(250);
lift.move(0);

chassis.pid_drive_set(8.47_in, 127); //8.3//8/7.5//7//true//6.5//8//8.5//8.1//8.6
pros::delay(10);

up.set(!up.get());
pros::delay(100);

lift.move(-70);//127//-70//-40//-20//40//100
pros::delay(1360);//1050//1250//1750//2000//1400//1320//1340//1500
//lift.move(0);

matchload.set(!matchload.get());
pros::delay(400);//500//300//500

lift.move(100);//127
pros::delay(300);//250
lift.move(0);

chassis.pid_drive_set(-3.9_in, 80); //8.3//true//80//100//-3.4//-2.8//3.3
chassis.pid_wait(); //quick chain

chassis.pid_turn_set(72_deg, 80);//80//75//60//80//100//68//70
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(2.5_in, 70, true); //8.3//80//70//20//2//1.5//20//2.3//2.5//2.3//2.035//2.35//3.2//25//4.1//2.5//2.05//1.8//2.3
chassis.pid_wait_quick_chain();// chassis.pid_wait_quick_chain();

chassis.pid_turn_relative_set(35_deg, 115);//80//60//20//110//117//110//30//120//10//135//127//7//15//20//117//100//117//110//24//35
chassis.pid_wait();//quick chain

chassis.pid_drive_set(-1_in, 100); //8.3//80//70//20//30//1//2.5//true//0.5//50//80//0.8//1.5//3//3.5//-4.2//-4
chassis.pid_wait();// chassis.pid_wait_quick_chain();

//chassis.pid_turn_relative_set(8, 127); //12//14//50//100//12//17//17//84//5//3//-20//-15//-16
//chassis.pid_wait(); 

lift.move(-127);
pros::delay(430);//400/550//400//450
lift.move(0);

chassis.pid_drive_set(4_in, 127, true); //8.3//4//2//20//5//7.2//20//30//8.2//7.7//7.1//6.5//4//2/3.3//3.7
chassis.pid_wait(); //quick chain

matchload.set(false);

lift.move(120); //127
pros::delay(450); //50//350
lift.move(0);

chassis.pid_turn_relative_set(-10, 100); //12//100//45//80//100//49//50/8//115
chassis.pid_wait_quick_chain();//chassis.pid_wait();

/*lift.move(120); //127
pros::delay(350); //50
lift.move(0);*/




/*chassis.pid_drive_set(-2.1_in, 127); //8.3//true//80//100
chassis.pid_wait_quick_chain();

lift.move(120);
pros::delay(300);
lift.move(0);*/

chassis.pid_drive_set(-10.5_in, 115); //8.3//100//true//8.1//80//8.6//9.1//100//8.8//8.5//8//10//12//12.8//13.4//13//8.7//8//7.3//12.3//10.5//10
chassis.pid_wait_quick_chain();

chassis.pid_turn_relative_set(-50, 115); //12//100//45//80//100//49//50//58//61//66//58//53
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(5.2_in, 127, true); //8.3//80//20//3.1//10//3.7//3.5//30//4.5//100//5.8//6.3//6.7//6.4//5.8//4.8
chassis.pid_wait(); //chassis.pid_wait_quick_chain();

lift.move(-70);//127//90
pros::delay(350);//100//300
lift.move(0);

matchload.set(true);/*(!matchload.get());
pros::delay(1);*/

chassis.pid_drive_set(-11.1_in, 127); //8.3//true//9.1
chassis.pid_wait(); //quick chain

chassis.pid_turn_relative_set(100, 110); //12//100//45//-90//80
chassis.pid_wait_quick_chain();//chassis.pid_wait();

up.set(!up.get());
pros::delay(1);

chassis.pid_drive_set(13.5_in,127); //8.3//true//17.1//14.1//9.1//10.5//12.5
chassis.pid_wait_quick_chain();//chassis.pid_wait(); 


chassis.pid_drive_set(-4.1_in,127); //8.3//true//6.1
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(8.8_in,127); //8.3//true//10.1//6.1//6.8//7.6//9.6
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(-6.1_in,127); //8.3//true
chassis.pid_wait(); 

 /* lift.move(-100);
  pros::delay(580);
  
  lift.move(127);
  pros::delay(600);
  
  lift.move(-10); //ratio 2/5 move fist then delay
  pros::delay(850);

  chassis.pid_drive_set(-7.5_in, 127, true); //7.6, //7.8, //8.5, //9 //10 //50//10.5//70//-10//50sp//-10.5//8//6//=6.5//-7.3//-7.6//-8//7.6//8.3// 
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-90, 127); //50sp
  chassis.pid_wait();
  
  lift.move(127);//110
  pros::delay(180);//200//170
  lift.move(0);

  pros::delay(100);

  clawturn.move(-75);//-64//-61
  pros::delay(100);//110//100//90//104//102
  clawturn.move(0);

  clawlift.move(-127); // makes claw go down parallel to the ground
  pros::delay(99);//88
  clawlift.move(0);

  chassis.pid_drive_set(16.5_in, 127, true); //12.5 //inch ////8//14//13//12//50sp//12.5//12.8//12//12.8//13.6//15//15.5//16//13.2//13.4//14.4//17.5
  chassis.pid_wait();

  lift.move(-50);//110//100//80
  pros::delay(670);//200//230//255//355//325//300
  lift.move(0);
   pros::delay(100); 


  
  matchload.set(!matchload.get());
  pros::delay(300); 

  pros::delay(100);

  chassis.pid_drive_set(-12.3_in, 50, true); //12 //10in//-12in
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_relative_set(65, 50); //55//60
  chassis.pid_wait(); 
  
  chassis.pid_drive_set(6.5_in, 80, true);//50//10in//5in, //5.5
  chassis.pid_wait();

  pros::delay(100);
//not here before bottom two commands
  chassis.pid_turn_relative_set(-26, 50); //33 degrees//-28
  chassis.pid_wait(); 

  chassis.pid_drive_set(9.6_in, 80, true);//50//10in//9in//9.3
  chassis.pid_wait();

  pros::delay(100);


 // going for yellow pin standing closet to the match load
 // right or left side for auton is shown by facing the opposite color diagnal from the match load and right of you is right side etc
  chassis.pid_turn_relative_set(-40, 50); //turn to drive straight between goal and wall//42 degrees//-38
  chassis.pid_wait_quick_chain();

  pros::delay(100);

  chassis.pid_drive_set(20_in, 100, true);//70
  chassis.pid_wait_quick_chain();

  pros::delay(200);

  chassis.pid_turn_relative_set(-34, 70); // turn to face standing pin //27 degrees, //34//-37//-32//-30//28//-31
  chassis.pid_wait();

  pros::delay(100);
  
  /*chassis.pid_drive_set(14_in, 70, true);
  chassis.pid_wait();

  pros::delay(100);
  
  /*chassis.pid_drive_set(14_in, 70, true);
  chassis.pid_wait();
  lift.move(-50);//110//100//80
  pros::delay(200);//200//230//255//355//325//300
  lift.move(0);
   pros::delay(100); 

   

  chassis.pid_drive_set(4.1_in, 127, true);//12in//70sp//60sp//10.1//9.2//9//8.5//8//7//6.5//5.7//40sp//6in //40sp//3in//3.3//3.5//3.9//4.1
  chassis.pid_wait_until(11_in);
  chassis.pid_speed_max_set(30);  // After driving blank inches at blank speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_drive_set(4.5_in, 100, true);//12in//70sp//60sp//10.1//9.2//9//8.5//8//7//6.5//5.7//40sp//6in //40sp//3in//50//4.1//4.3//4.6//4.4//4.5
  chassis.pid_wait_until(11_in);
  chassis.pid_speed_max_set(30);  // After driving blank inches at blank speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();


  matchload.set(!matchload.get());
  pros::delay(100);

  clawlift.move(70); 
  pros::delay(220);
  clawlift.move(0);

  pros::delay(200);

  lift.move(270);
  pros::delay(600);
  lift.move(0);
  //clawlift.move(0);
  
  //chassis.pid_drive_set(2_in, 70, true);
  //chassis.pid_wait();

  //pros::delay(100);

  chassis.pid_turn_relative_set(-130, 70); //turn to score//-130//-125//-132//-138//130//-135//-148
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(4.2_in, 100, true); //drive forward a bit to score//5//4.6 //5.4//5//3//3.8//4.8//70
  chassis.pid_wait();
  
  lift.move(-20);//-60//-40
  pros::delay(740);//600//650//700
  lift.move(0);
  //clawlift.move(-40); //adjust once replace wiring 
  //pros::delay(50);
  //clawlift.move(0);

  matchload.set(!matchload.get());
  pros::delay(500);



  /*chassis.pid_drive_set(-12.3_in, 110, true); //12 //10in//-12in//50
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_relative_set(65, 110); //55//60//50
  chassis.pid_wait(); 
  
  chassis.pid_drive_set(6.5_in, 110, true);//50//10in//5in, //5.5//80
  chassis.pid_wait();

  pros::delay(100);
//not here before bottom two commands
  chassis.pid_turn_relative_set(-26, 50); //33 degrees//-28//50
  chassis.pid_wait(); 

  chassis.pid_drive_set(9.6_in, 110, true);//50//10in//9in//9.3//80
  chassis.pid_wait();

  pros::delay(100);


 // going for yellow pin standing closet to the match load
 // right or left side for auton is shown by facing the opposite color diagnal from the match load and right of you is right side etc
  chassis.pid_turn_relative_set(-40, 50); //turn to drive straight between goal and wall//42 degrees//-38
  chassis.pid_wait_quick_chain();

  pros::delay(100);

  chassis.pid_drive_set(20_in, 100, true);//70
  chassis.pid_wait_quick_chain();

  pros::delay(200);

  chassis.pid_turn_relative_set(-33, 70); // turn to face standing pin //27 degrees, //34//-37//-32//-30//28//-31//34
  chassis.pid_wait();

  pros::delay(100);
  
  /*chassis.pid_drive_set(14_in, 70, true);
  chassis.pid_wait();

  pros::delay(100);
  
  /*chassis.pid_drive_set(14_in, 70, true);
  chassis.pid_wait();
  lift.move(-50);//110//100//80
  pros::delay(100);//200//230//255//355//325//300//200
  lift.move(0);
   pros::delay(100); 

   clawlift.move(70); 
  pros::delay(120);
  clawlift.move(0);


   

  chassis.pid_drive_set(4.1_in, 127, true);//12in//70sp//60sp//10.1//9.2//9//8.5//8//7//6.5//5.7//40sp//6in //40sp//3in//3.3//3.5//3.9//4.1
  chassis.pid_wait_until(11_in);
  chassis.pid_speed_max_set(30);  // After driving blank inches at blank speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_drive_set(4.5_in, 100, true);//12in//70sp//60sp//10.1//9.2//9//8.5//8//7//6.5//5.7//40sp//6in //40sp//3in//50//4.1//4.3//4.6//4.4//4.5
  chassis.pid_wait_until(11_in);
  chassis.pid_speed_max_set(30);  // After driving blank inches at blank speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();


  matchload.set(!matchload.get());
  pros::delay(100);

  clawlift.move(70); 
  pros::delay(220);
  clawlift.move(0);

  pros::delay(200);

  lift.move(270);
  pros::delay(600);
  lift.move(0);
  //clawlift.move(0);
  
  //chassis.pid_drive_set(2_in, 70, true);
  //chassis.pid_wait();

  //pros::delay(100);

  chassis.pid_turn_relative_set(-130, 70); //turn to score//-130//-125//-132//-138//130//-135//-148
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(4.2_in, 100, true); //drive forward a bit to score//5//4.6 //5.4//5//3//3.8//4.8//70
  chassis.pid_wait();
  
  lift.move(-20);//-60//-40
  pros::delay(740);//600//650//700
  lift.move(0);
  //clawlift.move(-40); //adjust once replace wiring 
  //pros::delay(50);
  //clawlift.move(0);

  matchload.set(!matchload.get());
  pros::delay(500);

  chassis.pid_drive_set(-10_in, 120, true); //drive back from goal//-18//-20//-20.5//21.5//22.5//24.5//19
  chassis.pid_wait();*/
}

  void skills(){

  intake.move(-127);
  pros::delay(1000);
  intake.move(0);

chassis.pid_drive_set(7.3_in, 127, true); 
  chassis.pid_wait_quick_chain();

chassis.pid_turn_set(180_deg, 127);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(4.3_in, 120, true); 
  chassis.pid_wait_quick_chain();

  lift.move(300);//-60//-40
  pros::delay(650);//600//650//700
  lift.move(0);

  chassis.pid_drive_set(9.3_in, 70, true); 
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-7.3_in, 100, true); 
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(180_deg, 127);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(15.3_in, 127, true); 
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-4_in, 70, true); 
  chassis.pid_wait_quick_chain();

  lift.move(-80);//-60//-40
  pros::delay(160);//600//650//700
  lift.move(0);

  up.set(!up.get());
  pros::delay(500);

  chassis.pid_drive_set(-8.5_in, 70, true); 
  chassis.pid_wait_quick_chain();


  chassis.pid_turn_set(90_deg, 50);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(15_in, 80, true); 
  chassis.pid_wait_quick_chain();

  lift.move(-60);//-60//-40
  pros::delay(1000);//600//650//700
  lift.move(0);

   matchload.set(!matchload.get());
  pros::delay(500);
  chassis.pid_drive_set(-8_in, 70, true); 
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(0_deg, 50);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(17_in, 70, true); 
  chassis.pid_wait_quick_chain();

  


/*
  chassis.pid_turn_relative_set(-130, 70);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(8_in, 127, true); 
  chassis.pid_wait_quick_chain();

  matchload.set(!matchload.get());
  pros::delay(500);

  chassis.pid_drive_set(-6.5_in, 127, true); 
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_relative_set(-30, 70);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(11.3_in, 127, true); 
  chassis.pid_wait_quick_chain();

  matchload.set(!matchload.get());
  pros::delay(500);

 chassis.pid_drive_set(-6.5_in, 127, true); 
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_relative_set(-130, 70);
  chassis.pid_wait_quick_chain();

  lift.move(20);//-60//-40
  pros::delay(740);//600//650//700
  lift.move(0);

  chassis.pid_drive_set(-6.5_in, 127, true); 
  chassis.pid_wait_quick_chain();

   lift.move(-20);//-60//-40
  pros::delay(740);//600//650//700
  lift.move(0);

  matchload.set(!matchload.get());
  pros::delay(500);

  end of new skills */






/*lift.move(127);
  pros::delay(600);

 /* lift.move(-100);
  pros::delay(580);
  
  lift.move(127);
  pros::delay(600);
  
  lift.move(-10); //ratio 2/5 move fist then delay
  pros::delay(850);

  chassis.pid_drive_set(-7.3_in, 127, true); //7.6, //7.8, //8.5, //9 //10 //50//10.5//70//-10//50sp//-10.5//8//6//=6.5//-7.3//-7.6//-8//7.6
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-90, 127); //50sp
  chassis.pid_wait();
  
  lift.move(150);//110
  pros::delay(180);//200//170
  lift.move(0);

  pros::delay(100);

  clawturn.move(-75);//-64//-61
  pros::delay(100);//110//100//90//104//102
  clawturn.move(0);

  clawlift.move(-127); // makes claw go down parallel to the ground
  pros::delay(99);//88
  clawlift.move(0);

  chassis.pid_drive_set(14.4_in, 127, true); //12.5 //inch ////8//14//13//12//50sp//12.5//12.8//12//12.8//13.6//15//15.5//16//13.2//13.4//14.4
  chassis.pid_wait();

  lift.move(-50);//110//100//80
  pros::delay(570);//200//230//255//355//325//300
  lift.move(0);
   pros::delay(100); 


  
  matchload.set(!matchload.get());
  pros::delay(300); 

  pros::delay(100);

  chassis.pid_drive_set(-12.3_in, 50, true); //12 //10in//-12in
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_relative_set(65, 50); //55//60
  chassis.pid_wait(); 
  
  chassis.pid_drive_set(6.5_in, 80, true);//50//10in//5in, //5.5
  chassis.pid_wait();

  pros::delay(100);
//not here before bottom two commands
  chassis.pid_turn_relative_set(-26, 50); //33 degrees//-28
  chassis.pid_wait(); 

  chassis.pid_drive_set(9.6_in, 80, true);//50//10in//9in//9.3
  chassis.pid_wait();

  pros::delay(100);


 // going for yellow pin standing closet to the match load
 // right or left side for auton is shown by facing the opposite color diagnal from the match load and right of you is right side etc
  chassis.pid_turn_relative_set(-40, 50); //turn to drive straight between goal and wall//42 degrees//-38
  chassis.pid_wait_quick_chain();

  pros::delay(100);

  chassis.pid_drive_set(20_in, 100, true);//70
  chassis.pid_wait_quick_chain();

  pros::delay(200);

  chassis.pid_turn_relative_set(-34, 70); // turn to face standing pin //27 degrees, //34//-37//-32//-30//28//-31
  chassis.pid_wait();

  pros::delay(100);
  
  /*chassis.pid_drive_set(14_in, 70, true);
  chassis.pid_wait();

  pros::delay(100);
  
  /*chassis.pid_drive_set(14_in, 70, true);
  chassis.pid_wait();
  lift.move(-50);//110//100//80
  pros::delay(200);//200//230//255//355//325//300
  lift.move(0);
   pros::delay(100); 

   

  chassis.pid_drive_set(4.1_in, 127, true);//12in//70sp//60sp//10.1//9.2//9//8.5//8//7//6.5//5.7//40sp//6in //40sp//3in//3.3//3.5//3.9//4.1
  chassis.pid_wait_until(11_in);
  chassis.pid_speed_max_set(30);  // After driving blank inches at blank speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_drive_set(4.5_in, 100, true);//12in//70sp//60sp//10.1//9.2//9//8.5//8//7//6.5//5.7//40sp//6in //40sp//3in//50//4.1//4.3//4.6//4.4//4.5
  chassis.pid_wait_until(11_in);
  chassis.pid_speed_max_set(30);  // After driving blank inches at blank speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();


  matchload.set(!matchload.get());
  pros::delay(100);

  clawlift.move(70); 
  pros::delay(220);
  clawlift.move(0);

  pros::delay(200);

  lift.move(270);
  pros::delay(600);
  lift.move(0);
  //clawlift.move(0);
  
  //chassis.pid_drive_set(2_in, 70, true);
  //chassis.pid_wait();

  //pros::delay(100);

  chassis.pid_turn_relative_set(-130, 70); //turn to score//-130//-125//-132//-138//130//-135//-148
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(4.2_in, 100, true); //drive forward a bit to score//5//4.6 //5.4//5//3//3.8//4.8//70
  chassis.pid_wait();
  
  lift.move(-20);//-60//-40
  pros::delay(740);//600//650//700
  lift.move(0);
  //clawlift.move(-40); //adjust once replace wiring 
  //pros::delay(50);
  //clawlift.move(0);

  matchload.set(!matchload.get());
  pros::delay(500);

  chassis.pid_drive_set(-20_in, 120, true); //drive back from goal//-18//-20//-20.5//21.5//22.5//24.5//19
  chassis.pid_wait();

  lift.move(-60);//-60//-40
  pros::delay(100);//600//650//700
  lift.move(0);
  chassis.pid_turn_set(137_deg, 127);//135
  chassis.pid_wait_quick_chain();
   
clawlift.move(127); // makes claw go down parallel to the ground
  pros::delay(70);//88
  clawlift.move(0);


  chassis.pid_drive_set(29_in, 100, true); //drive back from goal//-18//-20//-20.5//21.5//22.5//24.5
  chassis.pid_wait();
   chassis.pid_drive_set(4_in, 50, true); //drive back from goal//-18//-20//-20.5//21.5//22.5//24.5
  chassis.pid_wait();
 matchload.set(!matchload.get());
  pros::delay(500);
  lift.move(127);//-60//-40
  pros::delay(1040);//600//650//700
  lift.move(0);

  chassis.pid_drive_set(-25_in, 90, true); //drive back from goal//-18//-20//-20.5//21.5//22.5//24.5//27//26
  chassis.pid_wait();

  chassis.pid_turn_set(90_deg, 127);
  chassis.pid_wait_quick_chain();

  clawlift.move(127); // makes claw go down parallel to the ground
  pros::delay(140);//88
  clawlift.move(0);

  chassis.pid_drive_set(10.5_in, 90, true); //drive back from goal//-18//-20//-20.5//21.5//22.5//24.5//10
  chassis.pid_wait();

  lift.move(-20);//-60//-40
  pros::delay(2000);//600//650//800
  lift.move(0);
  matchload.set(!matchload.get());
  pros::delay(500);

  chassis.pid_drive_set(-19_in, 120, true); //drive back from goal//-18//-20//-20.5//21.5//22.5//24.5
  chassis.pid_wait();


 
 clawlift.move(70); 
  pros::delay(120);
  clawlift.move(0);

  chassis.pid_turn_set(55_deg, 127);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-8_in, 127, true); //drive back from matchload////8in2//-7
  chassis.pid_wait();
  chassis.pid_turn_set(0_deg, 127);//parallel to the wall//0_deg
  chassis.pid_wait_quick_chain();
  

  chassis.pid_drive_set(13_in, 127, true); //drive forward to matchload//
  chassis.pid_wait();
  
  chassis.pid_drive_set(-8_in, 127, true);//drive back from matchload//
  chassis.pid_wait();
  matchload.set(!matchload.get());
  pros::delay(500);
  
  lift.move(-270);//-60//-40
  pros::delay(100);//600//650
  lift.move(0);
   clawlift.move(70); 
  pros::delay(120);
  clawlift.move(0);
  chassis.pid_drive_set(16_in, 100, true); //drive forward to matchload//
  chassis.pid_wait();
  chassis.pid_drive_set(-12_in, 127, true);//drive back from matchload//
  chassis.pid_wait();
  chassis.pid_drive_set(12_in, 127, true); //drive forward to matchload//
  chassis.pid_wait();
   chassis.pid_drive_set(5_in, 127, true); //drive forward to matchload//
  chassis.pid_wait();
  lift.move(270);//-60//-40
  pros::delay(100);//600//650
  lift.move(0);
  chassis.pid_drive_set(-2_in, 127, true);//drive back from matchload//
  chassis.pid_wait();

  lift.move(80);//-60//-40
  pros::delay(100);//600//650
  lift.move(0);
   chassis.pid_drive_set(-9.5_in, 127, true);//drive back from matchload//
  chassis.pid_wait();

  


  chassis.pid_turn_set(90_deg, 127);
  chassis.pid_wait_quick_chain();

  lift.move(80);//-60//-40
  pros::delay(1200);//600//650
  lift.move(0);

   chassis.pid_drive_set(23_in, 127, true); //drive back from matchload//8/16
  chassis.pid_wait();

  lift.move(-80);//-60//-40
  pros::delay(200);//600//650
  lift.move(0);
  matchload.set(!matchload.get());
  pros::delay(500);

  //origin 
  
  chassis.pid_drive_set(-19_in, 120, true); //drive back from goal//-18//-20//-20.5//21.5//22.5//24.5
  chassis.pid_wait();

  lift.move(-80);//-60//-40
  pros::delay(2000);//600//650//800
  lift.move(0);

 
 clawlift.move(70); 
  pros::delay(120);
  clawlift.move(0);

  chassis.pid_turn_set(55_deg, 127);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-7_in, 127, true); //drive back from matchload////8in2
  chassis.pid_wait();
  chassis.pid_turn_set(-6_deg, 127);//parallel to the wall//0_deg
  chassis.pid_wait_quick_chain();
  

  chassis.pid_drive_set(13_in, 127, true); //drive forward to matchload//
  chassis.pid_wait();
  
  chassis.pid_drive_set(-12_in, 127, true);//drive back from matchload//
  chassis.pid_wait();
  matchload.set(!matchload.get());
  pros::delay(100);
  
  lift.move(-270);//-60//-40
  pros::delay(100);//600//650
  lift.move(0);
   clawlift.move(70); 
  pros::delay(120);
  clawlift.move(0);
   chassis.pid_turn_set(4_deg, 127);//parallel to the wall//0_deg
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(16_in, 127, true); //drive forward to matchload//
  chassis.pid_wait();
  chassis.pid_drive_set(-2_in, 127, true);//drive back from matchload//
  chassis.pid_wait();

  lift.move(80);//-60//-40
  pros::delay(200);//600//650
  lift.move(0);
   chassis.pid_drive_set(-9.5_in, 127, true);//drive back from matchload//
  chassis.pid_wait();

  


  chassis.pid_turn_set(90_deg, 127);
  chassis.pid_wait_quick_chain();

  lift.move(80);//-60//-40
  pros::delay(1500);//600//650
  lift.move(0);

  clawlift.move(70); 
  pros::delay(500);
  clawlift.move(0);

   chassis.pid_drive_set(23_in, 127, true); //drive back from matchload//8/16
  chassis.pid_wait();

  lift.move(-80);//-60//-40
  pros::delay(300);//600//650
  lift.move(0);
  matchload.set(!matchload.get());
  pros::delay(500);

  //next
chassis.pid_drive_set(-19_in, 120, true); //drive back from goal//-18//-20//-20.5//21.5//22.5//24.5
  chassis.pid_wait();

  lift.move(-80);//-60//-40
  pros::delay(2000);//600//650//800
  lift.move(0);

 
 clawlift.move(70); 
  pros::delay(120);
  clawlift.move(0);

  chassis.pid_turn_set(55_deg, 127);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-7_in, 127, true); //drive back from matchload////8in2
  chassis.pid_wait();
  chassis.pid_turn_set(-6_deg, 127);//parallel to the wall//0_deg
  chassis.pid_wait_quick_chain();
  

  chassis.pid_drive_set(13_in, 127, true); //drive forward to matchload//
  chassis.pid_wait();
  
  chassis.pid_drive_set(-12_in, 127, true);//drive back from matchload//
  chassis.pid_wait();
  matchload.set(!matchload.get());
  pros::delay(500);
  
  lift.move(-270);//-60//-40
  pros::delay(100);//600//650
  lift.move(0);
   clawlift.move(70); 
  pros::delay(120);
  clawlift.move(0);
   chassis.pid_turn_set(0_deg, 127);//parallel to the wall//0_deg
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(16_in, 127, true); //drive forward to matchload//
  chassis.pid_wait();
  chassis.pid_drive_set(-2_in, 127, true);//drive back from matchload//
  chassis.pid_wait();

  lift.move(80);//-60//-40
  pros::delay(200);//600//650
  lift.move(0);
   chassis.pid_drive_set(-9.5_in, 127, true);//drive back from matchload//
  chassis.pid_wait();

  


  chassis.pid_turn_set(90_deg, 127);
  chassis.pid_wait_quick_chain();

  lift.move(80);//-60//-40
  pros::delay(1500);//600//650
  lift.move(0);

   chassis.pid_drive_set(12_in, 127, true); //drive back from matchload//8/16
  chassis.pid_wait();

  lift.move(-80);//-60//-40
  pros::delay(200);//600//650
  lift.move(0);
  matchload.set(!matchload.get());
  pros::delay(500);
  
  chassis.pid_drive_set(-7_in, 127, true); //drive back from matchload////8in2
  chassis.pid_wait();
  chassis.pid_turn_set(78_deg, 127);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(20_in, 127, true); //drive back from matchload////8in2
  chassis.pid_wait();




//end of skills



  /*chassis.pid_drive_set(15_in, 127, true); //drive back from goal//
  chassis.pid_wait();
  chassis.pid_drive_set(8_in, 127, true); //drive back from matchload//
  chassis.pid_wait();

  lift.move(-80);//-60//-40
  pros::delay(500);//600//650
  lift.move(0);

  chassis.pid_drive_s
  
  clawlift.move(0);
  chassis.pid_drive_set(15_in, 127, true); //drive back from goal//
  chassis.pid_wait();
   chassis.pid_drive_set(-9_in, 127, true); //drive back from matchload//
   chassis.pid_wait();*/




  
  /*chassis.pid_drive_set(-24_in, 70, true); //drive forward a bit to score//5//4.6
  chassis.pid_wait();
  matchload.set(!matchload.get());
  pros::delay(100);

  chassis.pid_turn_relative_set(-60, 70); //turn to score//-130//-125//-132//-138//130//-135//-90//97
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-4_in, 70, true); //drive forward a bit to score//5//4.6//6in
  chassis.pid_wait();
  chassis.pid_turn_relative_set(-35, 70); //turn to score//-130//-125//-132//-138//130//-135//-90//97
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(16_in, 70, true); //drive forward a bit to score//5//4.6
  chassis.pid_wait();
  chassis.pid_drive_set(-8_in, 70, true); //drive forward a bit to score//5//4.6
  chassis.pid_wait();
  chassis.pid_drive_set(9_in, 70, true); //drive forward a bit to score//5//4.6
  chassis.pid_wait();
  


  chassis.pid_drive_set(-8_in, 70, true); //drive forward a bit to score
  chassis.pid_wait();

chassis.pid_turn_relative_set(90, 70); //turn to score
  chassis.pid_wait_quick_chain();*/


  /*chassis.pid_drive_set(6_in, 110, true);
  chassis.pid_wait_until(4_in);
  chassis.pid_speed_max_set(70);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  matchload.set(!matchload.get());
  
  
  /*set_lift_position(45,100);//starting point is full down if lift goes down change line negative so on and so forth may no be at exact hight (sensitive material)
  set_lift_position(-45,100);
  set_lift_position(45,100);
  set_lift_position(-45,100);
  set_clawlift_position(-45,100);

  chassis.pid_drive_set(-24_in, 110);//measured 
  chassis.pid_wait();

  chassis.pid_turn_set(-90,90);//if turns wrong way change to positive
  chassis.pid_wait();

  chassis.pid_drive_set(8_in, 110);//not measured dont change without lucas diaz 
  chassis.pid_wait();

  chassis.pid_drive_set(-3_in, 110);//measured 
  chassis.pid_wait();

  chassis.pid_turn_set(45,90);//if turns wrong way change to negative
  chassis.pid_wait();

  chassis.pid_drive_set(10_in, 110);//not measured dont change without lucas diaz 
  chassis.pid_wait();

  chassis.pid_drive_set(-4_in, 110);//not measured dont change without lucas diaz 
  chassis.pid_wait();

  chassis.pid_turn_set(-35,90);//if turns wrong way change to positive
  chassis.pid_wait();
  lift.move(45);
  //set_lift_position(45,100);
  chassis.pid_drive_set(-4_in, 110);//not measured dont change without lucas diaz 
  chassis.pid_wait();
  lift.move(-45);
  //set_lift_position(-45,100);*/
  }