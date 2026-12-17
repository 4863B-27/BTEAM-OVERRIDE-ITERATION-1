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



void Do_Nothing() { //REMEMBER TO TAKE ALL TEST CODE OUT AND UNCOMMA CHASSIS.PID_DRIVE SET FOR AWP IF ALLIANCE SAYS SO
  //chassis.pid_drive_set(2_in, 90, true);
  //chassis.pid_wait();
 lift.move(127);
  pros::delay(620);//600

 
  
  lift.move(-10); 
  pros::delay(870);//850
}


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
pros::delay(1000);//500//300//500


//second possible code
/*lift.move(100);//127//
pros::delay(300);//250//300
lift.move(0);



chassis.pid_drive_set(-3.9_in, 80); //8.3//true//80//100//-3.4//-2.8//3.3//3.9//3.9
chassis.pid_wait(); //quick chain

chassis.pid_turn_set(45_deg, 80);//80//75//60//80//100//68//70
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(15.5_in, 80, true);//20.5//23.5//24.5//12.5
chassis.pid_wait_until(12_in);
chassis.pid_speed_max_set(20);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
chassis.pid_wait();

lift.move(-180);//127//
pros::delay(370);//250//300//300

chassis.pid_turn_relative_set(-37.6_deg, 100);//10//-30//40//50//70//61//55//50//45//41//36
chassis.pid_wait();

chassis.pid_drive_set(7.2_in, 80, true);//10//12//6
chassis.pid_wait();

lift.move(0);

chassis.pid_drive_set(5.2_in, 20, true);//10//12//4.5
chassis.pid_wait();

matchload.set(false);

lift.move(70);//127//-70//-40//-20//40//100
pros::delay(160);
lift.move(0);

chassis.pid_drive_set(-10_in, 80, true);//20.5//23.5//24.5
chassis.pid_wait();

chassis.pid_turn_relative_set(-10_deg, 100);
chassis.pid_wait();

chassis.pid_drive_set(-10_in, 80, true);//20.5//23.5//24.5//12.5//15.5//13//10/-8//-9
chassis.pid_wait();


chassis.pid_turn_relative_set(-40_deg, 100);//30//-37
chassis.pid_wait();


lift.move(200);//127//-70//-40//-20//40//100//80
pros::delay(360);
lift.move(0);


chassis.pid_drive_set(10.4_in, 80); //8.3//true//80//100//-3.4//-2.8//3.3//3.9//3.9//6.4
chassis.pid_wait(); //quick chain

lift.move(-80);//127//-70//-40//-20//40//100//100
pros::delay(400);//360
lift.move(0);


matchload.set(!matchload.get());
pros::delay(400);//500//300//500

chassis.pid_drive_set(-10.4_in, 80); //8.3//true//80//100//-3.4//-2.8//3.3//3.9//3.9//6.4
chassis.pid_wait(); //quick chain

chassis.pid_turn_relative_set(-90_deg, 100);
chassis.pid_wait();

up.set(!up.get());
pros::delay(100);

chassis.pid_drive_set(14.5_in,50); //8.3//true//17.1//14.1//9.1//10.5//12.5//127//14.5//80
chassis.pid_wait_quick_chain();//chassis.pid_wait(); 

chassis.pid_drive_set(-4.1_in,127); //8.3//true//6.1
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(9.2_in,60); //8.3//true//10.1//6.1//6.8//7.6//127//9.2//80
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(-6.1_in,127); //8.3//true
chassis.pid_wait(); */


lift.move(100);//127
pros::delay(380);//250//300
lift.move(0);

chassis.pid_drive_set(-3.4_in, 80); //8.3//true//80//100//-3.4//-2.8//3.3//3.9//3.5//3.3
chassis.pid_wait(); //quick chain

chassis.pid_turn_set(-72_deg, 80);//80//75//60//80//100//68//70
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(2.5_in, 70, true); //8.3//80//70//20//2//1.5//20//2.3//2.5//2.3//2.035//2.35//3.2//25//4.1//2.5//2.05//1.8//2.3//2.5//2.9
chassis.pid_wait_quick_chain();// chassis.pid_wait_quick_chain();

chassis.pid_drive_set(1.3_in, 20, true); //8.3//80//70//20//2//1.5//20//2.3//2.5//2.3//2.035//2.35//3.2//25//4.1//2.5//2.05//1.8//2.3//2.5//.9//1//1.1
chassis.pid_wait_quick_chain();// chassis.pid_wait_quick_chain();

chassis.pid_turn_relative_set(-39_deg, 100);//80//60//20//110//117//110//30//120//10//135//127//7//15//20//117//100//117//110//24//35//115//127//35//40//38//35
chassis.pid_wait();//quick chain

chassis.pid_drive_set(-2.3_in, 100); //8.3//80//70//20//30//1//2.5//true//0.5//50//80//0.8//1.5//3//3.5//-4.2//-4//1//1.6//1.9//2.1
chassis.pid_wait();// chassis.pid_wait_quick_chain();

//chassis.pid_turn_relative_set(8, 127); //12//14//50//100//12//17//17//84//5//3//-20//-15//-16
//chassis.pid_wait(); 

lift.move(-127);
pros::delay(510);//400/550//400//450//430
lift.move(0);

chassis.pid_drive_set(4_in, 127, true); //8.3//4//2//20//5//7.2//20//30//8.2//7.7//7.1//6.5//4//2/3.3//3.7//4//3.7
chassis.pid_wait(); //quick chain

chassis.drive_set(0,45);
pros::delay(25);
chassis.drive_set(0,0);

matchload.set(false);

lift.move(127); //127
pros::delay(850); //50//350//450//550//650
lift.move(0);

lift.move(-100);//127//90//70//60
pros::delay(200);//100//300//400//500//700
lift.move(0);

chassis.pid_turn_relative_set(14.8, 100); //12//100//45//80//100//49//50/8//115//10//13
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(-10.7_in, 70); //8.3//100//true//8.1//80//8.6//9.1//100//8.8//8.5//8//10//12//12.8//13.4//13//8.7//8//7.3//12.3//10.5//115//90//12.25//12//11.25//11
chassis.pid_wait_quick_chain();

chassis.pid_turn_relative_set(50, 115); //12//100//45//80//100//49//50//58//61//66//58//53//50
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(5.8_in, 127, true); //8.3//80//20//3.1//10//3.7//3.5//30//4.5//100//5.8//6.3//6.7//6.4//5.8//4.8//5.2
chassis.pid_wait(); //chassis.pid_wait_quick_chain();

chassis.pid_drive_set(-0.9_in, 80, true); //8.3//80//20//3.1//10//3.7//3.5//30//4.5//100//5.8//6.3//6.7//6.4//5.8//4.8//-1.5//0.7
chassis.pid_wait(); //chassis.pid_wait_quick_chain();

lift.move(-50);//127//90//70//60
pros::delay(500);//100//300//400//500//700
lift.move(0);

matchload.set(true);

pros::delay(300);//100

chassis.pid_drive_set(-11.1_in, 127); //8.3//true//9.1
chassis.pid_wait(); //quick chain

chassis.pid_turn_relative_set(-100, 110); //12//100//45//-90//80
chassis.pid_wait_quick_chain();//chassis.pid_wait();

up.set(!up.get());
pros::delay(1);

chassis.pid_drive_set(13.3_in,80); //8.3//true//17.1//14.1//9.1//10.5//12.5//13.5//127//14.3//80//15.7//14.3//60
chassis.pid_wait_quick_chain();//chassis.pid_wait(); 


chassis.pid_drive_set(-4.1_in,127); //8.3//true//6.1
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(8.6_in,90); //8.3//true//10.1//6.1//6.8//7.6//127//9.6//10.6//80//9.6
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(-5.1_in,127); //8.3//true//6.1
chassis.pid_wait(); 

chassis.pid_turn_relative_set(90, 110); //12//100//45//-90//80
chassis.pid_wait(); 

chassis.pid_drive_set(31.1_in,60); //8.3//true//6.1//61//127//90
chassis.pid_wait(); 


/*lift.move(127);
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
pros::delay(350);//250//300
lift.move(0);

chassis.pid_drive_set(-3.3_in, 80); //8.3//true//80//100//-3.4//-2.8//3.3//3.9
chassis.pid_wait(); //quick chain

chassis.pid_turn_set(-72_deg, 80);//80//75//60//80//100//68//70//72//76//77.5//76
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(2.961_in, 70, true); //8.3//80//70//20//2//1.5//20//2.3//2.5//2.3//2.035//2.35//3.2//25//4.1//2.5//2.05//1.8//2.3//2.5//2.7//3.1//3.6//3//2.6/2.5//2.2//2.5//2.8/3//2.5//2.7
chassis.pid_wait_quick_chain();// chassis.pid_wait_quick_chain();

chassis.pid_turn_relative_set(-35_deg, 115);//80//60//20//110//117//110//30//120//10//135//127//7//15//20//117//100//117//110//24//35//35//40
chassis.pid_wait();//quick chain

chassis.pid_drive_set(-1.9_in, 100); //8.3//80//70//20//30//1//2.5//true//0.5//50//80//0.8//1.5//3//3.5//-4.2//-4//1//1.5//1.7
chassis.pid_wait();// chassis.pid_wait_quick_chain();

chassis.pid_turn_relative_set(6, 127); //12//14//50//100//12//17//17//84//5//3//-20//-15//-16//-4//-6
//chassis.pid_wait(); 

lift.move(-127);
pros::delay(500);//400/550//400//450//430//480
lift.move(0);

chassis.pid_drive_set(4_in, 127, true); //8.3//4//2//20//5//7.2//20//30//8.2//7.7//7.1//6.5//4//2/3.3//3.7//4//3.5//3.3//3.5
chassis.pid_wait(); //quick chain

matchload.set(false);
pros::delay(230);//400/550//400//450

lift.move(120); //127
pros::delay(50); //50//350//450//550
lift.move(0);


chassis.pid_drive_set(-2_in, 100);//1//1.6
chassis.pid_wait();

//lift.move(120); //127
//pros::delay(550); //50//350//450
//lift.move(0);

chassis.pid_turn_relative_set(16, 100); //12//100//45//80//100//49//50/8//115//10//12//13//14//15
chassis.pid_wait_quick_chain();//chassis.pid_wait();

lift.move(120); //127
pros::delay(490); //50//350//450//550
lift.move(0);



chassis.pid_drive_set(-11.6_in, 115); //8.3//100//true//8.1//80//8.6//9.1//100//8.8//8.5//8//10//12//12.8//13.4//13//8.7//8//7.3//12.3//10.5//10//11//10//11.6//12.5//13.6//12.6
chassis.pid_wait_quick_chain();

chassis.pid_turn_relative_set(53, 115); //12//100//45//80//100//49//50//58//61//66//58//53//50
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(4_in, 127, true); //8.3//80//20//3.1//10//3.7//3.5//30//4.5//100//5.8//6.3//6.7//6.4//5.8//4.8//5.2//4.7
chassis.pid_wait(); //chassis.pid_wait_quick_chain();

lift.move(-60);//127//90//70
pros::delay(300);//100
lift.move(0);

matchload.set(true);
pros::delay(100);



chassis.pid_drive_set(-16.1_in, 127); //8.3//true//9.1//11.1//14
chassis.pid_wait(); //quick chain

lift.move(-127);//127//90//70
pros::delay(150);//100//300
lift.move(0);


chassis.pid_turn_relative_set(-96, 110); //12//100//45//-90//80//100
chassis.pid_wait_quick_chain();//chassis.pid_wait();

up.set(!up.get());
pros::delay(1);

chassis.pid_drive_set(14.5_in,80); //8.3//true//17.1//14.1//9.1//10.5//12.5//127//14.5
chassis.pid_wait_quick_chain();//chassis.pid_wait(); 

chassis.pid_drive_set(-4.1_in,127); //8.3//true//6.1
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(9.2_in,80); //8.3//true//10.1//6.1//6.8//7.6//127//9.2
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(-6.1_in,127); //8.3//true
chassis.pid_wait(); 

 */

}

void Left_Blue() {

lift.move(127);
pros::delay(250);
lift.move(0);

chassis.pid_drive_set(8_in, 127); //8.3//8/7.5//7//true//6.5//8//8.5//8.1//8.6//8.47
pros::delay(10);

up.set(!up.get());
pros::delay(100);

lift.move(-70);//127//-70//-40//-20//40//100
pros::delay(1360);//1050//1250//1750//2000//1400//1320//1340//1500
//lift.move(0);

matchload.set(!matchload.get());
pros::delay(400);//500//300//500
//second possible code
/*chassis.pid_drive_set(-3.9_in, 80); //8.3//true//80//100//-3.4//-2.8//3.3//3.9//3.9
chassis.pid_wait(); //quick chain

chassis.pid_turn_set(45_deg, 80);//80//75//60//80//100//68//70
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(12.5_in, 80, true);//20.5//23.5//24.5
chassis.pid_wait_until(12_in);
chassis.pid_speed_max_set(20);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
chassis.pid_wait();

matchload.set(false);

lift.move(70);//127//-70//-40//-20//40//100
pros::delay(160);

chassis.pid_drive_set(-12.5_in, 80, true);//20.5//23.5//24.5
chassis.pid_wait_until(12_in);
chassis.pid_speed_max_set(20);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
chassis.pid_wait();

chassis.pid_turn_set(0_deg, 80);//80//75//60//80//100//68//70
chassis.pid_wait_quick_chain();

lift.move(70);//127//-70//-40//-20//40//100
pros::delay(360);

chassis.pid_drive_set(6.4_in, 80); //8.3//true//80//100//-3.4//-2.8//3.3//3.9//3.9
chassis.pid_wait(); //quick chain

lift.move(70);//127//-70//-40//-20//40//100
pros::delay(360);*/


lift.move(100);//127
pros::delay(300);//250
lift.move(0);

chassis.pid_drive_set(-3.4_in, 80); //8.3//true//80//100//-3.4//-2.8//3.3//3.9//3.9
chassis.pid_wait(); //quick chain

chassis.pid_turn_set(72_deg, 80);//80//75//60//80//100//68//70
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(2.3_in, 70, true); //8.3//80//70//20//2//1.5//20//2.3//2.5//2.3//2.035//2.35//3.2//25//4.1//2.5//2.05//1.8//2.3//2.5
chassis.pid_wait_quick_chain();// chassis.pid_wait_quick_chain();

chassis.pid_turn_relative_set(40.5_deg, 115);//80//60//20//110//117//110//30//120//10//135//127//7//15//20//117//100//117//110//24//35//32.5//36.5//37.5//39.5
chassis.pid_wait();//quick chain

chassis.pid_drive_set(-1.8_in, 100); //8.3//80//70//20//30//1//2.5//true//0.5//50//80//0.8//1.5//3//3.5//-4.2//-4//1//1.6
chassis.pid_wait();// chassis.pid_wait_quick_chain();

chassis.pid_turn_relative_set(-1, 127); //12//14//50//100//12//17//17//84//5//3//-20//-15//-16//4//3.5//4
//chassis.pid_wait(); 

lift.move(-127);
pros::delay(490);//400/550//400//450//430//440//470
lift.move(0);

chassis.pid_drive_set(3.5_in, 75, true); //8.3//4//2//20//5//7.2//20//30//8.2//7.7//7.1//6.5//4//2/3.3//3.7//4//4.5//127//4.8//4.5//4.1//3.9
chassis.pid_wait(); //quick chain

chassis.drive_set(55,0);//45
pros::delay(25);
chassis.drive_set(0,0);

matchload.set(false);


pros::delay(240);

chassis.pid_drive_set(-1.3_in, 100); //8.3//80//70//20//30//1//2.5//true//0.5//50//80//0.8//1.5//3//3.5//-4.2//-4//1//.8
chassis.pid_wait();// chassis.pid_wait_quick_chain();

lift.move(120); //127
pros::delay(450); //50//350
lift.move(0);

chassis.pid_turn_relative_set(-15.5, 100); //12//100//45//80//100//49//50/8//115//10//12//-13.5
chassis.pid_wait_quick_chain();//chassis.pid_wait();



chassis.pid_drive_set(-10.4_in, 115); //8.3//100//true//8.1//80//8.6//9.1//100//8.8//8.5//8//10//12//12.8//13.4//13//8.7//8//7.3//12.3//10.5//10//10.5//11//9.9//9.6//9.9
chassis.pid_wait_quick_chain();

chassis.pid_turn_relative_set(-50, 115); //12//100//45//80//100//49//50//58//61//66//58//53//50//53//55
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(5.2_in, 127, true); //8.3//80//20//3.1//10//3.7//3.5//30//4.5//100//5.8//6.3//6.7//6.4//5.8//4.8
chassis.pid_wait(); //chassis.pid_wait_quick_chain();

chassis.pid_drive_set(-1.4_in, 127, true); //8.3//80//20//3.1//10//3.7//3.5//30//4.5//100//5.8//6.3//6.7//6.4//5.8//4.8//1.8//0.8
chassis.pid_wait(); //chassis.pid_wait_quick_chain();


lift.move(-70);//127//90
pros::delay(420);//100//300//350//
lift.move(0);

matchload.set(true);/*(!matchload.get());
pros::delay(1);*/

pros::delay(200);

chassis.pid_drive_set(-11.1_in, 127); //8.3//true//9.1
chassis.pid_wait(); //quick chain

chassis.pid_turn_relative_set(100, 110); //12//100//45//-90//80
chassis.pid_wait_quick_chain();//chassis.pid_wait();

up.set(!up.get());
pros::delay(1);

lift.move(-70);//127//90
pros::delay(250);//100//300//350//350
lift.move(0);

chassis.pid_drive_set(11.5_in,80); //8.3//true//17.1//14.1//9.1//10.5//12.5//127//100//13.5
chassis.pid_wait_quick_chain();//chassis.pid_wait(); 


chassis.pid_drive_set(-4.1_in,127); //8.3//true//6.1
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(5.2_in,80); //8.3//true//10.1//6.1//6.8//7.6//9.6//127//8.8//8.2//7.2
chassis.pid_wait_quick_chain();//chassis.pid_wait();

chassis.pid_drive_set(-6.1_in,127); //8.3//true
chassis.pid_wait(); 

 
  
}

void skills() {

lift.move(127);
pros::delay(280);
lift.move(0);

up.set(!up.get());
pros::delay(100);

chassis.pid_drive_set(14.9_in,100);//15//14.3//14.7
chassis.pid_wait();

chassis.pid_turn_set(90_deg, 80); //90
chassis.pid_wait();

chassis.pid_drive_set(7.7_in,100); //100//6.1//8.1
chassis.pid_wait();

/*lift.move(-100);//127//90
pros::delay(800);//250//350//500//600//350//400//1400*/

lift.move(-70);//127//-70//-40//-20//40//100
pros::delay(1300);
matchload.set(true);
pros::delay(200);
//pros::delay(200);//150

chassis.pid_drive_set(-6.1_in,100); //127
chassis.pid_wait();

//lift.move(-90);//127//90
//pros::delay(200);//250//350//500//200
//lift.move(0);

chassis.pid_turn_set(0_deg, 80); //100
chassis.pid_wait_quick_chain();

/*lift.move(-127);
pros::delay(350);*/


chassis.pid_drive_set(-11_in,100);//6.1//8.1//11.1//10.6//10//100//-9.5 //change//11.5//10
chassis.pid_wait();

lift.move(-127);
pros::delay(350);//50//250//350//450

chassis.pid_turn_set(-90_deg, 80); //100
chassis.pid_wait(); //quick chain

chassis.pid_drive_set(24.5_in, 80, true);//20.5//23.5//24.5
chassis.pid_wait_until(12_in);
chassis.pid_speed_max_set(20);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
chassis.pid_wait();

matchload.set(false);
pros::delay(150); //250

lift.move(100);
pros::delay(112);//60//70//80//92//102
lift.move(0);

chassis.pid_drive_set(-6_in,100); //127
chassis.pid_wait();

/*chassis.pid_drive_set(6_in,100); //127
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(10.5_in,80);//10//100//9.5//90
chassis.pid_wait();

chassis.pid_drive_set(4_in,20);//40
chassis.pid_wait();

matchload.set(false);
pros::delay(250);

lift.move(100);
pros::delay(102);//60//70//80//92
lift.move(0);

chassis.pid_drive_set(-6_in,100); //127
chassis.pid_wait_quick_chain();*/

chassis.pid_drive_set(-10_in,100);
chassis.pid_wait();

chassis.pid_drive_set(-4_in,40);
chassis.pid_wait();

chassis.pid_turn_set(0_deg, 100);
chassis.pid_wait_quick_chain();

lift.move(127);
pros::delay(380);//380//380//450//550//950//750//950
lift.move(0);

chassis.pid_drive_set(7.8_in,100);//7.1//7.6//127//8.1//7//8.1
chassis.pid_wait_quick_chain();

chassis.pid_turn_set(90_deg, 80); //100
chassis.pid_wait_quick_chain();
chassis.pid_drive_set(7_in,80);//6.1//127//5.95//6.5//7.5//7//100
chassis.pid_wait();

lift.move(-60);//127//80//70
pros::delay(300);//250
lift.move(0);

matchload.set(true);

//second cycle

chassis.pid_drive_set(-2_in,90);//127
chassis.pid_wait_quick_chain();

lift.move(-127);
pros::delay(250);//150//200
lift.move(0);

chassis.pid_drive_set(-4_in,100); //127
chassis.pid_wait_quick_chain();

//lift.move(-90);//127//90
//pros::delay(200);//250//350//500//200
//lift.move(0);

chassis.pid_turn_set(0_deg, 80); //100
chassis.pid_wait_quick_chain();

lift.move(-127);
pros::delay(350);//350//350


chassis.pid_drive_set(-9.4_in,100);//6.1//8.1//11.1//10.7//9.7//127//9.1//10.1//10.6//9.6/9
chassis.pid_wait();

chassis.pid_turn_set(-90_deg, 80); //100
chassis.pid_wait_quick_chain();

/*chassis.pid_drive_set(6_in,100); //127
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(10_in,100);
chassis.pid_wait();

chassis.pid_drive_set(4_in,40);
chassis.pid_wait();*/

chassis.pid_drive_set(17_in, 80, true);//20.5//23.5//22////21//18.5//80//70//17.8
chassis.pid_wait_until(10_in);//12
chassis.pid_speed_max_set(10);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED//20
chassis.pid_wait();

matchload.set(false);
pros::delay(250);

lift.move(100);
pros::delay(132);//60//65//72//82//92//112
lift.move(0);

chassis.pid_drive_set(-6_in,100); //127
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(-10_in,100);
chassis.pid_wait();

chassis.pid_drive_set(-4_in,40);
chassis.pid_wait();

chassis.pid_turn_set(0_deg, 80); //100
chassis.pid_wait_quick_chain();


chassis.pid_drive_set(6.9_in,100);//7.1//7.6//100//8.6//8.3//7.5/7//6.2//6.95//6.9//6
chassis.pid_wait_quick_chain();

chassis.pid_turn_set(90_deg, 80); //100
chassis.pid_wait_quick_chain();

lift.move(127);
pros::delay(530);//380//380//70//500//900//1500//500
lift.move(0);
chassis.pid_drive_set(7.8_in,90); //127//6.1/7.7//100//7
chassis.pid_wait();

lift.move(-80);//127//90//70
pros::delay(350);//250//300
lift.move(0);

matchload.set(true);

//third cycle

chassis.pid_drive_set(-2_in,90);//127
chassis.pid_wait_quick_chain();

lift.move(-127);
pros::delay(200);//150
lift.move(0);

chassis.pid_drive_set(-4_in,100); //127
chassis.pid_wait_quick_chain();

//lift.move(-90);//127//90
//pros::delay(200);//250//350//500//200
//lift.move(0);

chassis.pid_turn_set(0_deg, 80); //100
chassis.pid_wait_quick_chain();

lift.move(-127);
pros::delay(341);//350


chassis.pid_drive_set(-10_in,100);//6.1//8.1//11.1//10.7//9.7//127//9.1//10.1//10.6//9.6//9.6//10.1//11.6//10//9.2
chassis.pid_wait();

chassis.pid_turn_set(-90_deg, 80); //100
chassis.pid_wait_quick_chain();

/*chassis.pid_drive_set(6_in,100); //127
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(10_in,100);
chassis.pid_wait();

chassis.pid_drive_set(4_in,40);
chassis.pid_wait();*/

chassis.pid_drive_set(18.4_in, 80, true);//20.5//23.5//22//21//19
chassis.pid_wait_until(12_in);
chassis.pid_speed_max_set(10);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED//20
chassis.pid_wait();

matchload.set(false);
pros::delay(250);

lift.move(100);
pros::delay(102);//60//65//72//82//92
lift.move(0);

chassis.pid_drive_set(-6_in,100); //127
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(-10_in,100);
chassis.pid_wait();

chassis.pid_drive_set(-4_in,40);
chassis.pid_wait();

chassis.pid_turn_set(0_deg, 80); //100
chassis.pid_wait_quick_chain();



chassis.pid_drive_set(7.5_in,100);//7.1//7.6//100//8.6//8.3//7.5//7
chassis.pid_wait_quick_chain();

chassis.pid_turn_set(90_deg, 80); //100
chassis.pid_wait_quick_chain();

lift.move(127);
pros::delay(620);//380//380//70//500//900//1500//500//530//620
lift.move(0);
chassis.pid_drive_set(7_in,100); //127//6.1//7.7//7.5
chassis.pid_wait();

lift.move(-70);//127//90
pros::delay(100);//250//300//350//300
lift.move(0);

matchload.set(true);

//fourth cycle

chassis.pid_drive_set(-2_in,90);//127
chassis.pid_wait_quick_chain();

lift.move(-70);
pros::delay(700);//150
lift.move(0);

chassis.pid_drive_set(-4_in,100); //127
chassis.pid_wait_quick_chain();

//lift.move(-90);//127//90
//pros::delay(200);//250//350//500//200
//lift.move(0);

chassis.pid_turn_set(0_deg, 80); //100
chassis.pid_wait_quick_chain();

lift.move(-127);
pros::delay(339);//350//341


chassis.pid_drive_set(-10_in,100);//6.1//8.1//11.1//10.7//9.7//127//9.1//10.1//10.6//9.6//10//10.3//10//10//10.9
chassis.pid_wait();

chassis.pid_turn_set(-90_deg, 80); //100
chassis.pid_wait_quick_chain();

/*chassis.pid_drive_set(6_in,100); //127
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(10_in,100);
chassis.pid_wait();

chassis.pid_drive_set(4_in,40);
chassis.pid_wait();*/

chassis.pid_drive_set(23_in, 70, true);//20.5//23.5//22//80//21
chassis.pid_wait_until(12_in);
chassis.pid_speed_max_set(10);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED//20
chassis.pid_wait();

matchload.set(false);
pros::delay(250);

lift.move(100);
pros::delay(82);//60//65//72
lift.move(0);

chassis.pid_drive_set(-6_in,100); //127
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(-10_in,100);
chassis.pid_wait();

chassis.pid_drive_set(-4_in,40);
chassis.pid_wait();

chassis.pid_turn_set(0_deg, 80); //100
chassis.pid_wait_quick_chain();



chassis.pid_drive_set(6.4_in,100);//7.1//7.6//100//8.6//8.3//7.5//7//6//5.7//6
chassis.pid_wait_quick_chain();

chassis.pid_turn_set(90_deg, 80); //100
chassis.pid_wait_quick_chain();

lift.move(127);
pros::delay(820);//380//380//70//500//900//1500//500//530//620
lift.move(0);
chassis.pid_drive_set(7.7_in,90); //127//6.1//100
chassis.pid_wait();

lift.move(-70);//127//90/
pros::delay(200);//250//300//350
lift.move(0);

matchload.set(true);

//fifth cycle
chassis.pid_drive_set(-2_in,90);//127
chassis.pid_wait_quick_chain();

lift.move(-127);
pros::delay(250);//150//200
lift.move(0);

chassis.pid_drive_set(-4_in,100); //127
chassis.pid_wait_quick_chain();

//lift.move(-90);//127//90
//pros::delay(200);//250//350//500//200
//lift.move(0);

chassis.pid_turn_set(0_deg, 80); //100
chassis.pid_wait_quick_chain();

lift.move(-127);
pros::delay(350);//350//350


chassis.pid_drive_set(-9.4_in,100);//6.1//8.1//11.1//10.7//9.7//127//9.1//10.1//10.6//9.6//9
chassis.pid_wait();

chassis.pid_turn_set(-90_deg, 80); //100
chassis.pid_wait_quick_chain();

/*chassis.pid_drive_set(6_in,100); //127
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(10_in,100);
chassis.pid_wait();

chassis.pid_drive_set(4_in,40);
chassis.pid_wait();*/

chassis.pid_drive_set(17_in, 80, true);//20.5//23.5//22////21//18.5//80//70//17.8
chassis.pid_wait_until(10_in);//12
chassis.pid_speed_max_set(10);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED//20
chassis.pid_wait();

matchload.set(false);
pros::delay(250);

lift.move(100);
pros::delay(112);//60//65//72//82//92
lift.move(0);

chassis.pid_drive_set(-6_in,100); //127
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(-10_in,100);
chassis.pid_wait();

chassis.pid_drive_set(-4_in,40);
chassis.pid_wait();

chassis.pid_turn_set(0_deg, 80); //100
chassis.pid_wait_quick_chain();


chassis.pid_drive_set(7.2_in,100);//7.1//7.6//100//8.6//8.3//7.5/7//6.2//6.95//6.9//6//6.9
chassis.pid_wait_quick_chain();

chassis.pid_turn_set(90_deg, 80); //100
chassis.pid_wait_quick_chain();

lift.move(127);
pros::delay(830);//380//380//70//500//900//1500//500/
lift.move(0);
chassis.pid_drive_set(7.8_in,90); //127//6.1/7.7//100//7
chassis.pid_wait();

lift.move(-80);//127//90//70
pros::delay(350);//250//300
lift.move(0);

matchload.set(true);
//toggle cycle

chassis.pid_drive_set(-5.7_in,100); //127//6.1//7.7//2.7//3.7
chassis.pid_wait();

up.set(!up.get());
pros::delay(100);

lift.move(-70);//127//90
pros::delay(700);//250//300//350//200//600
lift.move(0);


chassis.pid_turn_set(0_deg, 80); //100
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(15.7_in,100); //127//6.1//7.7//10.7//12.7//14.7
chassis.pid_wait();

chassis.pid_turn_set(90_deg, 80); //100
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(34.7_in,100); //127//6.1//12.7//18.7//26.7//32.7
chassis.pid_wait();

chassis.pid_turn_set(180_deg, 80); //100
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(35.7_in,80); //127//6.1//15.7//25//28.7//35.7
chassis.pid_wait();

chassis.pid_drive_set(-5.7_in,80); //127//6.1
chassis.pid_wait();

chassis.pid_drive_set(6.7_in,80); //127//6.1//7.7
chassis.pid_wait();

chassis.pid_drive_set(-40_in,80); //127//6.1//25
chassis.pid_wait();



}