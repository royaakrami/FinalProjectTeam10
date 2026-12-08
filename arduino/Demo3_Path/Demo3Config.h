// these are the final demo settings, the robot geometry and gains are still in RobotConfig.h
#ifndef DEMO3_CONFIG_H
#define DEMO3_CONFIG_H
#include <Arduino.h>

const int LED_PIN = 13;        // and it's on while the Pi reports the marker in view

// the wheel midpoint has to end within 1.5 ft of the beacon so we aim kind of inside that
// with 1.25 the robot stopped at 1.44 ft on the floor, so this is set lower to end up near 1.25
const float STOP_DIST_FT = 1.05f;
// this is how far the camera lens is in front of the wheel axle and that camera sits over the axle so its 0
// if the camera moves forward again the gap goes here in feet (10 cm = 0.328f for reference)
const float CAM_FWD_OFFSET_FT = 0.0f;

// this search turns in steps and looks and the step has to be smaller than the camera view so roughly 50 deg
const float SEARCH_STEP_DEG = 35.0f;
const int   SEARCH_DIR      = +1;       // +1= CCW i.e left and  -1=CW ie right
const unsigned long SEARCH_LOOK_MS = 700;  // stand still this long after each step which will be  long enough for 2 frames at roughlly 4 fps
const unsigned long FIRST_SEARCH_MAX_MS = 60000;  // about 4 full turns, then give up
const uint8_t FOUND_FRAMES = 2;         // back-to-back packets that have been seen so theyre needed lock on

// the robot stops 1.25 ft before the marker, so after the turn the next marker is off to one side
// at 5 ft thats about 14 deg, so we turn 14 deg less than 90 to point closer to it
const float TURN_AIM_DEG = 14.0f;
// if its still not in view, look at these headings, positive = away from the turn direction
// the small sweep keeps the markers we already passed out of view, this is not a full spin
const float SWEEP_OFFSETS_DEG[] = {0.0f, 20.0f, -20.0f, -40.0f};
const uint8_t SWEEP_STEPS = 4;
const uint8_t SWEEP_MAX_CYCLES = 2;     // look through all of them this many times, then stop
const unsigned long SWEEP_LOOK_MS = 900;
const unsigned long VISION_SETTLE_MS = 300;   // ignore frames this long after a turn, they were taken while moving
// the encoders remember where the last 2 markers were, a marker this close to one of those spots gets ignored
const float VISITED_RADIUS_FT = 1.0f;

// reading the arrow, the robot stands still at the marker for this
const uint8_t ARROW_CONFIRM_FRAMES = 2; // this many frames agree = turn right away
const uint8_t NO_ARROW_FRAMES = 6;      // this many clean frames with no arrow = end of the path (about 1.5 s)
const unsigned long ARROW_READ_MAX_MS = 3000;
const unsigned long ARROW_SETTLE_MS = 200;
// votes from the drive in are a backup if the arrow doesnt show up while stopped
const float ARROW_VOTE_MAX_FT = 3.5f;   // only count votes this close, far away the arrow is too small
const uint8_t ARROW_MIN_VOTES = 3;      // need this many votes, and twice as many as the other arrow

const float VISION_LATENCY_S = 0.25f;   //this is frame age when it reaches the Arduino, our camera runs at  about 4 fps
const float VISION_BLEND     = 0.4f;    // share of each new fix that moves the goal, so 1 would be to take it fully
const float VISION_CUTOFF_FT = 0.5f;    // closer than this to the stop point: ignore vision, finish on encoders
const float VISION_JUMP_FT   = 1.0f;    // this is a single fix that moves the goal more than this is ignored
const float VISION_JUMP_DEG  = 15.0f;
const uint8_t VISION_JUMP_ACCEPT = 3;   // unless this many in a row agree
const float BEACON_MIN_FT = 0.3f;       // fixes outside this range are thrown away
const float BEACON_MAX_FT = 6.0f;       // the pi already drops markers past 5.5 ft
const unsigned long PI_TIMEOUT_MS = 400;     // no packet for this long would mean that the marker isnt seen
const unsigned long PI_WAIT_MAX_MS = 20000;  // tis start searching even if the pi never shows up
// MAX_RUN_MS in RobotConfig.h is 55 s, too short for 8 markers, so the path uses this one
const unsigned long PATH_TIME_LIMIT_MS = 300000;

// this is the same speed limits as demo 1 but i will raise them when the runs are reliable and like it works with the robot
const float APPROACH_V_MAX = 0.35f;     // in m/s
const float APPROACH_A_MAX = 0.40f;     //in  m/s^2
const float TURN_W_MAX     = 1.5f;      // in rad/s
const float TURN_AW_MAX    = 2.0f;      //in  rad/s^2
const float ALIGN_DONE_DEG = 3.0f;      // this starts driving once the heading error is below this
const float TURN_DEG       = 90.0f;

// here are the arrival checks and theyre loose on purpose so  a timeout moves on instead of faulting
const float ARRIVE_RHO_TOL = 0.01f;     // m
const float ARRIVE_PHI_TOL = 0.035f;    // rad i.e 2 deg
const unsigned long ARRIVE_HOLD_MS    = 120;
const unsigned long ARRIVE_TIMEOUT_MS = 1500;
const unsigned long START_DELAY_MS_D2 = 500;

const uint8_t I2C_ADDR = 8;             // address as alwaysxz
#endif