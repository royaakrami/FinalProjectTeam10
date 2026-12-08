// this is the final demo arduino code, it follows the markers until it gets to the one with no arrow
// WAIT until the pi sends packets, SEARCH turns CCW in 35 deg steps until the first marker is seen,
// ALIGN turns to face it, APPROACH drives in and stops 1.25 ft away, READ_ARROW stands still and reads the arrow,
// TURN_90 turns toward the arrow, SWEEP finds the next marker and then it goes back to ALIGN
// a marker with no arrow is the end of the path, so it goes to DONE and stops
// each vision fix moves the goal a little, and the last 0.5 ft is done on the encoders only
// the control loop is the same as in demo 1 so the code doesnt change for RobotConfig.h and RobotIO.h
// test withut the pi: serial monitor 115200, type  v 20 5 R  (fake marker) or  s  (status)
#include <Wire.h>
#include "RobotConfig.h"
#include "RobotIO.h"
#include "Demo3Config.h"
#include "Demo3Types.h"

const float FT_TO_M = 0.3048f, M_TO_IN = 39.37007874f, DEG2RAD = PI / 180.0f;

// i2c from the pi, filled in the interrupt and used in loop
volatile uint8_t rxBuf[6];
volatile bool rxNew = false;
volatile uint16_t rxBad = 0;
volatile uint8_t txStatus = 0;

// the pi sends an offset byte and then 7 data bytes
void onI2CReceive(int n) {
  if (n < 1) return;               // heres the i2cdetect probe
  Wire.read();                     // and we dont use the offset byte here
  if (n - 1 != 7) { while (Wire.available()) Wire.read(); rxBad++; return; }
  uint8_t b[7];
  for (int i = 0; i < 7; i++) b[i] = Wire.read();
  uint8_t x = 0;
  for (int i = 0; i < 6; i++) x ^= b[i];
  if (x != b[6]) { rxBad++; return; }   // we drop a corrupted packet using this
  for (int i = 0; i < 6; i++) rxBuf[i] = b[i];
  rxNew = true;
}
// the pi reads one byte bavck: bits 0-3 state, bits 4-7 markers reached
void onI2CRequest() { Wire.write((uint8_t)txStatus); }

State state = WAIT;
uint32_t t0 = 0, state_ms = 0, run_ms = 0, lastUs = 0, lastLogMs = 0;
const char *faultReason = "NONE";
bool resultPrinted = false;

Ramp rr = {0, 0}, pr = {0, 0};      // thesee are refs to rho and phi
float rhoGoal = 0, phiGoal = 0;     //and these are the vision goals 
float rhoHold = 0, phiFinal = 0, searchGoal = 0;
bool haveFix = false;
float I_rho = 0, I_phi = 0;

// this is how we manage vision
bool piAlive = false;
uint32_t lastPacketMs = 0;
uint8_t seenStreak = 0, jumpCount = 0;
uint16_t packets = 0, votesL = 0, votesR = 0;   // arrow votes from the drive in, cleared every leg
uint8_t readL = 0, readR = 0, readNone = 0;     // frames while stopped at the marker
int8_t turnDir = 0;
uint8_t markersReached = 0;
uint32_t ignoreVisionUntil = 0;
float visitedX[2] = {0, 0}, visitedY[2] = {0, 0};   // where the last 2 markers are, from the encoders
float legHeading = 0;                               // direction of the path line we just drove

// sweep for the next marker
float sweepCenter = 0;
uint8_t sweepIdx = 0, sweepCycles = 0;

// these are the search / arrival timers
bool looking = false;
uint32_t lookStart = 0;
bool holdActive = false, refDone = false;
uint32_t holdStart = 0, refDoneMs = 0;

// stall detection  like in demo 1 
long activityR = 0, activityL = 0;
uint32_t lastActivityR = 0, lastActivityL = 0;

void stepRamp(Ramp &r, float goal, float vmax, float amax, float dt) {
  float e = goal - r.ref;
  float vstop = sqrtf(2.0f * amax * fabs(e));          // fthis is the fastest speed that can still stop on the goal
  float vdes = clipValue(e >= 0 ? vstop : -vstop, -vmax, vmax);
  r.vel += clipValue(vdes - r.vel, -amax * dt, amax * dt);
  float step = r.vel * dt;
  if ((e > 0 && step >= e) || (e < 0 && step <= e) || (e == 0 && fabs(r.vel) <= amax * dt)) {
    r.ref = goal; r.vel = 0;                           // land on the goal, don't step past it
  } else {
    r.ref += step;
  }
}
bool rampAt(const Ramp &r, float goal, float tol) { return fabs(goal - r.ref) <= tol && r.vel == 0; }

void enterState(State s) {
  state = s; state_ms = millis();
  holdActive = false; refDone = false; looking = false;
}
void fail(const char *why) { faultReason = why; enterState(FAULT); stopMotors(); digitalWrite(enablePin, LOW); }

// true when the robot is at the goal and still or like if the reference has sat there long enough to move on
bool arrived(float rhoG, float phiG, uint32_t now) {
  bool refAt = fabs(rhoG - rr.ref) < 1e-3f && fabs(phiG - pr.ref) < 1e-3f && rr.vel == 0 && pr.vel == 0;
  if (refAt && !refDone) { refDone = true; refDoneMs = now; }
  if (!refAt) refDone = false;
  bool close = fabs(rhoG - pose.rho) <= ARRIVE_RHO_TOL && fabs(phiG - pose.phi) <= ARRIVE_PHI_TOL &&
               fabs(pose.rhod) <= RATE_TOL_RHO * 3 && fabs(pose.phid) <= RATE_TOL_PHI * 3;
  if (refAt && close) {
    if (!holdActive) { holdActive = true; holdStart = now; }
    if (now - holdStart >= ARRIVE_HOLD_MS) return true;
  } else holdActive = false;
  return refDone && (now - refDoneMs >= ARRIVE_TIMEOUT_MS);
}

// true if this spot is a marker we already went to
bool isVisited(float mx, float my) {
  uint8_t n = markersReached < 2 ? markersReached : 2;
  float r = VISITED_RADIUS_FT * FT_TO_M;
  for (uint8_t i = 0; i < n; i++) {
    float dx = mx - visitedX[i], dy = my - visitedY[i];
    if (dx * dx + dy * dy < r * r) return true;
  }
  return false;
}

bool isMoving(State s) {
  return s == SEARCH || s == ALIGN || s == APPROACH || s == READ_ARROW || s == TURN_90 || s == SWEEP;
}

// +1 = left (CCW), -1 = right (CW), 0 = no arrow
// missing an arrow ends the run early, so any rough idea of an arrow counts
int8_t arrowFromAllVotes() {
  uint16_t L = votesL + readL, R = votesR + readR;
  if (L >= ARROW_MIN_VOTES && L >= 2 * R) return +1;
  if (R >= ARROW_MIN_VOTES && R >= 2 * L) return -1;
  return 0;
}

// saves where this marker is and works out the direction of the path line
// the line goes from the last marker to this one, the first leg just uses the way the robot drove in
void rememberMarker() {
  float mx = pose.x + STOP_DIST_FT * FT_TO_M * cos(phiGoal);
  float my = pose.y + STOP_DIST_FT * FT_TO_M * sin(phiGoal);
  legHeading = phiGoal;
  if (markersReached > 0) {
    uint8_t last = (markersReached - 1) % 2;
    float d = atan2(my - visitedY[last], mx - visitedX[last]) - phiGoal;
    legHeading = phiGoal + atan2(sin(d), cos(d));     // keeps it close to phiGoal, phi can go past 360
  }
  visitedX[markersReached % 2] = mx;
  visitedY[markersReached % 2] = my;
  markersReached++;
}

void startTurn(int8_t dir) {
  turnDir = dir;
  // turn from the path line and not from the way the robot is pointing
  // the robot drives in at a small angle because it stops short of each marker
  phiFinal = legHeading + turnDir * (TURN_DEG - TURN_AIM_DEG) * DEG2RAD;
  Serial.print(F("# MARKER ")); Serial.print(markersReached);
  Serial.println(turnDir > 0 ? F(" turn LEFT") : F(" turn RIGHT"));
  enterState(TURN_90);
}

// everything about the last marker gets cleared here so it cant carry over to the next one
void startNextLeg(uint32_t now) {
  haveFix = false; seenStreak = 0; jumpCount = 0;
  votesL = 0; votesR = 0;
  ignoreVisionUntil = now + VISION_SETTLE_MS;
  sweepCenter = phiFinal; searchGoal = phiFinal;
  sweepIdx = 0; sweepCycles = 0;
  enterState(SWEEP);
}

void handlePacket(const VisionPacket &p, uint32_t now) {
  piAlive = true; lastPacketMs = now; packets++;
  bool seen = p.flags & 0x01;
  uint8_t arrow = (p.flags >> 1) & 0x03;
  if (!seen || now < ignoreVisionUntil) { seenStreak = 0; return; }

  //this is the angle and distance from the wheel midpoint and the the camera sits ahead of it
  float a = p.angle_cdeg * 0.01f * DEG2RAD, d = p.dist_mm * 0.001f;
  float c = CAM_FWD_OFFSET_FT * FT_TO_M;
  float fx = c + d * cos(a), fy = d * sin(a);
  float bearing = atan2(fy, fx), range = sqrt(fx * fx + fy * fy);
  if (range < BEACON_MIN_FT * FT_TO_M || range > BEACON_MAX_FT * FT_TO_M) { seenStreak = 0; return; }

  // this is  where the robot was when the frame was taken
  float phiAt = pose.phi - pose.phid * VISION_LATENCY_S;
  float rhoAt = pose.rho - pose.rhod * VISION_LATENCY_S;
  float phiMeas = phiAt + bearing;

  // markers we already passed can still be close by, dont lock onto them again
  if (state != READ_ARROW && isVisited(pose.x + range * cos(phiMeas), pose.y + range * sin(phiMeas))) {
    seenStreak = 0;
    return;
  }
  if (seenStreak < 255) seenStreak++;

  if (state == READ_ARROW) {
    if (arrow == 1) readL++;
    else if (arrow == 2) readR++;
    else readNone++;
    return;
  }
  if (state == TURN_90 || state == DONE || state == FAULT) return;
  if (range < ARROW_VOTE_MAX_FT * FT_TO_M) {
    if (arrow == 1) votesL++;
    else if (arrow == 2) votesR++;
  }
  if (state == APPROACH && (rhoGoal - pose.rho) < VISION_CUTOFF_FT * FT_TO_M) return;

  float rhoMeas = rhoAt + range - STOP_DIST_FT * FT_TO_M;
  if (rhoMeas < pose.rho) rhoMeas = pose.rho;        // alr in the stop distance-> doesnt back up

  if (!haveFix) {
    if (seenStreak >= FOUND_FRAMES) { phiGoal = phiMeas; rhoGoal = rhoMeas; haveFix = true; jumpCount = 0; }
    return;
  }
  bool jump = fabs(phiMeas - phiGoal) > VISION_JUMP_DEG * DEG2RAD ||
              fabs(rhoMeas - rhoGoal) > VISION_JUMP_FT * FT_TO_M;
  if (jump) {
    // a marker farther away than the one were driving to is the wrong one, it cant be skipped to
    if (rhoMeas - rhoGoal > VISION_JUMP_FT * FT_TO_M) { jumpCount = 0; return; }
    if (++jumpCount >= VISION_JUMP_ACCEPT) { phiGoal = phiMeas; rhoGoal = rhoMeas; jumpCount = 0; }
    return;
  }
  jumpCount = 0;
  phiGoal += VISION_BLEND * (phiMeas - phiGoal);
  rhoGoal += VISION_BLEND * (rhoMeas - rhoGoal);
}

// seral test commands
char cmdBuf[40];
uint8_t cmdLen = 0;
void printStatus() {
  Serial.print(F("# STATUS state=")); Serial.print((int)state);
  Serial.print(F(" markers=")); Serial.print(markersReached);
  Serial.print(F(" pi=")); Serial.print(piAlive);
  Serial.print(F(" packets=")); Serial.print(packets);
  Serial.print(F(" bad=")); Serial.print(rxBad);
  Serial.print(F(" fix=")); Serial.print(haveFix);
  Serial.print(F(" rhoGoal_in=")); Serial.print(rhoGoal * M_TO_IN, 2);
  Serial.print(F(" phiGoal_deg=")); Serial.print(phiGoal / DEG2RAD, 2);
  Serial.print(F(" votesL=")); Serial.print(votesL);
  Serial.print(F(" votesR=")); Serial.println(votesR);
}
void readSerial(uint32_t now) {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch != '\n' && ch != '\r') { if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = ch; continue; }
    if (cmdLen == 0) continue;
    cmdBuf[cmdLen] = 0; cmdLen = 0;
    char *tok = strtok(cmdBuf, " ");
    if (!tok) continue;
    if (tok[0] == 's') { printStatus(); continue; }
    if (tok[0] == 'v') {
      char *sa = strtok(NULL, " "), *sd = strtok(NULL, " "), *sr = strtok(NULL, " ");
      if (!sa || !sd) { Serial.println(F("# use: v <angle_deg> <dist_ft> [L|R]")); continue; }
      VisionPacket p;
      p.seq = 0;
      p.flags = 0x01;
      if (sr && (sr[0] == 'L' || sr[0] == 'l')) p.flags |= (1 << 1);
      if (sr && (sr[0] == 'R' || sr[0] == 'r')) p.flags |= (2 << 1);
      p.angle_cdeg = (int16_t)(atof(sa) * 100.0f);
      p.dist_mm = (uint16_t)(atof(sd) * 304.8f);
      for (uint8_t i = 0; i < FOUND_FRAMES; i++) handlePacket(p, now);  // enough to lock on, then silnce
      Serial.println(F("# injected vision fix"));
    }
  }
}

void setup() {
  initRobot();
  Serial.begin(115200);
  printConfig();
  pinMode(LED_PIN, OUTPUT);
  Wire.begin(I2C_ADDR);
  Wire.onReceive(onI2CReceive);
  Wire.onRequest(onI2CRequest);
  Serial.print(F("# DEMO3 stop_ft=")); Serial.println(STOP_DIST_FT, 2);
  Serial.println(F("# t\tstate\trho_ref\trho\tphi_ref\tphi\trho_goal\tphi_goal\tseen\tVR\tVL"));
  Serial.println(F("# STATES 0=WAIT 1=SEARCH 2=ALIGN 3=APPROACH 4=TURN_90 5=DONE 6=FAULT 7=READ_ARROW 8=SWEEP"));
  if (!configValid()) fail("INVALID_CONFIG");
  t0 = millis(); run_ms = t0; lastLogMs = t0;
  lastActivityR = t0; lastActivityL = t0;
  enterState(state == FAULT ? FAULT : WAIT);
  lastUs = micros();
}

void loop() {
  uint32_t nowUs = micros(), elapsedUs = nowUs - lastUs;
  if (elapsedUs < TS_US) return;
  lastUs = nowUs;
  float dt = elapsedUs * 1e-6f;
  uint32_t now = millis();
  bool moving = isMoving(state);
  if (elapsedUs > 3 * TS_US && moving) fail("CONTROL_TIMING_OVERRUN");
  readPose(dt);

  // heres the new packet from the pi
  if (rxNew) {
    VisionPacket p;
    noInterrupts();
    p.seq = rxBuf[0]; p.flags = rxBuf[1];
    p.angle_cdeg = (int16_t)((uint16_t)rxBuf[2] | ((uint16_t)rxBuf[3] << 8));
    p.dist_mm = (uint16_t)rxBuf[4] | ((uint16_t)rxBuf[5] << 8);
    rxNew = false;
    interrupts();
    handlePacket(p, now);
  }
  if (piAlive && now - lastPacketMs > PI_TIMEOUT_MS) seenStreak = 0;   // Pi went quiet
  digitalWrite(LED_PIN, seenStreak > 0 ? HIGH : LOW);
  readSerial(now);

  if (moving && now - run_ms >= PATH_TIME_LIMIT_MS) fail("RUN_TIME_LIMIT");
  uint32_t inState = now - state_ms;
  float vmaxR = APPROACH_V_MAX, amaxR = APPROACH_A_MAX;

  switch (state) {
    case WAIT:
      // and this keep the references on the robot so nothing jumps when we start
      rr.ref = pose.rho; rr.vel = 0; pr.ref = pose.phi; pr.vel = 0;
      if (inState >= START_DELAY_MS_D2 && (piAlive || inState >= PI_WAIT_MAX_MS)) {
        run_ms = now;
        rhoHold = pose.rho;
        if (haveFix) enterState(ALIGN);
        else { searchGoal = pose.phi + SEARCH_DIR * SEARCH_STEP_DEG * DEG2RAD; enterState(SEARCH); }
      }
      break;

    case SEARCH:
      if (haveFix) { rhoHold = rr.ref; enterState(ALIGN); break; }
      if (inState >= FIRST_SEARCH_MAX_MS) { fail("FIRST_MARKER_NOT_FOUND"); break; }
      stepRamp(pr, searchGoal, TURN_W_MAX, TURN_AW_MAX, dt);
      stepRamp(rr, rhoHold, vmaxR, amaxR, dt);
      if (rampAt(pr, searchGoal, 1e-4f)) {
        if (!looking) { looking = true; lookStart = now; }
        else if (now - lookStart >= SEARCH_LOOK_MS) {
          searchGoal += SEARCH_DIR * SEARCH_STEP_DEG * DEG2RAD;
          looking = false;
        }
      }
      break;

    case ALIGN:
      stepRamp(pr, phiGoal, TURN_W_MAX, TURN_AW_MAX, dt);
      stepRamp(rr, rhoHold, vmaxR, amaxR, dt);
      if ((fabs(phiGoal - pr.ref) < 0.5f * DEG2RAD && fabs(phiGoal - pose.phi) < ALIGN_DONE_DEG * DEG2RAD) ||
          inState > 4000) {
        I_rho = 0;
        enterState(APPROACH);
      }
      break;

    case APPROACH:
      stepRamp(pr, phiGoal, TURN_W_MAX, TURN_AW_MAX, dt);
      stepRamp(rr, rhoGoal, vmaxR, amaxR, dt);
      if (arrived(rhoGoal, phiGoal, now)) {
        rememberMarker();
        rhoHold = rhoGoal;
        readL = 0; readR = 0; readNone = 0;
        ignoreVisionUntil = now + ARROW_SETTLE_MS;
        enterState(READ_ARROW);
      }
      break;

    case READ_ARROW: {
      // hold still and read the arrow on this marker
      stepRamp(pr, phiGoal, TURN_W_MAX, TURN_AW_MAX, dt);
      stepRamp(rr, rhoHold, vmaxR, amaxR, dt);
      if (readL >= ARROW_CONFIRM_FRAMES && readL > readR) { startTurn(+1); break; }
      if (readR >= ARROW_CONFIRM_FRAMES && readR > readL) { startTurn(-1); break; }
      if (readNone >= NO_ARROW_FRAMES || inState >= ARROW_READ_MAX_MS) {
        int8_t dir = arrowFromAllVotes();
        if (dir != 0) startTurn(dir);
        else { turnDir = 0; enterState(DONE); }     // no arrow = end of the path
      }
      break;
    }

    case TURN_90:
      stepRamp(pr, phiFinal, TURN_W_MAX, TURN_AW_MAX, dt);
      stepRamp(rr, rhoHold, vmaxR, amaxR, dt);
      if (arrived(rhoHold, phiFinal, now)) startNextLeg(now);
      break;

    case SWEEP:
      if (haveFix) { rhoHold = rr.ref; enterState(ALIGN); break; }
      stepRamp(pr, searchGoal, TURN_W_MAX, TURN_AW_MAX, dt);
      stepRamp(rr, rhoHold, vmaxR, amaxR, dt);
      if (rampAt(pr, searchGoal, 1e-4f)) {
        if (!looking) { looking = true; lookStart = now; }
        else if (now - lookStart >= SWEEP_LOOK_MS) {
          looking = false;
          if (++sweepIdx >= SWEEP_STEPS) {
            sweepIdx = 0;
            if (++sweepCycles >= SWEEP_MAX_CYCLES) { fail("NEXT_MARKER_NOT_FOUND"); break; }
          }
          // positive offsets go away from the turn direction
          searchGoal = sweepCenter - turnDir * SWEEP_OFFSETS_DEG[sweepIdx] * DEG2RAD;
        }
      }
      break;

    case DONE: case FAULT: break;
  }

  // this si the control, same cascade as like demo 1
  moving = isMoving(state);
  float vr = 0, vl = 0;
  if (moving) {
    float er = rr.ref - pose.rho, ep = pr.ref - pose.phi;
    float rd0 = rr.vel + KP_RHO * er + KI_RHO * I_rho;
    float pd0 = pr.vel + KP_PHI * ep + KI_PHI * I_phi;
    float rd = clipValue(rd0, -RHO_DOT_CMD_MAX, RHO_DOT_CMD_MAX);
    float pd = clipValue(pd0, -PHI_DOT_CMD_MAX, PHI_DOT_CMD_MAX);
    float vb = rd / K_RHO + KPV_RHO * (rd - pose.rhod);   // this is the sum of motor voltages
    float dv = pd / K_PHI + KPV_PHI * (pd - pose.phid);   // this is right minus left
    vr = (vb + dv) * 0.5f; vl = (vb - dv) * 0.5f;
    float largest = fmax(fabs(vr), fabs(vl));
    bool sat = largest > BATTERY_V;
    if (sat) { vr *= BATTERY_V / largest; vl *= BATTERY_V / largest; }
    if ((!sat && rd == rd0) || er * I_rho < 0) I_rho = clipValue(I_rho + er * dt, -I_RHO_MAX, I_RHO_MAX);
    if ((!sat && pd == pd0) || ep * I_phi < 0) I_phi = clipValue(I_phi + ep * dt, -I_PHI_MAX, I_PHI_MAX);

    if (pose.cR != activityR) { activityR = pose.cR; lastActivityR = now; }
    if (pose.cL != activityL) { activityL = pose.cL; lastActivityL = now; }
    if (fabs(vr) < STALL_VOLTAGE) lastActivityR = now;
    if (fabs(vl) < STALL_VOLTAGE) lastActivityL = now;
    if (now - lastActivityR > STALL_MS) fail("RIGHT_NO_ENCODER_PROGRESS");
    else if (now - lastActivityL > STALL_MS) fail("LEFT_NO_ENCODER_PROGRESS");
  } else { lastActivityR = now; lastActivityL = now; }
  if (state == FAULT || !moving) { vr = 0; vl = 0; }
  vr = setMotor(RIGHT_IDX, vr);
  vl = setMotor(LEFT_IDX, vl);

  txStatus = (uint8_t)((uint8_t)state | ((markersReached > 15 ? 15 : markersReached) << 4));

  // and this is the log
  if (now - lastLogMs >= 40 && state != DONE && state != FAULT) {
    lastLogMs = now;
    Serial.print((now - t0) * 0.001f, 3); Serial.print('\t');
    Serial.print((int)state); Serial.print('\t');
    Serial.print(rr.ref, 3); Serial.print('\t'); Serial.print(pose.rho, 3); Serial.print('\t');
    Serial.print(pr.ref, 3); Serial.print('\t'); Serial.print(pose.phi, 3); Serial.print('\t');
    Serial.print(rhoGoal, 3); Serial.print('\t'); Serial.print(phiGoal, 3); Serial.print('\t');
    Serial.print(seenStreak > 0); Serial.print('\t');
    Serial.print(vr, 2); Serial.print('\t'); Serial.println(vl, 2);
  }
  if ((state == DONE || state == FAULT) && !resultPrinted) {
    resultPrinted = true;
    Serial.print(state == DONE ? F("# RESULT SUCCESS") : F("# RESULT FAULT reason="));
    if (state == FAULT) Serial.print(faultReason);
    Serial.print(F(" run_s=")); Serial.print((now - run_ms) * 0.001f, 2);
    Serial.print(F(" rho_in=")); Serial.print(pose.rho * M_TO_IN, 2);
    Serial.print(F(" heading_deg=")); Serial.print(pose.phi / DEG2RAD, 2);
    Serial.print(F(" markers=")); Serial.print(markersReached);
    Serial.print(F(" packets=")); Serial.print(packets);
    Serial.print(F(" bad=")); Serial.println(rxBad);
  }
}
