#ifndef DEMO2_TYPES_H
#define DEMO2_TYPES_H
#include <Arduino.h>
// the types are in a header so arduino sees them before it makes the function prototypes

enum State { WAIT, SEARCH, ALIGN, APPROACH, FINAL_TURN, DONE, FAULT };

// the reference chases a goal that can change while moving and this is done with the same speed and accel limits
struct Ramp { float ref, vel; };

// this was an implementation to fix the pi vision and i talk about it in  I2C_PROTOCOL.md
struct VisionPacket {
  uint8_t seq;
  uint8_t flags;        // bit0 means that the markers seen and bits1-2 means the arrow where 0 is none, 1 is left, 2 is right)
  int16_t angle_cdeg;   // this si the bearing to marker center wehre we have 0.01 deg and left is positive
  uint16_t dist_mm;     // this is the camera to marker center in mm
};
#endif
