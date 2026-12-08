// these are the defaults but we edit from time to time 
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H
#include <Arduino.h>
const int RIGHT_IDX=1, LEFT_IDX=0; // this is motor 0 = LEFT 
const int MOTOR_SIGN[2]={-1,1};
const int ENC_SIGN[2]={-1,1};
const int enablePin=4;
const int directionPin[2]={7,8};
const int pwmPin[2]={9,10};
const int encoderA1=3, encoderB1=6;
const int encoderA2=2, encoderB2=5;
const float WHEEL_R=0.074895f;
const float WHEEL_D=0.3683f;
// we have the wheel radius trim where it's the fractional left/minus/right radius difference
// then the robot curves right on a striaght run which makes htis positive
// then the robot curves left and we make this negative
// and based on a straight run of the length of s it will end y to the side in the same units
// then we have wheel_r_trim_new = wheel_r_trim_old + 2wheel_dy/s^2 where y>0 means that its hte right end
const float WHEEL_R_TRIM=-0.0196f;
const float COUNTS_PER_REV=3200.0f;
const float BATTERY_V=7.8f;
const float K_RHO=0.0566f;
const float K_PHI=0.307f;
const float V_MAX=0.35f;
const float A_MAX=0.4f;
const float W_MAX=1.5f;
const float AW_MAX=2.0f;
const float RHO_DOT_CMD_MAX=0.5f;
const float PHI_DOT_CMD_MAX=2.5f;
const float I_RHO_MAX=0.05f;
const float I_PHI_MAX=0.1f;
const float RHO_TOL=0.002f;
const float PHI_TOL=0.0036f;
const float RATE_TOL_RHO=0.01f;
const float RATE_TOL_PHI=0.03f;
const float STALL_VOLTAGE=1.5f;
const float KPV_RHO=48.6f;
const float KPV_PHI=8.96f;
const float KP_RHO=6.0f;
const float KP_PHI = 6.0f;
const float KI_RHO=3.0f;
const float KI_PHI=3.0f;
const unsigned long TS_US=10000UL;
const unsigned long SETTLE_MS=250UL;
const unsigned long VERIFY_STOP_MS=350UL;
const unsigned long TIMEOUT_MS=5000UL;
const unsigned long START_DELAY_MS=1000UL;
const unsigned long PAUSE_MS=300UL;
const unsigned long MAX_RUN_MS=55000UL;
const unsigned long STALL_MS=2000UL;
const bool MODEL_IDENTIFIED=false;
#endif
