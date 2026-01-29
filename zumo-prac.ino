#include "zumo_state.h"

// setup a set of states here for the zumo to follow

/* -------- SET MOTOR VALUES---------- */

// These define statements allow us to set some useful values for later
// This type of construction is often used to make a system clearer to
// understand

// This is the maximum speed the motors will be allowed to turn.
// (400 lets the motors go at top speed; decrease to impose a speed limit)

#define SPEED_MAX 150
#define SPEED_HALT 0

/* -----------STATE ENCODING---------- */

// These defines define the state encoding - a mapping from a name to a numerical code
// Add new state definitions by copying the lines here and incrementing the number by one.
// Note: make sure each encoding is unique

enum class STATE {
  FORWARD,
  LEFT,
  RIGHT,
  HALT,
  FOLLOW_LINE,
  SHARP_RIGHT,
  SHARP_LEFT,
  AVOID_WALL,
  AVOID_WALL2,
  BACKWARD,
  FOLLOW_LINE_OFFSET
};

void printRobotState(STATE s) {
  switch (s) {
    case STATE::FORWARD:
      Serial0.print("ROBOT: FORWARD");
      break;
    case STATE::LEFT:
      Serial0.print("ROBOT: LEFT");
      break;
    case STATE::RIGHT:
      Serial0.print("ROBOT: RIGHT");
      break;
    case STATE::HALT:
      Serial0.print("ROBOT: HALT");
      break;
    case STATE::FOLLOW_LINE:
      Serial0.print("ROBOT: FOLLOW_LINE");
      break;
    case STATE::SHARP_RIGHT:
      Serial0.print("ROBOT: SHARP_RIGHT");
      break;
    case STATE::SHARP_LEFT:
      Serial0.print("ROBOT: SHARP_LEFT");
      break;
    case STATE::AVOID_WALL:
      Serial0.print("ROBOT: AVOID_WALL");
      break;
    case STATE::AVOID_WALL2:
      Serial0.print("ROBOT: AVOID_WALL2");
      break;
    case STATE::BACKWARD:
      Serial0.print("ROBOT: BACKWARD");
      break;
    case STATE::FOLLOW_LINE_OFFSET:
      Serial0.print("ROBOT: FOLLOW_LINE_OFFSET");
      break;
  }
}

enum class TRACK_POS {
  END,
  LAST_BEND,
  AWAIT_LOCK_LAST_BEND,
  BLIND_GAP,
  CLR,
  BRIDGE,
  AVOID_WALL1,
  AVOID_WALL2,
  TRANSITION_TO_AVOID_WALL,
  RETURN_TO_CROSS,
  CROSS,
  SLIDE1,
  SLIDE2,
  START,
  CROSS_TO_LINE,
};;;;;



/* ---------END STATE ENCODING---------- */



// Create a variable to hold a state.  This should be set to the default state.
STATE state = STATE::FOLLOW_LINE;


TRACK_POS track_pos = TRACK_POS::START;

/* -----------STATE IMPLEMENTATION---------- */

// Each state should be implemented by a function.
// Each function should also report its state to the wireless serial

// Serial  - usb connected serial interface
// Serial0 - wireless connected serial interface

// Each state implements a set of actions.  In this case, we can set the motor
// speeds.

void forward()
{
  motors.setSpeeds(SPEED_MAX, SPEED_MAX);
}

void backward()
{
  motors.setSpeeds(-SPEED_MAX, -SPEED_MAX);
}

void turnLeft()
{
  motors.setSpeeds(SPEED_HALT, SPEED_MAX);
}

void turnRight()
{
  motors.setSpeeds(SPEED_MAX, SPEED_HALT);
}

void sharpLeft()
{
  motors.setSpeeds(-SPEED_MAX, SPEED_MAX);
}

void sharpRight()
{
  motors.setSpeeds(SPEED_MAX, -SPEED_MAX);
}

void halt()
{
  motors.setSpeeds(SPEED_HALT, SPEED_HALT);
}

bool isOnLine() {
  unsigned int sensorReadings[6] = {0};
  reflectanceSensors.readCalibrated(sensorReadings);
  int nOnLine = 0;
  for (int i = 0; i < 6; i++) {
    Serial0.print("Sensor: ");
    Serial0.print(i);
    Serial0.print(" val: ");
    Serial0.println(sensorReadings[i]);
    if (i >= 1 && i <= 4 && sensorReadings[i] > 300) {
      nOnLine++;
    }
  }
  return nOnLine >= 1;
}

bool isOnCross() {
  unsigned int sensorReadings[6] = {0};
  reflectanceSensors.readCalibrated(sensorReadings);
  int nOnLine = 0;
  for (int i = 0; i < 6; i++) {
    Serial0.print("Sensor: ");
    Serial0.print(i);
    Serial0.print(" val: ");
    Serial0.println(sensorReadings[i]);
    if ( sensorReadings[i] > 300) {
      nOnLine++;
    }
  }
  return nOnLine >= 3;
}

void avoidWall() {
  unsigned int sensorReadings[6] = {0};
  uint32_t thresh = 200;
  reflectanceSensors.readCalibrated(sensorReadings);
  uint32_t left_speed = 100, right_speed = 100;
  uint8_t f = 0;
  if (sensorReadings[0] > thresh) {
    right_speed = -200;
  }
  if (sensorReadings[5] > thresh) {
    left_speed = -200;
  }
  motors.setSpeeds(left_speed, right_speed);
}

void avoidWall2() {
  unsigned int sensorReadings[6] = {0};
  uint32_t thresh = 200;
  reflectanceSensors.readCalibrated(sensorReadings);
  uint32_t left_speed = 100, right_speed = 100;
  uint8_t f = 0;
  if (sensorReadings[5] > thresh) {
    left_speed = -200;
  }
  motors.setSpeeds(left_speed, right_speed);
}

bool detectEdgeWalls() {
  unsigned int sensorReadings[6] = {0};
  uint32_t thresh = 200;
  reflectanceSensors.readCalibrated(sensorReadings);
  for (int i = 0; i < 6; i++) {
    Serial0.print("Sensor: ");
    Serial0.print(i);
    Serial0.print(" val: ");
    Serial0.println(sensorReadings[i]);
  }
  return (sensorReadings[0] > thresh) || (sensorReadings[5] > thresh);
}

bool notDetectEdgeWalls() {
  unsigned int sensorReadings[6] = {0};
  uint32_t thresh = 200;
  reflectanceSensors.readCalibrated(sensorReadings);
  for (int i = 0; i < 6; i++) {
    Serial0.print("Sensor: ");
    Serial0.print(i);
    Serial0.print(" val: ");
    Serial0.println(sensorReadings[i]);
  }
  return (sensorReadings[0] < thresh) || (sensorReadings[5] < thresh);
}

void followLine() {
  int position = reflectanceSensors.readLine(sensors);
  if (position > 4000) {
    sharpRight();
  } else if (position > 2500) {
    turnRight();
  } else if (position > 1000) {
    turnLeft();
  } else {
    sharpLeft();
  }
}

void followLineOffset() {
  int position = reflectanceSensors.readLine(sensors);
  if (position > 1000) {
    turnRight();
  } else {
    turnLeft();
  }
}

/* -------END STATE IMPLEMENTATION---------- */

/* -----------STATE CHOICE---------- */

void selectState()
{
  printRobotState(state);
  Serial0.print(" | ");
  switch (track_pos) {
    case TRACK_POS::END:
      Serial0.print("TRACK_POS: END");
      break;
    case TRACK_POS::LAST_BEND:
      Serial0.print("TRACK_POS: LAST_BEND");
      break;
    case TRACK_POS::AWAIT_LOCK_LAST_BEND:
      Serial0.print("TRACK_POS: AWAIT_LOCK_LAST_BEND");
      break;
    case TRACK_POS::BLIND_GAP:
      Serial0.print("TRACK_POS: BLIND_GAP");
      break;
    case TRACK_POS::CLR:
      Serial0.print("TRACK_POS: CLR");
      break;
    case TRACK_POS::BRIDGE:
      Serial0.print("TRACK_POS: BRIDGE");
      break;
    case TRACK_POS::AVOID_WALL1:
      Serial0.print("TRACK_POS: AVOID_WALL1");
      break;
    case TRACK_POS::AVOID_WALL2:
      Serial0.print("TRACK_POS: AVOID_WALL2");
      break;
    case TRACK_POS::TRANSITION_TO_AVOID_WALL:
      Serial0.print("TRACK_POS: TRANSITION_TO_AVOID_WALL");
      break;
    case TRACK_POS::RETURN_TO_CROSS:
      Serial0.print("TRACK_POS: RETURN_TO_CROSS");
      break;
    case TRACK_POS::CROSS:
      Serial0.print("TRACK_POS: CROSS");
      break;
    case TRACK_POS::SLIDE1:
      Serial0.print("TRACK_POS: SLIDE1");
      break;
    case TRACK_POS::SLIDE2:
      Serial0.print("TRACK_POS: SLIDE2");
      break;
    case TRACK_POS::CROSS_TO_LINE:
      Serial0.print("TRACK_POS: CROSS_TO_LINE");
      break;
    case TRACK_POS::START:
      Serial0.print("TRACK_POS: START");
      break;
  }
  Serial0.println();


  static int strikes = 3;
  position = reflectanceSensors.readLine(sensors);
  switch (track_pos) {
    case TRACK_POS::END:
      state = STATE::HALT;
      break;
    case TRACK_POS::BLIND_GAP:
      state = STATE::FORWARD;
      if (isOnLine()) {
        track_pos = TRACK_POS::AWAIT_LOCK_LAST_BEND;
      }
      break;
    case TRACK_POS::AWAIT_LOCK_LAST_BEND:
      state = STATE::SHARP_RIGHT;
      delay(100);
      if (isOnLine()) {
        track_pos = TRACK_POS::LAST_BEND;
      }
      break;
    case TRACK_POS::LAST_BEND:
      state = STATE::FOLLOW_LINE;
      if (!isOnLine()) {
        strikes--;
      } else {
        strikes = 3;
      }
      if (strikes == 0) {
        track_pos = TRACK_POS::END;
        strikes = 3;
      }
      break;
    case TRACK_POS::CLR: // Credit position
      state = STATE::FOLLOW_LINE;
      if (!isOnLine()) {
        strikes--;
      } else {
        strikes = 6;
      }
      if (strikes == 0) {
        track_pos = TRACK_POS::BLIND_GAP;
        strikes = 3;
      }
      break;
    case TRACK_POS::AVOID_WALL1:
      state = STATE::AVOID_WALL;
      if (isOnLine()) {
        strikes--;
      } else {
        strikes = 3;
      }
      if (strikes == 0) {
        track_pos = TRACK_POS::BRIDGE;
        strikes = 3;
      }
      break;
    case TRACK_POS::AVOID_WALL2:
      state = STATE::AVOID_WALL2;
      if (isOnLine()) {
        strikes--;
      } else {
        strikes = 3;
      }
      if (strikes == 0) {
        strikes = 3;
        track_pos = TRACK_POS::CLR;
      }
      break;
    case TRACK_POS::BRIDGE:
      state = STATE::FOLLOW_LINE;
      if (!isOnLine()) {
        strikes--;
      } else {
        strikes = 3;
      }
      if (strikes == 0) {
        track_pos = TRACK_POS::AVOID_WALL2;
        strikes = 3;
      }
      break;
    case TRACK_POS::START:
      state = STATE::FOLLOW_LINE_OFFSET;
      if (isOnCross()) {
        track_pos = TRACK_POS::CROSS;
        delay(500);
      }
      break;

    case TRACK_POS::CROSS:
      static bool cross_flag = false;
      state = STATE::SHARP_RIGHT;
      if (cross_flag) {
        delay(500);
        track_pos = TRACK_POS::SLIDE1;
      }
      cross_flag = true;
      break;
    case TRACK_POS::SLIDE1:
      state = STATE::FORWARD;
      if (detectEdgeWalls()){
        strikes--;
      } else {
        strikes = 3;
      }
      if (strikes == 0) {
        strikes = 3;
        track_pos = TRACK_POS::SLIDE2;
      }
      break;
    case TRACK_POS::SLIDE2:
      state = STATE::FORWARD;
      if (notDetectEdgeWalls()) {
        track_pos = TRACK_POS::RETURN_TO_CROSS;
      }
      break;
    case TRACK_POS::RETURN_TO_CROSS:
      static bool rtc_flag = false;

      state = STATE::BACKWARD;
      /*if (isOnLine()) {
        strikes--;
      } else {
        strikes = 3;
      }
      if (strikes == 0) {*/
      if (rtc_flag) {
        delay(500);
        track_pos = TRACK_POS::CROSS_TO_LINE;
        //strikes = 3;
      }
      rtc_flag = true;
      break;
    case TRACK_POS::CROSS_TO_LINE:
      state = STATE::SHARP_LEFT;
      static bool ctl_flag = false;
      /*if (isOnLine()) {
      strikes--;
      } else {
        strikes = 3;
      }
      if (strikes == 0) {
        strikes = 3; */
        if (ctl_flag) {
          delay(500);
        track_pos = TRACK_POS::TRANSITION_TO_AVOID_WALL;
      }
      ctl_flag = true;
      break;
    case TRACK_POS::TRANSITION_TO_AVOID_WALL:
      state = STATE::FOLLOW_LINE;
      if (!isOnLine()) {
        strikes--; 
      } else {
        strikes = 3;
      }
      if (strikes == 0) {
        strikes = 3;
        track_pos = TRACK_POS::AVOID_WALL1;
      }
      break;
  }

  switch (state)
  {
    case STATE::FORWARD:
      forward();
      break;

    case STATE::LEFT:
      turnLeft();
      break;

    case STATE::RIGHT:
      turnRight();
      break;

    case STATE::SHARP_LEFT:
      sharpLeft();
      break;


    case STATE::SHARP_RIGHT:
      sharpRight();
      break;

    case STATE::HALT:
      halt();
      exit(0);
      break;

    case STATE::FOLLOW_LINE:
      followLine();
      break;

    case STATE::AVOID_WALL:
      avoidWall();
      break;
    case STATE::AVOID_WALL2:
      avoidWall2();
      break;

    case STATE::BACKWARD:
      backward();
      break;
    case STATE::FOLLOW_LINE_OFFSET:
      followLineOffset();
      break;

    default:
      halt();
  }
}

/* -----------END STATE CHOICE---------- */

#include "zumo_driver.h"
