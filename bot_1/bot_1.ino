/*
  SelfParkBot v1.3.0 — ESP32 (30-pin DevKit) + L298N + 2WD kit + SG90 + HC-SR04
  Libraries : ESP32Servo (Library Manager). Board: "ESP32 Dev Module". Baud: 115200.
  Core      : works with Arduino-ESP32 2.0.x and 3.x.
  Track     : 71 x 96 cm board, bays 23 cm wide x 30 cm deep, lane ~41 cm.
  Robot     : 27 cm long x 15 cm wide.
  Strategy  : drive along the row of bays holding a fixed distance (smooth PD steering),
              find the empty bay (width + depth), back up so the wheel axle is at the
              bay centre, spin 90 deg in the lane, drive straight in, stop at the back wall.
  Serial cmds (idle only): g=start  s=abort  d=print distances (front/left/right)
                           f=10 forward steps  r=spin right 90  l=spin left 90

  v1.3.0: 2 s start delay after BOOT (so your hand isn't seen as a parked car);
          only objects close beside the bot count as the parked row (chairs, people,
          table edges further away are ignored); refuses to start if it sees neither
          an end wall ahead nor anything beside it; sensor-to-axle set to 120 mm.

  v1.2.0: fully self-calibrating step size. During the search the bot compares the
          front-sensor distance to the end wall with the number of steps taken, so
          MM_PER_STEP is only a starting guess. Lining up with the bay also uses the
          front sensor (closed loop) instead of counting steps in reverse.
          Only TURN_90_MS still needs tuning by eye.

  v1.1.0 changes (why it circled / didn't park):
   - Gap check now uses the robot WIDTH (it drives straight into the bay); the old code
     required spin-diameter + clearance (280-360 mm), so a 230 mm bay was always rejected.
   - Steering is now a gentle speed difference during each forward step (PD on distance),
     instead of hard spin pulses (up to ~17 deg each) that over-corrected into circles.
   - Row distance raised to 130 mm: with a 15 cm wide bot the old 80 mm left ~5 mm of
     clearance, so it clipped the parked cars and got knocked off course.
   - An empty bay at the END of the row now works (front wall closes the gap).
   - Final approach uses 10 mm steps and treats "no echo" right at the wall as arrived.
*/
#include <Arduino.h>
#include <ESP32Servo.h>
#include <esp_system.h>

#define FW_NAME    "SelfParkBot"
#define FW_VERSION "1.3.0"

// ======================= USER CONFIGURATION =======================
// In your track picture the bot drives right -> left with the bays BELOW it,
// which is the bot's LEFT side. If your bays are on the bot's right, set true.
constexpr bool PARK_ON_RIGHT = false;
constexpr bool DEBUG_LOG     = false;    // verbose [DEBUG] / [STATE] output

// ---- Pins ----
constexpr uint8_t PIN_ENA = 25, PIN_IN1 = 26, PIN_IN2 = 27;   // LEFT motor
constexpr uint8_t PIN_ENB = 13, PIN_IN3 = 32, PIN_IN4 = 33;   // RIGHT motor
constexpr uint8_t PIN_SERVO  = 18;
constexpr uint8_t PIN_TRIG   = 19;
constexpr uint8_t PIN_ECHO   = 34;       // input-only pin, use 5V->3.3V divider
constexpr uint8_t PIN_BUTTON = 0;
constexpr uint8_t PIN_LED    = 2;

// ---- Motor tuning ----
constexpr bool LEFT_INVERT  = false;     // flip if a side drives backwards
constexpr bool RIGHT_INVERT = false;
constexpr int  LEFT_SCALE_PCT  = 100;    // trim so the bot drives straight ('f' test)
constexpr int  RIGHT_SCALE_PCT = 100;
constexpr int  CRUISE_PWM    = 170;
constexpr int  TURN_PWM      = 190;
constexpr int  PARK_PWM      = 150;
constexpr int  MOTOR_MIN_PWM = 110;      // below this the motors just whine

// ---- Servo ----
constexpr int SERVO_FRONT_DEG = 90;
constexpr int SERVO_RIGHT_DEG = 5;       // check with 'd': hold your hand on the right side
constexpr int SERVO_LEFT_DEG  = 175;     //   - if "right" reacts to the left side, swap these
constexpr uint32_t SERVO_SETTLE_MS = 300;

// ---- Chassis geometry (mm) - MEASURE THESE ----
constexpr int ROBOT_LENGTH_MM         = 270;  // front to back
constexpr int ROBOT_WIDTH_MM          = 150;  // outside of wheel to outside of wheel
constexpr int ROBOT_SPIN_DIAMETER_MM  = 310;  // circle swept when spinning in place
constexpr int SENSOR_AHEAD_OF_AXLE_MM = 120;  // servo shaft to centre of the DRIVEN wheels, measured
                                              //  along the bot. Too small = turns too early (short of bay)
constexpr int ALIGN_OFFSET_MM         = 0;    // fine-tune: + = turn further ahead, - = turn earlier

// ---- Track (mm) ----
constexpr int BAY_WIDTH_MM  = 230;
constexpr int BAY_DEPTH_MM  = 300;
constexpr int LANE_WIDTH_MM = 410;            // 710 board - 300 bay depth

// ---- Search behaviour ----
constexpr int ROW_DIST_TARGET_MM = 130;  // sensor-to-parked-cars distance to hold
constexpr int ROW_DEADBAND_MM    = 15;
constexpr int MIN_BAY_DEPTH_MM   = 200;  // a reading this far past the row = empty bay
constexpr int MIN_GAP_MM         = 130;  // MEASURED width needed (sonar cone makes gaps
                                         //  read narrower than real; see "Gap" log line)
constexpr int GAP_MAX_MM         = 500;  // stop measuring an open space after this width
constexpr int MAX_SEARCH_STEPS   = 70;   // ~1 m of travel at 14 mm/step
constexpr int ROW_SEEN_MAX_MM    = 250;  // only objects closer than this count as the parked row
constexpr uint32_t START_DELAY_MS = 2000; // wait after BOOT so your hand is out of the way
constexpr int MAX_NO_ROW_STEPS   = 12;   // steps allowed before a parked car must be seen
constexpr int CONFIRM_COUNT      = 2;    // consecutive readings to accept a change
constexpr int FRONT_CHECK_EVERY  = 3;    // look ahead every N steps
constexpr int FRONT_STOP_MM      = 130;

// ---- Steering (PD on side distance, applied as a speed difference) ----
constexpr float STEER_KP      = 0.4f;    // PWM per mm of distance error
constexpr float STEER_KD      = 0.8f;    // PWM per mm of change since last step
constexpr int   STEER_MAX_PWM = 25;      // max speed difference between wheels
constexpr int   STEER_ERR_CLAMP_MM = 60; // ignore wilder readings (curved toy-car sides)

// ---- Time-based dead reckoning - CALIBRATE (use 'f' and 'r'/'l' commands) ----
constexpr uint32_t STEP_DRIVE_MS = 150;
constexpr float    MM_PER_STEP   = 14.0f;   // starting guess only - measured automatically each run
constexpr uint32_t TURN_90_MS    = 420;     // spin time for exactly 90 degrees
constexpr uint32_t SETTLE_MS     = 150;     // pause after each move before sensing

// ---- Auto-calibration / closed-loop alignment (front sensor vs end wall) ----
constexpr int FRONT_VALID_MAX_MM   = 1500;  // front readings above this are not trusted
constexpr int AUTO_CAL_MIN_MM      = 60;    // need this much travel before trusting the estimate
constexpr float STEP_MM_MIN = 5.0f, STEP_MM_MAX = 40.0f;  // sanity range for the estimate
constexpr int ALIGN_MAX_MOVES      = 30;    // give up refining after this many nudges

// ---- Final approach ----
constexpr uint32_t PARK_STEP_MS     = 150;
constexpr float    PARK_MM_PER_STEP = 10.0f;
constexpr int PARK_STOP_MM           = 45;  // sensor-to-back-wall at the final stop
constexpr int PARK_FALLBACK_DEPTH_MM = 330; // drive this far if there is no back wall

constexpr uint32_t RUN_TIMEOUT_MS = 120000;

// ---- Ultrasonic ----
constexpr uint32_t ECHO_TIMEOUT_US = 24000; // ~4 m
constexpr int SENSOR_MIN_MM = 20, SENSOR_MAX_MM = 3500, NO_ECHO_MM = 9999;

// ======================= DERIVED / CHECKS =======================
constexpr int SERVO_SIDE_DEG = PARK_ON_RIGHT ? SERVO_RIGHT_DEG : SERVO_LEFT_DEG;
constexpr int SIDE_SIGN      = PARK_ON_RIGHT ? 1 : -1;
constexpr int FREE_ABOVE_MM  = ROW_DIST_TARGET_MM + MIN_BAY_DEPTH_MM;
constexpr int PARK_MAX_STEPS = (int)(PARK_FALLBACK_DEPTH_MM / PARK_MM_PER_STEP);
constexpr int SPIN_RADIUS_MM = ROBOT_SPIN_DIAMETER_MM / 2;
constexpr int PARK_TAIL_OUT_MM = PARK_STOP_MM + ROBOT_LENGTH_MM - BAY_DEPTH_MM; // + = sticks out

static_assert(ROW_SEEN_MAX_MM > ROW_DIST_TARGET_MM + 40 && ROW_SEEN_MAX_MM < FREE_ABOVE_MM, "ROW_SEEN_MAX_MM out of range");
static_assert(GAP_MAX_MM >= MIN_GAP_MM, "GAP_MAX_MM must be >= MIN_GAP_MM");
static_assert(ROW_DIST_TARGET_MM - ROBOT_WIDTH_MM / 2 >= 30, "ROW_DIST_TARGET_MM too small: bot will scrape the row");
static_assert(ROW_DIST_TARGET_MM + SPIN_RADIUS_MM + 20 <= LANE_WIDTH_MM, "Lane too narrow to spin at this row distance");
static_assert(FRONT_STOP_MM > FRONT_CHECK_EVERY * MM_PER_STEP + 40, "FRONT_STOP_MM too small for blind travel");
static_assert(PARK_STOP_MM >= SENSOR_MIN_MM + 20, "PARK_STOP_MM too close to sensor minimum");
static_assert(CRUISE_PWM - STEER_MAX_PWM >= MOTOR_MIN_PWM, "Steering would drop a wheel below MOTOR_MIN_PWM");

// PWM channels (explicit, to stay clear of ESP32Servo which uses timer 0)
constexpr uint8_t  PWM_CH_L = 4, PWM_CH_R = 5;
constexpr uint32_t PWM_FREQ_HZ = 2000;
constexpr uint8_t  PWM_BITS = 8;

// ======================= LOGGING =======================
#define LOG(tag, ...) do { Serial.print(tag); Serial.print(' '); Serial.printf(__VA_ARGS__); Serial.println(); } while (0)
#define LOGD(...)     do { if (DEBUG_LOG) LOG("[DEBUG]", __VA_ARGS__); } while (0)

// ======================= STATE =======================
enum State : uint8_t {
  ST_IDLE, ST_AIM_FRONT, ST_READ_FRONT, ST_AIM_SIDE, ST_READ_SIDE, ST_STEP,
  ST_BACK, ST_TURN, ST_AIM_PARK, ST_PARK, ST_DONE, ST_FAIL, ST_COUNT
};
const char* const STATE_NAME[ST_COUNT] = {
  "IDLE", "AIM_FRONT", "READ_FRONT", "AIM_SIDE", "READ_SIDE", "STEP",
  "BACK", "TURN", "AIM_PARK", "PARK", "DONE", "FAIL"
};

Servo servo;
State state = ST_IDLE;
int  servoDeg = -1;
bool startRequested = false;
uint32_t runStartMs = 0, holdUntilMs = 0, motorStopAtMs = 0;
bool motorTimed = false;

// search bookkeeping
int   posSteps, noRowSteps, rowStreak, freeStreak, blockedStreak;
int   firstFreePos, firstBlockedPos, backSteps, parkSteps;
bool  rowSeen, inGap;
float gapStartEdge, gapEndEdge;
int   steerCorr;          // PWM difference to apply on the next forward step
int   prevSideMm;         // last valid wall-follow reading (for the D term), -1 = none
int   lastParkMm;         // last valid front reading during the final approach
float mmPerStep;          // live step size (auto-measured)
int   frontStartMm;       // front distance at step 0, -1 = unusable
int   targetFrontMm;      // front distance at which the axle is on the gap centre
int   alignMoves;
bool  alignByFront;

inline bool reached(uint32_t t) { return (int32_t)(millis() - t) >= 0; }  // millis()-wrap safe

// ======================= MOTORS =======================
void pwmInit() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(PIN_ENA, PWM_FREQ_HZ, PWM_BITS, PWM_CH_L);
  ledcAttachChannel(PIN_ENB, PWM_FREQ_HZ, PWM_BITS, PWM_CH_R);
#else
  ledcSetup(PWM_CH_L, PWM_FREQ_HZ, PWM_BITS); ledcAttachPin(PIN_ENA, PWM_CH_L);
  ledcSetup(PWM_CH_R, PWM_FREQ_HZ, PWM_BITS); ledcAttachPin(PIN_ENB, PWM_CH_R);
#endif
}

void pwmWrite(bool left, uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(left ? PIN_ENA : PIN_ENB, duty);
#else
  ledcWrite(left ? PWM_CH_L : PWM_CH_R, duty);
#endif
}

void driveMotor(bool left, int speed) {           // speed: -255..255
  speed = constrain(speed, -255, 255);
  if (left ? LEFT_INVERT : RIGHT_INVERT) speed = -speed;
  const uint8_t pinA = left ? PIN_IN1 : PIN_IN3;
  const uint8_t pinB = left ? PIN_IN2 : PIN_IN4;
  int mag = abs(speed);
  if (mag == 0) {
    digitalWrite(pinA, LOW); digitalWrite(pinB, LOW); pwmWrite(left, 0);
    return;
  }
  mag = mag * (left ? LEFT_SCALE_PCT : RIGHT_SCALE_PCT) / 100;
  mag = constrain(mag, MOTOR_MIN_PWM, 255);       // beat motor dead-band
  digitalWrite(pinA, speed > 0 ? HIGH : LOW);
  digitalWrite(pinB, speed < 0 ? HIGH : LOW);
  pwmWrite(left, (uint8_t)mag);
}

void setDrive(int l, int r) { driveMotor(true, l); driveMotor(false, r); }
void stopMotors() { setDrive(0, 0); motorTimed = false; }

// Non-blocking timed move; the state machine waits via holdUntilMs.
void moveFor(int l, int r, uint32_t ms) {
  setDrive(l, r);
  motorStopAtMs = millis() + ms;
  motorTimed = true;
  holdUntilMs = millis() + ms + SETTLE_MS;
}
void serviceMotor() {
  if (motorTimed && reached(motorStopAtMs)) { setDrive(0, 0); motorTimed = false; }
}

// ======================= SERVO + SONAR =======================
void aimServo(int deg) {
  if (deg == servoDeg) return;
  servo.write(deg);
  servoDeg = deg;
  holdUntilMs = millis() + SERVO_SETTLE_MS;
}

int readOnceMm() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return NO_ECHO_MM;
  int mm = (int)(us * 0.1715f);                   // 343 m/s, round trip
  if (mm > SENSOR_MAX_MM) return NO_ECHO_MM;
  if (mm < SENSOR_MIN_MM) mm = SENSOR_MIN_MM;
  return mm;
}

int readDistanceMm() {                            // median of 3 rejects single-ping glitches
  int a[3];
  for (int i = 0; i < 3; i++) { a[i] = readOnceMm(); if (i < 2) delay(30); }
  if (a[0] > a[1]) { int t = a[0]; a[0] = a[1]; a[1] = t; }
  if (a[1] > a[2]) { int t = a[1]; a[1] = a[2]; a[2] = t; }
  if (a[0] > a[1]) { int t = a[0]; a[0] = a[1]; a[1] = t; }
  return a[1];
}

// ======================= STATE HELPERS =======================
void enterState(State s) {
  const bool major = (s == ST_IDLE || s == ST_BACK || s == ST_TURN || s == ST_PARK ||
                      s == ST_DONE || s == ST_FAIL);
  if (major || DEBUG_LOG) LOG("[STATE]", "%s -> %s", STATE_NAME[state], STATE_NAME[s]);
  state = s;
}

bool isRunning() { return state != ST_IDLE && state != ST_DONE && state != ST_FAIL; }

void failStop(const char* reason) {
  stopMotors();
  LOG("[ERROR]", "STOPPED: %s", reason);
  enterState(ST_FAIL);
}

void resetRun() {
  posSteps = 0; noRowSteps = 0; rowStreak = 0; freeStreak = 0; blockedStreak = 0;
  firstFreePos = 0; firstBlockedPos = 0; backSteps = 0; parkSteps = 0;
  rowSeen = false; inGap = false; gapStartEdge = 0; gapEndEdge = 0;
  steerCorr = 0; prevSideMm = -1; lastParkMm = NO_ECHO_MM;
  mmPerStep = MM_PER_STEP; frontStartMm = -1; targetFrontMm = 0; alignMoves = 0; alignByFront = false;
}

void beginRun() {
  resetRun();
  runStartMs = millis();
  LOG("[INFO]", "Run start. Side=%s, gap>=%d mm (measured), empty-bay reading>=%d mm",
      PARK_ON_RIGHT ? "RIGHT" : "LEFT", MIN_GAP_MM, FREE_ABOVE_MM);
  enterState(ST_AIM_FRONT);
  holdUntilMs = millis() + START_DELAY_MS;         // hands off!
  LOG("[INFO]", "Starting in %lu ms...", (unsigned long)START_DELAY_MS);
}

void finishPark(const char* why) {
  stopMotors();
  LOG("[INFO]", "PARKED (%s) after %d park steps", why, parkSteps);
  enterState(ST_DONE);
}

// Work out how far to move so the wheel axle sits on the gap centre, then go.
void startAlign() {
  const float centre = (gapStartEdge + gapEndEdge) * 0.5f;
  const float mm = (posSteps - centre) * mmPerStep - SENSOR_AHEAD_OF_AXLE_MM - ALIGN_OFFSET_MM;
  backSteps = (int)lroundf(mm / mmPerStep);     // + = reverse, - = forward (dead-reckoning fallback)
  alignMoves = 0;
  alignByFront = (frontStartMm > 0);
  if (alignByFront) {
    // sensor position (from start) where the axle sits on the gap centre
    targetFrontMm = frontStartMm - (int)lroundf(centre * mmPerStep + SENSOR_AHEAD_OF_AXLE_MM + ALIGN_OFFSET_MM);
    LOG("[INFO]", "Aligning axle to gap centre using front sensor: target front=%d mm (step %.1f mm)",
        targetFrontMm, (double)mmPerStep);
  } else {
    LOG("[INFO]", "Aligning axle to gap centre by counting: %d step(s) %s", abs(backSteps), backSteps >= 0 ? "back" : "forward");
  }
  aimServo(SERVO_FRONT_DEG);
  enterState(ST_BACK);
}

// ======================= GAP LOGIC =======================
// Returns true when a suitable gap has been fully measured. May call failStop().
bool analyzeSide(int mm) {
  const bool blocked = (mm < FREE_ABOVE_MM);      // parked car, or bay too shallow
  LOG("[INFO]", "pos=%d side=%s mm  %s%s", posSteps, mm == NO_ECHO_MM ? "---" : String(mm).c_str(),
      blocked ? "BLOCKED" : "free", inGap ? " (in gap)" : "");

  if (!rowSeen) {                                  // must see a parked car before any gap counts
    if (blocked && mm <= ROW_SEEN_MAX_MM) { if (++rowStreak >= CONFIRM_COUNT) { rowSeen = true; LOG("[INFO]", "Row detected"); } }
    else {
      rowStreak = 0;
      if (++noRowSteps > MAX_NO_ROW_STEPS) { failStop("no parked car seen at the side (check PARK_ON_RIGHT / servo side angle)"); }
    }
    return false;
  }

  if (!inGap) {
    if (!blocked) {
      if (freeStreak == 0) firstFreePos = posSteps;
      if (++freeStreak >= CONFIRM_COUNT) { inGap = true; blockedStreak = 0; LOG("[INFO]", "Gap started at step %d", firstFreePos); }
    } else freeStreak = 0;
    return false;
  }

  if (blocked) {                                   // possible end of gap
    if (blockedStreak == 0) firstBlockedPos = posSteps;
    if (++blockedStreak >= CONFIRM_COUNT) {
      const int widthMm = (int)((firstBlockedPos - firstFreePos) * mmPerStep);
      if (widthMm >= MIN_GAP_MM) {
        gapStartEdge = firstFreePos - 0.5f;
        gapEndEdge   = firstBlockedPos - 0.5f;
        LOG("[INFO]", "Gap OK: measured ~%d mm (need %d)", widthMm, MIN_GAP_MM);
        return true;
      }
      LOG("[WARN]", "Gap too narrow: measured ~%d mm (need %d) - continuing", widthMm, MIN_GAP_MM);
      inGap = false; freeStreak = 0; blockedStreak = 0;
    }
  } else {
    blockedStreak = 0;                             // single glitch healed
    if ((int)((posSteps + 1 - firstFreePos) * mmPerStep) >= GAP_MAX_MM) {   // open-ended space
      gapStartEdge = firstFreePos - 0.5f;
      gapEndEdge   = posSteps + 0.5f;
      LOG("[INFO]", "Open space >= %d mm, parking in measured part", GAP_MAX_MM);
      return true;
    }
  }
  return false;
}

// Compute a gentle wheel-speed difference for the NEXT forward step.
// Only follows the row while beside a parked car; drives straight across gaps.
void updateSteer(int mm) {
  const bool valid = rowSeen && !inGap && freeStreak == 0 && mm < FREE_ABOVE_MM && mm != NO_ECHO_MM;
  if (!valid) { steerCorr = 0; prevSideMm = -1; return; }

  int err = constrain(mm - ROW_DIST_TARGET_MM, -STEER_ERR_CLAMP_MM, STEER_ERR_CLAMP_MM); // + = too far
  if (abs(err) <= ROW_DEADBAND_MM) err = 0;
  int dErr = (prevSideMm < 0) ? 0 : constrain(mm - prevSideMm, -STEER_ERR_CLAMP_MM, STEER_ERR_CLAMP_MM);
  prevSideMm = mm;

  // + corr = turn toward the row (too far, or drifting away)
  steerCorr = constrain((int)lroundf(STEER_KP * err + STEER_KD * dErr), -STEER_MAX_PWM, STEER_MAX_PWM);
  LOGD("steer err=%d d=%d corr=%d", err, dErr, steerCorr);
}

// Measure the real step size from how much closer the end wall got.
void autoCalibrate(int f) {
  if (f == NO_ECHO_MM || f > FRONT_VALID_MAX_MM) return;
  if (posSteps == 0) {
    frontStartMm = f;
    LOG("[INFO]", "Auto-cal: start distance to end wall %d mm", f);
    return;
  }
  if (frontStartMm < 0) return;
  const int travelled = frontStartMm - f;
  if (travelled < AUTO_CAL_MIN_MM) return;
  const float est = (float)travelled / posSteps;
  if (est < STEP_MM_MIN || est > STEP_MM_MAX) {
    LOG("[WARN]", "Auto-cal: odd estimate %.1f mm/step ignored", (double)est);
    return;
  }
  mmPerStep = est;
  LOG("[INFO]", "Auto-cal: %.1f mm per step (%d mm over %d steps)", (double)est, travelled, posSteps);
}

// ======================= STATE MACHINE =======================
void runState() {
  switch (state) {
    case ST_IDLE:
      if (startRequested) { startRequested = false; beginRun(); }
      break;

    case ST_AIM_FRONT:  aimServo(SERVO_FRONT_DEG); enterState(ST_READ_FRONT); break;

    case ST_READ_FRONT: {
      const int f = readDistanceMm();
      LOGD("front=%d mm", f);
      autoCalibrate(f);
      if (f < FRONT_STOP_MM) {
        // Empty bay at the very end of the row: the end wall closes the gap.
        if (inGap) {
          const int widthMm = (int)((posSteps + 1 - firstFreePos) * mmPerStep);
          if (widthMm >= MIN_GAP_MM) {
            gapStartEdge = firstFreePos - 0.5f;
            gapEndEdge   = posSteps + 0.5f;
            LOG("[INFO]", "End of track reached inside gap: measured ~%d mm, parking", widthMm);
            startAlign();
            break;
          }
        }
        failStop("path blocked ahead; no suitable gap found");
        break;
      }
      enterState(ST_AIM_SIDE);
      break;
    }

    case ST_AIM_SIDE:   aimServo(SERVO_SIDE_DEG); enterState(ST_READ_SIDE); break;

    case ST_READ_SIDE: {
      const int s = readDistanceMm();
      if (posSteps == 0 && frontStartMm < 0 && s >= FREE_ABOVE_MM) {
        failStop("nothing to see: no end wall ahead and nothing beside me - put me on the track");
        break;
      }
      const bool found = analyzeSide(s);
      if (state == ST_FAIL) break;
      if (found) { startAlign(); break; }
      updateSteer(s);
      enterState(ST_STEP);
      break;
    }

    case ST_STEP: {
      if (posSteps >= MAX_SEARCH_STEPS) { failStop("search distance limit reached; no gap"); break; }
      const int c = SIDE_SIGN * steerCorr;            // + = turn right
      moveFor(CRUISE_PWM + c, CRUISE_PWM - c, STEP_DRIVE_MS);
      posSteps++;
      enterState((posSteps % FRONT_CHECK_EVERY == 0) ? ST_AIM_FRONT : ST_READ_SIDE);
      break;
    }

    case ST_BACK:
      if (alignByFront) {
        const int f = readDistanceMm();
        if (f == NO_ECHO_MM || f > FRONT_VALID_MAX_MM) {
          LOG("[WARN]", "Front reading lost while aligning - finishing by step count (%d)", backSteps);
          alignByFront = false;
          break;
        }
        const int err = targetFrontMm - f;            // + = need to go back
        const int tolStep = (int)lroundf(mmPerStep * 0.6f);
        const int tol = tolStep > 6 ? tolStep : 6;
        backSteps = (int)lroundf(err / mmPerStep);    // keep fallback up to date
        LOGD("align front=%d target=%d err=%d", f, targetFrontMm, err);
        if (abs(err) <= tol) { LOG("[INFO]", "Aligned: front=%d mm (target %d)", f, targetFrontMm); enterState(ST_TURN); break; }
        if (++alignMoves > ALIGN_MAX_MOVES) { LOG("[WARN]", "Alignment not converging - turning now"); enterState(ST_TURN); break; }
        if (err > 0) moveFor(-CRUISE_PWM, -CRUISE_PWM, STEP_DRIVE_MS);
        else         moveFor( CRUISE_PWM,  CRUISE_PWM, STEP_DRIVE_MS);
        break;
      }
      if (backSteps > 0)      { moveFor(-CRUISE_PWM, -CRUISE_PWM, STEP_DRIVE_MS); backSteps--; }
      else if (backSteps < 0) { moveFor( CRUISE_PWM,  CRUISE_PWM, STEP_DRIVE_MS); backSteps++; }
      else enterState(ST_TURN);
      break;

    case ST_TURN:
      moveFor(SIDE_SIGN * TURN_PWM, -SIDE_SIGN * TURN_PWM, TURN_90_MS);
      enterState(ST_AIM_PARK);
      break;

    case ST_AIM_PARK:
      aimServo(SERVO_FRONT_DEG);
      parkSteps = 0;
      lastParkMm = NO_ECHO_MM;
      enterState(ST_PARK);
      break;

    case ST_PARK: {
      const int f = readDistanceMm();
      LOG("[INFO]", "park step=%d front=%s mm", parkSteps, f == NO_ECHO_MM ? "---" : String(f).c_str());
      if (parkSteps == 0 && f < BAY_DEPTH_MM / 2) { failStop("bay obstructed after turning"); break; }
      if (f <= PARK_STOP_MM)           { finishPark("back wall reached"); break; }
      // Very close to a wall the HC-SR04 can lose the echo: treat that as arrived.
      if (f == NO_ECHO_MM && lastParkMm < PARK_STOP_MM + 60) { finishPark("echo lost at back wall"); break; }
      if (f != NO_ECHO_MM) lastParkMm = f;
      if (parkSteps >= PARK_MAX_STEPS) { LOG("[WARN]", "No back wall seen - using fallback depth"); finishPark("fallback depth"); break; }
      moveFor(PARK_PWM, PARK_PWM, PARK_STEP_MS);
      parkSteps++;
      break;
    }

    case ST_DONE:
    case ST_FAIL:
    default:
      break;
  }
}

// ======================= INPUT =======================
bool buttonPressed() {                             // debounced falling edge
  static bool last = HIGH;
  static uint32_t lastChange = 0;
  const bool now = digitalRead(PIN_BUTTON);
  if (now != last && (millis() - lastChange) > 40) {
    lastChange = millis(); last = now;
    if (now == LOW) return true;
  }
  return false;
}

void onButton() {
  switch (state) {
    case ST_IDLE: startRequested = true; break;
    case ST_DONE:
    case ST_FAIL: enterState(ST_IDLE); break;
    default:      failStop("aborted by user"); break;
  }
}

void calForward() {
  LOG("[INFO]", "CAL: 10 forward steps - measure distance, MM_PER_STEP = distance/10. Bot should go straight.");
  for (int i = 0; i < 10; i++) { setDrive(CRUISE_PWM, CRUISE_PWM); delay(STEP_DRIVE_MS); stopMotors(); delay(SETTLE_MS); }
}
void calSpin(int dir) {
  LOG("[INFO]", "CAL: spin %s for TURN_90_MS=%lu - adjust until exactly 90 deg", dir > 0 ? "RIGHT" : "LEFT", (unsigned long)TURN_90_MS);
  setDrive(dir * TURN_PWM, -dir * TURN_PWM); delay(TURN_90_MS); stopMotors();
}
void calDistances() {
  aimServo(SERVO_FRONT_DEG); delay(SERVO_SETTLE_MS + 100); const int f = readDistanceMm();
  aimServo(SERVO_LEFT_DEG);  delay(SERVO_SETTLE_MS + 200); const int l = readDistanceMm();
  aimServo(SERVO_RIGHT_DEG); delay(SERVO_SETTLE_MS + 200); const int r = readDistanceMm();
  LOG("[INFO]", "front=%d  left=%d  right=%d mm (9999 = no echo). Parking side = %s",
      f, l, r, PARK_ON_RIGHT ? "RIGHT" : "LEFT");
  aimServo(SERVO_FRONT_DEG);
}

void handleSerial() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r' || c == ' ') continue;
    if (c == 's') { if (isRunning()) failStop("aborted by user (serial)"); continue; }
    if (c == 'g') { if (state == ST_IDLE) startRequested = true; else if (!isRunning()) enterState(ST_IDLE); continue; }
    if (state != ST_IDLE) { LOG("[WARN]", "Command '%c' ignored: not idle", c); continue; }
    switch (c) {
      case 'f': calForward();   break;
      case 'r': calSpin(+1);    break;
      case 'l': calSpin(-1);    break;
      case 'd': calDistances(); break;
      default:  LOG("[WARN]", "Unknown command '%c' (g s d f r l)", c); break;
    }
  }
}

void updateLed() {
  const uint32_t t = millis();
  bool on;
  switch (state) {
    case ST_IDLE: on = ((t / 500) % 2) == 0; break;   // slow blink = ready
    case ST_DONE: on = ((t / 250) % 2) == 0; break;   // medium blink = parked
    case ST_FAIL: on = ((t / 60)  % 2) == 0; break;   // fast blink = error
    default:      on = true;                 break;   // solid = running
  }
  digitalWrite(PIN_LED, on);
}

// ======================= SETUP / LOOP =======================
void setup() {
  // Outputs to a safe state before anything else
  const uint8_t outs[] = { PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4, PIN_TRIG, PIN_LED };
  for (uint8_t p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  Serial.begin(115200);
  delay(300);
  LOG("[BOOT]", "%s v%s | 115200 baud | side=%s | servo+HC-SR04+L298N", FW_NAME, FW_VERSION, PARK_ON_RIGHT ? "RIGHT" : "LEFT");
  const esp_reset_reason_t rr = esp_reset_reason();
  LOG("[BOOT]", "Reset reason code: %d", (int)rr);
  if (rr == ESP_RST_BROWNOUT) LOG("[WARN]", "BROWNOUT reset - power supply too weak (motors/servo)!");
  LOG("[BOOT]", "Bay %dx%d mm | gap>=%d mm measured | empty-bay reading>=%d mm | step %.1f mm | turn90 %lu ms",
      BAY_WIDTH_MM, BAY_DEPTH_MM, MIN_GAP_MM, FREE_ABOVE_MM, (double)MM_PER_STEP, (unsigned long)TURN_90_MS);
  LOG("[BOOT]", "Step size is auto-measured each run from the front sensor (start value above is a guess)");
  if (PARK_TAIL_OUT_MM > 0)
    LOG("[WARN]", "Bay is short for this bot: tail will stick out ~%d mm at the final stop", PARK_TAIL_OUT_MM);

  pwmInit();
  stopMotors();
  LOG("[INIT]", "Motor PWM OK");

  ESP32PWM::allocateTimer(0);                      // keep servo on timer 0, motors on timer 2
  servo.setPeriodHertz(50);
  servo.attach(PIN_SERVO, 500, 2400);
  if (!servo.attached()) { LOG("[ERROR]", "Servo attach FAILED"); }
  else {
    LOG("[INIT]", "Servo OK");
    aimServo(SERVO_FRONT_DEG);
    delay(SERVO_SETTLE_MS + 200);
  }

  // Sensor self-test
  const int f = readDistanceMm();
  aimServo(SERVO_SIDE_DEG); delay(SERVO_SETTLE_MS + 100);
  const int s = readDistanceMm();
  aimServo(SERVO_FRONT_DEG); delay(SERVO_SETTLE_MS + 100);
  LOG("[INIT]", "Sonar self-test: front=%d mm side=%d mm (9999 = no echo)", f, s);
  if (f == NO_ECHO_MM && s == NO_ECHO_MM)
    LOG("[WARN]", "No echo in either direction: check TRIG/ECHO wiring, 5V supply, divider (or nothing within range)");

  holdUntilMs = millis();
  enterState(ST_IDLE);
  LOG("[INFO]", "Ready. Press BOOT button or send 'g' to start. 'd','f','r','l' = calibration.");
}

void loop() {
  delay(1);                                        // yield to FreeRTOS, 1 ms tick
  serviceMotor();
  handleSerial();
  if (buttonPressed()) onButton();
  updateLed();

  if (!isRunning()) holdUntilMs = millis();        // avoid stale-timestamp issues on long idle
  if (isRunning() && (millis() - runStartMs) > RUN_TIMEOUT_MS) failStop("run timeout");
  if (!reached(holdUntilMs)) return;               // waiting for a move / servo to finish
  runState();
}
