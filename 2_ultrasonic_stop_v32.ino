#include <LiquidCrystal.h>
#include <EEPROM.h>

const int rs = 8, en = 9, d4 = 4, d5 = 5, d6 = 6, d7 = 7;
LiquidCrystal lcd(rs, en, d4, d5, d6, d7);
// NOTE: don't use pin 10 for anything - it controls the LCD backlight on the keypad shield.

// ---- Motor driver (wired to the shield's A1-A4 header) ----
// Left motor (Motor A)
const int IN1 = A1;
const int IN2 = A2;
// Right motor (Motor B)
const int IN3 = A3;
const int IN4 = A4;

// ---- Line sensors ----
const int LEFT_SENSOR  = 12;
const int RIGHT_SENSOR = 11;

// ---- Wheel encoders (D2 and D3 are the Uno's interrupt pins) ----
const int LEFT_ENCODER  = 3;
const int RIGHT_ENCODER = 2;
const int CAL_DISTANCE_CM = 100;             // how far you push the car during calibration
// Built-in calibration (used unless a newer one is saved by the calibration mode).
// Measured: left encoder = 197 pulses over 100 cm. Only the left encoder is used for distance.
// To fine-tune after a run:  new value = old value * (shown cm) / (real cm)
const float DEFAULT_LEFT_TICKS_PER_CM  = 1.97;
const float DEFAULT_RIGHT_TICKS_PER_CM = 1.97;   // not used for distance
const unsigned long ENC_DEBOUNCE_US = 1000;  // ignore pulses closer together than this (noise)

// ---- Debug display ----
// false: during a run the screen shows live time + distance, and
//        "Obstacle ahead" while it's stopped for something in front.
// true:  also shows the decision log, raw sensor readings on the start screen,
//        and the log after a run (for tuning / finding bugs).
const bool DEBUG = false;

const int COUNTDOWN_SECONDS = 3;
const int DRIVE_SECONDS = 60;

// ---- Ultrasonic sensor (HC-SR04): stop for anything in front ----
// Set TRIG and ECHO to the SAME pin if the two are joined (single-pin mode),
// or to two different pins if they're wired separately.
const int ULTRA_TRIG_PIN = 2;
const int ULTRA_ECHO_PIN = 2;
const int OBSTACLE_STOP_CM = 15;              // stop if something is closer than this
const unsigned long OBSTACLE_CLEAR_MS = 500;  // way must be clear this long before it drives on
const unsigned long ULTRA_INTERVAL_MS = 65;   // time between measurements (sensor needs 60+)

// ================= TUNING =================
// Speeds go from 0 (stopped) to 255 (full speed).
// If a wheel just hums and doesn't turn, that speed is too low - raise it.

// Straight driving. Set these separately to fix drifting:
//   drifts to the RIGHT -> lower LEFT_FORWARD_SPEED (or raise right)
//   drifts to the LEFT  -> lower RIGHT_FORWARD_SPEED (or raise left)
const int LEFT_FORWARD_SPEED  = 80;
const int RIGHT_FORWARD_SPEED = 110;

// Finish line: when both sensors go black the car drives straight and times it.
// Still both black after FINISH_MS -> finish, stop. Comes off sooner -> it was a corner.
// Must be SHORTER than the time the car takes to cross the finish band.
//   stops at corners by mistake                    -> raise it
//   turns / spins at the finish instead of stopping -> lower it
const unsigned long FINISH_MS = 100;
// Same idea during a full turn: both sensors on black this long mid-spin = finish area.
//   stops at a corner by mistake -> raise it (5000 switches it off)
const unsigned long SPIN_FINISH_MS = 300;

// Jitter corrections (no braking): while a sensor is on the line, the wheels run at
// these speeds. The inside wheel goes slightly BACKWARD and the outside wheel is no
// faster than normal driving, so the car pivots toward the line instead of rolling
// across it. At a corner that keeps the sensor on the line long enough to be noticed.
//   too slow / jerky on straights -> STEER_INNER_SPEED toward 0 (-40, -20)
//   still rolls over corners      -> STEER_INNER_SPEED more negative (-80) or STEER_OUTER lower
const int STEER_INNER_SPEED = -60;
const int STEER_OUTER_SPEED = 100;

// ---- Jitter corrections vs full turns ----
// JITTER: the car has corrected within the last CRUISE_MS, so a touch is just a wiggle:
//   gentle steer (STEER_ speeds above).
// FULL TURN: the car brakes, then spins toward a side until the OTHER sensor finds the line.
//   Happens when:
//   - a touch comes after CRUISE_MS of straight driving (crossed a corner line)
//   - a sensor stays on the line longer than CORNER_MS (corner while jittering)
//   - both sensors go black right after a touch (corner toward the side that touched)
//   - both sensors were black and one comes off first (the line goes the other way)
const unsigned long CRUISE_MS        = 250;  // straight this long -> next touch is a full turn
const unsigned long CORNER_MS        = 80;   // sensor stuck on line this long -> full turn
                                             //   full turns on plain straights -> raise it
                                             //   misses corners after a wiggle -> lower it
const unsigned long CORNER_MEMORY_MS = 400;  // both black within this long of a touch -> a corner goes that way
const unsigned long SETTLE_MS        = 400;  // after a full turn, no full turn the OTHER way for
                                             // this long (stops ping-pong). Same way is allowed.

// Spin speeds. Both POSITIVE numbers. Keep them equal so it rotates on the spot.
const int TURN_OUTER_SPEED = 150;  // outside wheel, forward
const int TURN_INNER_SPEED = 150;  // inside wheel, backward
const unsigned long SPIN_KICK_MS   = 60;   // full power at the start of a spin to get the wheels moving
const unsigned long ENTRY_BRAKE_MS = 80;   // brake before a full turn from straight driving
const unsigned long BRAKE_MS       = 30;   // brake before other spins
const unsigned long END_BRAKE_MS   = 40;   // brake after a spin so it doesn't over-rotate
const unsigned long MIN_TURN_MS    = 15;   // short spins: minimum spin time
const unsigned long FULL_MIN_MS    = 40;   // full turns: ignore the other sensor for this long at the start
const unsigned long MAX_TURN_MS    = 3000; // give up spinning after this long
// ==========================================

// Both sensors are the same type now:
//   white = HIGH, black = LOW
bool leftOnBlack()  { return digitalRead(LEFT_SENSOR)  == LOW; }
bool rightOnBlack() { return digitalRead(RIGHT_SENSOR) == LOW; }

// ---- Software speed control ----
// A1-A4 can't do hardware PWM, so we switch the motors on and off quickly ourselves.
// Speed: -255 (full backward) .. 0 (stop) .. 255 (full forward)
const unsigned long PWM_PERIOD_US = 5000;  // 200 times per second
int leftSpeed  = 0;
int rightSpeed = 0;

void applyMotor(int pinA, int pinB, int speed, unsigned long phase) {
  unsigned long onTime = (unsigned long)abs(speed) * PWM_PERIOD_US / 255;
  if (speed == 0 || phase >= onTime) {
    digitalWrite(pinA, LOW);  digitalWrite(pinB, LOW);    // off part of the cycle
  } else if (speed > 0) {
    digitalWrite(pinA, HIGH); digitalWrite(pinB, LOW);    // forward
  } else {
    digitalWrite(pinA, LOW);  digitalWrite(pinB, HIGH);   // backward
  }
}

// Must be called constantly while driving
void updateMotors() {
  unsigned long phase = micros() % PWM_PERIOD_US;
  applyMotor(IN1, IN2, leftSpeed,  phase);
  applyMotor(IN3, IN4, rightSpeed, phase);
}

// ---- Wheel encoders ----
// Each slot in the encoder disc gives one pulse. The encoders can't tell direction,
// so each pulse is counted + or - depending on which way that motor is being driven
// (spins then cancel out instead of adding fake distance).
volatile long leftTicks  = 0;
volatile long rightTicks = 0;
volatile int8_t leftDir  = 1;    // +1 forward, -1 backward (single byte = safe to share with the interrupt)
volatile int8_t rightDir = 1;
volatile unsigned long lastLeftUs  = 0;
volatile unsigned long lastRightUs = 0;
float leftTicksPerCm  = DEFAULT_LEFT_TICKS_PER_CM;   // replaced by a saved calibration if there is one
float rightTicksPerCm = DEFAULT_RIGHT_TICKS_PER_CM;

void leftEncoderISR() {
  unsigned long t = micros();
  if (t - lastLeftUs < ENC_DEBOUNCE_US) return;
  lastLeftUs = t;
  leftTicks += leftDir;
}

void rightEncoderISR() {
  unsigned long t = micros();
  if (t - lastRightUs < ENC_DEBOUNCE_US) return;
  lastRightUs = t;
  rightTicks += rightDir;
}

void resetEncoders() {
  noInterrupts();
  leftTicks = 0;
  rightTicks = 0;
  interrupts();
}

long getLeftTicks()  { noInterrupts(); long v = leftTicks;  interrupts(); return v; }
long getRightTicks() { noInterrupts(); long v = rightTicks; interrupts(); return v; }

bool encodersCalibrated() {
  return leftTicksPerCm > 0;     // only the left encoder is used for distance
}

// Distance the car has moved since resetEncoders(), in cm - LEFT encoder only.
// (Pulses count backward while the left wheel is driven backward, so spins
//  roughly cancel out instead of adding distance.)
float distanceCm() {
  if (leftTicksPerCm <= 0) return 0;
  return getLeftTicks() / leftTicksPerCm;
}

// EEPROM layout: [0..1] marker, [2..5] left ticks/cm, [6..9] right ticks/cm
const int EE_MARKER = 0x4C47;   // changed: ignores the old saved calibration
void loadCalibration() {
  int marker;
  EEPROM.get(0, marker);
  if (marker != EE_MARKER) return;           // never calibrated
  float l, r;
  EEPROM.get(2, l);
  EEPROM.get(6, r);
  if (l > 0 && l < 1000) leftTicksPerCm  = l;   // otherwise keep the built-in value
  if (r > 0 && r < 1000) rightTicksPerCm = r;
}

void saveCalibration() {
  EEPROM.put(0, EE_MARKER);
  EEPROM.put(2, leftTicksPerCm);
  EEPROM.put(6, rightTicksPerCm);
}

void setMotors(int left, int right) {
  leftSpeed  = left;
  rightSpeed = right;
  // Remember which way each wheel is driven, for the encoder count.
  // At 0 keep the last direction (the wheel may still be rolling that way).
  if (left > 0) leftDir = 1;   else if (left < 0) leftDir = -1;
  if (right > 0) rightDir = 1; else if (right < 0) rightDir = -1;
}

void stopMotors() {
  setMotors(0, 0);
  updateMotors();
}

// ---- Line following ----
// Plain ints instead of an enum: the Arduino IDE's auto-generated
// function prototypes can't see an enum type declared mid-sketch.
const int FOLLOW     = 0;
const int TURN_LEFT  = 1;
const int TURN_RIGHT = 2;

int mode = FOLLOW;                 // FOLLOW, or spinning TURN_LEFT / TURN_RIGHT
bool fullTurn = false;             // current spin is a FULL turn (true) or a SHORT spin (false)
bool otherArmed = false;           // full turn: other sensor has been on white, so its next black counts
bool spinBothBlack = false;        // both sensors on black during the current full turn
unsigned long spinBothBlackStart = 0;
unsigned long turnStart = 0;

int steerSide = FOLLOW;            // which side is currently doing a jitter correction
unsigned long steerStart = 0;      // when that correction began
unsigned long lastSteerTime = 0;   // last time the robot was correcting or spinning
unsigned long lastFullTurnEnd = 0; // when the last full turn finished
int lastFullTurnSide = FOLLOW;     // which way it went
int lastTouchSide = FOLLOW;        // which sensor most recently touched the line on its own
unsigned long lastTouchTime = 0;   // when that was
unsigned long bothBlackStart = 0;  // since when
int bothBlackTurnSide = FOLLOW;    // side that touched just before both went black
bool finished = false;             // reached the finish line
unsigned long runTimeMs = 0;       // how long the last run took
float runDistanceCm = 0;           // how far it went

bool sensorOnBlack(int side) {
  return (side == TURN_LEFT) ? leftOnBlack() : rightOnBlack();
}

int otherSide(int side) {
  return (side == TURN_LEFT) ? TURN_RIGHT : TURN_LEFT;
}

// ---- Debug log on LCD line 2 ----
// Each decision adds one letter. '_' marks where the newest letter is.
//   l / r  jitter correction left / right (gentle steer)
//   c      touch after driving straight -> full turn coming
//   e      both sensors were black, one came off -> full turn toward the one still on black
//   < / >  FULL turn left / right
//   +      full turn done (other sensor found the line)
//   T      spin gave up (MAX_TURN_MS)
//   =      both sensors on black, no recent touch -> drive straight (crossing / finish check)
//   F      both sensors on black for FINISH_MS -> finish line, stopped
//   O      stopped for an obstacle (ultrasonic sensor)
int logPos = 0;
char logBuf[17] = "                ";   // copy of the log line, so it can be shown again after the run
void logEvent(char c) {
  if (!DEBUG) return;            // log switched off
  lcd.setCursor(logPos, 1);
  lcd.print(c);
  logBuf[logPos] = c;
  logPos = (logPos + 1) % 16;
  lcd.setCursor(logPos, 1);
  lcd.print('_');
  logBuf[logPos] = '_';
}

void clearLog() {
  logPos = 0;
  for (int i = 0; i < 16; i++) logBuf[i] = ' ';
  logBuf[16] = 0;
}

void startSpin(int dir, bool full, unsigned long brakeMs) {
  if (brakeMs > 0) {
    stopMotors();
    delay(brakeMs);
  }
  mode = dir;
  fullTurn = full;
  turnStart = millis();
  steerSide = FOLLOW;
  // Full turn: if the other sensor is already on black (e.g. both black at a corner),
  // wait for it to leave the line first, so only a NEW detection ends the turn.
  otherArmed = !sensorOnBlack(otherSide(dir));
  spinBothBlack = false;
  logEvent(full ? (dir == TURN_LEFT ? '<' : '>')
                : (dir == TURN_LEFT ? 'L' : 'R'));
}

// Stop briefly when a spin finishes so momentum doesn't swing it past the line
void endSpin(char reason) {
  logEvent(reason);
  if (END_BRAKE_MS > 0) {
    stopMotors();
    delay(END_BRAKE_MS);
  }
  if (fullTurn) {
    lastFullTurnEnd = millis();
    lastFullTurnSide = mode;       // TURN_LEFT / TURN_RIGHT (before mode is reset below)
  }
  mode = FOLLOW;
  steerSide = FOLLOW;
  lastSteerTime = millis();
}

// Just after a full turn, block a full turn the OTHER way (that's the ping-pong).
// A full turn the same way (another corner in the same direction) is allowed.
bool blocked(int side, unsigned long now) {
  return (now - lastFullTurnEnd < SETTLE_MS) && (side != lastFullTurnSide);
}

// A sensor (side = TURN_LEFT or TURN_RIGHT) is on the line, the other isn't
void handleTouch(int side, unsigned long now) {
  if (steerSide != side) {
    // A new touch
    bool fromBothBlack = (steerSide == -1);
    steerSide = side;
    steerStart = now;
    lastTouchSide = side;
    lastTouchTime = now;

    if (fromBothBlack) {
      // Both sensors were on black (shorter than FINISH_MS, so not the finish line)
      // and now only one is -> a corner. Turn toward the side that touched just
      // before the black, or if there wasn't one, toward the sensor still on black.
      int dir = (bothBlackTurnSide != FOLLOW) ? bothBlackTurnSide : side;
      if (!blocked(dir, now)) {
        logEvent('e');
        startSpin(dir, true, BRAKE_MS);
        return;
      }
    }

    bool cruising = (now - lastSteerTime > CRUISE_MS);
    if (cruising && !blocked(side, now)) {
      // Been driving straight and suddenly hit the line -> brake and look again
      logEvent('c');
      stopMotors();
      delay(ENTRY_BRAKE_MS);
      if (leftOnBlack() && rightOnBlack()) {
        // BOTH on black after braking -> a wide line (finish), not a corner.
        // Carry on straight; the finish check in followLine() stops it.
        logEvent('=');
        lastTouchSide = FOLLOW;        // so it isn't treated as a corner
        bothBlackTurnSide = FOLLOW;
        steerSide = -1;
        bothBlackStart = millis();
        lastSteerTime = millis();
        return;
      }
      startSpin(side, true, 0);        // a corner -> FULL turn (already braked)
      return;
    }
    logEvent(side == TURN_LEFT ? 'l' : 'r');   // otherwise just a jitter correction
  }
  lastSteerTime = now;
  lastTouchSide = side;
  lastTouchTime = now;

  if (now - steerStart > CORNER_MS && !blocked(side, now)) {
    startSpin(side, true, BRAKE_MS);                     // stuck on the line -> corner -> FULL turn
  } else if (side == TURN_LEFT) {
    setMotors(STEER_INNER_SPEED, STEER_OUTER_SPEED);     // gentle left
  } else {
    setMotors(STEER_OUTER_SPEED, STEER_INNER_SPEED);     // gentle right
  }
}

// One spin step.
//   SHORT spin: stops when both sensors are back on white.
//   FULL turn:  stops when the OTHER sensor finds the line.
void spinStep(int side, bool turnSensor, bool otherSensor, unsigned long now) {
  unsigned long t = now - turnStart;

  // Short full-power kick first, then the normal spin speed
  int outer = (t < SPIN_KICK_MS) ? 255 : TURN_OUTER_SPEED;
  int inner = (t < SPIN_KICK_MS) ? 255 : TURN_INNER_SPEED;
  if (side == TURN_LEFT) setMotors(-inner, outer);
  else                   setMotors(outer, -inner);

  // Both sensors stuck on black for a while during a full turn -> it's the
  // finish area, not a corner: stop instead of spinning round.
  if (fullTurn && turnSensor && otherSensor) {
    if (!spinBothBlack) { spinBothBlack = true; spinBothBlackStart = now; }
    else if (now - spinBothBlackStart >= SPIN_FINISH_MS) {
      stopMotors();
      logEvent('F');
      finished = true;
      return;
    }
  } else {
    spinBothBlack = false;
  }

  if (t > MAX_TURN_MS) {
    endSpin('T');                                     // safety limit
  } else if (fullTurn) {
    if (!otherSensor) otherArmed = true;
    if (otherArmed && otherSensor && t > FULL_MIN_MS) {
      endSpin('+');                                   // other sensor found the line
    }
  } else {
    if (!turnSensor && !otherSensor && t > MIN_TURN_MS) {
      endSpin('.');                                   // line back in the middle
    }
  }
}

// One steering decision. Called over and over, very quickly.
// Sensors sit either side of the black line.
void followLine() {
  bool L = leftOnBlack();
  bool R = rightOnBlack();
  unsigned long now = millis();

  switch (mode) {
    case FOLLOW:
      if (L && !R) {
        handleTouch(TURN_LEFT, now);
      } else if (R && !L) {
        handleTouch(TURN_RIGHT, now);
      } else if (L && R) {
        // Both sensors on black. Never spin here - drive straight and time it:
        //   still both black after FINISH_MS -> finish line, stop
        //   comes off sooner                 -> corner, turned when it comes off
        if (steerSide != -1) {
          logEvent('=');
          bothBlackStart = now;
          // Remember which way a corner would go: the side that touched just before
          if (lastTouchSide != FOLLOW && now - lastTouchTime < CORNER_MEMORY_MS) {
            bothBlackTurnSide = lastTouchSide;
          } else {
            bothBlackTurnSide = FOLLOW;
          }
        }
        steerSide = -1;
        lastSteerTime = now;

        if (now - bothBlackStart >= FINISH_MS) {
          stopMotors();
          logEvent('F');
          finished = true;
          return;
        }
        setMotors(LEFT_FORWARD_SPEED, RIGHT_FORWARD_SPEED);
      } else {
        // Line between sensors: straight
        steerSide = FOLLOW;
        setMotors(LEFT_FORWARD_SPEED, RIGHT_FORWARD_SPEED);
      }
      break;

    case TURN_LEFT:
      spinStep(TURN_LEFT, L, R, now);
      break;

    case TURN_RIGHT:
      spinStep(TURN_RIGHT, R, L, now);
      break;
  }
}

// Shows a title on line 1 and counts down the seconds on line 2
void showCountdown(const char *title, int seconds) {
  for (int s = seconds; s > 0; s--) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print(title);
    lcd.setCursor(0, 1);
    lcd.print(s);
    delay(1000);
  }
}

// Line 1 while driving: "45s     123cm" (or raw encoder ticks if not calibrated)
void showRunLine(int remaining) {
  char buf[17];
  if (encodersCalibrated()) {
    snprintf(buf, sizeof(buf), "%2ds %7ldcm   ", remaining, (long)distanceCm());
  } else {
    snprintf(buf, sizeof(buf), "%2ds L%-4ld R%-4ld", remaining, getLeftTicks(), getRightTicks());
  }
  lcd.setCursor(0, 0);
  lcd.print(buf);
}

// ---- Ultrasonic sensor ----
// Returns the distance to whatever is in front, in cm, or 0 if nothing is within range.
// Only listens long enough for OBSTACLE_STOP_CM + 30 cm, so it never holds up the steering
// for more than a few milliseconds.
int readUltrasonicCm() {
  unsigned long timeoutUs = (unsigned long)(OBSTACLE_STOP_CM + 30) * 58UL + 500;
  pinMode(ULTRA_TRIG_PIN, OUTPUT);
  digitalWrite(ULTRA_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRA_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRA_TRIG_PIN, LOW);
  if (ULTRA_ECHO_PIN == ULTRA_TRIG_PIN) pinMode(ULTRA_ECHO_PIN, INPUT);   // single-pin mode
  unsigned long us = pulseIn(ULTRA_ECHO_PIN, HIGH, timeoutUs);
  if (us == 0) return 0;          // no echo in time = nothing close
  return (int)(us / 58);          // sound: about 58 microseconds per cm, there and back
}

bool obstacleAhead(int cm) {
  return cm > 0 && cm < OBSTACLE_STOP_CM;
}

// Stopped for something in front: wait until the way has been clear for OBSTACLE_CLEAR_MS.
// Returns how long it waited (ms), or 0 if a button was pressed to end the run.
unsigned long waitForObstacle() {
  stopMotors();
  logEvent('O');
  unsigned long waitStart = millis();
  unsigned long clearSince = 0;
  int lastShownCm = -1;
  lcd.clear();
  lcd.print("Obstacle ahead!");

  while (true) {
    int cm = readUltrasonicCm();
    unsigned long now = millis();

    if (obstacleAhead(cm)) {
      clearSince = 0;
    } else if (clearSince == 0) {
      clearSince = now;
    }
    if (clearSince != 0 && now - clearSince >= OBSTACLE_CLEAR_MS) break;   // clear -> go

    if (cm != lastShownCm) {
      lastShownCm = cm;
      lcd.setCursor(0, 1);
      if (cm > 0) {
        char buf[17];
        snprintf(buf, sizeof(buf), "%3d cm  stopped ", cm);
        lcd.print(buf);
      } else {
        lcd.print("clear...        ");
      }
    }

    if (buttonPressed()) return 0;   // button ends the run
    delay(ULTRA_INTERVAL_MS);
  }

  lcd.clear();                    // back to the driving screen
  if (DEBUG) {                    // put the log back
    lcd.setCursor(0, 1);
    lcd.print(logBuf);
  }
  // Start fresh so the wait isn't mistaken for a long straight / long black
  unsigned long now = millis();
  steerSide = FOLLOW;
  lastTouchSide = FOLLOW;
  lastSteerTime = now;
  steerStart = now;
  return now - waitStart;
}

// Follows the line for the given time without long delays,
// so the sensors and motor speed are updated thousands of times per second.
void driveForSeconds(int seconds) {
  unsigned long start = millis();
  unsigned long duration = (unsigned long)seconds * 1000UL;
  mode = FOLLOW;
  steerSide = FOLLOW;
  lastTouchSide = FOLLOW;
  finished = false;

  lcd.clear();
  clearLog();
  resetEncoders();
  unsigned long lastScreen = 0;
  unsigned long lastUltra = 0;

  while (millis() - start < duration) {
    followLine();
    if (finished) break;            // reached the finish line
    updateMotors();

    // Something in front? Check every ULTRA_INTERVAL_MS (only between turns).
    // Two close readings in a row are needed, so one stray echo doesn't stop it.
    if (mode == FOLLOW && millis() - lastUltra >= ULTRA_INTERVAL_MS) {
      lastUltra = millis();
      if (obstacleAhead(readUltrasonicCm())) {
        stopMotors();
        delay(ULTRA_INTERVAL_MS);
        if (obstacleAhead(readUltrasonicCm())) {
          unsigned long waited = waitForObstacle();
          if (waited == 0) break;          // button pressed while waiting -> end the run
          duration += waited;              // waiting doesn't eat into the driving time
        }
        lastUltra = millis();
      }
    }

    // Press any button to stop early (so you can read the log right after a miss)
    if (buttonPressed()) break;

    // Line 1: seconds left + distance, updated 4 times a second so it doesn't slow the steering
    if (millis() - lastScreen >= 250) {
      lastScreen = millis();
      unsigned long elapsed = millis() - start;
      int remaining = (elapsed < duration) ? (int)((duration - elapsed + 999) / 1000UL) : 0;
      showRunLine(remaining);          // live time + distance (always shown)
    }
  }

  stopMotors();
  runTimeMs = millis() - start;
  delay(300);                     // let the wheels stop rolling
  runDistanceCm = distanceCm();
  while (buttonPressed()) {}      // wait for release
  delay(50);
}

bool buttonPressed() {
  return analogRead(A0) < 1000;  // any keypad button
}

// Wait for any button to be pressed and released
void waitForButton() {
  while (!buttonPressed()) {}
  delay(30);
  while (buttonPressed()) {}
  delay(50);
}

// ---- Encoder calibration ----
// HOLD any button for 2 seconds on the start screen. Then:
//   1. Put the car at the 0 mark of a ruler / tape measure, press any button
//   2. Push it by hand, straight, exactly CAL_DISTANCE_CM, press any button
//   3. It saves ticks-per-cm for each wheel, then shows live distance so you can check
void calibrateEncoders() {
  stopMotors();
  leftDir = 1;                      // pushing by hand = forward
  rightDir = 1;

  lcd.clear();
  lcd.print("ENCODER CALIB");
  lcd.setCursor(0, 1);
  lcd.print("At 0cm, press");
  waitForButton();

  resetEncoders();
  lcd.clear();
  lcd.print("Push ");
  lcd.print(CAL_DISTANCE_CM);
  lcd.print("cm,press");
  char buf[17];
  while (!buttonPressed()) {
    snprintf(buf, sizeof(buf), "L:%-5ld R:%-5ld", getLeftTicks(), getRightTicks());
    lcd.setCursor(0, 1);
    lcd.print(buf);
    delay(100);
  }
  while (buttonPressed()) {}
  delay(50);

  long l = getLeftTicks();
  long r = getRightTicks();
  lcd.clear();
  if (l <= 0 && r <= 0) {
    // Neither encoder counted -> wiring / sensor problem
    lcd.print("No pulses from");
    lcd.setCursor(0, 1);
    lcd.print("BOTH (D3 + D2)");
    waitForButton();
    lcd.clear();
    return;
  }
  if (l <= 0 || r <= 0) {
    // Only one encoder counted -> use its value for both wheels, and say which one is silent
    lcd.print(l <= 0 ? "LEFT enc (D3)" : "RIGHT enc (D2)");
    lcd.setCursor(0, 1);
    lcd.print("no pulses! press");
    waitForButton();
    lcd.clear();
    if (l <= 0) l = r; else r = l;
  }

  leftTicksPerCm  = (float)l / CAL_DISTANCE_CM;
  rightTicksPerCm = (float)r / CAL_DISTANCE_CM;
  saveCalibration();

  lcd.print("Saved ticks/cm");
  lcd.setCursor(0, 1);
  lcd.print("L");
  lcd.print(leftTicksPerCm, 2);
  lcd.print(" R");
  lcd.print(rightTicksPerCm, 2);
  waitForButton();

  // Check: push the car and watch the distance
  resetEncoders();
  lcd.clear();
  lcd.print("Check: push it");
  while (!buttonPressed()) {
    lcd.setCursor(0, 1);
    lcd.print(distanceCm(), 1);
    lcd.print(" cm      ");
    delay(100);
  }
  while (buttonPressed()) {}
  delay(50);
  lcd.clear();
}

// While idle, show live sensor readings on line 2 (W = white, B = black).
// Slide the car over the line by hand to check both sensors switch correctly.
int lastSensorState = -1;
bool hasRun = false;   // after a run, line 2 keeps the debug log instead
void showSensors() {
  if (hasRun) return;
  if (!DEBUG) {
    if (lastSensorState == -1) {   // draw once
      lastSensorState = 0;
      lcd.clear();
      lcd.print("Press to start");
    }
    return;
  }
  bool L = leftOnBlack();
  bool R = rightOnBlack();
  int raw11 = digitalRead(11);
  int raw12 = digitalRead(12);
  int state = (L ? 2 : 0) + (R ? 1 : 0) + (raw11 ? 4 : 0) + (raw12 ? 8 : 0);
  if (state != lastSensorState) {
    lastSensorState = state;
    // Line 1: raw pin readings (H = HIGH, L = LOW)
    lcd.setCursor(0, 0);
    lcd.print("Start  11:");
    lcd.print(raw11 ? 'H' : 'L');
    lcd.print(" 12:");
    lcd.print(raw12 ? 'H' : 'L');
    // Line 2: what the code thinks each sensor sees
    lcd.setCursor(0, 1);
    lcd.print("L:");
    lcd.print(L ? "BLACK" : "WHITE");
    lcd.print(" R:");
    lcd.print(R ? "BLACK" : "WHITE");
  }
}

// ---- Motor test ----
// Hold any keypad button while switching on (or while pressing RST) to run this.
// Hold the car in the air and check each wheel does what the screen says.
void testStep(const char *label, int left, int right) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("MOTOR TEST");
  lcd.setCursor(0, 1);
  lcd.print(label);
  setMotors(left, right);
  unsigned long start = millis();
  while (millis() - start < 2000) updateMotors();
  stopMotors();
  delay(700);
}

void motorTest() {
  while (buttonPressed()) {}   // wait for release
  delay(300);
  testStep("Left FORWARD",   TURN_OUTER_SPEED, 0);
  testStep("Left BACKWARD", -TURN_INNER_SPEED, 0);
  testStep("Right FORWARD",  0, TURN_OUTER_SPEED);
  testStep("Right BACKWARD", 0, -TURN_INNER_SPEED);
  testStep("Spin LEFT",     -TURN_INNER_SPEED, TURN_OUTER_SPEED);
  testStep("Spin RIGHT",     TURN_OUTER_SPEED, -TURN_INNER_SPEED);
  lcd.clear();
  lcd.print("Test done");
  delay(1500);
  lcd.clear();
}

// ---- End-of-run display ----
// Switches every 3 seconds between:
//   0: the result   "Time:  15.8 s" / "Dist: 342.5 cm"
//   1: the debug log "Finished - log:" / "r>+=F_  ..."
int resultScreen = 0;
unsigned long resultScreenTime = 0;

void showResultScreen() {
  lcd.clear();
  if (resultScreen == 0) {
    lcd.print("Time:  ");
    lcd.print(runTimeMs / 1000);
    lcd.print('.');
    lcd.print((runTimeMs / 100) % 10);
    lcd.print(" s");
    lcd.setCursor(0, 1);
    lcd.print("Dist: ");
    lcd.print(runDistanceCm, 1);
    lcd.print(" cm");
  } else {
    lcd.print(finished ? "Finished - log:" : "Ended - log:");
    lcd.setCursor(0, 1);
    lcd.print(logBuf);
  }
}

void updateResultScreen() {
  if (!DEBUG) return;              // no log screen -> keep showing time + distance
  if (millis() - resultScreenTime >= 3000) {
    resultScreenTime = millis();
    resultScreen = 1 - resultScreen;
    showResultScreen();
  }
}

void runSequence() {
  stopMotors();
  showCountdown("Starting in:", COUNTDOWN_SECONDS);

  driveForSeconds(DRIVE_SECONDS);

  hasRun = true;
  resultScreen = 0;
  resultScreenTime = millis();
  showResultScreen();
}

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(LEFT_SENSOR, INPUT);
  pinMode(RIGHT_SENSOR, INPUT);
  stopMotors();

  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  if (RIGHT_ENCODER != ULTRA_TRIG_PIN && RIGHT_ENCODER != ULTRA_ECHO_PIN) pinMode(RIGHT_ENCODER, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER),  leftEncoderISR,  RISING);
  if (RIGHT_ENCODER != ULTRA_TRIG_PIN && RIGHT_ENCODER != ULTRA_ECHO_PIN) {
    attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER), rightEncoderISR, RISING);
  }   // (right encoder isn't used for distance; its pin may be the ultrasonic sensor's)
  loadCalibration();

  pinMode(ULTRA_TRIG_PIN, OUTPUT);
  digitalWrite(ULTRA_TRIG_PIN, LOW);
  if (ULTRA_ECHO_PIN != ULTRA_TRIG_PIN) pinMode(ULTRA_ECHO_PIN, INPUT);

  lcd.begin(16, 2);
  lcd.print("Line follower");
  lcd.setCursor(0, 1);
  lcd.print("version 32");       // if you don't see this on power-up, the new code isn't uploaded
  delay(1500);

  if (buttonPressed()) { lcd.clear(); motorTest(); }   // button held at power-on -> motor test

  lcd.clear();
  lcd.print("Hold btn 2s =");
  lcd.setCursor(0, 1);
  lcd.print(encodersCalibrated() ? "enc calib (OK)" : "enc calib (none)");
  delay(1500);
  lcd.clear();
}

void loop() {
  showSensors();
  if (hasRun) updateResultScreen();   // after a run: switch between result and log

  if (buttonPressed()) {
    // Short press -> start a run. Hold 2 seconds -> encoder calibration.
    unsigned long pressStart = millis();
    bool longPress = false;
    while (buttonPressed()) {
      if (!longPress && millis() - pressStart > 2000) {
        longPress = true;
        lcd.clear();
        lcd.print("Release for");
        lcd.setCursor(0, 1);
        lcd.print("encoder calib");
      }
    }
    delay(50);

    if (longPress) {
      calibrateEncoders();
      hasRun = false;           // back to the live sensor screen
    } else {
      runSequence();
    }
    lastSensorState = -1;       // redraw the idle screen
  }
}
