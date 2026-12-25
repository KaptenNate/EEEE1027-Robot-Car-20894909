#include <LiquidCrystal.h>
#include <EEPROM.h>
#include <Wire.h>

const int rs = 8, en = 9, d4 = 4, d5 = 5, d6 = 6, d7 = 7;
LiquidCrystal lcd(rs, en, d4, d5, d6, d7);
// NOTE: don't use pin 10 for anything - it controls the LCD backlight on the keypad shield.

// ---- Motor driver ----
// Left motor (Motor A)
const int IN1 = A1;
const int IN2 = A2;
// Right motor (Motor B)
const int IN3 = A3;
const int IN4 = 13;   // moved from A4: the MPU needs A4 (SDA) and A5 (SCL)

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
// false: during a run the screen shows live time + distance and the ramp angle.
// true:  also shows a log of what the car decided, the live tilt on the start screen,
//        and the log after a run (for tuning / finding problems).
const bool DEBUG = false;

const int COUNTDOWN_SECONDS = 3;
// A run ends after the 360 degree turn at the top of the ramp, or when a button is pressed.

// ================= TUNING =================
// Speeds go from 0 (stopped) to 255 (full speed).
// If a wheel just hums and doesn't turn, that speed is too low - raise it.

// Straight driving. Set these separately to fix drifting:
//   drifts to the RIGHT -> lower LEFT_FORWARD_SPEED (or raise right)
//   drifts to the LEFT  -> lower RIGHT_FORWARD_SPEED (or raise left)
const int LEFT_FORWARD_SPEED  = 80;
const int RIGHT_FORWARD_SPEED = 110;

// ---- MPU (gyro + accelerometer on A4 = SDA, A5 = SCL): ramp ----
// The car must be on LEVEL ground during the start countdown - that's when the MPU
// learns what "flat" is and zeroes its gyro.
const float RAMP_UP_DEG   = 8.0;           // tilted more than this = on the ramp
const unsigned long RAMP_MIN_MS = 400;     // ...for at least this long (ignores bumps)
const float LEVEL_DEG     = 4.0;           // back under this after climbing = on top
const unsigned long LEVEL_MS = 250;        // ...for at least this long
const unsigned long TOP_STOP_MS = 4000;    // stop at the top for this long

// The 360 degree turn at the top
const int  ROTATE_SPEED = 150;             // wheel speed (one forward, one backward)
const unsigned long SPIN_KICK_MS = 60;     // full power for this long at the start, to get moving
const float ROTATE_EARLY_DEG = 15.0;       // cut power this many degrees early (it coasts the rest)
                                           //   turns more than 360 -> raise it, less -> lower it
const unsigned long ROTATE_MAX_MS = 8000;  // give up turning after this long
const bool ROTATE_RIGHT = true;            // direction of the 360 degree turn
// ==========================================

// ---- Software speed control ----
// A1-A3 and D13 aren't all PWM pins, so we switch the motors on and off quickly ourselves.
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
// so each pulse is counted + or - depending on which way that motor is being driven.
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
float distanceCm() {
  if (leftTicksPerCm <= 0) return 0;
  return getLeftTicks() / leftTicksPerCm;
}

// EEPROM layout: [0..1] marker, [2..5] left ticks/cm, [6..9] right ticks/cm
const int EE_MARKER = 0x4C47;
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

void driveForward() {
  setMotors(LEFT_FORWARD_SPEED, RIGHT_FORWARD_SPEED);
}

// ---- Results of the last run ----
unsigned long runTimeMs = 0;       // how long the last run took
float runDistanceCm = 0;           // how far it went

// ---- Debug log on LCD line 2 (only when DEBUG is true) ----
// Each event adds one letter. '_' marks where the newest letter is.
//   u      started climbing the ramp
//   P      top of the ramp: stopped
//   o      360 degree turn done
//   T      360 degree turn gave up (ROTATE_MAX_MS)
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

// ---- MPU-6050 (gyro + accelerometer) ----
const int MPU_ADDR = 0x68;
bool  mpuOK = false;
float accF[3]  = {0, 0, 1};       // smoothed accelerometer (gravity direction)
float g0[3]    = {0, 0, 1};       // "level" gravity direction, from the start countdown
float gyroBias[3] = {0, 0, 0};
float gyroDps[3]  = {0, 0, 0};    // latest gyro reading, degrees per second, bias removed
const float ACC_SMOOTH = 0.05;    // lower = smoother angle (less jumpy from bumps / braking)

bool mpuWriteReg(byte reg, byte val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// Two bytes from the MPU, high byte first (read in a fixed order)
int16_t readWord() {
  byte hi = Wire.read();
  byte lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

// Raw read: a[] accelerometer, g[] gyro
bool mpuReadRaw(int16_t a[3], int16_t g[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14) != 14) return false;
  for (int i = 0; i < 3; i++) a[i] = readWord();
  readWord();                                     // temperature (not used)
  for (int i = 0; i < 3; i++) g[i] = readWord();
  return true;
}

bool mpuInit() {
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);                // don't hang if a wire comes loose
  mpuOK = mpuWriteReg(0x6B, 0x00)                 // wake up
       && mpuWriteReg(0x1A, 0x03)                 // filter out motor vibration (44 Hz)
       && mpuWriteReg(0x1B, 0x08)                 // gyro +-500 deg/s
       && mpuWriteReg(0x1C, 0x00);                // accelerometer +-2 g
  return mpuOK;
}

// Car standing still on level ground: learn "flat" and the gyro's zero
void mpuCalibrate(unsigned long ms) {
  if (!mpuOK) { delay(ms); return; }
  float aSum[3] = {0, 0, 0}, gSum[3] = {0, 0, 0};
  int n = 0;
  unsigned long start = millis();
  while (millis() - start < ms) {
    int16_t a[3], g[3];
    if (mpuReadRaw(a, g)) {
      for (int i = 0; i < 3; i++) { aSum[i] += a[i]; gSum[i] += g[i]; }
      n++;
    }
    delay(5);
  }
  if (n == 0) return;
  float len = 0;
  for (int i = 0; i < 3; i++) {
    accF[i] = aSum[i] / n;
    gyroBias[i] = gSum[i] / n;
    len += accF[i] * accF[i];
  }
  len = sqrt(len);
  if (len > 0) for (int i = 0; i < 3; i++) g0[i] = accF[i] / len;
}

// Read the MPU once (call often): updates the smoothed tilt and the gyro reading
void mpuUpdate() {
  if (!mpuOK) return;
  int16_t a[3], g[3];
  if (!mpuReadRaw(a, g)) return;
  for (int i = 0; i < 3; i++) {
    accF[i] += ACC_SMOOTH * (a[i] - accF[i]);
    gyroDps[i] = (g[i] - gyroBias[i]) / 65.5;     // +-500 deg/s range
  }
}

// How far the car is tilted from level, in degrees (works however the MPU is mounted)
float tiltDeg() {
  float len = sqrt(accF[0] * accF[0] + accF[1] * accF[1] + accF[2] * accF[2]);
  if (len <= 0) return 0;
  float c = (accF[0] * g0[0] + accF[1] * g0[1] + accF[2] * g0[2]) / len;
  if (c > 1) c = 1;
  if (c < -1) c = -1;
  return acos(c) * 57.2958;
}

// How fast the car is turning on the spot, degrees per second
float yawRateDps() {
  return gyroDps[0] * g0[0] + gyroDps[1] * g0[1] + gyroDps[2] * g0[2];
}

void printDeg(float d) {
  lcd.print(d, 1);
  lcd.print((char)223);           // degree symbol on this LCD
}

// ---- Ramp: detect climbing, then level again = top ----
const int RAMP_FLAT = 0, RAMP_CLIMBING = 1, RAMP_DONE = 2;
int rampState = RAMP_FLAT;
unsigned long rampSince = 0;      // start of the current "tilted" or "level" stretch
float rampAngleSum = 0;           // for the average angle while climbing
long  rampAngleCount = 0;
float rampAngle = 0;              // the measured ramp angle (0 = no ramp yet)

void resetRamp() {
  rampState = RAMP_FLAT;
  rampSince = 0;
  rampAngleSum = 0;
  rampAngleCount = 0;
  rampAngle = 0;
}

// Spin 360 degrees on the spot, measured with the gyro
void rotate360() {
  long savedLeft = getLeftTicks();          // the spin shouldn't count as distance
  float turned = 0;
  unsigned long start = millis();
  unsigned long lastUs = micros();
  unsigned long lastScreen = 0;
  int dir = ROTATE_RIGHT ? 1 : -1;

  lcd.clear();
  lcd.print("Rotating 360");
  lcd.print((char)223);

  while (fabs(turned) < 360.0 - ROTATE_EARLY_DEG && millis() - start < ROTATE_MAX_MS) {
    unsigned long t = millis() - start;
    int sp = (t < SPIN_KICK_MS) ? 255 : ROTATE_SPEED;   // short kick to get going
    setMotors(dir * sp, -dir * sp);
    updateMotors();

    mpuUpdate();
    unsigned long nowUs = micros();
    turned += yawRateDps() * (nowUs - lastUs) / 1000000.0;
    lastUs = nowUs;

    if (millis() - lastScreen >= 200) {
      lastScreen = millis();
      lcd.setCursor(0, 1);
      printDeg(fabs(turned));
      lcd.print("     ");
    }
  }
  bool timedOut = (millis() - start >= ROTATE_MAX_MS);
  stopMotors();
  delay(300);                               // settle

  noInterrupts();
  leftTicks = savedLeft;
  interrupts();
  logEvent(timedOut ? 'T' : 'o');
}

// At the top: stop TOP_STOP_MS showing the ramp angle, then turn 360. That ends the run.
void topOfRamp() {
  unsigned long begin = millis();
  stopMotors();
  logEvent('P');

  lcd.clear();
  lcd.print("Top! Ramp ");
  printDeg(rampAngle);
  while (millis() - begin < TOP_STOP_MS) {
    long left = (long)((TOP_STOP_MS - (millis() - begin) + 999) / 1000);
    lcd.setCursor(0, 1);
    lcd.print("Stopped  ");
    lcd.print(left);
    lcd.print("s   ");
    delay(100);
  }

  rotate360();
}

// Call ~100 times a second while driving. Returns true once the top has been reached
// and the stop + 360 degree turn are done (= end of the run).
bool rampStep() {
  if (!mpuOK || rampState == RAMP_DONE) return false;
  float tilt = tiltDeg();
  unsigned long now = millis();

  if (rampState == RAMP_FLAT) {
    if (tilt > RAMP_UP_DEG) {
      if (rampSince == 0) rampSince = now;
      if (now - rampSince >= RAMP_MIN_MS) {          // tilted long enough -> on the ramp
        rampState = RAMP_CLIMBING;
        rampSince = 0;
        logEvent('u');
      }
    } else {
      rampSince = 0;
    }
  } else if (rampState == RAMP_CLIMBING) {
    if (tilt > RAMP_UP_DEG) {                        // average the angle while on the slope
      rampAngleSum += tilt;
      rampAngleCount++;
    }
    if (tilt < LEVEL_DEG) {
      if (rampSince == 0) rampSince = now;
      if (now - rampSince >= LEVEL_MS) {             // level again -> on top
        if (rampAngleCount > 0) rampAngle = rampAngleSum / rampAngleCount;
        rampState = RAMP_DONE;
        topOfRamp();
        return true;
      }
    } else {
      rampSince = 0;
    }
  }
  return false;
}

// Line 1 while driving: "12s     123cm" (time so far + distance)
void showRunLine(int seconds) {
  char buf[17];
  if (encodersCalibrated()) {
    snprintf(buf, sizeof(buf), "%3ds %7ldcm  ", seconds, (long)distanceCm());
  } else {
    snprintf(buf, sizeof(buf), "%3ds L%-4ld R%-4ld", seconds, getLeftTicks(), getRightTicks());
  }
  lcd.setCursor(0, 0);
  lcd.print(buf);
}

bool buttonPressed() {
  return analogRead(A0) < 1000;  // any keypad button
}

// Drives straight until the stop + 360 degree turn at the top of the ramp is done,
// or a button is pressed.
void driveRun() {
  unsigned long start = millis();

  lcd.clear();
  clearLog();
  resetEncoders();
  resetRamp();
  unsigned long lastScreen = 0;
  unsigned long lastMpu = 0;
  driveForward();

  while (true) {
    updateMotors();

    // MPU: read 100 times a second, watch for the top of the ramp
    if (mpuOK && millis() - lastMpu >= 10) {
      lastMpu = millis();
      mpuUpdate();
      if (rampStep()) break;        // stopped + turned 360 at the top -> run over
    }

    // Press any button to stop
    if (buttonPressed()) break;

    // Screen: time so far + distance, and the ramp angle, 4 times a second
    if (millis() - lastScreen >= 250) {
      lastScreen = millis();
      showRunLine((int)((millis() - start) / 1000UL));
      if (!DEBUG && mpuOK) {           // line 2: live ramp angle
        lcd.setCursor(0, 1);
        lcd.print("Angle ");
        printDeg(tiltDeg());
        lcd.print("     ");
      }
    }
  }

  stopMotors();
  runTimeMs = millis() - start;
  delay(300);                     // let the wheels stop rolling
  runDistanceCm = distanceCm();
  while (buttonPressed()) {}      // wait for release
  delay(50);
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

// ---- Start screen ----
// Normal: "Press to start". DEBUG: also the live tilt, to check the MPU works
// (tilt the car by hand - the number should follow).
bool startScreenDrawn = false;
bool hasRun = false;               // after a run, the result stays on screen instead
unsigned long lastStartScreen = 0;
void showStartScreen() {
  if (hasRun) return;
  if (!startScreenDrawn) {
    startScreenDrawn = true;
    lcd.clear();
    lcd.print("Press to start");
  }
  if (DEBUG && mpuOK && millis() - lastStartScreen >= 250) {
    lastStartScreen = millis();
    mpuUpdate();
    lcd.setCursor(0, 1);
    lcd.print("Tilt ");
    printDeg(tiltDeg());
    lcd.print("     ");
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
  testStep("Left FORWARD",    ROTATE_SPEED, 0);
  testStep("Left BACKWARD",  -ROTATE_SPEED, 0);
  testStep("Right FORWARD",   0, ROTATE_SPEED);
  testStep("Right BACKWARD",  0, -ROTATE_SPEED);
  testStep("Spin LEFT",      -ROTATE_SPEED, ROTATE_SPEED);
  testStep("Spin RIGHT",      ROTATE_SPEED, -ROTATE_SPEED);
  lcd.clear();
  lcd.print("Test done");
  delay(1500);
  lcd.clear();
}

// ---- End-of-run display ----
// Normal: the result, "15.8s  342cm" / "Ramp: 15.2deg".
// DEBUG: switches every 3 seconds between the result and the log.
int resultScreen = 0;
unsigned long resultScreenTime = 0;

void showResultScreen() {
  lcd.clear();
  if (resultScreen == 0) {
    lcd.print(runTimeMs / 1000);
    lcd.print('.');
    lcd.print((runTimeMs / 100) % 10);
    lcd.print("s  ");
    lcd.print((long)(runDistanceCm + 0.5));
    lcd.print("cm");
    lcd.setCursor(0, 1);
    if (!mpuOK)            lcd.print("Ramp: no MPU");
    else if (rampAngle > 0) { lcd.print("Ramp: "); printDeg(rampAngle); }
    else                   lcd.print("Ramp: none found");
  } else {
    lcd.print("Log:");
    lcd.setCursor(0, 1);
    lcd.print(logBuf);
  }
}

void updateResultScreen() {
  if (!DEBUG) return;              // no log screen -> keep showing the result
  if (millis() - resultScreenTime >= 3000) {
    resultScreenTime = millis();
    resultScreen = 1 - resultScreen;
    showResultScreen();
  }
}

void runSequence() {
  stopMotors();
  // Countdown. During the last second the car is still, so the MPU learns "level".
  for (int sec = COUNTDOWN_SECONDS; sec > 0; sec--) {
    lcd.clear();
    lcd.print("Starting in:");
    lcd.setCursor(0, 1);
    lcd.print(sec);
    if (sec == 1) mpuCalibrate(1000);
    else delay(1000);
  }

  driveRun();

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
  stopMotors();

  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER),  leftEncoderISR,  RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER), rightEncoderISR, RISING);
  loadCalibration();

  lcd.begin(16, 2);
  lcd.print("Ramp car");
  lcd.setCursor(0, 1);
  lcd.print("version 36");       // if you don't see this on power-up, the new code isn't uploaded
  delay(1500);

  if (buttonPressed()) { lcd.clear(); motorTest(); }   // button held at power-on -> motor test

  mpuInit();                      // if the MPU isn't found, the result screen says "no MPU"
  lcd.clear();
}

void loop() {
  showStartScreen();
  if (hasRun) updateResultScreen();   // DEBUG: switch between result and log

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
      hasRun = false;           // back to the start screen
    } else {
      runSequence();
    }
    startScreenDrawn = false;   // redraw the start screen when it's next shown
  }
}
