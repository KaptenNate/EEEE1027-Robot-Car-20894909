#include <Wire.h>
#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

//Motor pins
const int IN1 = A1;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = 13;

const int LEFT_ENCODER = 3;
const int MPU = 0x68;  //MPU-6050 address

//Encoder
const float leftTicksPerCm = 1.97;           //197 pulses in 100 cm
const unsigned long ENC_DEBOUNCE_US = 1000;  //ignore pulses faster than this

//Speeds from 0 to 255, right is higher because the car drifts
const int LEFT_FORWARD_SPEED = 80;
const int RIGHT_FORWARD_SPEED = 110;
const int ROTATE_SPEED = 150;
const unsigned long SPIN_KICK_MS = 60;  //full power to get the wheels moving

//Ramp
const float RAMP_UP_DEG = 8.0;           //more than this is the ramp
const unsigned long RAMP_MIN_MS = 400;
const float LEVEL_DEG = 4.0;             //less than this is the top
const unsigned long LEVEL_MS = 250;
const unsigned long TOP_STOP_MS = 4000;

//360 turn
const float ROTATE_EARLY_DEG = 15.0;     //stops early because the car keeps rolling
const unsigned long ROTATE_MAX_MS = 8000;

//Motors
int leftSpeed = 0;
int rightSpeed = 0;

//Encoder counting
volatile long leftTicks = 0;
volatile int leftDir = 1;
volatile unsigned long lastLeftUs = 0;

//MPU values for x, y and z
float accF[3] = {0, 0, 1};      //smoothed accelerometer
float g0[3] = {0, 0, 1};        //which way is down on flat ground
float gyroBias[3] = {0, 0, 0};
float gyroDps[3] = {0, 0, 0};   //degrees per second

//Ramp detection
bool climbing = false;
unsigned long tiltStart = 0;
float angleSum = 0;
long angleCount = 0;
float rampAngle = 0;

//Turns one motor on or off depending on its speed
void applyMotor(int pinA, int pinB, int speed, unsigned long phase) {
  unsigned long onTime = abs(speed) * 5000L / 255;

  if (phase >= onTime) {
    //off part of the cycle
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, LOW);
  } else if (speed > 0) {
    //forward
    digitalWrite(pinA, HIGH);
    digitalWrite(pinB, LOW);
  } else {
    //backward
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, HIGH);
  }
}

//Software PWM, 5 ms cycle, has to run all the time
void updateMotors() {
  unsigned long phase = micros() % 5000;
  applyMotor(IN1, IN2, leftSpeed, phase);
  applyMotor(IN3, IN4, rightSpeed, phase);
}

//Sets the motor speeds, negative is backwards
void setMotors(int left, int right) {
  leftSpeed = left;
  rightSpeed = right;

  //the encoder can't tell direction so save it here
  if (left > 0) {
    leftDir = 1;
  }
  if (left < 0) {
    leftDir = -1;
  }
}

void stopMotors() {
  setMotors(0, 0);
  updateMotors();
}

//Counts the encoder pulses
void leftEncoderISR() {
  unsigned long t = micros();

  //ignore noise
  if (t - lastLeftUs < ENC_DEBOUNCE_US) {
    return;
  }

  lastLeftUs = t;
  leftTicks += leftDir;
}

long getLeftTicks() {
  noInterrupts();
  long ticks = leftTicks;
  interrupts();
  return ticks;
}

void setLeftTicks(long ticks) {
  noInterrupts();
  leftTicks = ticks;
  interrupts();
}

//Distance in cm, only uses the left encoder
float distanceCm() {
  return getLeftTicks() / leftTicksPerCm;
}

//Any button on the LCD shield
bool buttonPressed() {
  return analogRead(A0) < 1000;
}

void waitForRelease() {
  while (buttonPressed()) {
  }
  delay(50);
}

//Writes one setting to the MPU
void writeMPU(byte address, byte value) {
  Wire.beginTransmission(MPU);
  Wire.write(address);
  Wire.write(value);
  Wire.endTransmission();
}

//Each MPU value is sent as 2 bytes
int16_t readWord() {
  byte high = Wire.read();
  byte low = Wire.read();
  return (high << 8) | low;
}

//Reads the raw accelerometer and gyro values
bool readRaw(float a[3], float g[3]) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  if (Wire.requestFrom(MPU, 14) != 14) {
    return false;
  }

  for (int i = 0; i < 3; i++) {
    a[i] = readWord();
  }
  readWord();  //temperature, not used
  for (int i = 0; i < 3; i++) {
    g[i] = readWord();
  }
  return true;
}

//Dot product of two vectors
float dot(float a[3], float b[3]) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

//Length of a vector
float length(float v[3]) {
  return sqrt(dot(v, v));
}

void setupMPU() {
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);  //so it doesn't freeze if a wire is loose
  writeMPU(0x6B, 0x00);  //wake up
  writeMPU(0x1A, 0x03);  //44 Hz low pass filter
  writeMPU(0x1B, 0x08);  //gyro 500 deg/s
  writeMPU(0x1C, 0x00);  //accelerometer 2 g
}

//Finds the level position and gyro error for 1 second, about 180 samples
//car has to be still and flat
void calibrateMPU() {
  float accSum[3] = {0, 0, 0};
  float gyroSum[3] = {0, 0, 0};
  int samples = 0;

  unsigned long start = millis();
  while (millis() - start < 1000) {
    float a[3];
    float g[3];
    if (readRaw(a, g)) {
      for (int i = 0; i < 3; i++) {
        accSum[i] += a[i];
        gyroSum[i] += g[i];
      }
      samples++;
    }
    delay(5);
  }

  if (samples == 0) {
    return;
  }

  for (int i = 0; i < 3; i++) {
    accF[i] = accSum[i] / samples;
    gyroBias[i] = gyroSum[i] / samples;
  }

  float len = length(accF);
  for (int i = 0; i < 3; i++) {
    g0[i] = accF[i] / len;
  }
}

//Updates the smoothed accelerometer and the gyro
void updateMPU() {
  float a[3];
  float g[3];
  if (!readRaw(a, g)) {
    return;
  }

  for (int i = 0; i < 3; i++) {
    accF[i] += 0.05 * (a[i] - accF[i]);
    gyroDps[i] = (g[i] - gyroBias[i]) / 65.5;
  }
}

//Tilt of the car in degrees
float tiltDeg() {
  float c = dot(accF, g0) / length(accF);

  //acos only works from -1 to 1
  if (c > 1) {
    c = 1;
  }
  if (c < -1) {
    c = -1;
  }

  return acos(c) * 57.2958;
}

//How fast the car is turning
float yawRateDps() {
  return dot(gyroDps, g0);
}

//360 degree turn using the gyro
void rotate360() {
  long savedTicks = getLeftTicks();  //the turn shouldn't count as distance
  float turned = 0;
  unsigned long start = millis();
  unsigned long lastUs = micros();

  lcd.clear();
  lcd.print("Rotating 360");

  while (fabs(turned) < 360.0 - ROTATE_EARLY_DEG && millis() - start < ROTATE_MAX_MS) {
    int speed = ROTATE_SPEED;
    if (millis() - start < SPIN_KICK_MS) {
      speed = 255;
    }
    setMotors(speed, -speed);
    updateMotors();

    //angle = speed x time
    updateMPU();
    unsigned long nowUs = micros();
    float dt = (nowUs - lastUs) / 1000000.0;
    turned += yawRateDps() * dt;
    lastUs = nowUs;
  }

  stopMotors();
  delay(300);
  setLeftTicks(savedTicks);
}

//Shows the ramp angle and stops for 4 seconds
void stopAtTop() {
  stopMotors();
  lcd.clear();
  lcd.print("Ramp: ");
  lcd.print(rampAngle, 1);
  lcd.print(" deg");
  delay(TOP_STOP_MS);
}

//Checks the tilt, true when the car is at the top
bool reachedTop() {
  float tilt = tiltDeg();
  unsigned long now = millis();

  if (!climbing) {
    //waiting for the ramp to start
    if (tilt > RAMP_UP_DEG) {
      if (tiltStart == 0) {
        tiltStart = now;
      }
      if (now - tiltStart >= RAMP_MIN_MS) {
        climbing = true;
        tiltStart = 0;
      }
    } else {
      tiltStart = 0;
    }
    return false;
  }

  //average the angle on the way up
  if (tilt > RAMP_UP_DEG) {
    angleSum += tilt;
    angleCount++;
  }

  if (tilt < LEVEL_DEG) {
    if (tiltStart == 0) {
      tiltStart = now;
    }
    if (now - tiltStart >= LEVEL_MS) {
      if (angleCount > 0) {
        rampAngle = angleSum / angleCount;
      }
      return true;
    }
  } else {
    tiltStart = 0;
  }
  return false;
}

//Time, distance and the live angle
void showRun(unsigned long time) {
  lcd.setCursor(0, 0);
  lcd.print(time / 1000);
  lcd.print("s  ");
  lcd.print(distanceCm(), 0);
  lcd.print("cm    ");
  lcd.setCursor(0, 1);
  lcd.print("Angle: ");
  lcd.print(tiltDeg(), 1);
  lcd.print("   ");
}

//Final time, distance and ramp angle
void showResult(unsigned long runTime) {
  lcd.clear();
  lcd.print(runTime / 1000.0, 1);
  lcd.print("s  ");
  lcd.print(distanceCm(), 0);
  lcd.print("cm");
  lcd.setCursor(0, 1);
  lcd.print("Ramp: ");
  lcd.print(rampAngle, 1);
  lcd.print(" deg");
}

//Calibrates during the last second
void countdown() {
  for (int i = 3; i > 0; i--) {
    lcd.clear();
    lcd.print("Starting in:");
    lcd.setCursor(0, 1);
    lcd.print(i);
    if (i == 1) {
      calibrateMPU();
    } else {
      delay(1000);
    }
  }
  lcd.clear();
}

//Week 3 task 2: ramp angle, stop at the top and 360 turn
void run() {
  unsigned long startTime = millis();
  unsigned long lastScreen = 0;
  unsigned long lastRead = 0;

  climbing = false;
  tiltStart = 0;
  angleSum = 0;
  angleCount = 0;
  rampAngle = 0;
  setLeftTicks(0);
  setMotors(LEFT_FORWARD_SPEED, RIGHT_FORWARD_SPEED);

  while (true) {
    updateMotors();

    //read the MPU 100 times a second
    if (millis() - lastRead >= 10) {
      lastRead = millis();
      updateMPU();
      if (reachedTop()) {
        stopAtTop();
        rotate360();
        break;
      }
    }

    //press a button to stop early
    if (buttonPressed()) {
      break;
    }

    //update the screen 4 times a second
    if (millis() - lastScreen >= 250) {
      lastScreen = millis();
      showRun(millis() - startTime);
    }
  }

  stopMotors();
  unsigned long totalTime = millis() - startTime;
  delay(300);
  showResult(totalTime);
  waitForRelease();
}

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER), leftEncoderISR, RISING);

  setupMPU();
  lcd.begin(16, 2);
  lcd.print("Press to start");
}

void loop() {
  if (buttonPressed()) {
    waitForRelease();
    countdown();
    run();
  }
}
