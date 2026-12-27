#include <Wire.h>
#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

//Motor pins
const int IN1 = A1;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = 13;

const int MPU = 0x68;  //MPU-6050 address

//Speeds, right is higher because the car drifts
const int LEFT_FORWARD = 80;
const int RIGHT_FORWARD = 110;
const int TURN_SPEED = 150;

const float RAMP_ANGLE = 8.0;    //more than this is the ramp
const float LEVEL_ANGLE = 4.0;   //less than this is flat
const float TURN_ANGLE = 345.0;  //stops early because the car keeps rolling

//Motors
int leftSpeed = 0;
int rightSpeed = 0;
unsigned long pwmStart = 0;

//MPU readings for x, y and z
float acc[3] = {0, 0, 1};
float gyro[3] = {0, 0, 0};
float gyroBias[3] = {0, 0, 0};
float level[3] = {0, 0, 1};  //which way is down on flat ground

//Ramp
bool onRamp = false;
bool finished = false;
unsigned long rampStart = 0;
unsigned long levelStart = 0;
float angleSum = 0;
int angleCount = 0;

//Sets the motor speeds, negative is backwards
void setMotors(int left, int right) {
  leftSpeed = left;
  rightSpeed = right;
}

//Turns one motor on or off depending on its speed
void driveMotor(int pinA, int pinB, int speed, unsigned long phase) {
  unsigned long onTime = abs(speed) * 5000L / 255;

  if (phase >= onTime) {
    //off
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

//Speed control for both motors, has to run all the time
void updateMotors() {
  unsigned long phase = micros() - pwmStart;

  //start a new cycle every 5 ms
  if (phase >= 5000) {
    pwmStart = micros();
    phase = 0;
  }

  driveMotor(IN1, IN2, leftSpeed, phase);
  driveMotor(IN3, IN4, rightSpeed, phase);
}

//Writes one setting to the MPU
void writeMPU(byte address, byte value) {
  Wire.beginTransmission(MPU);
  Wire.write(address);
  Wire.write(value);
  Wire.endTransmission();
}

//Each MPU value is sent as 2 bytes
int16_t readValue() {
  byte high = Wire.read();
  byte low = Wire.read();
  return (high << 8) | low;
}

//Reads the accelerometer and gyro
void readMPU() {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 14, true);

  //accelerometer, smoothed because of the vibrations
  for (int i = 0; i < 3; i++) {
    float newValue = readValue() / 16384.0;
    acc[i] = acc[i] + 0.05 * (newValue - acc[i]);
  }

  readValue();  //temperature, not used

  //gyro in degrees per second
  for (int i = 0; i < 3; i++) {
    gyro[i] = readValue() / 65.5 - gyroBias[i];
  }
}

//Length of a vector
float getLength(float v[3]) {
  return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

//Dot product of two vectors
float dotProduct(float a[3], float b[3]) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

//Tilt of the car in degrees
float getTilt() {
  float c = dotProduct(acc, level) / getLength(acc);

  //acos only works from -1 to 1
  if (c > 1) {
    c = 1;
  }
  if (c < -1) {
    c = -1;
  }

  return acos(c) * 57.2958;
}

//Finds the level position and gyro error, car has to be still and flat
void calibrateMPU() {
  float accSum[3] = {0, 0, 0};
  float gyroSum[3] = {0, 0, 0};

  for (int n = 0; n < 100; n++) {
    readMPU();
    for (int i = 0; i < 3; i++) {
      accSum[i] = accSum[i] + acc[i];
      gyroSum[i] = gyroSum[i] + gyro[i];
    }
    delay(10);
  }

  float length = getLength(accSum);
  for (int i = 0; i < 3; i++) {
    level[i] = accSum[i] / length;
    gyroBias[i] = gyroSum[i] / 100;
  }
}

//Shows the ramp angle and stops for 4 seconds
void stopAtTop(float angle) {
  setMotors(0, 0);

  //use the average angle from the climb
  if (angleCount > 0) {
    angle = angleSum / angleCount;
  }

  lcd.clear();
  lcd.print(angle, 1);
  lcd.print(" deg");

  unsigned long stopStart = millis();
  while (millis() - stopStart < 4000) {
    updateMotors();
  }
}

//360 degree turn using the gyro
void turn360() {
  float turned = 0;
  unsigned long lastTime = micros();
  unsigned long turnStart = millis();

  setMotors(TURN_SPEED, -TURN_SPEED);

  //gives up after 8 seconds
  while (fabs(turned) < TURN_ANGLE && millis() - turnStart < 8000) {
    readMPU();

    //angle = speed x time
    unsigned long now = micros();
    float seconds = (now - lastTime) / 1000000.0;
    turned = turned + dotProduct(gyro, level) * seconds;
    lastTime = now;

    updateMotors();
  }

  setMotors(0, 0);
}

//Checks if the car has started going up
void checkRampStart(float tilt) {
  if (tilt > RAMP_ANGLE) {
    if (rampStart == 0) {
      rampStart = millis();
    }
    if (millis() - rampStart >= 400) {
      onRamp = true;
    }
  } else {
    rampStart = 0;
  }
}

//Checks if the car has reached the top
void checkRampTop(float tilt) {
  if (tilt > RAMP_ANGLE) {
    angleSum = angleSum + tilt;
    angleCount++;
  }

  if (tilt < LEVEL_ANGLE) {
    if (levelStart == 0) {
      levelStart = millis();
    }
    if (millis() - levelStart >= 250) {
      stopAtTop(tilt);
      turn360();
      finished = true;
    }
  } else {
    levelStart = 0;
  }
}

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  Wire.begin();
  Wire.setClock(400000);
  writeMPU(0x6B, 0x00);  //wake up
  writeMPU(0x1B, 0x08);  //gyro 500 deg/s
  writeMPU(0x1C, 0x00);  //accelerometer 2 g
  calibrateMPU();

  lcd.begin(16, 2);
  pwmStart = micros();
}

//Week 3 task 2: ramp angle, stop at the top and 360 turn
void loop() {
  if (finished) {
    setMotors(0, 0);
    updateMotors();
    return;
  }

  readMPU();
  float tilt = getTilt();
  setMotors(LEFT_FORWARD, RIGHT_FORWARD);

  if (onRamp) {
    checkRampTop(tilt);
  } else {
    checkRampStart(tilt);
  }

  updateMotors();
}
