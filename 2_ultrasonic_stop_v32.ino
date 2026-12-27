#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

//Motor pins
const int IN1 = A1;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = 13;

//Sensor pins
const int LEFT_SENSOR = 12;
const int RIGHT_SENSOR = 11;
const int ULTRASONIC = 2;  //trig and echo are joined

//Speeds, right is higher because the car drifts
const int LEFT_FORWARD = 80;
const int RIGHT_FORWARD = 110;
const int STEER_INNER = -60;
const int STEER_OUTER = 100;

const int STOP_CM = 15;
const unsigned long CLEAR_TIME = 500;
const unsigned long CHECK_TIME = 65;

//Motors
int leftSpeed = 0;
int rightSpeed = 0;
unsigned long pwmStart = 0;

//Obstacle
int closeReadings = 0;
bool stopped = false;
unsigned long lastCheck = 0;
unsigned long clearStart = 0;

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

//Distance in front of the car in cm, 0 means nothing is close
int readDistance() {
  //send the pulse
  pinMode(ULTRASONIC, OUTPUT);
  digitalWrite(ULTRASONIC, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC, LOW);

  //wait for the echo on the same pin
  pinMode(ULTRASONIC, INPUT);
  unsigned long echoTime = pulseIn(ULTRASONIC, HIGH, 3110);

  //58 us per cm, 0 if there was no echo
  return echoTime / 58;
}

//Week 3 task 3: stop for obstacles
void checkObstacle() {
  int cm = readDistance();

  if (cm > 0 && cm < STOP_CM) {
    clearStart = 0;
    closeReadings++;

    //needs 2 close readings in a row
    if (closeReadings >= 2) {
      stopped = true;
    }
  } else {
    closeReadings = 0;

    //wait until it's been clear for half a second
    if (stopped) {
      if (clearStart == 0) {
        clearStart = millis();
      }
      if (millis() - clearStart >= CLEAR_TIME) {
        stopped = false;
      }
    }
  }

  lcd.setCursor(0, 0);
  lcd.print(cm);
  lcd.print(" cm   ");
}

//Week 2: line following
void followLine() {
  //LOW means black
  bool leftBlack = digitalRead(LEFT_SENSOR) == LOW;
  bool rightBlack = digitalRead(RIGHT_SENSOR) == LOW;

  if (leftBlack && !rightBlack) {
    setMotors(STEER_INNER, STEER_OUTER);
  } else if (rightBlack && !leftBlack) {
    setMotors(STEER_OUTER, STEER_INNER);
  } else {
    setMotors(LEFT_FORWARD, RIGHT_FORWARD);
  }
}

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(LEFT_SENSOR, INPUT);
  pinMode(RIGHT_SENSOR, INPUT);

  lcd.begin(16, 2);
  pwmStart = micros();
}

void loop() {
  if (millis() - lastCheck >= CHECK_TIME) {
    lastCheck = millis();
    checkObstacle();
  }

  if (stopped) {
    setMotors(0, 0);
  } else {
    followLine();
  }

  updateMotors();
}
