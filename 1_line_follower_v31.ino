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
const int ENCODER = 3;

//Speeds, right is higher because the car drifts
const int LEFT_FORWARD = 80;
const int RIGHT_FORWARD = 110;
const int STEER_INNER = -60;
const int STEER_OUTER = 100;

const float TICKS_PER_CM = 1.97;  //197 pulses in 100 cm
const float STOP_CM = 280.0;
const unsigned long STOP_TIME = 3000;
const unsigned long FINISH_TIME = 100;

//Encoder
volatile long ticks = 0;
volatile int direction = 1;
volatile unsigned long lastPulse = 0;

//Motors
int leftSpeed = 0;
int rightSpeed = 0;
unsigned long pwmStart = 0;

float distance = 0;
unsigned long startTime = 0;
unsigned long blackStart = 0;
unsigned long lastScreen = 0;
bool stopDone = false;
bool finished = false;

//Counts the encoder pulses
void countPulse() {
  unsigned long now = micros();

  //ignore noise
  if (now - lastPulse < 1000) {
    return;
  }

  lastPulse = now;
  ticks = ticks + direction;
}

//Distance in cm
float getDistance() {
  noInterrupts();
  long count = ticks;
  interrupts();
  return count / TICKS_PER_CM;
}

//Time since the start in seconds
float getTime() {
  return (millis() - startTime) / 1000.0;
}

//Sets the motor speeds, negative is backwards
void setMotors(int left, int right) {
  leftSpeed = left;
  rightSpeed = right;

  //the encoder can't tell direction so save it here
  if (left > 0) {
    direction = 1;
  }
  if (left < 0) {
    direction = -1;
  }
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

//Week 3 task 1: stop for 3 seconds at 280 cm
void stopAt280() {
  stopDone = true;
  setMotors(0, 0);

  unsigned long stopStart = millis();
  while (millis() - stopStart < STOP_TIME) {
    updateMotors();
  }

  //don't count the stop in the time
  startTime = startTime + STOP_TIME;
}

//Finish line, stops and shows the result
void finishRun() {
  finished = true;
  setMotors(0, 0);

  lcd.clear();
  lcd.print(getTime(), 1);
  lcd.print(" s");
  lcd.setCursor(0, 1);
  lcd.print(distance, 1);
  lcd.print(" cm");
}

//Week 2: line following
void followLine() {
  //LOW means black
  bool leftBlack = digitalRead(LEFT_SENSOR) == LOW;
  bool rightBlack = digitalRead(RIGHT_SENSOR) == LOW;

  if (leftBlack && rightBlack) {
    //both black, could be the finish line
    if (blackStart == 0) {
      blackStart = millis();
    }

    if (millis() - blackStart >= FINISH_TIME) {
      finishRun();
    } else {
      setMotors(LEFT_FORWARD, RIGHT_FORWARD);
    }
  } else {
    blackStart = 0;

    if (leftBlack) {
      setMotors(STEER_INNER, STEER_OUTER);
    } else if (rightBlack) {
      setMotors(STEER_OUTER, STEER_INNER);
    } else {
      setMotors(LEFT_FORWARD, RIGHT_FORWARD);
    }
  }
}

//Live distance and time on the LCD
void updateScreen() {
  lcd.setCursor(0, 0);
  lcd.print(distance, 1);
  lcd.print(" cm   ");
  lcd.setCursor(0, 1);
  lcd.print(getTime(), 1);
  lcd.print(" s   ");
}

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(LEFT_SENSOR, INPUT);
  pinMode(RIGHT_SENSOR, INPUT);
  pinMode(ENCODER, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER), countPulse, RISING);

  lcd.begin(16, 2);
  delay(3000);
  startTime = millis();
  pwmStart = micros();
}

void loop() {
  if (finished) {
    setMotors(0, 0);
    updateMotors();
    return;
  }

  distance = getDistance();

  if (stopDone == false && distance >= STOP_CM) {
    stopAt280();
  }

  followLine();
  updateMotors();

  //update the screen 4 times a second
  if (millis() - lastScreen >= 250) {
    lastScreen = millis();
    updateScreen();
  }
}
