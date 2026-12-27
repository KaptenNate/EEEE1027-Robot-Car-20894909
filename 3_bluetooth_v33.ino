#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

//Motor pins
const int IN1 = A1;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = 13;

//Motors
int leftSpeed = 0;
int rightSpeed = 0;
unsigned long pwmStart = 0;

int speed = 150;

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

//Week 3 task 4: does what the letter from the phone says
void runCommand(char command) {
  command = toupper(command);
  int slow = speed / 2;  //inside wheel when turning

  if (command >= '0' && command <= '9') {
    //0 to 9 changes the speed
    speed = map(command - '0', 0, 9, 80, 230);
  } else if (command == 'Q') {
    speed = 255;
  } else if (command == 'F') {
    //forward
    setMotors(speed, speed);
  } else if (command == 'B') {
    //back
    setMotors(-speed, -speed);
  } else if (command == 'L') {
    //spin left
    setMotors(-speed, speed);
  } else if (command == 'R') {
    //spin right
    setMotors(speed, -speed);
  } else if (command == 'G') {
    //forward left
    setMotors(slow, speed);
  } else if (command == 'I') {
    //forward right
    setMotors(speed, slow);
  } else if (command == 'H') {
    //back left
    setMotors(-slow, -speed);
  } else if (command == 'J') {
    //back right
    setMotors(-speed, -slow);
  } else if (command == 'S') {
    //stop
    setMotors(0, 0);
  }
}

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  Serial.begin(9600);  //HC-05
  lcd.begin(16, 2);
  lcd.print("BT Ready");
  pwmStart = micros();
}

void loop() {
  if (Serial.available() > 0) {
    char command = Serial.read();
    runCommand(command);
  }

  updateMotors();
}
