#define LEFT_FWD_LEVEL  LOW
#define RIGHT_FWD_LEVEL LOW

// True when the last command was "both motors off". The gyro uses this to know when the bot is still.
bool motorsIdle = true;

void motorInit(){
  pinMode(DIR1, OUTPUT);
  pinMode(PWM1, OUTPUT);
  pinMode(DIR2, OUTPUT);
  pinMode(PWM2, OUTPUT);

  digitalWrite(DIR1, LOW);
  digitalWrite(DIR2, LOW);
  analogWrite(PWM1, 0);
  analogWrite(PWM2, 0);
}

void moveMotor(int leftSpeed, int rightSpeed) {
  leftSpeed = leftSpeed * 0.9425;

  leftSpeed  = constrain(leftSpeed,  -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  motorsIdle = (leftSpeed == 0 && rightSpeed == 0);

  // Left motor = channel 2
  if (leftSpeed >= 0) {
    digitalWrite(DIR1, LEFT_FWD_LEVEL);
    analogWrite(PWM1, leftSpeed);
  } else {
    digitalWrite(DIR1, !LEFT_FWD_LEVEL);
    analogWrite(PWM1, -leftSpeed);
  }

  // Right motor = channel 1
  if (rightSpeed >= 0) {
    digitalWrite(DIR2, RIGHT_FWD_LEVEL);
    analogWrite(PWM2, rightSpeed);
  } else {
    digitalWrite(DIR2, !RIGHT_FWD_LEVEL);
    analogWrite(PWM2, -rightSpeed);
  }
}
