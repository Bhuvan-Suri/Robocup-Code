#define kp_turn 5.5
#define ki_turn 3
#define kd_turn 0.45

static unsigned long lastUpdate = 0;

int lastErrorMove = 0;
unsigned long lastTimeMove= = 0;

char lineBuf[24];

#define baseMoveSpeed 150
#define kp_move 1
#define ki_move 1
#define kd_move 1

void update(){
  getAngleZ();

  if (millis() - lastUpdate >= 50) {
    lastUpdate = millis();

    Serial.print("ENC FL:"); Serial.print(pos[mot_FL]);
    Serial.print(" FR:");    Serial.print(pos[mot_FR]);
    Serial.print(" BL:");    Serial.print(pos[mot_BL]);
    Serial.print(" BR:");    Serial.print(pos[mot_BR]);

    Serial.print(" | ANG:"); Serial.println(AngleZ, 2);

    //Serial.print(" | DIST FR:"); Serial.print(FR.readRangeContinuousMillimeters());
    //Serial.print(" | DIST L:");         Serial.print(L.readRangeContinuousMillimeters());
    //Serial.print(" R:");         Serial.println(R.readRangeContinuousMillimeters());
  }
}

void delayWithUpdates(unsigned long _millis){
  unsigned long currTime = millis();
  while(millis()<currTime+_millis){
    update();
  }
}

void turnBot(int degrees){
  update();
  AngleZ = 0;

  unsigned long lastTime = micros();
  unsigned long currTime = 0;
  float error = degrees - AngleZ;
  float lastError = error;

  float P = 0;
  float I = 0;
  float I_sum = 0;
  float D = 0;

  float dt = 0;

  int PID = 0;

  while(abs(degrees-AngleZ)>=2.0 /*|| abs(gyroZ) > 15.0*/){
    update();
    currTime = micros();
    dt = (currTime-lastTime)/1000000.0;

    error = AngleZ - degrees;

    P = error*kp_turn;
    I_sum += error * dt;
    I = I_sum*ki_turn;
    I = constrain(I, -50.0, 50.0);
    D = ((error-lastError)/dt)*kd_turn;

    PID = P+I+D;

    moveMotor(PID, -PID);

    lastError = error;
    lastTime = currTime;
  }

  moveMotor(0, 0);
}

void moveStraightAligned(bool leftAligned = false, bool rightAligned = false){
  int error = R.readRangeContinuousMillimeters()-L.readRangeContinuousMillimeters();

  float P = 0;
  float I = 0;
  float I_sum = 0;
  float D = 0;

  float dt = (micros()-lastTimeMove)/1000000.0;

  P = error*kp_move;
  I_sum += error * dt;
  I = I_sum*ki_move;
  I = I, -50.0, 50.0;
  D = ((error-lastErrorMove)/dt)*kd_move;

  float PID = P+I+D;

  PID = constrain(PID, -50.0, 50.0)

  lastErrorMove = Error;

  moveMotor(baseMoveSpeed+PID, baseMoveSpeed-PID);

  lastTimeMove = micros();
}


