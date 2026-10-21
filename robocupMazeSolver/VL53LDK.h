VL53L0X FR;
VL53L0X FL;
VL53L0X R;
VL53L0X L;

#define TOF_COUNT 4
#define TOF_FR 0
#define TOF_FL 1
#define TOF_R  2
#define TOF_L  3

VL53L0X* const tof[TOF_COUNT]      = { &FR,      &FL,      &R,      &L      };
const uint8_t  tofXshut[TOF_COUNT] = { VSHUT_FR, VSHUT_FL, VSHUT_R, VSHUT_L };
const uint8_t  tofAddr[TOF_COUNT]  = { FR_addr,  FL_addr,  R_addr,  L_addr  };
const char*    tofName[TOF_COUNT]  = { "FR",     "FL",     "R",     "L"     };

uint8_t tofFailMask = 0;

bool VL53LDK_init() {
  for (int i = 0; i < TOF_COUNT; i++) {
    pinMode(tofXshut[i], OUTPUT);
    digitalWrite(tofXshut[i], LOW);
  }
  delay(10);

  tofFailMask = 0;

  for (int i = 0; i < TOF_COUNT; i++) {
    *tof[i] = VL53L0X();

    digitalWrite(tofXshut[i], HIGH);
    delay(10);

    tof[i]->setTimeout(100);
    if (!tof[i]->init()) {
      digitalWrite(tofXshut[i], LOW);
      tofFailMask |= (1 << i);
      Serial.print("ToF "); Serial.print(tofName[i]); Serial.println(" init FAILED");
      continue;
    }
    tof[i]->setAddress(tofAddr[i]);
    tof[i]->startContinuous();
  }

  return tofFailMask == 0;
}

uint16_t readTof(uint8_t i) {
  int16_t mm = tof[i]->readRangeContinuousMillimeters();
  bool timedOut = tof[i]->timeoutOccurred();   
  uint8_t i2cStatus = tof[i]->last_status;     
  if (timedOut || i2cStatus != 0 || mm == 65535) {
    if (!(tofFailMask & (1 << i))) {           
      Serial.print("ToF "); Serial.print(tofName[i]);
      Serial.print(timedOut ? " TIMED OUT" : " NOT ANSWERING");
      Serial.print(" (I2C status "); Serial.print(i2cStatus); Serial.println(")");
    }
    tofFailMask |= (1 << i);
  }

  if(i == TOF_L){
    mm = mm-50;
  }if(i == TOF_FR){
    mm = mm-50;
  }

  mm = constrain(mm, 0, 8191);
  return mm;
}

bool tofRecoverIfNeeded() {
  static unsigned long lastAttempt = 0;
  if (tofFailMask == 0) return false;
  if (millis() - lastAttempt < 500) return true;
  lastAttempt = millis();

  Serial.print("Re-initialising ToF sensors, fail mask 0b");
  Serial.println(tofFailMask, BIN);
  VL53LDK_init();
  return tofFailMask != 0;
}

bool getRightWall(){
  if(readTof(TOF_R)<wallThreshold){
    return true;
  }else{
    return false;
  }
}

bool getLeftWall(){
  if(readTof(TOF_L)<wallThreshold){
    return true;
  }else{
    return false;
  }
}

bool getFrontWall(){
  if(readTof(TOF_FL)<frontWallThreshold || readTof(TOF_FR)<frontWallThreshold){
    return true;
  }else{
    return false;
  }
}
