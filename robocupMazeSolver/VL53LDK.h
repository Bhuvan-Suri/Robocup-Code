VL53L0X tofFrontRight;
VL53L0X tofFrontLeft;
VL53L0X tofRight;
VL53L0X tofLeft;

#define TOF_COUNT 4
#define TOF_FR 0
#define TOF_FL 1
#define TOF_R  2
#define TOF_L  3

#define TOF_STALE_MS 150   // no new reading from a sensor for this long = count it as failed

VL53L0X* const tof[TOF_COUNT]      = { &tofFrontRight, &tofFrontLeft, &tofRight, &tofLeft };
const uint8_t  tofXshut[TOF_COUNT] = { VSHUT_FR,       VSHUT_FL,      VSHUT_R,   VSHUT_L  };
const uint8_t  tofAddr[TOF_COUNT]  = { FR_ADDR,        FL_ADDR,       R_ADDR,    L_ADDR   };
const char*    tofName[TOF_COUNT]  = { "FR",           "FL",          "R",       "L"      };
const int      tofOffset[TOF_COUNT] = { TOF_OFFSET_FR, TOF_OFFSET_FL, TOF_OFFSET_R, TOF_OFFSET_L };

uint8_t tofFailMask = 0;

// Latest reading from each sensor (offsets already applied).
// readTof() returns these instantly instead of waiting for the next measurement.
uint16_t      tofCache[TOF_COUNT]   = { 8191, 8191, 8191, 8191 };
unsigned long tofLastNew[TOF_COUNT] = { 0, 0, 0, 0 };

bool tofInit() {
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
    tofLastNew[i] = millis();
  }

  return tofFailMask == 0;
}

void tofMarkFailed(uint8_t i, const char* why) {
  if (!(tofFailMask & (1 << i))) {
    Serial.print("ToF "); Serial.print(tofName[i]);
    Serial.print(" "); Serial.print(why);
    Serial.print(" (I2C status "); Serial.print(tof[i]->last_status); Serial.println(")");
  }
  tofFailMask |= (1 << i);
}

// Checks ONE sensor and stores a new reading if it has one.
// This is what readRangeContinuousMillimeters() does internally, minus the waiting:
// if there's no new measurement yet, it keeps the cached one and returns.
void tofPollOne(uint8_t i) {
  if (tofFailMask & (1 << i)) return;

  uint8_t ready = tof[i]->readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07;
  if (tof[i]->last_status != 0) { tofMarkFailed(i, "NOT ANSWERING"); return; }

  if (!ready) {
    if (millis() - tofLastNew[i] > TOF_STALE_MS) tofMarkFailed(i, "TIMED OUT");
    return;
  }

  int mm = tof[i]->readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
  tof[i]->writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  if (tof[i]->last_status != 0) { tofMarkFailed(i, "NOT ANSWERING"); return; }

  mm += tofOffset[i];   // per-sensor mounting offsets, set in calibration_values.h

  tofCache[i]   = constrain(mm, 0, 8191);
  tofLastNew[i] = millis();
}

// Polls all four. Called from update() so the cache stays fresh during turns, delays etc.
void tofPoll() {
  for (uint8_t i = 0; i < TOF_COUNT; i++) tofPollOne(i);
}

// Never blocks: returns the newest reading this sensor has produced
uint16_t readTof(uint8_t i) {
  tofPollOne(i);
  return tofCache[i];
}

bool tofRecoverIfNeeded() {
  static unsigned long lastAttempt = 0;
  if (tofFailMask == 0) return false;
  if (millis() - lastAttempt < 500) return true;
  lastAttempt = millis();

  Serial.print("Re-initialising ToF sensors, fail mask 0b");
  Serial.println(tofFailMask, BIN);
  tofInit();
  return tofFailMask != 0;
}

bool getRightWall(){
  return readTof(TOF_R) < WALL_THRESHOLD;
}

bool getLeftWall(){
  return readTof(TOF_L) < WALL_THRESHOLD;
}

bool getFrontWall(){
  return readTof(TOF_FL) < FRONT_WALL_THRESHOLD || readTof(TOF_FR) < FRONT_WALL_THRESHOLD;
}
