#define IMU_ADDRESS 0x68
MPU6886 IMU;

calData calib = { 0 };
AccelData accelData;
GyroData gyroData;

unsigned long lastGyroTime = 0;

volatile float gyroZ = 0;    // deg/s, bias removed and scale corrected
volatile float angleZ = 0;   // deg, integrated heading

float gyroOffsetZ = 0;       // bias, in raw gyro units (deg/s before scaling)

// ---------- Stillness detection + live bias tracking ----------
int stillPosL = 0;
int stillPosR = 0;
unsigned long stillSince = 0;

float biasSum = 0;
int biasCount = 0;
unsigned long biasWindowStart = 0;

void calcOffsetZ(){
  unsigned long time = micros();
  float sum = 0;
  float samples = 0;
  while(time + 10000000>micros()){
    IMU.update();
    IMU.getGyro(&gyroData);
    sum += gyroData.gyroZ;
    samples++;
  }

  gyroOffsetZ = sum/samples;
}

// The bot counts as still when the motors are off, neither encoder has changed for
// STILL_CONFIRM_MS, and the gyro isn't reporting real rotation (e.g. being picked up and turned).
bool robotIsStill(){
  unsigned long now = millis();
  int posL = pos[MOT_L];
  int posR = pos[MOT_R];

  bool moving = !motorsIdle
             || posL != stillPosL
             || posR != stillPosR
             || fabsf(gyroZ) > STILL_MAX_RATE;

  if (moving) {
    stillPosL = posL;
    stillPosR = posR;
    stillSince = now;
    return false;
  }
  return (now - stillSince) >= STILL_CONFIRM_MS;
}

// Fix 1: while still, the gyro should read exactly zero, so whatever it averages IS the bias.
// Each finished window nudges gyroOffsetZ a little towards that average, so the bias follows
// the board as it warms up instead of staying at the cold-boot value.
void trackBias(float rawZ){
  if (biasCount == 0) biasWindowStart = millis();
  biasSum += rawZ;
  biasCount++;

  if (millis() - biasWindowStart >= BIAS_WINDOW_MS) {
    if (biasCount >= BIAS_MIN_SAMPLES) {
      float windowMean = biasSum / biasCount;
      if (fabsf(windowMean - gyroOffsetZ) <= BIAS_MAX_JUMP) {
        gyroOffsetZ += BIAS_BLEND * (windowMean - gyroOffsetZ);
      }
    }
    biasSum = 0;
    biasCount = 0;
  }
}

void resetBiasWindow(){
  biasSum = 0;
  biasCount = 0;
}

float getGyroZ(){
  IMU.update();
  IMU.getGyro(&gyroData);
  gyroZ = (gyroData.gyroZ - gyroOffsetZ) * GYRO_SCALE;
  return gyroZ;
}

float getAngleZ() {
  unsigned long now = micros();
  float dt = (unsigned long)(now - lastGyroTime) / 1000000.0f;
  lastGyroTime = now;

  IMU.update();
  IMU.getGyro(&gyroData);
  float rawZ = gyroData.gyroZ;

  gyroZ = (rawZ - gyroOffsetZ) * GYRO_SCALE;

  if (robotIsStill()) {
    // Fix 2: a bot that isn't moving isn't rotating, so don't integrate (anything here is drift)
    trackBias(rawZ);
    return angleZ;
  }

  resetBiasWindow();
  angleZ += gyroZ * dt;
  return angleZ;
}

void gyroInit(){
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x80);
  Wire.endTransmission();

  delay(100);

  int err = IMU.init(calib, IMU_ADDRESS);
  if (err != 0) {
    logOut.print("Error initializing IMU: ");
    logOut.println(err);
  }

  IMU.setGyroLPF(50);

  calcOffsetZ();

  lastGyroTime = micros();
}
