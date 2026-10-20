#define IMU_ADDRESS 0x68
MPU6886 IMU; 

calData calib = { 0 };
AccelData accelData;
GyroData gyroData;

volatile unsigned long currTime = 0;
volatile unsigned long lastTime = 0;

volatile float gyro_dt = 0;

volatile float gyroZ = 0;
volatile float AngleZ = 0;

float gyroOffsetZ = 0;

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

float getGyroZ(){
  IMU.update();
  IMU.getGyro(&gyroData);
  gyroZ = gyroData.gyroZ - gyroOffsetZ;
  return gyroZ;
}

float getAngleZ() {
  unsigned long currTime = micros();

  float dt = (unsigned long)(currTime - lastTime) / 1000000.0f;
  lastTime = currTime;

  IMU.update();
  IMU.getGyro(&gyroData);

  gyroZ = gyroData.gyroZ - gyroOffsetZ;
  AngleZ += gyroZ * dt;

  return AngleZ;
}

void gyroInit(){
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x80);
  Wire.endTransmission();

  delay(100);
  
  int err = IMU.init(calib, IMU_ADDRESS);
  if (err != 0) {
    Serial.print("Error initializing IMU: ");
    Serial.println(err);
  }

  IMU.setGyroLPF(50);

  calcOffsetZ();
  currTime = micros();

  lastTime = micros();
}
