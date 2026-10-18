//VL53L0X FR;
//VL53L0X FL;
VL53L0X R;
VL53L0X L;

void VL53LDK_init() {
  pinMode(VSHUT_FR, OUTPUT);
  //pinMode(VSHUT_FL, OUTPUT);
  pinMode(VSHUT_R, OUTPUT);
  pinMode(VSHUT_L, OUTPUT);

  digitalWrite(VSHUT_FR, LOW);
  //digitalWrite(VSHUT_FL, LOW);
  digitalWrite(VSHUT_R, LOW);
  digitalWrite(VSHUT_L, LOW);

  // FR Sensor Initialization
  //digitalWrite(VSHUT_FR, HIGH);
  //delay(100);

  //FR.init();
  //FR.setAddress(FR_addr);

  //digitalWrite(VSHUT_FL, HIGH);
  //delay(500);

  // FL Sensor Initialization
  //FL.init();
  //FL.setAddress(FL_addr);

  digitalWrite(VSHUT_R, HIGH);
  delay(100);

  // R Sensor Initialization
  R.init();
  R.setAddress(R_addr);

  digitalWrite(VSHUT_L, HIGH);
  delay(500);

  // L Sensor Initialization
  L.init();
  L.setAddress(L_addr);

  delay(100);

  //FR.startContinuous();
  //FL.startContinuous();
  R.startContinuous();
  L.startContinuous();
}