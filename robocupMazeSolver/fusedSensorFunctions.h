const float mmPerTick = 0.06731984257;
      
// ---------- Logging ----------
#define USB_LOG_MS 50         // USB serial is cheap, keep it fast
#define BT_LOG_MS  200        // Bluetooth: 5 lines/sec is plenty to read on a phone

static unsigned long lastUsbLog = 0;
static unsigned long lastBtLog  = 0;
static bool tofWasFailing = false;
char logBuf[128];

// ---------- Straight-move PID state (renamed so it doesn't clash with turnBot's local I_sum) ----------
float I_sumMove = 0;
int lastErrorMove = 0;
unsigned long lastTimeMove = 0;
int lastMoveMode = -1;        // -1 = none, 0 = centered, 1 = left wall, 2 = right wall

void update(bool transmit = true){
  getAngleZ();

  unsigned long now = millis();
  bool usbDue = (now - lastUsbLog >= USB_LOG_MS);
  bool btDue  = (bool)SerialBT && (now - lastBtLog >= BT_LOG_MS);

  if ((usbDue || btDue) && transmit) {
    // Build the line once, then send it as a single write.
    // Many small SerialBT.print() calls are slow because each one can become its own packet.
    snprintf(logBuf, sizeof(logBuf),
             "ENC L:%ld R:%ld | ANG:%.2f | BTN L:%d R:%d | DIST R:%d FR:%d FL:%d L:%d",
             (long)pos[mot_L], (long)pos[mot_R],
             AngleZ,
             digitalRead(Button_Pin_L), digitalRead(Button_Pin_R),
             (int)readTof(TOF_R), (int)readTof(TOF_FR), (int)readTof(TOF_FL), (int)readTof(TOF_L));

    if (usbDue) { Serial.println(logBuf);   lastUsbLog = now; }
    if (btDue)  { SerialBT.println(logBuf); lastBtLog  = now; }
  }

  if (tofFailMask) {
    if (!tofWasFailing) {
      SerialBT.print("[TOF] Sensor failure, mask 0x");
      SerialBT.print(tofFailMask, HEX);
      SerialBT.println(". Stopping motors and recovering.");
      tofWasFailing = true;
    }
    moveMotor(0, 0);
    tofRecoverIfNeeded();
  } else if (tofWasFailing) {
    SerialBT.println("[TOF] Sensors recovered");
    tofWasFailing = false;
  }
}

void delayWithUpdates(unsigned long _millis){
  unsigned long start = millis();
  while (millis() - start < _millis) {   // overflow-safe form
    update();
  }
}

void turnBot(int degrees){
  update(false);
  AngleZ = 0;

  unsigned long lastTime = micros();
  unsigned long currTime = 0;
  float error = AngleZ - degrees;        
  float lastError = error;

  float P = 0;
  float I = 0;
  float I_sum = 0;
  float D = 0;
  float dt = 0;
  int PID = 0;

  SerialBT.print("[TURN] Turning ");
  SerialBT.print(degrees);
  SerialBT.println(" deg");

  while (abs(degrees - AngleZ) >= 2.0) {
    update(false);
    currTime = micros();
    dt = (currTime - lastTime) / 1000000.0;
    if (dt <= 0) continue;

    error = AngleZ - degrees;

    P = error * kp_turn;
    I_sum += error * dt;
    I = constrain(I_sum * ki_turn, -50.0, 50.0);
    D = ((error - lastError) / dt) * kd_turn;

    PID = P + I + D;
    moveMotor(PID, -PID);

    lastError = error;
    lastTime = currTime;
  }

  moveMotor(0, 0);
  SerialBT.print("[TURN] Done, final angle ");
  SerialBT.println(AngleZ, 1);
}

void resetMovePID(){
  I_sumMove = 0;
  lastErrorMove = 0;
  lastTimeMove = micros();
  lastMoveMode = -1;
}

void moveStraightAligned(bool leftAligned = false, bool rightAligned = false){
  update(false);
  if (tofFailMask) return;   // this is part of the stupid vl53l0x bandaid fix (if sensors fail bot should stop momentarily)

  if (leftAligned && rightAligned) {
    if (lastMoveMode != -1) SerialBT.println("[MOVE] No walls, driving open-loop");
    moveMotor(baseMoveSpeed, baseMoveSpeed);
    lastMoveMode = -1;
    return;
  }

  int mode = leftAligned ? 1 : (rightAligned ? 2 : 0);
  int error = 0;
  if (mode == 0)      error = readTof(TOF_R) - readTof(TOF_L);
  else if (mode == 1) error = WallOffset - readTof(TOF_L);
  else                error = readTof(TOF_R) - WallOffset;

  if (abs(error) > 300) {
    moveMotor(0, 0);
    SerialBT.print("[MOVE] Error too large (");
    SerialBT.print(error);
    SerialBT.println("mm), stopping");
    flashLED(LED_0, 50);
    flashLED(LED_1, 50);
    lastMoveMode = -1;      
    return;
  }

  unsigned long now = micros();
  float dt = (now - lastTimeMove) / 1000000.0;

  bool fresh = (mode != lastMoveMode) || dt > 0.1 || dt <= 0;
  if (fresh) {
    I_sumMove = 0;
    lastErrorMove = error;   
    dt = 0.02;
    SerialBT.print("[MOVE] Aligning to ");
    SerialBT.println(mode == 0 ? "both walls" : (mode == 1 ? "left wall" : "right wall"));
  }

  float P = error * kp_move;
  I_sumMove = constrain(I_sumMove + error * dt, -I_MAX_MOVE, I_MAX_MOVE);
  float I = I_sumMove * ki_move;
  float D = ((error - lastErrorMove) / dt) * kd_move;

  float PID = constrain(P + I + D, -100.0, 100.0);
  moveMotor(baseMoveSpeed - PID, baseMoveSpeed + PID);

  lastErrorMove = error;
  lastTimeMove = now;
  lastMoveMode = mode;
}


//Has been put into code without much testing may not actually work properly:
void moveStraightAlignedToDistance(int mmDistance){
  pos[mot_L] = 0;
  pos[mot_R] = 0;
  resetMovePID();

  SerialBT.print("[MOVE] Driving ");
  SerialBT.print(mmDistance);
  SerialBT.println("mm");

  while (true) {
    float avgTicks = (pos[mot_L] + pos[mot_R]) / 2.0f;
    float mm = avgTicks * mmPerTick;

    if (mm >= mmDistance) {
      SerialBT.println("[MOVE] Distance reached");
      break;
    }
    if (getFrontWall()) {
      SerialBT.print("[MOVE] Front wall, stopped after ");
      SerialBT.print(mm, 0);
      SerialBT.println("mm");
      break;
    }

    moveStraightAligned(true, true);
  }

  moveMotor(0, 0);
}
