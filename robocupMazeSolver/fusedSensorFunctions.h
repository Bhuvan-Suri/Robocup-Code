const float mmPerTick = 0.06731984257;

// ---------- Logging ----------
#define USB_LOG_MS 50         // USB serial is cheap, keep it fast
#define BT_LOG_MS  200        // Bluetooth: 5 lines/sec is plenty to read on a phone

static unsigned long lastUsbLog = 0;
static unsigned long lastBtLog  = 0;
static bool tofWasFailing = false;
char logBuf[140];

// ---------- Heading ----------
// The absolute heading the bot SHOULD be facing, in the same units as angleZ.
// Turns add to this instead of zeroing angleZ, so a turn that ends 2 degrees off
// gets corrected by the straight-line heading hold instead of carrying into the next tile.
float targetHeading = 0;

// ---------- Straight-move state ----------
float headingIntegral = 0;
unsigned long lastTimeMove = 0;
int lastMoveMode = -2;        // -2 = fresh start, -1 = gyro only, 0 = both walls, 1 = left wall, 2 = right wall

void update(bool transmit = true){
  getAngleZ();
  tofPoll();   // grab any new ToF readings, never waits

  unsigned long now = millis();
  bool usbDue = (now - lastUsbLog >= USB_LOG_MS);
  bool btDue  = (bool)SerialBT && (now - lastBtLog >= BT_LOG_MS);

  if ((usbDue || btDue) && transmit) {
    // Uses the cached ToF values, so logging never stalls the loop
    snprintf(logBuf, sizeof(logBuf),
             "ENC L:%ld R:%ld | ANG:%.2f TGT:%.1f | BTN L:%d R:%d | DIST R:%d FR:%d FL:%d L:%d",
             (long)pos[MOT_L], (long)pos[MOT_R],
             (float)angleZ, targetHeading,
             digitalRead(BUTTON_PIN_L), digitalRead(BUTTON_PIN_R),
             (int)tofCache[TOF_R], (int)tofCache[TOF_FR], (int)tofCache[TOF_FL], (int)tofCache[TOF_L]);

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

// Turns by `degrees` relative to where the bot is SUPPOSED to be facing (targetHeading),
// not relative to wherever it happens to be pointing right now.
void turnBot(int degrees){
  update(false);
  targetHeading += degrees;
  float goal = targetHeading;

  unsigned long lastTime = micros();
  unsigned long currTime = 0;
  float error = angleZ - goal;
  float lastError = error;

  float P = 0;
  float I = 0;
  float iSum = 0;
  float D = 0;
  float dt = 0;
  int pid = 0;

  SerialBT.print("[TURN] Turning ");
  SerialBT.print(degrees);
  SerialBT.print(" deg, to heading ");
  SerialBT.println(goal, 1);

  while (fabsf(goal - angleZ) >= 2.0) {
    update(false);
    currTime = micros();
    dt = (currTime - lastTime) / 1000000.0;
    if (dt <= 0) continue;

    error = angleZ - goal;

    P = error * KP_TURN;
    iSum += error * dt;
    I = constrain(iSum * KI_TURN, -50.0, 50.0);
    D = ((error - lastError) / dt) * KD_TURN;

    pid = P + I + D;
    moveMotor(pid, -pid);

    lastError = error;
    lastTime = currTime;
  }

  moveMotor(0, 0);
  SerialBT.print("[TURN] Done, angle ");
  SerialBT.print(angleZ, 1);
  SerialBT.print(" (target ");
  SerialBT.print(goal, 1);
  SerialBT.println(")");
}

void resetMovePID(){
  headingIntegral = 0;
  lastTimeMove = micros();
  lastMoveMode = -2;
}

// Drives forward holding targetHeading with the gyro. Side walls can only tilt that heading
// by up to MAX_HEADING_CORR degrees, so a misleading side reading can't swing the bot into a curve.
// Arguments are the same as before so callers don't change:
//   (false,false) = both walls, (true,false) = left wall only, (false,true) = right wall only, (true,true) = gyro only
void moveStraightAligned(bool leftAligned = false, bool rightAligned = false){
  update(false);
  if (tofFailMask) return;   // this is part of the stupid vl53l0x bandaid fix (if sensors fail bot should stop momentarily)

  int distL = readTof(TOF_L);
  int distR = readTof(TOF_R);

  // Only steer off a wall that's close enough to be one we're actually driving beside.
  // Readings between ALIGN_TRUST_DIST and WALL_THRESHOLD are usually a wall ending or an angled beam.
  bool useLeft  = !rightAligned && distL < ALIGN_TRUST_DIST;
  bool useRight = !leftAligned  && distR < ALIGN_TRUST_DIST;

  // Lateral error in mm (same sign convention as before).
  // Centred mode is halved so all three modes have the same gain and switching between them doesn't jolt.
  float lateral = 0;
  int mode = -1;
  if (useLeft && useRight) { lateral = (distR - distL) / 2.0; mode = 0; }
  else if (useLeft)        { lateral = WALL_OFFSET - distL;   mode = 1; }
  else if (useRight)       { lateral = distR - WALL_OFFSET;   mode = 2; }

  // Outer loop: how far off-centre -> how many degrees to tilt the heading (capped)
  float headingCorr = constrain(lateral * KP_LAT, -MAX_HEADING_CORR, MAX_HEADING_CORR);
  float headingErr  = (targetHeading + headingCorr) - angleZ;

  unsigned long now = micros();
  float dt = (now - lastTimeMove) / 1000000.0;
  bool restart = (lastMoveMode == -2) || dt > 0.1 || dt <= 0;
  if (restart) {
    headingIntegral = 0;
    dt = 0.01;
  }

  if (mode != lastMoveMode) {
    SerialBT.print("[MOVE] Steering by ");
    SerialBT.println(mode == 0 ? "both walls" : mode == 1 ? "left wall" : mode == 2 ? "right wall" : "gyro only");
  }

  // Inner loop: heading PID. D uses the gyro rate directly, which is far cleaner than differencing ToF readings.
  headingIntegral = constrain(headingIntegral + headingErr * dt, -I_MAX_HEAD, I_MAX_HEAD);
  float steer = KP_HEAD * headingErr + KI_HEAD * headingIntegral - KD_HEAD * gyroZ;
  steer = constrain(steer, -MAX_STEER, MAX_STEER);

  moveMotor(BASE_MOVE_SPEED - steer, BASE_MOVE_SPEED + steer);

  lastTimeMove = now;
  lastMoveMode = mode;
}


//Has been put into code without much testing may not actually work properly:
void moveStraightAlignedToDistance(int mmDistance){
  resetEncoderPos();
  resetMovePID();

  SerialBT.print("[MOVE] Driving ");
  SerialBT.print(mmDistance);
  SerialBT.println("mm");

  while (true) {
    float avgTicks = (pos[MOT_L] + pos[MOT_R]) / 2.0f;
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

    moveStraightAligned(true, true);   // gyro only for fixed-distance moves
  }

  moveMotor(0, 0);
}
