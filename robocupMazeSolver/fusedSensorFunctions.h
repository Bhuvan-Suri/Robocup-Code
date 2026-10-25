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

// ---------- Side-wall heading reference ----------
// While driving beside a straight wall, the slope of (side distance vs distance travelled)
// gives the bot's REAL angle to that wall. Comparing it with what the gyro claimed over the
// same stretch gives the gyro's error, which then gets corrected. This keeps the gyro honest
// whenever there are walls, so it's still accurate when the bot reaches an open area.

// Least-squares straight line through (x, y) points
struct LineFit {
  int n;
  float sumX, sumY, sumXX, sumXY, sumYY;

  void reset(){ n = 0; sumX = sumY = sumXX = sumXY = sumYY = 0; }

  void add(float x, float y){
    n++;
    sumX += x;  sumY += y;
    sumXX += x * x;  sumXY += x * y;  sumYY += y * y;
  }

  float slope(){
    float den = n * sumXX - sumX * sumX;
    return (den > 0) ? (n * sumXY - sumX * sumY) / den : 0;
  }

  // Typical distance of the points from the fitted line (mm). Big = not one straight wall.
  float rmsResidual(){
    if (n == 0) return 0;
    float b = slope();
    float a = (sumY - b * sumX) / n;
    float sse = sumYY - a * sumY - b * sumXY;
    return sqrtf(fmaxf(sse, 0.0f) / n);
  }
};

LineFit wallFitL;
LineFit wallFitR;
int   wallRefMode = -1;                 // -1 = no wall, 0 = both, 1 = left, 2 = right
float wallRefStartMm = 0;
float wallRefTarget = 0;
float wallRefHeadingSum = 0;
int   wallRefHeadingCount = 0;
unsigned long wallRefLastStampL = 0;
unsigned long wallRefLastStampR = 0;

float odometerMm(){
  return (odoTicks[MOT_L] + odoTicks[MOT_R]) / 2.0f * mmPerTick;
}

void wallRefReset(int mode){
  wallRefMode = mode;
  wallRefStartMm = odometerMm();
  wallRefTarget = targetHeading;
  wallRefHeadingSum = 0;
  wallRefHeadingCount = 0;
  wallFitL.reset();
  wallFitR.reset();
}

// Called every straight-driving loop. Uses any side wall it can see, even during gyro-only moves.
void trackWallHeading(int distL, int distR){
  bool refL = distL < ALIGN_TRUST_DIST;
  bool refR = distR < ALIGN_TRUST_DIST;
  int mode = (refL && refR) ? 0 : refL ? 1 : refR ? 2 : -1;

  if (mode != wallRefMode || targetHeading != wallRefTarget) wallRefReset(mode);
  if (mode == -1) return;

  float travelled = odometerMm() - wallRefStartMm;
  if (travelled < 0) { wallRefReset(mode); return; }

  // Only add a point when the sensor has produced a NEW reading
  bool added = false;
  if (refL && tofLastNew[TOF_L] != wallRefLastStampL) {
    wallRefLastStampL = tofLastNew[TOF_L];
    wallFitL.add(travelled, distL);
    added = true;
  }
  if (refR && tofLastNew[TOF_R] != wallRefLastStampR) {
    wallRefLastStampR = tofLastNew[TOF_R];
    wallFitR.add(travelled, distR);
    added = true;
  }
  if (added) {
    wallRefHeadingSum += angleZ - targetHeading;
    wallRefHeadingCount++;
  }

  if (travelled < WALL_REF_TRAVEL) return;

  // Real angle to the walls. Positive = rotated right (same convention as turns):
  // the left wall getting further away, or the right wall getting closer, means it's pointing right.
  bool okL = refL && wallFitL.n >= WALL_REF_MIN_SAMPLES && wallFitL.rmsResidual() <= WALL_REF_MAX_RESIDUAL;
  bool okR = refR && wallFitR.n >= WALL_REF_MIN_SAMPLES && wallFitR.rmsResidual() <= WALL_REF_MAX_RESIDUAL;
  float angleL =  atanf(wallFitL.slope()) * 180.0 / PI;
  float angleR = -atanf(wallFitR.slope()) * 180.0 / PI;

  float realAngle;
  if (okL && okR) {
    if (fabsf(angleL - angleR) > WALL_REF_MAX_DISAGREE) {
      logOut.println("[WALLREF] Left and right walls disagree, skipped");
      wallRefReset(mode);
      return;
    }
    realAngle = (angleL + angleR) / 2.0;
  } else if (okL) {
    realAngle = angleL;
  } else if (okR) {
    realAngle = angleR;
  } else {
    logOut.println("[WALLREF] Wall not straight/clean enough, skipped");
    wallRefReset(mode);
    return;
  }

  realAngle *= SIDE_WALL_ANGLE_SIGN;
  float gyroAngle = wallRefHeadingSum / wallRefHeadingCount;   // what the gyro said over the same stretch
  float gyroError = gyroAngle - realAngle;

  logOut.print("[WALLREF] Real ");
  logOut.print(realAngle, 2);
  logOut.print(" deg, gyro said ");
  logOut.print(gyroAngle, 2);
  if (fabsf(gyroError) <= WALL_REF_MAX_CORR) {
    angleZ -= WALL_REF_BLEND * gyroError;
    logOut.print(" -> corrected gyro by ");
    logOut.println(-WALL_REF_BLEND * gyroError, 2);
  } else {
    logOut.println(" -> error too big, ignored");
  }

  wallRefReset(mode);
}

void update(bool transmit = true){
  updateFloorColour();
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
      logOut.print("[TOF] Sensor failure, mask 0x");
      logOut.print(tofFailMask, HEX);
      logOut.println(". Stopping motors and recovering.");
      tofWasFailing = true;
    }
    moveMotor(0, 0);
    tofRecoverIfNeeded();
  } else if (tofWasFailing) {
    logOut.println("[TOF] Sensors recovered");
    tofWasFailing = false;
  }
}

void delayWithUpdates(unsigned long _millis){
  unsigned long start = millis();
  while (millis() - start < _millis) {   // overflow-safe form
    update();
  }
}

void stopAndSettle(){
  moveMotor(0, 0);
  delayWithUpdates(SETTLE_MS);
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

  logOut.print("[TURN] Turning ");
  logOut.print(degrees);
  logOut.print(" deg, to heading ");
  logOut.println(goal, 1);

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
  logOut.print("[TURN] Done, angle ");
  logOut.print(angleZ, 1);
  logOut.print(" (target ");
  logOut.print(goal, 1);
  logOut.println(")");
}


bool handleFloorTile() {
  return false;

  FloorColour tile = pendingFloorTile;

  // Consume the queued event before performing any actions
  floorTilePending = false;
  prevFloorColour = tile;

  switch (tile) {
    case COLOUR_WHITE:
      return false;

    case COLOUR_BLUE: {
      moveMotor(0, 0);
      delayWithUpdates(SETTLE_MS);

      logOut.println("[TILE] Blue - waiting 5 seconds");

      flashLED(LED_0, 50);
      flashLED(LED_1, 50);

      unsigned long waitStart = millis();

      while (millis() - waitStart < 5000) {
        update();

        // Detect black either through a queued event or the current colour.
        if (
          (floorTilePending && pendingFloorTile == COLOUR_BLACK) ||
          floorColour == COLOUR_BLACK
        ) {
          floorTilePending = false;
          prevFloorColour = COLOUR_BLACK;

          logOut.println("[TILE] Black detected during blue wait - U-turn");

          moveMotor(0, 0);
          delayWithUpdates(SETTLE_MS);

          flashLED(LED_0, 50);
          flashLED(LED_1, 50);

          turnBot(180);
          return true;
        }
      }

      logOut.println("[TILE] Blue wait complete");
      return false;
    }

    case COLOUR_BLACK:
      moveMotor(0, 0);
      delayWithUpdates(SETTLE_MS);

      logOut.println("[TILE] Black - U-turn");

      flashLED(LED_0, 50);
      flashLED(LED_1, 50);

      turnBot(180);
      return true;
  }

  return false;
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
    wallRefReset(-1);   // don't join a wall measurement across a stop/turn
  }

  trackWallHeading(distL, distR);

  if (mode != lastMoveMode) {
    logOut.print("[MOVE] Steering by ");
    logOut.println(mode == 0 ? "both walls" : mode == 1 ? "left wall" : mode == 2 ? "right wall" : "gyro only");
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

  logOut.print("[MOVE] Driving ");
  logOut.print(mmDistance);
  logOut.println("mm");

  while (true) {
    float avgTicks = (pos[MOT_L] + pos[MOT_R]) / 2.0f;
    float mm = avgTicks * mmPerTick;

    if (mm >= mmDistance) {
      logOut.println("[MOVE] Distance reached");
      break;
    }
    if (getFrontWall()) {
      logOut.print("[MOVE] Front wall, stopped after ");
      logOut.print(mm, 0);
      logOut.println("mm");
      break;
    }

    moveStraightAligned(true, true);   // gyro only for fixed-distance moves

    updateFloorColour();

    if(handleFloorTile()){break;}
  }

  moveMotor(0, 0);
}
