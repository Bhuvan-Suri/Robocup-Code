#define MAX_CHAINED_TURNS 3

bool rightWallFollow = false;
bool leftWallFollow = false;

void logWalls(bool left, bool front, bool right){
  SerialBT.print("[SENSE] L:");
  SerialBT.print(left);
  SerialBT.print(" F:");
  SerialBT.print(front);
  SerialBT.print(" R:");
  SerialBT.println(right);
}

bool startup(){
  if(digitalRead(BUTTON_PIN_L)){
    leftWallFollow = true;
    rightWallFollow = false;
    SerialBT.println("[START] Left button pressed -> LEFT wall follow mode");
    return true;
  }else if (digitalRead(BUTTON_PIN_R)){
    rightWallFollow = true;
    leftWallFollow = false;
    SerialBT.println("[START] Right button pressed -> RIGHT wall follow mode");
    return true;
  }
  return false;
}

bool followSideOpen(bool left, bool right){ return leftWallFollow ? !left : !right; }
int  followTurn(){ return leftWallFollow ? -90 : 90; }
const char* followName(){ return leftWallFollow ? "LEFT" : "RIGHT"; }

int chooseTurn(bool left, bool front, bool right){
  if(leftWallFollow){
    if(!left)  return -90;
    if(!front) return 0;
    if(!right) return 90;
    return 180;
  }else{
    if(!right) return 90;
    if(!front) return 0;
    if(!left)  return -90;
    return 180;
  }
}

// Kill the motors and let the bot actually come to rest before doing anything else
void stopAndSettle(){
  moveMotor(0, 0);
  delayWithUpdates(SETTLE_MS);
}

// Averages a few fresh readings from the front pair (each new ToF reading takes ~33ms)
void readFrontAvg(float &fl, float &fr){
  float sumL = 0, sumR = 0;
  for(int k = 0; k < FRONT_SQUARE_SAMPLES; k++){
    delayWithUpdates(35);
    sumL += readTof(TOF_FL);
    sumR += readTof(TOF_FR);
  }
  fl = sumL / FRONT_SQUARE_SAMPLES;
  fr = sumR / FRONT_SQUARE_SAMPLES;
}

// Small on-the-spot rotation to an absolute gyro angle.
// Same direction convention as turnBot: moveMotor(-x, +x) makes angleZ increase.
void rotateInPlaceTo(float goal){
  unsigned long start = millis();
  while(millis() - start < SQUARE_TIMEOUT_MS){
    update(false);
    float err = goal - angleZ;
    if(fabsf(err) <= SQUARE_ANGLE_TOL) break;

    float u = constrain(err * SQUARE_KP, -SQUARE_MAX_SPEED, SQUARE_MAX_SPEED);
    if(fabsf(u) < SQUARE_MIN_SPEED) u = (u > 0) ? SQUARE_MIN_SPEED : -SQUARE_MIN_SPEED;
    moveMotor(-u, u);
  }
  moveMotor(0, 0);
}

// Rotates on the spot until FL and FR read the same, i.e. the bot is parallel to the wall ahead.
// Every measurement also re-references the gyro to the wall: the bot's real heading is
// targetHeading + (measured angle to the wall), which wipes out any drift built up since the last wall.
void squareToFrontWall(){
  SerialBT.println("[DO]    Squaring up to front wall");

  for(int attempt = 0; attempt < FRONT_SQUARE_MAX_TRIES; attempt++){
    float fl, fr;
    readFrontAvg(fl, fr);
    float diff = fr - fl;

    SerialBT.print("[SQUARE] FL:");
    SerialBT.print(fl, 1);
    SerialBT.print(" FR:");
    SerialBT.print(fr, 1);
    SerialBT.print(" diff:");
    SerialBT.println(diff, 1);

    if(fl > FRONT_SQUARE_MAX_DIST || fr > FRONT_SQUARE_MAX_DIST || fabsf(diff) > FRONT_SQUARE_MAX_DIFF){
      SerialBT.println("[SQUARE] Front sensors aren't both on one flat wall, skipping");
      return;
    }

    // tan(angle) = difference / spacing. Positive = rotated right of square (FL closer than FR)
    float angleOff = FRONT_SQUARE_SIGN * atan2f(diff, FRONT_SENSOR_SPACING) * 180.0 / PI;

    // Use the MEASURED angle, not "exactly square". Assuming zero would bake up to the
    // tolerance (about 2.5 deg at 3mm) straight into the gyro every time it squares up.
    angleZ = targetHeading + angleOff;

    if(fabsf(diff) <= FRONT_SQUARE_TOL){
      SerialBT.print("[SQUARE] Parallel (");
      SerialBT.print(angleOff, 1);
      SerialBT.println(" deg). Gyro referenced to wall");
      return;
    }

    SerialBT.print("[SQUARE] Off by ");
    SerialBT.print(angleOff, 1);
    SerialBT.println(" deg, gyro referenced, rotating");
    rotateInPlaceTo(targetHeading);
  }

  SerialBT.println("[SQUARE] Didn't get within tolerance, but gyro is still referenced to the wall");
}

// Drive forward/backward until the closest front sensor reads FRONT_CENTER_DIST.
// Uses the closer of the two sensors so a slightly angled bot keeps its nearest corner off the wall.
void alignToFrontWall(){
  SerialBT.println("[DO]    Aligning distance to front wall before turning");
  unsigned long start = millis();
  int dist = 0;

  while(millis() - start < FRONT_ALIGN_TIMEOUT_MS){
    update(false);
    dist = min((int)readTof(TOF_FL), (int)readTof(TOF_FR));
    int error = dist - FRONT_CENTER_DIST;   // positive = too far, drive forward

    if(abs(error) <= FRONT_ALIGN_TOL) break;

    int speed = constrain(error * FRONT_ALIGN_KP, -FRONT_ALIGN_MAX_SPEED, FRONT_ALIGN_MAX_SPEED);
    if(abs(speed) < FRONT_ALIGN_MIN_SPEED) speed = (speed > 0) ? FRONT_ALIGN_MIN_SPEED : -FRONT_ALIGN_MIN_SPEED;
    moveMotor(speed, speed);
  }

  moveMotor(0, 0);
  SerialBT.print("[DONE]  Front distance: ");
  SerialBT.print(dist);
  SerialBT.println("mm");
}

// Square up and set distance whenever there's a wall ahead to do it against
void alignToFrontWallFull(){
  squareToFrontWall();
  alignToFrontWall();
}

// Executes a turn. After a 90 degree turn it only forces a tile forward if the followed
// side is open (i.e. we're looking back at where we came from). If the followed wall is
// already there, there's nothing to escape from, so it just carries on.
void turnAndEnter(int turn){
  turnBot(turn);

  if(turn == 180){
    SerialBT.println("[DONE]  Turned around");
    return;
  }

  int chained = 0;
  while(true){
    bool left  = getLeftWall();
    bool right = getRightWall();
    bool front = getFrontWall();

    if(!followSideOpen(left, right)){
      logWalls(left, front, right);
      SerialBT.print("[THINK] ");
      SerialBT.print(followName());
      SerialBT.println(" wall present after turn, no forced tile needed");
      return;
    }

    logWalls(left, front, right);
    SerialBT.print("[THINK] ");
    SerialBT.print(followName());
    SerialBT.println(" side open after turn (came from there), forcing 1 tile forward");
    moveStraightAlignedToDistance(TILE_SIZE);

    left  = getLeftWall();
    right = getRightWall();
    front = getFrontWall();

    if(left || right || front) chained = 0; 

    if(!followSideOpen(left, right)){
      logWalls(left, front, right);
      SerialBT.print("[THINK] ");
      SerialBT.print(followName());
      SerialBT.println(" wall found, resuming normal driving");
      return;
    }

    if(chained >= MAX_CHAINED_TURNS){
      logWalls(left, front, right);
      SerialBT.println("[THINK] Too many chained turns (open area?), resuming normal driving");
      return;
    }

    logWalls(left, front, right);
    SerialBT.print("[THINK] ");
    SerialBT.print(followName());
    SerialBT.println(" side still open after the tile, turning again");
    stopAndSettle();
    if(front) alignToFrontWallFull();
    turnBot(followTurn());
    chained++;
    // loop back: re-checks the followed side straight after this turn too
  }
}

// Decide at a junction/corner and execute it
void decideAndTurn(bool left, bool front, bool right){
  stopAndSettle();
  logWalls(left, front, right);
  int turn = chooseTurn(left, front, right);

  SerialBT.print("[THINK] ");
  SerialBT.print(leftWallFollow ? "Left" : "Right");
  SerialBT.print("-follow decision: ");

  switch(turn){
    case -90: SerialBT.println("turn LEFT");             break;
    case 90:  SerialBT.println("turn RIGHT");            break;
    case 180: SerialBT.println("dead end, turn AROUND"); break;
    default:  SerialBT.println("go STRAIGHT");           break;
  }

  if(turn != 0){
    // With a wall ahead: get parallel to it, then set a known distance, so the pivot has room
    if(front) alignToFrontWallFull();
    turnAndEnter(turn);
  }
}

// Drives backwards a set distance, holding targetHeading with the gyro
void reverseDistance(int mmDistance){
  resetEncoderPos();
  unsigned long start = millis();

  while(millis() - start < REVERSE_TIMEOUT_MS){
    update(false);
    float mm = -(pos[MOT_L] + pos[MOT_R]) / 2.0f * mmPerTick;
    if(mm >= mmDistance) break;

    // Turning depends only on (right - left), so the same steering sign works in reverse
    float steer = constrain(KP_HEAD * (targetHeading - angleZ) - KD_HEAD * gyroZ, -MAX_STEER, MAX_STEER);
    moveMotor(-REVERSE_SPEED - steer, -REVERSE_SPEED + steer);
  }
  moveMotor(0, 0);
}

// Blue: drive to the tile centre, wait while flashing the LEDs, then carry on as normal
void handleBlueTile(){
  SerialBT.println("[TILE] Blue: moving to tile centre");
  moveStraightAlignedToDistance(TILE_SIZE / 2 + COLOUR_SENSOR_OFFSET);
  moveMotor(0, 0);

  SerialBT.println("[TILE] Blue: waiting");
  unsigned long start = millis();
  unsigned long lastFlash = 0;
  while(millis() - start < BLUE_WAIT_MS){
    update();
    if(millis() - lastFlash >= BLUE_FLASH_MS){
      lastFlash = millis();
      alterLedState(LED_0);
      alterLedState(LED_1);
    }
  }
  if(ledState0) alterLedState(LED_0);   // make sure both end up off
  if(ledState1) alterLedState(LED_1);

  bool left  = getLeftWall();
  bool right = getRightWall();
  bool front = getFrontWall();
  SerialBT.println("[TILE] Blue: done waiting, deciding where to go");
  decideAndTurn(left, front, right);   // turns if needed; if it's straight, normal driving takes it out
}

// Black: back out to the centre of the tile we came from, then turn around
void handleBlackTile(){
  moveMotor(0, 0);
  SerialBT.println("[TILE] Black: backing out to the previous tile centre");
  int backDistance = TILE_SIZE / 2 - COLOUR_SENSOR_OFFSET;
  if(backDistance > 0) reverseDistance(backDistance);
  stopAndSettle();

  SerialBT.println("[TILE] Black: turning around");
  turnBot(180);
  stopAndSettle();
}

void solveMaze(){
  digitalWrite(LED_BUILTIN, LOW);
  SerialBT.println("[INIT] Waiting for button press to choose mode...");
  while(!startup()){delayWithUpdates(5);}

  SerialBT.println("[INIT] Starting in 1 second. Release the button.");
  delayWithUpdates(1000);   // keeps the gyro (and its bias tracking) running while you let go

  // Whichever way it's facing at the start counts as "straight"
  targetHeading = angleZ;
  resetMovePID();
  SerialBT.println("[INIT] Go! Press either button to stop.");

  bool prevLeft  = getLeftWall();
  bool prevRight = getRightWall();
  bool cruising  = false;   // This is just for debugging otherwise serial output is annoying to parse
  
  TileColour lastTile = confirmedColour;

  while(!digitalRead(BUTTON_PIN_L) && !digitalRead(BUTTON_PIN_R)){
    TileColour tile = getTileColour();
    bool newTile = (tile != lastTile);
    lastTile = tile;

    if(newTile && (tile == TILE_BLUE || tile == TILE_BLACK)){
      if(tile == TILE_BLUE) handleBlueTile();
      else                  handleBlackTile();

      // Re-baseline walls so the new position doesn't look like a wall edge
      prevLeft  = getLeftWall();
      prevRight = getRightWall();
      cruising  = false;
      continue;
    }

    // Front first: it's the one where a few ms of delay means hitting a wall
    bool front = getFrontWall();
    if(front) moveMotor(0, 0);   // stop immediately, before any other sensor reads or logging

    bool left  = getLeftWall();
    bool right = getRightWall();

    bool lostLeft  = prevLeft  && !left;
    bool lostRight = prevRight && !right;
    bool lostFollow = leftWallFollow ? lostLeft  : lostRight;
    bool lostOther  = leftWallFollow ? lostRight : lostLeft;

    if(lostFollow){
      // The wall we're following just ended: centre on the opening, then decide
      logWalls(left, front, right);
      SerialBT.print("[EVENT] Lost ");
      SerialBT.print(followName());
      SerialBT.println(" (followed) wall");
      SerialBT.println("[DO]    Moving half a tile to centre on the opening");
      moveStraightAlignedToDistance(TILE_SIZE / 2);

      left  = getLeftWall();
      right = getRightWall();
      front = getFrontWall();
      decideAndTurn(left, front, right);

      // Re-baseline after the turn so openings beside us now don't count as new edges
      prevLeft  = getLeftWall();
      prevRight = getRightWall();
      cruising = false;
      

    }else if(front){
      // Blocked ahead: corner or dead end
      SerialBT.println("[EVENT] Wall ahead");
      decideAndTurn(left, front, right);

      prevLeft  = getLeftWall();
      prevRight = getRightWall();
      cruising = false;

    }else{
      // The non-followed wall ending is not a decision point, just note it and keep going
      if(lostOther){
        logWalls(left, front, right);
        SerialBT.print("[EVENT] Non-followed wall ended, ignoring (still following ");
        SerialBT.print(followName());
        SerialBT.println(")");
        cruising = false;
      }

      if(!cruising){
        logWalls(left, front, right);
        SerialBT.println("[DO]    Driving straight");
        cruising = true;
      }
      moveStraightAligned(!right, !left);   // (alignLeft, alignRight); both missing = gyro only

      prevLeft  = left;
      prevRight = right;
    }
  }

  while(digitalRead(BUTTON_PIN_L) && digitalRead(BUTTON_PIN_R)){}
  moveMotor(0, 0);
  SerialBT.println("[STOP] Button pressed, exiting solveMaze()");
}
