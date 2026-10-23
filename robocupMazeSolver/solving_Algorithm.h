#define MAX_CHAINED_TURNS 3

bool rightWallFollow = false;
bool leftWallFollow = false;

void logWalls(bool left, bool front, bool right){
  logOut.print("[SENSE] L:");
  logOut.print(left);
  logOut.print(" F:");
  logOut.print(front);
  logOut.print(" R:");
  logOut.println(right);
}

bool startup(){
  if(digitalRead(BUTTON_PIN_L)){
    leftWallFollow = true;
    rightWallFollow = false;
    logOut.println("[START] Left button pressed -> LEFT wall follow mode");
    return true;
  }else if (digitalRead(BUTTON_PIN_R)){
    rightWallFollow = true;
    leftWallFollow = false;
    logOut.println("[START] Right button pressed -> RIGHT wall follow mode");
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
  logOut.println("[DO]    Squaring up to front wall");

  for(int attempt = 0; attempt < FRONT_SQUARE_MAX_TRIES; attempt++){
    float fl, fr;
    readFrontAvg(fl, fr);
    float diff = fr - fl;

    logOut.print("[SQUARE] FL:");
    logOut.print(fl, 1);
    logOut.print(" FR:");
    logOut.print(fr, 1);
    logOut.print(" diff:");
    logOut.println(diff, 1);

    if(fl > FRONT_SQUARE_MAX_DIST || fr > FRONT_SQUARE_MAX_DIST || fabsf(diff) > FRONT_SQUARE_MAX_DIFF){
      logOut.println("[SQUARE] Front sensors aren't both on one flat wall, skipping");
      return;
    }

    // tan(angle) = difference / spacing. Positive = rotated right of square (FL closer than FR)
    float angleOff = FRONT_SQUARE_SIGN * atan2f(diff, FRONT_SENSOR_SPACING) * 180.0 / PI;

    // Use the MEASURED angle, not "exactly square". Assuming zero would bake up to the
    // tolerance (about 2.5 deg at 3mm) straight into the gyro every time it squares up.
    angleZ = targetHeading + angleOff;

    if(fabsf(diff) <= FRONT_SQUARE_TOL){
      logOut.print("[SQUARE] Parallel (");
      logOut.print(angleOff, 1);
      logOut.println(" deg). Gyro referenced to wall");
      return;
    }

    logOut.print("[SQUARE] Off by ");
    logOut.print(angleOff, 1);
    logOut.println(" deg, gyro referenced, rotating");
    rotateInPlaceTo(targetHeading);
  }

  logOut.println("[SQUARE] Didn't get within tolerance, but gyro is still referenced to the wall");
}

// Drive forward/backward until the closest front sensor reads FRONT_CENTER_DIST.
// Uses the closer of the two sensors so a slightly angled bot keeps its nearest corner off the wall.
void alignToFrontWall(){
  logOut.println("[DO]    Aligning distance to front wall before turning");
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
  logOut.print("[DONE]  Front distance: ");
  logOut.print(dist);
  logOut.println("mm");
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
    logOut.println("[DONE]  Turned around");
    return;
  }

  int chained = 0;
  while(true){
    bool left  = getLeftWall();
    bool right = getRightWall();
    bool front = getFrontWall();

    if(!followSideOpen(left, right)){
      logWalls(left, front, right);
      logOut.print("[THINK] ");
      logOut.print(followName());
      logOut.println(" wall present after turn, no forced tile needed");
      return;
    }

    logWalls(left, front, right);
    logOut.print("[THINK] ");
    logOut.print(followName());
    logOut.println(" side open after turn (came from there), forcing 1 tile forward");
    moveStraightAlignedToDistance(TILE_SIZE);

    left  = getLeftWall();
    right = getRightWall();
    front = getFrontWall();

    if(left || right || front) chained = 0; 

    if(!followSideOpen(left, right)){
      logWalls(left, front, right);
      logOut.print("[THINK] ");
      logOut.print(followName());
      logOut.println(" wall found, resuming normal driving");
      return;
    }

    if(chained >= MAX_CHAINED_TURNS){
      logWalls(left, front, right);
      logOut.println("[THINK] Too many chained turns (open area?), resuming normal driving");
      return;
    }

    logWalls(left, front, right);
    logOut.print("[THINK] ");
    logOut.print(followName());
    logOut.println(" side still open after the tile, turning again");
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

  logOut.print("[THINK] ");
  logOut.print(leftWallFollow ? "Left" : "Right");
  logOut.print("-follow decision: ");

  switch(turn){
    case -90: logOut.println("turn LEFT");             break;
    case 90:  logOut.println("turn RIGHT");            break;
    case 180: logOut.println("dead end, turn AROUND"); break;
    default:  logOut.println("go STRAIGHT");           break;
  }

  if(turn != 0){
    // With a wall ahead: get parallel to it, then set a known distance, so the pivot has room
    if(front) alignToFrontWallFull();
    turnAndEnter(turn);
  }
}

void solveMaze(){
  digitalWrite(LED_BUILTIN, LOW);
  logOut.println("[INIT] Waiting for button press to choose mode...");
  while(!startup()){delayWithUpdates(5);}

  logOut.println("[INIT] Starting in 1 second. Release the button.");
  delayWithUpdates(1000);   // keeps the gyro (and its bias tracking) running while you let go

  // Whichever way it's facing at the start counts as "straight"
  targetHeading = angleZ;
  resetMovePID();
  logOut.println("[INIT] Go! Press either button to stop.");

  bool prevLeft  = getLeftWall();
  bool prevRight = getRightWall();
  bool cruising  = false;   // This is just for debugging otherwise serial output is annoying to parse

  while(!digitalRead(BUTTON_PIN_L) && !digitalRead(BUTTON_PIN_R)){
    // Front first: it's the one where a few ms of delay means hitting a wall
    bool front = getFrontWall();
    if(front) moveMotor(0, 0);   // stop immediately, before any other sensor reads or logging

    bool left  = getLeftWall();
    bool right = getRightWall();

    bool lostLeft  = prevLeft  && !left;
    bool lostRight = prevRight && !right;
    bool lostFollow = leftWallFollow ? lostLeft  : lostRight;
    bool lostOther  = leftWallFollow ? lostRight : lostLeft;

    if(lostLeft || lostRight){
      moveStraightAlignedToDistance(10);
      left  = getLeftWall();
      right = getRightWall();
      lostLeft  = prevLeft  && !left;
      lostRight = prevRight && !right;
      lostFollow = leftWallFollow ? lostLeft  : lostRight;
      lostOther  = leftWallFollow ? lostRight : lostLeft;
    }

    if(lostFollow){
      // The wall we're following just ended: centre on the opening, then decide
      logWalls(left, front, right);
      logOut.print("[EVENT] Lost ");
      logOut.print(followName());
      logOut.println(" (followed) wall");
      logOut.println("[DO]    Moving half a tile to centre on the opening");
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
      logOut.println("[EVENT] Wall ahead");
      decideAndTurn(left, front, right);

      prevLeft  = getLeftWall();
      prevRight = getRightWall();
      cruising = false;

    }else{
      // The non-followed wall ending is not a decision point, just note it and keep going
      if(lostOther){
        logWalls(left, front, right);
        logOut.print("[EVENT] Non-followed wall ended, ignoring (still following ");
        logOut.print(followName());
        logOut.println(")");
        cruising = false;
      }

      if(!cruising){
        logWalls(left, front, right);
        logOut.println("[DO]    Driving straight");
        cruising = true;
      }
      moveStraightAligned(!right, !left);   // (alignLeft, alignRight); both missing = gyro only

      prevLeft  = left;
      prevRight = right;
    }
  }

  while(digitalRead(BUTTON_PIN_L) && digitalRead(BUTTON_PIN_R)){}
  moveMotor(0, 0);
  logOut.println("[STOP] Button pressed, exiting solveMaze()");
}
