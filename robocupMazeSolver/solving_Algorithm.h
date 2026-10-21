#pragma once

#define MAX_CHAINED_TURNS 3

// ---------- Stopping / front alignment ----------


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
  if(digitalRead(Button_Pin_L)){
    leftWallFollow = true;
    rightWallFollow = false;
    SerialBT.println("[START] Left button pressed -> LEFT wall follow mode");
    return true;
  }else if (digitalRead(Button_Pin_R)){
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

// Drive forward/backward until the closest front sensor reads FRONT_CENTER_DIST.
// Uses the closer of the two sensors so a slightly angled bot keeps its nearest corner off the wall.
void alignToFrontWall(){
  SerialBT.println("[DO]    Aligning distance to front wall before turning");
  unsigned long start = millis();
  int dist = 0;

  while(millis() - start < FRONT_ALIGN_TIMEOUT_MS){
    update();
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
    moveStraightAlignedToDistance(tileSize);

    left  = getLeftWall();
    right = getRightWall();
    front = getFrontWall();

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
    // With a wall ahead, set a known distance to it first so the pivot has room
    if(front) alignToFrontWall();
    turnAndEnter(turn);
  }
}

void solveMaze(){
  digitalWrite(LED_BUILTIN, LOW);
  SerialBT.println("[INIT] Waiting for button press to choose mode...");
  while(!startup()){delayWithUpdates(5);}

  SerialBT.println("[INIT] Starting in 1 second. Release the button.");
  delay(1000);
  SerialBT.println("[INIT] Go! Press either button to stop.");

  bool prevLeft  = getLeftWall();
  bool prevRight = getRightWall();
  bool cruising  = false;   // This is just for debugging otherwise serial output is annoying to parse

  while(!digitalRead(Button_Pin_L) && !digitalRead(Button_Pin_R)){
    // Front first: it's the one where a few ms of delay means hitting a wall
    bool front = getFrontWall();
    if(front) moveMotor(0, 0);   // stop immediately, before any slow sensor reads or logging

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
      moveStraightAlignedToDistance(tileSize / 2);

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
      moveStraightAligned(!right, !left);   // (alignLeft, alignRight); both missing = open-loop

      prevLeft  = left;
      prevRight = right;
    }
  }

  while(digitalRead(Button_Pin_L) && digitalRead(Button_Pin_R)){}
  moveMotor(0, 0);
  SerialBT.println("[STOP] Button pressed, exiting solveMaze()");
}