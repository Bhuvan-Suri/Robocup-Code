enum TileColour { TILE_UNKNOWN, TILE_WHITE, TILE_BLUE, TILE_BLACK };
 
Adafruit_AS7341 as7341;
 
bool colourOk = false;
TileColour confirmedColour = TILE_UNKNOWN;
uint16_t colourBuf[12];
unsigned long colourReadStart = 0;
unsigned long lastColourLog = 0;
bool colourSaturationWarned = false;
 
float lastBrightness = 0;
float lastBlueness = 0;
 
// Highest count a channel can reach with the current integration settings
const unsigned long colourMaxCount =
  ((unsigned long)(COLOUR_ATIME + 1) * (COLOUR_ASTEP + 1) > 65535UL)
    ? 65535UL
    : (unsigned long)(COLOUR_ATIME + 1) * (COLOUR_ASTEP + 1);
 
const char* tileColourName(TileColour c){
  switch(c){
    case TILE_WHITE: return "WHITE";
    case TILE_BLUE:  return "BLUE";
    case TILE_BLACK: return "BLACK";
    default:         return "UNKNOWN";
  }
}
 
void colourStartReading(){
  as7341.startReading();
  colourReadStart = millis();
}
 
// Normalises against the white reference (white = 1.0 on every channel) and decides the colour
TileColour classifyTile(const uint16_t *ch){
  float f2    = ch[AS7341_CHANNEL_445nm_F2] / (float)WHITE_REF_F2;
  float f3    = ch[AS7341_CHANNEL_480nm_F3] / (float)WHITE_REF_F3;
  float f7    = ch[AS7341_CHANNEL_630nm_F7] / (float)WHITE_REF_F7;
  float f8    = ch[AS7341_CHANNEL_680nm_F8] / (float)WHITE_REF_F8;
 
  float brightness = ch[AS7341_CHANNEL_CLEAR] / (float)WHITE_REF_CLEAR;
  float blueness   = (f2 + f3) / (f7 + f8 + COLOUR_RATIO_EPS);   // ~1.0 on white, higher on blue
 
  lastBrightness = brightness;
  lastBlueness   = blueness;
 
  // Colour first, then brightness: a sensor half over black and half over white reads
  // mid-grey, and that must never be mistaken for blue
  if (blueness >= BLUE_MIN_BLUENESS && brightness >= BLUE_MIN_BRIGHTNESS) return TILE_BLUE;
  if (brightness <= BLACK_MAX_BRIGHTNESS) return TILE_BLACK;
  return TILE_WHITE;
}
 
void colourCheckSaturation(const uint16_t *ch){
  if (colourSaturationWarned) return;
  if (ch[AS7341_CHANNEL_CLEAR] >= colourMaxCount * 0.95) {
    SerialBT.println("[COLOUR] WARNING: clear channel near saturation, lower COLOUR_GAIN or COLOUR_LED_MA");
    colourSaturationWarned = true;
  }
}
 
// Streams readings over Bluetooth (rate limited). Use this on calibration day.
void colourLog(const uint16_t *ch, TileColour seen){
  if (COLOUR_LOG_MS == 0 || !(bool)SerialBT) return;
  unsigned long now = millis();
  if (now - lastColourLog < COLOUR_LOG_MS) return;
  lastColourLog = now;
 
  char buf[128];
  snprintf(buf, sizeof(buf),
           "[COLOUR] F2:%u F3:%u F7:%u F8:%u CLR:%u | bright:%.2f blue:%.2f -> %s",
           ch[AS7341_CHANNEL_445nm_F2], ch[AS7341_CHANNEL_480nm_F3],
           ch[AS7341_CHANNEL_630nm_F7], ch[AS7341_CHANNEL_680nm_F8],
           ch[AS7341_CHANNEL_CLEAR],
           lastBrightness, lastBlueness, tileColourName(seen));
  SerialBT.println(buf);
}
 
// Starts a reading and waits for it, keeping the gyro and ToF updated meanwhile
bool colourWaitForReading(){
  colourStartReading();
  while (millis() - colourReadStart < COLOUR_READ_TIMEOUT_MS) {
    update(false);
    if (as7341.checkReadingProgress()) {
      as7341.getAllChannels(colourBuf);
      return true;
    }
  }
  return false;
}
 
// Call after tofInit() in setup()
bool colourInit(){
  if (!as7341.begin()) {
    Serial.println("AS7341 init FAILED");
    SerialBT.println("[COLOUR] AS7341 init FAILED, tile colour disabled");
    colourOk = false;
    return false;
  }
 
  as7341.setATIME(COLOUR_ATIME);
  as7341.setASTEP(COLOUR_ASTEP);
  as7341.setGain(COLOUR_GAIN);
  as7341.setLEDCurrent(COLOUR_LED_MA);
  as7341.enableLED(true);
  colourOk = true;
 
  // Seed the starting colour so the first loop doesn't stop to "confirm" the start tile
  if (colourWaitForReading()) {
    confirmedColour = classifyTile(colourBuf);
    colourCheckSaturation(colourBuf);
    SerialBT.print("[COLOUR] Init OK, starting tile: ");
    SerialBT.println(tileColourName(confirmedColour));
  } else {
    SerialBT.println("[COLOUR] Init OK but first reading timed out");
  }
 
  colourStartReading();
  return true;
}
 
// Call at the start of every solveMaze loop. Returns immediately if no new reading is ready.
TileColour getTileColour(){
  if (!colourOk) return TILE_UNKNOWN;
 
  if (!as7341.checkReadingProgress()) {
    // Still measuring. If it's been far too long, the reading got stuck: start a new one.
    if (millis() - colourReadStart > COLOUR_READ_TIMEOUT_MS) {
      SerialBT.println("[COLOUR] Reading timed out, restarting");
      colourStartReading();
    }
    return confirmedColour;
  }
 
  as7341.getAllChannels(colourBuf);
  TileColour seen = classifyTile(colourBuf);
  colourCheckSaturation(colourBuf);
  colourLog(colourBuf, seen);
  colourStartReading();
 
  if (seen == confirmedColour) return confirmedColour;
 
  // Colour changed: stop and make sure before reporting it
  moveMotor(0, 0);
  SerialBT.print("[COLOUR] Saw ");
  SerialBT.print(tileColourName(seen));
  SerialBT.print(" (was ");
  SerialBT.print(tileColourName(confirmedColour));
  SerialBT.println("), stopping to confirm");
 
  for (int i = 0; i < COLOUR_CONFIRM_READS; i++) {
    if (!colourWaitForReading()) {
      SerialBT.println("[COLOUR] Confirm reading timed out, keeping old colour");
      colourStartReading();
      return confirmedColour;
    }
 
    TileColour again = classifyTile(colourBuf);
    colourLog(colourBuf, again);
    if (again != seen) {
      SerialBT.print("[COLOUR] Not confirmed (read ");
      SerialBT.print(tileColourName(again));
      SerialBT.println("), keeping old colour");
      colourStartReading();
      return confirmedColour;
    }
  }
 
  confirmedColour = seen;
  SerialBT.print("[COLOUR] Confirmed ");
  SerialBT.println(tileColourName(confirmedColour));
  colourStartReading();
  return confirmedColour;
}