Adafruit_AS7341 as7341;

enum FloorColor {
  COLOR_WHITE,
  COLOR_BLACK,
  COLOR_BLUE
};

FloorColor floorColor = COLOR_WHITE;
bool as7341Initialized = false;
bool as7341ReadingActive = false;

bool as7341Init() {
  if (!as7341.begin()) {
    logOut.println("AS7341 init FAILED");
    as7341Initialized = false;
    return false;
  }

  // Adjust ATIME, ASTEP, and Gain depending on your lighting and height off the ground
  as7341.setATIME(29);
  as7341.setASTEP(599);
  as7341.setGain(AS7341_GAIN_16X);
  
  as7341Initialized = true;
  as7341ReadingActive = false;
  return true;
}

// Non-blocking update function: call this regularly in your main loop()
void updateFloorColor() {
  if (!as7341Initialized) return;

  if (!as7341ReadingActive) {
    if (as7341.startReading()) {
      as7341ReadingActive = true;
    }
    return;
  }

  // Non-blocking check to see if the sensor finished integration
  if (as7341.checkReadingProgress()) {
    uint16_t readings[12];
    if (as7341.getAllChannels(readings)) {
      uint16_t clearVal = readings[10]; // Clear channel
      uint16_t blueVal  = readings[2];  // F3 channel (480nm blue band)

      if (clearVal < BLACK_CLEAR_THRESHOLD) {
        floorColor = COLOR_BLACK;
      } else {
        // Check if the blue wavelength ratio qualifies as a blue tile
        if ((float)blueVal / (float)clearVal > BLUE_RATIO_THRESHOLD) {
          floorColor = COLOR_BLUE;
        } else {
          floorColor = COLOR_WHITE;
        }
      }
    }
    as7341ReadingActive = false; // Reset flag to trigger the next non-blocking read
  }
}