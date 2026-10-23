Adafruit_AS7341 as7341;

enum FloorColour {
  COLOUR_WHITE,
  COLOUR_BLACK,
  COLOUR_BLUE
};

FloorColour floorColour = COLOUR_WHITE;
FloorColour prevFloorColour = COLOUR_WHITE;

bool as7341Initialized = false;
bool as7341ReadingActive = false;

// ---------- Rolling average buffers ----------
uint16_t floorClearBuffer[3] = {0, 0, 0};
uint16_t floorBlueBuffer[3]  = {0, 0, 0};

uint8_t floorSampleIdx = 0;
uint8_t floorSamplesCollected = 0;


// ---------- Initialise AS7341 ----------
bool as7341Init() {
  if (!as7341.begin()) {
    logOut.println("AS7341 init FAILED");
    as7341Initialized = false;
    return false;
  }

  // Adjust depending on lighting and sensor height
  as7341.setATIME(29);
  as7341.setASTEP(599);
  as7341.setGain(AS7341_GAIN_512X);

  as7341Initialized = true;
  as7341ReadingActive = false;

  logOut.println("AS7341 init SUCCESS");
  return true;
}


// ---------- Non-blocking colour update ----------
void updateFloorColour() {
  if (!as7341Initialized) return;

  // Start a new reading
  if (!as7341ReadingActive) {
    if (as7341.startReading()) {
      as7341ReadingActive = true;
    }
    return;
  }

  // Wait until the reading is complete
  if (as7341.checkReadingProgress()) {
    uint16_t readings[12];

    if (as7341.getAllChannels(readings)) {

      // Insert the latest reading, overwriting the oldest
      floorClearBuffer[floorSampleIdx] = readings[10];
      floorBlueBuffer[floorSampleIdx]  = readings[2];

      // Advance circular buffer index
      floorSampleIdx = (floorSampleIdx + 1) % 3;

      // Track how many valid readings we have collected
      if (floorSamplesCollected < 3) {
        floorSamplesCollected++;
      }

      // Classify only after collecting 3 valid readings
      if (floorSamplesCollected == 3) {
        uint32_t sumClear = 0;
        uint32_t sumBlue  = 0;

        for (int i = 0; i < 3; i++) {
          sumClear += floorClearBuffer[i];
          sumBlue  += floorBlueBuffer[i];
        }

        uint16_t avgClear = sumClear / 3;
        uint16_t avgBlue  = sumBlue / 3;

        // Determine the new floor colour
        FloorColour newColour;

        if (avgClear < BLACK_CLEAR_THRESHOLD) {
          newColour = COLOUR_BLACK;
        }
        else if (
          avgClear > 0 &&
          (float)avgBlue / (float)avgClear > BLUE_RATIO_THRESHOLD
        ) {
          newColour = COLOUR_BLUE;
        }
        else {
          newColour = COLOUR_WHITE;
        }

        prevFloorColour = floorColour;
        floorColour = newColour;

        // Only update the transition state when the colour changes
        if (newColour != floorColour) {

          logOut.print("[FLOOR] Colour changed: ");

          switch (floorColour) {
            case COLOUR_WHITE:
              logOut.println("WHITE");
              break;

            case COLOUR_BLACK:
              logOut.println("BLACK");
              break;

            case COLOUR_BLUE:
              logOut.println("BLUE");
              break;
          }
        }
        float blueRatio = (avgClear > 0)? (float)avgBlue / (float)avgClear: 0.0f;

        logOut.print("[AS7341] Clear: ");
        logOut.print(avgClear);
        logOut.print(" | Blue: ");
        logOut.print(avgBlue);
        logOut.print(" | B/C ratio: ");
        logOut.print(blueRatio, 4);

        logOut.print(" | Black threshold: ");
        logOut.print(BLACK_CLEAR_THRESHOLD);
        logOut.print(" | Blue threshold: ");
        logOut.print(BLUE_RATIO_THRESHOLD, 4);

        logOut.println();
      }
    }

    // Reading finished; next call can start another
    as7341ReadingActive = false;

  }
}