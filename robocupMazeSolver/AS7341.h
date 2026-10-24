
Adafruit_AS7341 as7341;

enum FloorColour {
  COLOUR_WHITE,
  COLOUR_BLACK,
  COLOUR_BLUE
};

FloorColour floorColour = COLOUR_WHITE;
FloorColour prevFloorColour = COLOUR_WHITE;

// Pending tile event, consumed by handleFloorTile()
bool floorTilePending = false;
FloorColour pendingFloorTile = COLOUR_WHITE;

bool as7341Initialized = false;
bool as7341ReadingActive = false;

uint16_t floorClearBuffer[3] = {0, 0, 0};
uint16_t floorBlueBuffer[3] = {0, 0, 0};

uint8_t floorSampleIdx = 0;
uint8_t floorSamplesCollected = 0;

bool as7341Init() {
  if (!as7341.begin()) {
    logOut.println("AS7341 init FAILED");
    as7341Initialized = false;
    return false;
  }

  as7341.setATIME(29);
  as7341.setASTEP(599);
  as7341.setGain(AS7341_GAIN_512X);

  as7341Initialized = true;
  as7341ReadingActive = false;

  floorSampleIdx = 0;
  floorSamplesCollected = 0;
  floorTilePending = false;

  logOut.println("AS7341 init SUCCESS");
  return true;
}

void updateFloorColour() {
  if (!as7341Initialized) return;

  // Start a reading without blocking
  if (!as7341ReadingActive) {
    if (as7341.startReading()) {
      as7341ReadingActive = true;
    }
    return;
  }

  // Wait for the current reading to finish
  if (!as7341.checkReadingProgress()) return;

  uint16_t readings[12];

  if (as7341.getAllChannels(readings)) {
    floorClearBuffer[floorSampleIdx] = readings[10];
    floorBlueBuffer[floorSampleIdx] = readings[2];

    floorSampleIdx = (floorSampleIdx + 1) % 3;

    if (floorSamplesCollected < 3) {
      floorSamplesCollected++;
    }

    // Classify after collecting three valid samples
    if (floorSamplesCollected == 3) {
      uint32_t sumClear = 0;
      uint32_t sumBlue = 0;

      for (int i = 0; i < 3; i++) {
        sumClear += floorClearBuffer[i];
        sumBlue += floorBlueBuffer[i];
      }

      uint16_t avgClear = sumClear / 3;
      uint16_t avgBlue = sumBlue / 3;

      float blueRatio = (avgClear > 0)
        ? (float)avgBlue / (float)avgClear
        : 0.0f;

      FloorColour newColour;

      if (avgClear < BLACK_CLEAR_THRESHOLD) {
        newColour = COLOUR_BLACK;
      } else if (
        avgClear > 0 &&
        blueRatio > BLUE_RATIO_THRESHOLD
      ) {
        newColour = COLOUR_BLUE;
      } else {
        newColour = COLOUR_WHITE;
        if(avgBlue<BLACK_BLUE_THRESHOLD && avgClear<BLACK_SPECIAL_THRESHOLD){
          newColour = COLOUR_BLACK;
        }
      }

      // Detect transitions BEFORE updating floorColour
      if (newColour != floorColour) {
        floorColour = newColour;

        logOut.print("[FLOOR] Colour changed: ");

        switch (newColour) {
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

        // Queue black and blue tile events.
        // Preserve an existing event until it is handled.
        if (
          !floorTilePending &&
          (newColour == COLOUR_BLACK ||
           newColour == COLOUR_BLUE)
        ) {
          pendingFloorTile = newColour;
          floorTilePending = true;

          logOut.println("[FLOOR] Tile event queued");
        }
      }

      logOut.print("[AS7341] Clear: ");
      logOut.print(avgClear);
      logOut.print(" | Blue: ");
      logOut.print(avgBlue);
      logOut.print(" | B/C ratio: ");
      logOut.print(blueRatio, 4);
      logOut.print(" | Black threshold: ");
      logOut.print(BLACK_CLEAR_THRESHOLD);
      logOut.print(" | Blue threshold: ");
      logOut.println(BLUE_RATIO_THRESHOLD, 4);
    }
  }

  // Allow the next reading to start
  as7341ReadingActive = false;
}
