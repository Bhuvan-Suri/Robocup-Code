#include <Wire.h>
#include "FastIMU.h"
#include <VL53L0X.h>
#include <Adafruit_AS7341.h>

#include "header.h"

#include <SerialBT.h>

#include "calibration_values.h"
#include "logging.h"

#include "AS7341.h"
#include "led.h"
#include "VL53LDK.h"
#include "motor_encoders.h"
#include "motor_movement.h"
#include "MPU6886.h"
#include "fusedSensorFunctions.h"
#include "solving_Algorithm.h"

#define RUN_MODE 0

#define GYRO_TEST_TURNS 8
#define COLOUR_LOG_INTERVAL_MS 250

void gyroScaleTest() {
  logOut.println("[TEST] Gyro scale test. Line the bot up with a mark, then press either button.");

  while (!digitalRead(BUTTON_PIN_L) &&
         !digitalRead(BUTTON_PIN_R)) {
    update(false);
  }

  while (digitalRead(BUTTON_PIN_L) ||
         digitalRead(BUTTON_PIN_R)) {
    update(false);
  }

  delayWithUpdates(2000);

  targetHeading = angleZ;

  for (int i = 0; i < GYRO_TEST_TURNS; i++) {
    turnBot(90);
    delayWithUpdates(200);
  }

  logOut.print("[TEST] Done. Gyro thinks it turned ");
  logOut.print(GYRO_TEST_TURNS * 90);
  logOut.println(" deg. Check how far past or short of the mark it ended.");

  logOut.println("[TEST] New GYRO_SCALE = old GYRO_SCALE * (real degrees turned / gyro degrees)");

  while (true) {
    update();
  }
}

void straightDriveTest() {
  logOut.println("[TEST] Straight drive test. Press BOOTSEL to start.");

  while (!BOOTSEL) {
    update();
  }

  while (BOOTSEL) {
    update();
  }

  targetHeading = angleZ;
  resetMovePID();

  while (!BOOTSEL) {
    moveStraightAligned(!getRightWall(), !getLeftWall());
  }

  moveMotor(0, 0);

  while (BOOTSEL) {
    update();
  }

  logOut.println("[TEST] Stopped.");
}

void colourSensorTest() {
  logOut.println("[TEST] AS7341 colour calibration");
  logOut.println("[TEST] Place sensor over white, black and blue tiles.");
  logOut.println("[TEST] Press either button to exit.");

  if (!as7341Init()) {
    logOut.println("[TEST] AS7341 INIT FAILED. Check wiring and I2C.");

    while (true) {
      update(false);
      delay(10);
    }
  }

  unsigned long lastLog = 0;

  while (!digitalRead(BUTTON_PIN_L) &&
         !digitalRead(BUTTON_PIN_R)) {

    update(false);

    unsigned long now = millis();

    if (now - lastLog < COLOUR_LOG_INTERVAL_MS) {
      continue;
    }

    lastLog = now;

    if (floorSamplesCollected < 3) {
      logOut.print("[COLOUR] Warming up: ");
      logOut.print(floorSamplesCollected);
      logOut.println("/3 samples");
      continue;
    }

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

    logOut.print("[COLOUR] Clear: ");
    logOut.print(avgClear);

    logOut.print(" | Blue: ");
    logOut.print(avgBlue);

    logOut.print(" | Blue/Clear: ");
    logOut.print(blueRatio, 4);

    logOut.print(" | Black threshold: ");
    logOut.print(BLACK_CLEAR_THRESHOLD);

    logOut.print(" | Blue threshold: ");
    logOut.print(BLUE_RATIO_THRESHOLD, 4);

    logOut.print(" | Colour: ");

    switch (floorColour) {
      case COLOUR_WHITE:
        logOut.print("WHITE");
        break;

      case COLOUR_BLACK:
        logOut.print("BLACK");
        break;

      case COLOUR_BLUE:
        logOut.print("BLUE");
        break;
    }

    logOut.print(" | Previous: ");

    switch (prevFloorColour) {
      case COLOUR_WHITE:
        logOut.print("WHITE");
        break;

      case COLOUR_BLACK:
        logOut.print("BLACK");
        break;

      case COLOUR_BLUE:
        logOut.print("BLUE");
        break;
    }

    logOut.println();
  }

  moveMotor(0, 0);
  logOut.println("[TEST] Colour sensor test stopped.");

  while (digitalRead(BUTTON_PIN_L) ||
         digitalRead(BUTTON_PIN_R)) {
    update(false);
    delay(5);
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  SerialBT.setName("Pico2W_Serial");
  SerialBT.begin();

  Serial.begin(115200);
  ledInit();

  pinMode(BUTTON_PIN_L, INPUT_PULLUP);
  pinMode(BUTTON_PIN_R, INPUT_PULLUP);

  Wire.begin();
  Wire.setTimeout(25, true);

  flashLED(LED_0, 50);
  flashLED(LED_1, 50);

  initMotorEncoders();
  logOut.println("Encoder Init");

  flashLED(LED_0, 50);
  flashLED(LED_1, 50);

  gyroInit();
  logOut.println("Gyro Init");

  flashLED(LED_0, 50);
  flashLED(LED_1, 50);

  motorInit();
  logOut.println("Motor Init");

  flashLED(LED_0, 50);
  flashLED(LED_1, 50);

  tofInit();
  as7341Init();
  logOut.println("VL53LDK Init");

  flashLED(LED_0, 50);
  flashLED(LED_1, 50);

  digitalWrite(LED_BUILTIN, LOW);

  angleZ = 0;
}

void loop() {
#if RUN_MODE == 1

  gyroScaleTest();

#elif RUN_MODE == 2

  straightDriveTest();

#elif RUN_MODE == 3

  colourSensorTest();

#else

  while (!BOOTSEL) {
    solveMaze();
  }

  moveMotor(0, 0);

  while (true) {
    delay(250);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(250);
    digitalWrite(LED_BUILTIN, LOW);
  }

#endif
}