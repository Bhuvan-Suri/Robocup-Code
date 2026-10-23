#include <Wire.h>
#include "FastIMU.h"
#include <VL53L0X.h>

#include <Adafruit_AS7341.h>

#include "header.h"


#include <SerialBT.h>
#include "logging.h"

#include "led.h"
#include "calibration_values.h"
#include "VL53LDK.h"
#include "motor_encoders.h"
#include "motor_movement.h"
#include "MPU6886.h"
#include "fusedSensorFunctions.h"
#include "solving_Algorithm.h"

// What loop() runs:
//   0 = solve the maze
//   1 = gyro scale test (turns GYRO_TEST_TURNS x 90 deg, then you check how far off it ended)
//   2 = straight-driving test (BOOTSEL to start, BOOTSEL again to stop)
#define RUN_MODE 0

#define GYRO_TEST_TURNS 8   // 8 turns = 720 deg. More turns = more accurate result


// Turns GYRO_TEST_TURNS times at normal speed, with normal stops in between.
// Line the bot up with a mark on the floor first, then press either button.
// New GYRO_SCALE = old GYRO_SCALE * (real degrees turned / (GYRO_TEST_TURNS * 90))
void gyroScaleTest(){
  logOut.println("[TEST] Gyro scale test. Line the bot up with a mark, then press either button.");
  while (!digitalRead(BUTTON_PIN_L) && !digitalRead(BUTTON_PIN_R)) { update(false); }
  while (digitalRead(BUTTON_PIN_L) || digitalRead(BUTTON_PIN_R)) { update(false); }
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
  while (true) { update(); }
}

// Drives straight with the normal wall/gyro steering. BOOTSEL to start, BOOTSEL again to stop.
void straightDriveTest(){
  logOut.println("[TEST] Straight drive test. Press BOOTSEL to start.");
  while (!BOOTSEL) { update(); }
  while (BOOTSEL) { update(); }

  targetHeading = angleZ;
  resetMovePID();
  while (!BOOTSEL) {
    moveStraightAligned(!getRightWall(), !getLeftWall());
  }
  moveMotor(0, 0);
  while (BOOTSEL) { update(); }
  logOut.println("[TEST] Stopped.");
}


void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  SerialBT.setName("Pico2W_Serial"); //Remember to change to smth like hotspot before event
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
