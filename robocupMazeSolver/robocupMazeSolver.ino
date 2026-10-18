#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "FastIMU.h"
#include <VL53L0X.h>
#include "hardware/watchdog.h"
#include "hardware/structs/watchdog.h"

#include "header.h"
#include "led.h"
#include "VL53LDK.h"
#include "motor_encoders.h"
#include "motor_movement.h"
#include "MPU6886.h"
#include "fusedSensorFunctions.h"
#include "Button_Pin.h"
#include "solving_Algorithm.h"


void setup() {
  Serial.begin(115200);
  init_LED();

  pinMode(Button_Pin_L, INPUT_PULLUP);
  pinMode(Button_Pin_R, INPUT_PULLUP);

  flashLED(LED_0, 500);
  delay(100);
  flashLED(LED_1, 500);
  delay(100);
  flashLED(LED_0, 500);
  delay(100);
  flashLED(LED_1, 500);

  Wire.begin();
  Wire.setClock(400000);

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  flashLED(LED_0, 50);
  flashLED(LED_1, 50);

  initMotorEncoders();
  Serial.println("Encoder Init");

  flashLED(LED_0, 50);
  flashLED(LED_1, 50);

  gyroInit();
  Serial.println("Gyro Init");

  flashLED(LED_0, 50);
  flashLED(LED_1, 50);

  motorInit();
  Serial.println("Motor Init");

  flashLED(LED_0, 50);
  flashLED(LED_1, 50);

  //VL53LDK_init();
  Serial.println("VL53LDK Init");

  flashLED(LED_0, 50);
  flashLED(LED_1, 50);

  //LOP_ButtonInit(); //This function has to be changed later to actual LOP init for now its just testing

  AngleZ = 0;
}

void loop() {

  if (BOOTSEL) {
    turnBot(90);

    delay(500);

    turnBot(-90);

    delay(500);

    turnBot(180);

    delay(500);
    /*
    moveMotor(100, 100);
    delay(250);
    moveMotor(0, 0);
    */
  }

  delayWithUpdates(50);
/*
  if(!digitalRead(Button_Pin_L) || !digitalRead(Button_Pin_R)){
    solveMaze();
  }
*/
}
