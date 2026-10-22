#include <Wire.h>
#include "FastIMU.h"
#include <VL53L0X.h>
#include <Adafruit_AS7341.h>

#include "header.h"


#include <SerialBT.h>

#include "led.h"
#include "calibration_values.h"
#include "VL53LDK.h"
#include "motor_encoders.h"
#include "motor_movement.h"
#include "MPU6886.h"
#include "fusedSensorFunctions.h"
#include "AS7341.h"
#include "solving_Algorithm.h"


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

  tofInit();
  Serial.println("VL53LDK Init");

  colourInit();
  Serial.println("Colour Sensing Init");

  flashLED(LED_0, 50);
  flashLED(LED_1, 50);

  digitalWrite(LED_BUILTIN, LOW);

  angleZ = 0;
}

void loop() {
// GYRO_SCALE = old GYRO_SCALE * (real degrees turned / 3600)
 

/* delayWithUpdates(2000);
targetHeading = angleZ;
for(int i = 0; i < 8; i++){
  turnBot(90);
  delayWithUpdates(200);
}
while(true){ update(); } */



/*   while(!BOOTSEL){
    update();
  }
  while(BOOTSEL){}
  while(!BOOTSEL){
    moveStraightAligned();
  }
  moveMotor(0,0);
  while(BOOTSEL){} */


/*   while(!BOOTSEL){
    solveMaze();
  }
  while(true){
    delay(250);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(250);
  } */

  getTileColour();

}
