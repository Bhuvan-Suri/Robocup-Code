bool ledState_LY = false;
bool ledState_LG = false;

bool ledState_RY = false;
bool ledState_RG = false;

void init_LED(){
  pinMode(LED_0, OUTPUT);
  pinMode(LED_1, OUTPUT);
}

void alterLedState(int led){
  switch (led) {
  case LED_0:
    digitalWrite(led, !ledState_LY);
    ledState_LY = !ledState_LY;
    break;
  case LED_1:
    digitalWrite(led, !ledState_LG);
    ledState_LG = !ledState_LG;
    break;
  default:
    Serial.println("Incorrect Pin");
  }
}

void flashLED(int led, int _delay = 100){
  alterLedState(led);
  delay(_delay);
  alterLedState(led);
}