bool ledState0 = false;
bool ledState1 = false;

void ledInit(){
  pinMode(LED_0, OUTPUT);
  pinMode(LED_1, OUTPUT);
}

void alterLedState(int led){
  switch (led) {
  case LED_0:
    digitalWrite(led, !ledState0);
    ledState0 = !ledState0;
    break;
  case LED_1:
    digitalWrite(led, !ledState1);
    ledState1 = !ledState1;
    break;
  default:
    logOut.println("Incorrect Pin");
  }
}

void flashLED(int led, int _delay = 100){
  alterLedState(led);
  delay(_delay);
  alterLedState(led);
}
