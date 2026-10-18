volatile int pos[4] = {0, 0, 0, 0};
volatile uint8_t encState[4] = {0, 0, 0, 0};

#define mot_FR 0
#define mot_FL 1
#define mot_BR 2
#define mot_BL 3

const int enc1Pins[4] = {
    enc1_FR,
    enc1_FL
};

const int enc2Pins[4] = {
    enc2_FR,
    enc2_FL
};

void motorISR(uint8_t encoder) {

    uint8_t currentState =
        (digitalRead(enc1Pins[encoder]) << 1) |
         digitalRead(enc2Pins[encoder]);

    uint8_t transition =
        (encState[encoder] << 2) | currentState;

    switch (transition) {

        // Forward
        case 0b0001:
        case 0b0111:
        case 0b1110:
        case 0b1000:
            pos[encoder]++;
            break;

        // Backward
        case 0b0010:
        case 0b1011:
        case 0b1101:
        case 0b0100:
            pos[encoder]--;
            break;
    }

    encState[encoder] = currentState;
}

void ISR_FR() {
    motorISR(mot_FR);
}

void ISR_FL() {
    motorISR(mot_FL);
}

void ISR_BR() {
    motorISR(mot_BR);
}

void ISR_BL() {
    motorISR(mot_BL);
}

void initMotorEncoders(){

  for (int i = 0; i < 4; i++) {
      pinMode(enc1Pins[i], INPUT_PULLUP);
      pinMode(enc2Pins[i], INPUT_PULLUP);

      encState[i] =
          (digitalRead(enc1Pins[i]) << 1) |
            digitalRead(enc2Pins[i]);
  }
  
  attachInterrupt(enc1_FR, ISR_FR, CHANGE);
  attachInterrupt(enc2_FR, ISR_FR, CHANGE);

  attachInterrupt(enc1_FL, ISR_FL, CHANGE);
  attachInterrupt(enc2_FL, ISR_FL, CHANGE);
}
