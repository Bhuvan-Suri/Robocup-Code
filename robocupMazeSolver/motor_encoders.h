volatile int pos[2] = {0, 0};
volatile uint8_t encState[2] = {0, 0};

#define mot_R 0
#define mot_L 1


const int enc1Pins[4] = {
    enc1_R,
    enc1_L
};

const int enc2Pins[4] = {
    enc2_R,
    enc2_L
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

void ISR_R() {
    motorISR(mot_R);
}

void ISR_L() {
    motorISR(mot_L);
}

void initMotorEncoders(){

  for (int i = 0; i < 2; i++) {
      pinMode(enc1Pins[i], INPUT_PULLUP);
      pinMode(enc2Pins[i], INPUT_PULLUP);

      encState[i] =
          (digitalRead(enc1Pins[i]) << 1) |
            digitalRead(enc2Pins[i]);
  }
  
  attachInterrupt(enc1_R, ISR_R, CHANGE);
  attachInterrupt(enc2_R, ISR_R, CHANGE);

  attachInterrupt(enc1_L, ISR_L, CHANGE);
  attachInterrupt(enc2_L, ISR_L, CHANGE);
}

void resetEncoderPos(){
    pos[mot_L] = 0;
    pos[mot_R] = 0;
}


