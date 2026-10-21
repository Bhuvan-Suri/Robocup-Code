volatile int pos[2] = {0, 0};
volatile long odoTicks[2] = {0, 0};   // like pos, but never reset: used to measure distance travelled beside a wall
volatile uint8_t encState[2] = {0, 0};

#define MOT_R 0
#define MOT_L 1


const int enc1Pins[2] = {
    ENC1_R,
    ENC1_L
};

const int enc2Pins[2] = {
    ENC2_R,
    ENC2_L
};

void encoderIsr(uint8_t encoder) {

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
            odoTicks[encoder]++;
            break;

        // Backward
        case 0b0010:
        case 0b1011:
        case 0b1101:
        case 0b0100:
            pos[encoder]--;
            odoTicks[encoder]--;
            break;
    }

    encState[encoder] = currentState;
}

void rightEncoderIsr() {
    encoderIsr(MOT_R);
}

void leftEncoderIsr() {
    encoderIsr(MOT_L);
}

void initMotorEncoders(){

  for (int i = 0; i < 2; i++) {
      pinMode(enc1Pins[i], INPUT_PULLUP);
      pinMode(enc2Pins[i], INPUT_PULLUP);

      encState[i] =
          (digitalRead(enc1Pins[i]) << 1) |
            digitalRead(enc2Pins[i]);
  }

  attachInterrupt(ENC1_R, rightEncoderIsr, CHANGE);
  attachInterrupt(ENC2_R, rightEncoderIsr, CHANGE);

  attachInterrupt(ENC1_L, leftEncoderIsr, CHANGE);
  attachInterrupt(ENC2_L, leftEncoderIsr, CHANGE);
}

void resetEncoderPos(){
    pos[MOT_L] = 0;
    pos[MOT_R] = 0;
}
