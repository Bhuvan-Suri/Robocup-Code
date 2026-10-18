/*
volatile bool LOP = false;

void Button_Pin_Interrupt(){
  LOP = digitalRead(Button_Pin);
}

void LOP_ButtonInit(){
  pinMode(Button_Pin, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(Button_Pin), Button_Pin_Interrupt, CHANGE);
}
*/