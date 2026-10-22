// Sends everything to BOTH the USB serial port (laptop) and Bluetooth (phone).
// Use logOut.print() / logOut.println() exactly like Serial.
// Whichever one isn't connected is just skipped, so this never waits on a missing connection.
class DualPrint : public Print {
public:
  size_t write(uint8_t c) override {
    return write(&c, 1);
  }

  size_t write(const uint8_t *buffer, size_t size) override {
    if (Serial)   Serial.write(buffer, size);
    if (SerialBT) SerialBT.write(buffer, size);
    return size;
  }
};

DualPrint logOut;
