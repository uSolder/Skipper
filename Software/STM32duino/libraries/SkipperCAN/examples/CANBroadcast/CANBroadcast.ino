// Blinks the LED and sends it, the DIP switch and a counter every 10 ms.
// There's no CAN code in loop(): CAN.broadcast() sends the current value
// of `status` by itself. CANListen on the other Skipper copies the LED, so
// the two blink together.

#include <SkipperCAN.h>

struct Status {
  byte dip;
  byte counter;
  byte led;
};

volatile Status status;

const int dipPins[] = { DIP0, DIP1, DIP2, DIP3, DIP4, DIP5 };

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 6; i++) {
    pinMode(dipPins[i], INPUT);
  }

  CAN.begin(500000);
  CAN.broadcast(0x200, status, 10);  // send status every 10 ms
}

void loop() {
  byte dip = 0;
  for (int i = 0; i < 6; i++) {
    if (digitalRead(dipPins[i]) == HIGH) {
      dip += 1 << i;
    }
  }

  status.dip = dip;
  status.counter++;
  status.led = (millis() / 500) % 2;   // on for half a second, off for half
  digitalWrite(LED_BUILTIN, status.led);
  delay(10);
}
