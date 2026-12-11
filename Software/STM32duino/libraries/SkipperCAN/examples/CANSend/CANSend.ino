// Blinks the LED and sends a CAN message every second with a counter and
// the LED state. CANReceive on the other board copies the LED, so the two
// blink together.
// Connect two Skippers with a 120 ohm terminator at each end of the bus,
// and run CANReceive on the other one.

#include <SkipperCAN.h>

byte counter = 0;
byte led = LOW;

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  CAN.begin(500000);  // 500 kbit/s
}

void loop() {
  led = !led;
  digitalWrite(LED_BUILTIN, led);

  byte data[] = { counter, led };
  CAN.send(0x100, data, sizeof(data));

  counter++;
  delay(1000);
}
