// Skippers on the Skipper bus, blinking together. Load it on every board on
// the bus and turn on DIP switch 0 on one of them: that board runs the bus.
//
// The LEDs blink from bus time, so they all blink at the same moment.
// Put a 120 ohm terminator at each end of the bus.

#include <SkipperBusCore.h>

// Runs every half second of bus time, on every board at the same moment.
// time is the bus time it was set for, in microseconds.
void blink(uint64_t time) {
  digitalWrite(LED_BUILTIN, (time / 500000) % 2);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(DIP0, INPUT);

  if (digitalRead(DIP0) == HIGH) {
    Bus.beginManager();   // DIP 0 on: this board runs the bus
  } else {
    Bus.begin();
  }

  Bus.every(500000, 0, blink);   // every 500000 us, on whole half seconds
}

void loop() {
  // Your code here.
}
