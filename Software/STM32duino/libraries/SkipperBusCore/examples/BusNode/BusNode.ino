// A Skipper on the Skipper bus. Load it on every board on the bus, and set
// manager to true on one of them: that board runs the bus.
//
// The LEDs blink from bus time, so they all blink together.
// Put a 120 ohm terminator at each end of the bus.

#include <SkipperBusCore.h>

bool manager = false;   // true on one board only

// Runs every half second of bus time, on every board at the same moment.
// time is the bus time it was set for, in microseconds.
void blink(uint64_t time) {
  digitalWrite(LED_BUILTIN, (time / 500000) % 2);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);

  if (manager) {
    Bus.beginManager();
  } else {
    Bus.begin();
  }

  Bus.every(500000, 0, blink);   // every 500000 us, on whole half seconds
}

void loop() {
  // Your code here.
}
