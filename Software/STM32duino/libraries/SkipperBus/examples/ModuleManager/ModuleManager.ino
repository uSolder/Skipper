// This Skipper runs the bus and talks to one module: a second Skipper
// running the BusNode example. Put that board's ID below (it prints it
// at startup, or run ModuleList here).
//
// Prints the module's counter and A1 reading. Both LEDs blink from bus
// time, so they blink together.

#include <SkipperBus.h>

SkipperBusModule other(0x12345678);   // <- board ID of the other Skipper

// Must match the Status struct in BusNode.
struct Status {
  uint32_t counter;
  uint16_t a1;
};

volatile Status status;   // filled from the module's PDO 1
bool led = false;

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  other.receive(1, status);

  int found = SkipperBus.begin();
  Serial.print("Modules found: ");
  Serial.println(found);
}

void loop() {
  // On for half a second, off for half a second, in bus time.
  bool on = (Bus.micros() / 500000) % 2;
  if (on != led) {
    led = on;
    digitalWrite(LED_BUILTIN, led);

    // Print right after a blink, long before the next one.
    if (other.online()) {
      Serial.print("Node ");
      Serial.print(other.nodeId());
      Serial.print("  counter ");
      Serial.print(status.counter);
      Serial.print("  A1 ");
      Serial.println(status.a1);
    } else {
      Serial.println("Module offline");
    }
  }
}
