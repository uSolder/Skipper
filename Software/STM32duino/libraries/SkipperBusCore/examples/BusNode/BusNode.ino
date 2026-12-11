// A Skipper as a module on the Skipper bus.
// It waits for the manager to give it a node ID, then sends a counter and
// the reading of A1 every 100 ms. Above 3000 on A1 it reports an
// emergency. Its LED blinks from bus time, together with the manager's.
//
// Run BusManager (or ModuleManager) on a second Skipper. Put a
// 120 ohm terminator at each end of the bus.

#include <SkipperBusCore.h>

struct Status {
  uint32_t counter;
  uint16_t a1;
};

volatile Status status;     // sent to the manager
bool alarm = false;
unsigned long lastRead = 0;

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);

  Bus.transmitPDO(1, status, 100);
  Bus.entry(0x2000, 1, status.counter, SB_RO);
  Bus.begin();

  Serial.print("Board ID: 0x");
  Serial.println(Bus.serialNumber(), HEX);
}

void loop() {
  // On for half a second, off for half a second, in bus time.
  digitalWrite(LED_BUILTIN, (Bus.micros() / 500000) % 2);

  if (millis() - lastRead >= 100) {
    lastRead = millis();
    status.counter = status.counter + 1;
    status.a1 = analogRead(A1);

    if (status.a1 > 3000 && !alarm) {
      Bus.emergency(0x5000, status.a1);
      alarm = true;
    } else if (status.a1 < 2900 && alarm) {
      Bus.clearEmergency();
      alarm = false;
    }
  }

  // Show changes of node ID and state.
  static byte lastId = 0, lastState = 0;
  if (Bus.nodeId() != lastId || Bus.state() != lastState) {
    lastId = Bus.nodeId();
    lastState = Bus.state();
    if (lastId == SB_UNCONFIGURED) {
      Serial.println("Waiting for a node ID");
    } else {
      Serial.print("Node ");
      Serial.print(lastId);
      Serial.println(Bus.operational() ? ": operational" : ": waiting for start");
    }
  }
}
