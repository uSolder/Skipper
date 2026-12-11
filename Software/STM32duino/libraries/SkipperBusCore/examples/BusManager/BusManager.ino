// The manager of a Skipper bus, done by hand (SkipperBus does all this
// for you). Gives every module without a node ID the next free one, starts
// them all, and prints each node's board ID and counter every 2 seconds.
// Send a number over Serial to set the LED blink time (ms) on every node.
//
// Run BusNode on the other Skipper(s).

#include <SkipperBusCore.h>

void setup() {
  Serial.begin(115200);
  Bus.beginManager();
  delay(300);   // let the nodes that already have an ID say hello

  // Modules without a node ID: find them one at a time and give each one
  // the next free ID. They keep it in flash.
  uint32_t identity[4];
  byte next = 2;
  while (Bus.lssFind(identity)) {
    while (Bus.online(next)) {
      next++;
    }
    Serial.print("New module 0x");
    Serial.print(identity[3], HEX);
    Serial.print(" -> node ");
    Serial.println(next);
    Bus.lssAssign(next);
    next++;
  }

  Bus.start();   // every node: operational
}

void loop() {
  for (byte node = 2; node <= 127; node++) {
    if (!Bus.online(node)) {
      continue;
    }
    uint32_t boardId = 0, counter = 0;
    Bus.read(node, 0x1018, 4, boardId);
    Serial.print("Node ");
    Serial.print(node);
    Serial.print("  board 0x");
    Serial.print(boardId, HEX);
    if (Bus.read(node, 0x2000, 1, counter)) {
      Serial.print("  counter ");
      Serial.print(counter);
    }
    Serial.println();
  }

  while (Bus.emergencyAvailable()) {
    BusEmergency e = Bus.readEmergency();
    Serial.print("Emergency from node ");
    Serial.print(e.node);
    if (e.active) {
      Serial.print(": 0x");
      Serial.println(e.code, HEX);
    } else {
      Serial.println(": cleared");
    }
  }

  if (Serial.available()) {
    uint16_t blinkMs = Serial.parseInt();
    for (byte node = 2; node <= 127; node++) {
      if (Bus.online(node)) {
        Bus.write(node, 0x2001, 0, blinkMs);
      }
    }
  }
  delay(2000);
}
