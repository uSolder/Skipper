// The manager of a Skipper bus, done by hand (SkipperBus does all this
// for you). Gives every module without a node ID the next free one and
// starts them. Every 2 seconds it prints each node's board ID and counter.
//
// The manager keeps the bus time, and every node follows it. The LED
// blinks from bus time here and on each node, so they all blink together.
//
// Run BusNode on the other Skipper(s).

#include <SkipperBusCore.h>

bool led = false;
byte blinks = 0;

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);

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
}

void loop() {
  // On for half a second, off for half a second, in bus time.
  bool on = (Bus.micros() / 500000) % 2;
  if (on != led) {
    led = on;
    digitalWrite(LED_BUILTIN, led);

    // Slow work goes right after a blink: it has half a second before
    // the next one.
    blinks++;
    if (blinks % 4 == 0) {
      checkNodes();
    }
    showEmergencies();
  }
}

void checkNodes() {
  for (byte node = 2; node <= 127; node++) {
    if (!Bus.online(node)) {
      continue;
    }
    // A node that isn't running yet (new, or just rebooted): start it.
    if (Bus.nodeState(node) != SB_STATE_OPERATIONAL) {
      Bus.start(node);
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
}

void showEmergencies() {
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
}
