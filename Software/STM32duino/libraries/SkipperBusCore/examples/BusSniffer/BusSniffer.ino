// Prints every frame on the bus, with what it means on the Skipper bus.
// The Skipper takes no part in the protocol; it only acknowledges frames, so it
// also works with a single other node. Use Bus.beginSniffer(false) to
// listen without acknowledging when there are two or more other nodes.

#include <SkipperBusCore.h>

void setup() {
  Serial.begin(115200);
  Bus.beginSniffer();
}

void printName(uint32_t id) {
  byte node = id & 0x7F;
  if (id == 0x000) {
    Serial.print("NMT       ");
  } else if (id == 0x080) {
    Serial.print("SYNC      ");
  } else if (id > 0x080 && id < 0x100) {
    Serial.print("EMCY ");
    Serial.print(node);
  } else if (id == 0x100) {
    Serial.print("TIME      ");
  } else if (id >= 0x181 && id < 0x580) {
    byte number = (id - 0x180) / 0x100 + 1;
    Serial.print((id & 0x80) ? "TPDO" : "RPDO");
    Serial.print(number);
    Serial.print(' ');
    Serial.print(node);
  } else if (id > 0x580 && id < 0x600) {
    Serial.print("USDO< ");
    Serial.print(node);
  } else if (id > 0x600 && id < 0x680) {
    Serial.print("USDO> ");
    Serial.print(node);
  } else if (id >= 0x680 && id <= 0x6DF) {
    Serial.print("user      ");
  } else if (id > 0x700 && id < 0x780) {
    Serial.print("HB ");
    Serial.print(node);
  } else if (id == 0x7E5) {
    Serial.print("LSS>      ");
  } else if (id == 0x7E4) {
    Serial.print("LSS<      ");
  } else {
    Serial.print("          ");
  }
}

void loop() {
  while (Bus.available()) {
    CanMessage msg = Bus.read();
    Serial.print(millis());
    Serial.print("  ");
    Serial.print(msg.id, HEX);
    Serial.print(msg.extended ? "x " : "  ");
    if (!msg.extended) {
      printName(msg.id);
    }
    Serial.print("  [");
    Serial.print(msg.length);
    Serial.print("]");
    for (int i = 0; i < msg.length; i++) {
      Serial.print(' ');
      if (msg.data[i] < 0x10) Serial.print('0');
      Serial.print(msg.data[i], HEX);
    }
    Serial.println();
  }
  if (Bus.droppedMessages() > 0) {
    static uint32_t reported = 0;
    if (Bus.droppedMessages() != reported) {
      reported = Bus.droppedMessages();
      Serial.print("Missed frames: ");
      Serial.println(reported);
    }
  }
}
