// Lists every module on the bus with its board ID, so you know what to
// put in SkipperBusModule. Doesn't change any module settings.

#include <SkipperBus.h>

void printModule(uint32_t identity[4]) {
  Serial.print("board 0x");
  Serial.print(identity[3], HEX);
  Serial.print("  product 0x");
  Serial.print(identity[1], HEX);
  Serial.print("  revision 0x");
  Serial.println(identity[2], HEX);
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }
  Bus.beginManager();
  Bus.resetCommunication();   // every module with a node ID says hello
  delay(300);

  int total = 0;
  for (byte node = 2; node <= 127; node++) {
    uint32_t identity[4];
    if (!Bus.online(node)) {
      continue;
    }
    bool ok = true;
    for (byte sub = 1; sub <= 4; sub++) {
      ok = ok && Bus.read(node, 0x1018, sub, identity[sub - 1]);
    }
    if (ok) {
      Serial.print("Node ");
      Serial.print(node);
      Serial.print(":  ");
      printModule(identity);
      total++;
    }
  }

  // Modules without a node ID answer LSS fastscan.
  uint32_t identity[4];
  while (Bus.lssFind(identity)) {
    Serial.print("No ID:  ");
    printModule(identity);
    total++;
  }

  Serial.print(total);
  Serial.println(" modules");
}

void loop() {
}
