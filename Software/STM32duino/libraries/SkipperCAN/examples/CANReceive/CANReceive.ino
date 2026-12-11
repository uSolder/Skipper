// Prints every CAN message it receives. For the messages from CANSend
// (ID 0x100) it also sets the LED like the sender's, so the two boards
// blink together.
// Open the Serial Monitor at 115200 baud.

#include <SkipperCAN.h>

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  CAN.begin(500000);  // 500 kbit/s
}

void loop() {
  if (CAN.available()) {
    CanMessage msg = CAN.read();

    if (msg.id == 0x100 && msg.length >= 2) {
      digitalWrite(LED_BUILTIN, msg.data[1]);
    }

    Serial.print("ID 0x");
    Serial.print(msg.id, HEX);
    Serial.print(":");
    for (int i = 0; i < msg.length; i++) {
      Serial.print(" ");
      Serial.print(msg.data[i]);
    }
    Serial.println();
  }
}
