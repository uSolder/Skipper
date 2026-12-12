// Load this same sketch on two or more Skippers, connect them to the bus connectors (dont forget terminators),
// and open the Serial Monitor at 115200.
//
// The LEDs blink together on bus time. Once a second each board prints the
// bus info and sends its board ID; it prints every board ID it hears.

#include <SkipperBusCore.h>

const uint32_t MESSAGE_ID = 0x680;   // IDs 0x680-0x6DF are free for your own messages

// Runs every half second of bus time, at the same moment on every board.
void blink(uint64_t time) {
  digitalWrite(LED_BUILTIN, (time / 500000) % 2);
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  Bus.begin();
  Bus.every(500000, 0, blink);   // every 500000us (500ms)
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();

    Serial.print("Bit rate ");
    Serial.print(Bus.bitRate());
    Serial.print(" / ");
    Serial.print(Bus.dataBitRate());
    Serial.print(", node ");
    Serial.print(Bus.nodeId());
    Serial.print(", time ");
    Serial.println(Bus.timeSynced() ? "synced" : "not synced");

    uint32_t board = Bus.serialNumber();
    Bus.send(MESSAGE_ID, (uint8_t *)&board, 4);
  }

  while (Bus.available()) {
    CanMessage message = Bus.read();
    if (message.id == MESSAGE_ID && message.length >= 4) {
      uint32_t board;
      memcpy(&board, message.data, 4);
      Serial.print("Heard board ");
      Serial.println(board, HEX);
    }
  }
}