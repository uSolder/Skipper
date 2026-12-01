// Logs a line to LOG.TXT on the microSD card once a second and blinks the LED
// on every write.
//
// Needs the "STM32duino STM32SD" library: Sketch > Include Library >
// Manage Libraries, search for STM32SD and click Install (accept FatFs too).
//
// Open the Serial Monitor at 115200 baud and type a letter, then Enter:
//   r  read LOG.TXT back
//   d  delete LOG.TXT and start again
//   p  pause or resume logging
//
// Before you take the card out, pause logging with 'p' so the file isn't
// cut off in the middle of a write.

#include <STM32SD.h>

const char *fileName = "LOG.TXT";
const unsigned long logInterval = 1000;  // ms between lines

bool logging = true;
unsigned long lastLog = 0;
unsigned long lineNumber = 0;

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);

  Serial.println("Skipper SD card example");
  Serial.print("Waiting for a card");
  // SD_DETECT_PIN is the slot's card-detect switch, so this waits until a
  // card is actually inserted.
  while (!SD.begin(SD_DETECT_PIN)) {
    Serial.print(".");
    delay(500);
  }
  Serial.println(" found.");

  // Carry on numbering from the last line already in the file.
  lineNumber = countLines();
  Serial.print(fileName);
  Serial.print(" has ");
  Serial.print(lineNumber);
  Serial.println(" lines. Type r, d or p (see the top of the sketch).");
}

void loop() {
  if (logging && millis() - lastLog >= logInterval) {
    lastLog = millis();
    writeLine();
  }

  if (Serial.available()) {
    char command = Serial.read();
    if (command == 'r') {
      printFile();
    } else if (command == 'd') {
      SD.remove(fileName);
      lineNumber = 0;
      Serial.println("Deleted. Starting a new log.");
    } else if (command == 'p') {
      logging = !logging;
      Serial.println(logging ? "Logging." : "Paused. Safe to remove the card.");
    }
  }
}

void writeLine() {
  File file = SD.open(fileName, FILE_WRITE);
  if (!file) {
    Serial.println("Could not open the file. Is the card still in?");
    return;
  }
  file.seek(file.size());  // add to the end instead of writing over the start

  lineNumber++;
  file.print(lineNumber);
  file.print(", ");
  file.print(millis() / 1000);
  file.println(" s");
  file.close();  // close after every line so nothing is lost on power-off

  digitalWrite(LED_BUILTIN, HIGH);
  delay(20);
  digitalWrite(LED_BUILTIN, LOW);
}

void printFile() {
  File file = SD.open(fileName);
  if (!file) {
    Serial.println("No log yet.");
    return;
  }
  Serial.println("----- LOG.TXT -----");
  while (file.available()) {
    Serial.write(file.read());
  }
  Serial.println("-------------------");
  file.close();
}

unsigned long countLines() {
  unsigned long lines = 0;
  File file = SD.open(fileName);
  if (file) {
    while (file.available()) {
      if (file.read() == '\n') {
        lines++;
      }
    }
    file.close();
  }
  return lines;
}
