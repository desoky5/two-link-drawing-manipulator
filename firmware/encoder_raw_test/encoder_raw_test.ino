// encoder_raw_test.ino
// Diagnostic: shows the raw logic level of each encoder channel and how many
// times each one has changed. Turn each link slowly by hand and watch.
// Healthy channel: its level toggles 0/1 and its change counter grows.
// Both channels of one encoder should grow at about the same rate.

const int PINS[4] = {18, 19, 22, 23};          // ENC1_A, ENC1_B, ENC2_A, ENC2_B
const char* NAMES[4] = {"E1A", "E1B", "E2A", "E2B"};
const int DRIVER_PINS[] = {13, 27, 26, 25, 33, 32};  // keep the motors off

int last[4];
long changes[4] = {0, 0, 0, 0};

void setup() {
  Serial.begin(115200);
  for (int p : DRIVER_PINS) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  for (int k = 0; k < 4; k++) {
    pinMode(PINS[k], INPUT_PULLUP);
    last[k] = digitalRead(PINS[k]);
  }
}

void loop() {
  // sample fast so no change is missed while turning by hand
  for (int n = 0; n < 1000; n++) {
    for (int k = 0; k < 4; k++) {
      int v = digitalRead(PINS[k]);
      if (v != last[k]) { changes[k]++; last[k] = v; }
    }
    delayMicroseconds(100);
  }
  // print about 10 times per second: level and number of changes
  for (int k = 0; k < 4; k++) {
    Serial.printf("%s=%d (%5ld)   ", NAMES[k], last[k], changes[k]);
  }
  Serial.println();
}
