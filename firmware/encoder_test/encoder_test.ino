// encoder_test.ino
// Step 1 of the firmware: read both quadrature encoders and print the counts.
// Board: ESP32 DevKit (HW-394). Library: ESP32Encoder (Library Manager).
// Power from USB only for this test (VIN wire unplugged); motors stay off.

#include <ESP32Encoder.h>

// --- 1. Pins (from the wiring diagram) ---
const int ENC1_A = 18, ENC1_B = 19;                    // motor 1 (shoulder)
const int ENC2_A = 22, ENC2_B = 23;                    // motor 2 (elbow)
const int DRIVER_PINS[] = {13, 27, 26, 25, 33, 32};    // ENA, IN1, IN2, IN3, IN4, ENB

ESP32Encoder enc1, enc2;

void setup() {
  Serial.begin(115200);

  // --- 2. Keep the motors off: all driver pins LOW ---
  for (int p : DRIVER_PINS) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }

  // --- 3. Encoders in full-quadrature (x4) mode, counted by the PCNT hardware ---
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  enc1.attachFullQuad(ENC1_A, ENC1_B);
  enc2.attachFullQuad(ENC2_A, ENC2_B);
  enc1.setFilter(1023);   // ignore pulses shorter than ~12.8 us (motor noise)
  enc2.setFilter(1023);
  enc1.clearCount();
  enc2.clearCount();
}

void loop() {
  // --- 4. Print both counts 10 times per second ---
  Serial.printf("enc1: %6lld    enc2: %6lld\n",
                (long long)enc1.getCount(), (long long)enc2.getCount());
  delay(100);
}
