// motor_ident.ino
// Step 2 of the firmware: identify each joint (one at a time).
//   Test A: start duty  -> slowly raise the PWM until the link moves (friction / dead zone)
//   Test B: step tests  -> apply a duty step and log the angle every 2 ms (gives K and tau)
// PWM mode: EN pins held HIGH, 20 kHz PWM on the IN pins ("drive / brake"): between pulses
// the motor is braked instead of coasting, so speed is nearly proportional to duty, and silent.
//
// BEFORE PRESSING EN: put BOTH links gently against their CLOCKWISE stops
//   (shoulder at -5 deg, elbow at 10 deg). The angles are then known.
// Power: battery -> L298N (motors). ESP32 on USB, VIN wire UNPLUGGED.
// Serial Monitor 115200, "No line ending" or "Newline". Type 1 or 2 and press Enter.
// When a test finishes, copy ALL the text of the Serial Monitor into a .txt file.

#include <ESP32Encoder.h>

// ---------------- 1. Pins and calibration ----------------
struct Joint {
  const char* name;
  int en, inA, inB;          // L298N pins
  int encA, encB;            // encoder pins
  float countsPerRad;        // measured with the mechanical stops (sign: counts drop when theta rises)
  float thetaHome;           // angle at the clockwise stop [rad]
  float thetaMin, thetaMax;  // safe range for the tests [rad]
  int dir;                   // +1 or -1: which way of the H-bridge makes theta increase (found by test)
  int id;                    // index of its encoder in ENC[]
  float startDuty;           // measured in Test A (0.45 until then)
};
ESP32Encoder ENC[2];
const float DEG = PI / 180.0;
Joint J[2] = {
  {"shoulder", 13, 27, 26, 18, 19, -311.1, -5 * DEG,  5 * DEG, 165 * DEG, +1, 0, 0.45},
  {"elbow",    32, 25, 33, 22, 23, -246.9, 10 * DEG, 20 * DEG, 140 * DEG, +1, 1, 0.45}
};
const int PWM_FREQ = 20000, PWM_BITS = 10, PWM_MAX = (1 << PWM_BITS) - 1;
const float STEP_ABOVE[3] = {0.10, 0.20, 0.35};   // Test B duties = start duty + these

// ---------------- 2. Small helpers ----------------
float theta(Joint& j) { return j.thetaHome + ENC[j.id].getCount() / j.countsPerRad; }

// duty in [-1, 1]; positive = theta increases (after the direction test)
// EN stays HIGH; the PWM goes on one IN pin, the other IN pin is LOW (off-time = brake)
void drive(Joint& j, float duty) {
  duty = constrain(duty, -1.0f, 1.0f) * j.dir;
  int d = (int)(fabs(duty) * PWM_MAX);
  ledcWrite(j.inA, duty > 0 ? d : 0);
  ledcWrite(j.inB, duty < 0 ? d : 0);
}
void brake(Joint& j) {                // both IN low with EN high: motor shorted, stops fast
  ledcWrite(j.inA, 0); ledcWrite(j.inB, 0);
  delay(150);
}
// a move is safe if we are inside the range, or if it heads back into the range
bool safe(Joint& j, float duty) {
  float t = theta(j);
  if (t > j.thetaMax + 8 * DEG && duty > 0) return false;
  if (t < j.thetaMin - 8 * DEG && duty < 0) return false;
  return true;
}

// ---------------- 3. Direction test ----------------
// The link starts on its clockwise stop, so theta can only go UP. Ramp the duty from 0.2
// to 1.0 until the link moves 2 deg. If it never moves (it is pushing into the stop),
// swap the direction and ramp again.
void findDirection(Joint& j) {
  for (int attempt = 0; attempt < 2; attempt++) {
    float t0 = theta(j), duty = 0.2;
    while (duty <= 0.75 && theta(j) - t0 < 2 * DEG) {
      drive(j, duty); delay(25);
      duty += 0.02;
    }
    brake(j); delay(300);
    float dt = theta(j) - t0;
    Serial.printf("# %s direction test %d: dtheta = %.1f deg, moved at duty %.2f\n",
                  j.name, attempt + 1, dt / DEG, duty);
    if (dt > 2 * DEG) { Serial.printf("# %s dir = %+d\n", j.name, j.dir); return; }
    j.dir = -j.dir;
  }
  Serial.printf("# %s: NO MOTION up to 75%% duty - check power and wiring!\n", j.name);
  j.dir = 0;                                  // marks the joint as not usable
}

// ---------------- 4. Move slowly to an angle (bang-bang, low duty) ----------------
void moveTo(Joint& j, float target) {
  float duty = min(0.6f, j.startDuty + 0.08f);
  unsigned long t0 = millis();
  while (fabs(theta(j) - target) > 2 * DEG && millis() - t0 < 4000) {
    float d = theta(j) < target ? duty : -duty;
    if (!safe(j, d)) break;
    drive(j, d);
    delay(2);
  }
  brake(j); delay(300);
}

// ---------------- 5. Test A: start duty (friction) ----------------
float startDuty(Joint& j, int sign) {
  long c0 = ENC[j.id].getCount();
  float duty = 0;
  while (duty < 0.8 && llabs(ENC[j.id].getCount() - c0) < 4) {   // 4 counts = first clear motion
    duty += 0.0025;
    drive(j, sign * duty);
    delay(20);
  }
  brake(j); delay(300);
  Serial.printf("START,%s,%+d,%.4f\n", j.name, sign, duty);
  return duty;
}

// ---------------- 6. Test B: step response ----------------
// The angle is sampled every 2 ms into RAM; after the run the ESP32 computes the speed,
// the steady speed and the time to reach 63 % of it (= tau), and prints a short summary
// plus the angle every 20 ms (so the Serial Monitor does not drop lines).
const int NMAX = 750;            // 1.5 s at 2 ms
float TH[NMAX];
void stepTest(Joint& j, float duty) {
  int n = 0;
  unsigned long t0 = micros(), next = t0;
  drive(j, duty);
  while (n < NMAX) {
    while (micros() < next) {}
    TH[n++] = theta(j);
    if (TH[n - 1] > j.thetaMax || !safe(j, duty)) break;
    if (n == 150 && fabs(TH[n - 1] - TH[0]) < 1 * DEG) {   // 0.3 s and no motion: encoder or motor fault
      brake(j); Serial.printf("# %s WATCHDOG: no encoder motion after 0.3 s - stopped\n", j.name); break;
    }
    next += 2000;
  }
  brake(j);
  // speed by central difference over 10 ms (5 samples each side)
  const float DT = 0.002;
  float wss = 0; int m = 0;
  for (int k = (int)(0.6 * n); k < n - 5; k++) { wss += (TH[k + 5] - TH[k - 5]) / (10 * DT); m++; }
  if (m > 0) wss /= m;
  float tau = -1;
  for (int k = 5; k < n - 5; k++) {
    float w = (TH[k + 5] - TH[k - 5]) / (10 * DT);
    if (w >= 0.632 * wss) { tau = k * DT; break; }
  }
  Serial.printf("RESULT,%s,duty=%.2f,omega_ss=%.3f rad/s,tau=%.1f ms,samples=%d\n",
                j.name, duty, wss, tau * 1000, n);
  Serial.println("t_ms,theta_rad");
  for (int k = 0; k < n; k += 10) Serial.printf("%d,%.4f\n", k * 2, TH[k]);
  Serial.println("END");
  delay(400);
}

void runJoint(Joint& j) {
  Serial.printf("# ===== %s =====  start angle %.1f deg\n", j.name, theta(j) / DEG);
  findDirection(j);
  if (j.dir == 0) return;
  moveTo(j, j.thetaMin);
  float worst = 0;
  for (int k = 0; k < 3; k++) {
    worst = max(worst, startDuty(j, +1));
    worst = max(worst, startDuty(j, -1));
    moveTo(j, j.thetaMin + 20 * DEG);
  }
  j.startDuty = worst;                          // the largest start duty seen
  Serial.printf("# %s start duty used for moves: %.3f\n", j.name, j.startDuty);
  for (float a : STEP_ABOVE) { moveTo(j, j.thetaMin); stepTest(j, min(0.95f, j.startDuty + a)); }
  moveTo(j, j.thetaMin);
  Serial.printf("# ===== %s done =====\n", j.name);
}

void setup() {
  Serial.begin(115200);
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  for (Joint& j : J) {
    ledcAttach(j.inA, PWM_FREQ, PWM_BITS); ledcWrite(j.inA, 0);
    ledcAttach(j.inB, PWM_FREQ, PWM_BITS); ledcWrite(j.inB, 0);
    pinMode(j.en, OUTPUT); digitalWrite(j.en, HIGH);
    ENC[j.id].attachFullQuad(j.encA, j.encB);
    ENC[j.id].setFilter(1023);                 // ignore pulses < ~12.8 us (motor PWM noise)
    ENC[j.id].clearCount();
  }
  delay(500);
  Serial.println("# Ready. Links must be on their clockwise stops. Type 1 (shoulder) or 2 (elbow).");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == '1') runJoint(J[0]);
    if (c == '2') runJoint(J[1]);
  }
}
