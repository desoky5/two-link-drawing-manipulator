// arm_control.ino  --  two-link drawing arm, joint control on the ESP32
// ---------------------------------------------------------------------------
// Controller per joint (every 10 ms), same structure as the MTE423 design:
//   state feedback  u = -k_theta (theta - theta_ref) - k_omega (omega_hat - omega_ref) + kI*xi + uff
//   xref = [theta_ref, omega_ref],  uff = omega_ref/Kv + d0*sign(omega_ref)  (speed + friction feedforward)
//   integral of the error with back-calculation anti-windup, duty limited to +-UMAX
//   2-state observer (theta, omega) from the identified model (ZOH) with a Coulomb friction term
// A PID (same gains: Kp = k_theta, Ki = kI, Kd = k_omega, D on filtered measured speed) can be
// selected with 'm' for the classical-vs-state-space comparison.
//
// Serial Monitor 115200, line ending "Newline". Commands:
//   h          home both joints on their clockwise stops, then go to (90, 90) deg
//   c / l / i  draw circle / line / infinity: moves to the start pose (pen up), waits for g (pen down), draws
//   p J DEG    move joint J (1 or 2) to DEG degrees (set-point demo)
//   s J [DEG]  step test on joint J (default +30 deg), prints the response
//   d J        disturbance test: holds joint J for 4 s while you push the link
//   m          toggle controller: state feedback <-> PID
//   f          toggle feedforward on/off
//   a          print the angles
//   o J DUTY   open-loop 0.5 s pulse on joint J (test), e.g. o 1 0.4
//   x          stop (motors off)
// Power: battery -> L298N, ESP32 on USB, L298N GND = ESP32 GND, VIN unplugged.
// ---------------------------------------------------------------------------
#include <ESP32Encoder.h>
#include "trajectories.h"

// ===== 1. Settings ==========================================================
const float TS = 0.01f;                    // control period [s]
const float DEG = PI / 180.0f;
const int PWM_FREQ = 20000, PWM_BITS = 10, PWM_MAX = 1023;
const float UMAX = 0.95f;                  // duty limit
const float LINK1 = 10.0f, LINK2 = 7.5f;   // link lengths [cm]
const float WSIGN = 0.01f;                 // speed below which the friction feedforward fades [rad/s]
const float EBAND = 5.0f * PI / 180.0f;     // integrator active only for |error| < 5 deg (large steps do not wind it up)

struct Joint {
  const char* name;
  int en, inA, inB, encA, encB, dir;
  float cpr, thHome, thMin, thMax;         // counts/rad, angle at the clockwise stop, software limits
  float a01, a11, b0, b1;                  // discrete model: Ad = [1 a01; 0 a11], Bd = [b0; b1]
  float kth, kw, kI, l0, l1;               // feedback gains, integral gain, observer gains
  float Kv, d0;                            // speed per duty [rad/s], friction duty
  float xh0, xh1, xi, thPrev, wf, u;       // run-time state
};
ESP32Encoder ENC[2];
Joint J[2] = {
  {"shoulder", 13, 27, 26, 18, 19, +1, -311.1f, -5 * DEG, 0 * DEG, 180 * DEG,
   0.008547f, 0.724278f, 0.022225f, 4.218554f,  4.3744f, 0.0837f, 46.055f, 0.9071f, 11.4644f,
   15.3f, 0.18f,  0, 0, 0, 0, 0, 0},
  {"elbow",    32, 25, 33, 22, 23, +1, -246.9f, 10 * DEG, 15 * DEG, 150 * DEG,
   0.008588f, 0.731616f, 0.035151f, 6.682771f,  2.7616f, 0.0540f, 29.0726f, 0.9144f, 11.9556f,
   24.9f, 0.15f,  0, 0, 0, 0, 0, 0}
};

// ===== 2. Hardware helpers ==================================================
float thetaOf(int i) { return J[i].thHome + ENC[i].getCount() / J[i].cpr; }

void drive(int i, float duty) {            // EN high, PWM on one IN pin, other IN low (off-time = brake)
  duty = constrain(duty, -1.0f, 1.0f) * J[i].dir;
  int d = (int)(fabsf(duty) * PWM_MAX);
  ledcWrite(J[i].inA, duty > 0 ? d : 0);
  ledcWrite(J[i].inB, duty < 0 ? d : 0);
}
void stopAll() { drive(0, 0); drive(1, 0); }

void resetState(int i) {                   // start the observer and integrator at the measured angle
  float th = thetaOf(i);
  J[i].xh0 = th; J[i].xh1 = 0; J[i].xi = 0; J[i].thPrev = th; J[i].wf = 0; J[i].u = 0;
}

// ===== 3. Reference generator (state machine) ===============================
enum Mode { IDLE, HOLD, MOVE, TRAJ, STEP, DIST };
Mode mode = IDLE;
bool homed = false, fault = false, useFF = true, waitPen = false;
int preStage = 0;                          // 0: going to the pre-start point, 1: going to the start point
int ctrlMode = 0;                          // 0 = state feedback, 1 = PID
float r[2], wr[2];                         // current references
float mvStart[2], mvEnd[2]; int mvK = 0, mvN = 0;
const float *RT1, *RT2, *RW1, *RW2; int trK = 0; bool trPending = false; int holdK = 0;
int testJ = 0, testK = 0, testN = 0; float testR0 = 0;
const char* shapeName = "";

// logging (printed after a run, with the motors stopped)
const int NLOG = 900;
float LG[4][NLOG]; int nLog = 0;
bool printPending = false; Mode printWhat = IDLE;

void startMove(float t1, float t2, float dur) {
  mvStart[0] = r[0]; mvStart[1] = r[1]; mvEnd[0] = t1; mvEnd[1] = t2;
  mvK = 0; mvN = max(1, (int)(dur / TS)); mode = MOVE;
}

// ===== 4. One controller step for joint i ====================================
void control(int i) {
  Joint& j = J[i];
  float th = thetaOf(i);
  float e = r[i] - th, uc;
  // friction feedforward: direction from the reference speed AND the position error, so a joint
  // that is stuck behind its reference still gets the breakaway push (reduces stick-slip)
  float fc  = useFF ? j.d0 * tanhf(wr[i] / WSIGN + e / 0.004f) : 0;
  float uff = useFF ? wr[i] / j.Kv + fc : 0;                 // + speed feedforward
  if (ctrlMode == 0) {                                       // state feedback: theta from the encoder, omega from the observer
    uc = -(j.kth * (th - r[i]) + j.kw * (j.xh1 - wr[i])) + j.kI * j.xi + uff;
  } else {                                                   // PID, D on filtered measured speed
    float wraw = (th - j.thPrev) / TS;
    j.wf += 0.4f * (wraw - j.wf);
    uc = j.kth * e + j.kw * (wr[i] - j.wf) + j.kI * j.xi + uff;
  }
  float u = constrain(uc, -UMAX, UMAX);
  if (fabsf(e) < EBAND)                                      // integrate only near the reference (clamping):
    j.xi += TS * e + (TS / (j.kI * 0.05f)) * (u - uc);       // integral + back-calculation anti-windup
  // observer model with Coulomb friction (Karnopp): a stopped joint stays stopped until u beats friction,
  // so the observer no longer "believes" a stuck joint is moving
  float fr = (fabsf(j.xh1) < 0.05f) ? constrain(u, -j.d0, j.d0) : j.d0 * (j.xh1 > 0 ? 1.0f : -1.0f);
  float um = u - fr;
  float innov = th - j.xh0;                                  // observer (predictor form)
  float n0 = j.xh0 + j.a01 * j.xh1 + j.b0 * um + j.l0 * innov;
  float n1 = j.a11 * j.xh1 + j.b1 * um + j.l1 * innov;
  j.xh0 = n0; j.xh1 = n1; j.thPrev = th; j.u = u;
  drive(i, u);
}

// ===== 5. Safety ============================================================
int wdCount[2] = {0, 0}; float wdTh[2] = {0, 0};
bool safetyOK(int i) {
  float th = thetaOf(i);
  if (th < J[i].thMin - 10 * DEG || th > J[i].thMax + 10 * DEG) {
    Serial.printf("# FAULT: %s out of range (%.1f deg)\n", J[i].name, th / DEG); return false;
  }
  if (fabsf(J[i].u) > 0.7f) {                                // encoder watchdog: big duty but no motion
    if (wdCount[i] == 0) wdTh[i] = th;
    if (++wdCount[i] > 40 && fabsf(th - wdTh[i]) < 0.5f * DEG) {
      Serial.printf("# FAULT: %s no encoder motion at high duty (duty %.2f, ref %.1f deg, theta %.1f deg, count %ld)\n",
                    J[i].name, J[i].u, r[i] / DEG, th / DEG, (long)ENC[i].getCount()); return false;
    }
  } else wdCount[i] = 0;
  return true;
}

// ===== 6. The 10 ms tick ======================================================
void tick() {
  if (mode == IDLE || fault || printPending) return;
  switch (mode) {
    case MOVE: {
      float u_ = (float)mvK / mvN, s = 3 * u_ * u_ - 2 * u_ * u_ * u_, sd = (6 * u_ - 6 * u_ * u_) / (mvN * TS);
      for (int i = 0; i < 2; i++) { r[i] = mvStart[i] + (mvEnd[i] - mvStart[i]) * s; wr[i] = (mvEnd[i] - mvStart[i]) * sd; }
      if (++mvK > mvN) { r[0] = mvEnd[0]; r[1] = mvEnd[1]; wr[0] = wr[1] = 0; mode = HOLD; holdK = 0; }
      break;
    }
    case HOLD:
      wr[0] = wr[1] = 0;
      if (trPending && preStage == 0 && ++holdK > 30) {   // second leg: approach the start in the drawing direction
        preStage = 1; holdK = 0; startMove(RT1[0], RT2[0], 1.0f); break;
      }
      if (trPending && preStage == 1 && !waitPen && ++holdK > 50) {
        waitPen = true;
        Serial.println("# at the start pose: put the pen on the paper, then type g + Enter (x = cancel)");
      }
      break;
    case TRAJ:
      r[0] = RT1[trK]; r[1] = RT2[trK]; wr[0] = RW1[trK]; wr[1] = RW2[trK];
      break;
    case STEP: case DIST:
      wr[0] = wr[1] = 0;
      break;
    default: break;
  }
  for (int i = 0; i < 2; i++) control(i);
  for (int i = 0; i < 2; i++) if (!safetyOK(i)) { fault = true; stopAll(); mode = IDLE; return; }

  if (mode == TRAJ) {                                        // log, advance
    if (nLog < NLOG) { LG[0][nLog] = r[0]; LG[1][nLog] = thetaOf(0); LG[2][nLog] = r[1]; LG[3][nLog] = thetaOf(1); nLog++; }
    if (++trK >= TRAJ_N) { r[0] = RT1[TRAJ_N - 1]; r[1] = RT2[TRAJ_N - 1]; mode = HOLD; printPending = true; printWhat = TRAJ; }
  } else if (mode == STEP || mode == DIST) {
    if (nLog < NLOG) { LG[0][nLog] = r[testJ]; LG[1][nLog] = thetaOf(testJ); LG[2][nLog] = J[testJ].u; LG[3][nLog] = 0; nLog++; }
    if (++testK >= testN) { printWhat = mode; mode = HOLD; printPending = true; }
  }
}

// ===== 7. Printing results (motors stopped while printing) ====================
void printResults() {
  stopAll();
  if (printWhat == TRAJ) {
    float m1 = 0, m2 = 0, s1 = 0, s2 = 0, mp = 0, sp = 0;
    for (int k = 0; k < nLog; k++) {
      float e1 = LG[0][k] - LG[1][k], e2 = LG[2][k] - LG[3][k];
      m1 = max(m1, fabsf(e1)); m2 = max(m2, fabsf(e2)); s1 += e1 * e1; s2 += e2 * e2;
      float xr = LINK1 * cosf(LG[0][k]) + LINK2 * cosf(LG[0][k] + LG[2][k]), yr = LINK1 * sinf(LG[0][k]) + LINK2 * sinf(LG[0][k] + LG[2][k]);
      float xm = LINK1 * cosf(LG[1][k]) + LINK2 * cosf(LG[1][k] + LG[3][k]), ym = LINK1 * sinf(LG[1][k]) + LINK2 * sinf(LG[1][k] + LG[3][k]);
      float ep = 10 * sqrtf((xr - xm) * (xr - xm) + (yr - ym) * (yr - ym)); mp = max(mp, ep); sp += ep * ep;
    }
    Serial.printf("RESULT,%s,%s,ff=%d, e1_max=%.4f rad, e1_rms=%.4f, e2_max=%.4f, e2_rms=%.4f, pen_max=%.2f mm, pen_rms=%.2f mm\n",
                  shapeName, ctrlMode ? "PID" : "SS", useFF, m1, sqrtf(s1 / nLog), m2, sqrtf(s2 / nLog), mp, sqrtf(sp / nLog));
    Serial.println("t_s,th1_ref,th1,th2_ref,th2");
    for (int k = 0; k < nLog; k += 2) Serial.printf("%.2f,%.4f,%.4f,%.4f,%.4f\n", k * TS, LG[0][k], LG[1][k], LG[2][k], LG[3][k]);
  } else {
    float rf = LG[0][nLog - 1], y0 = LG[1][0], peak = y0, ts = 0, tr = -1;
    for (int k = 0; k < nLog; k++) {
      peak = max(peak, LG[1][k]);
      if (tr < 0 && LG[1][k] - y0 >= 0.9f * (rf - y0)) tr = k * TS;
      if (fabsf(LG[1][k] - rf) > 0.02f * fabsf(rf - y0)) ts = (k + 1) * TS;
    }
    if (printWhat == STEP)
      Serial.printf("RESULT,step,%s,%s, overshoot=%.1f %%, t90=%.2f s, ts2=%.2f s, ess=%.4f rad\n", J[testJ].name, ctrlMode ? "PID" : "SS",
                    100 * (peak - rf) / (rf - y0), tr, ts, rf - LG[1][nLog - 1]);
    else Serial.printf("RESULT,disturbance,%s,%s\n", J[testJ].name, ctrlMode ? "PID" : "SS");
    Serial.println("t_s,ref,theta,duty");
    for (int k = 0; k < nLog; k++) Serial.printf("%.2f,%.4f,%.4f,%.3f\n", k * TS, LG[0][k], LG[1][k], LG[2][k]);
  }
  Serial.println("END");
  if (printWhat == TRAJ) Serial.println("# done: lift the pen before the next command");
  for (int i = 0; i < 2; i++) { resetState(i); r[i] = thetaOf(i); wr[i] = 0; }   // resume holding here
  printPending = false; mode = HOLD;
}

// ===== 8. Homing on the clockwise stops ======================================
void homeJoint(int i) {
  float duty = -(J[i].d0 + 0.17f);                 // firm enough to beat pen drag, slow enough not to slam
  long c0 = ENC[i].getCount(), last = c0; unsigned long tStill = millis(), t0 = millis();
  while (millis() - t0 < 6000) {
    drive(i, duty); delay(10);
    long c = ENC[i].getCount();
    if (c != last) { last = c; tStill = millis(); } else if (millis() - tStill > 500) break;
  }
  drive(i, 0); delay(300);
  Serial.printf("# %s homing: moved %ld counts in %lu ms\n", J[i].name, (long)(ENC[i].getCount() - c0), millis() - t0);
  ENC[i].clearCount(); resetState(i); r[i] = J[i].thHome; wr[i] = 0;
  Serial.printf("# %s homed at %.1f deg\n", J[i].name, J[i].thHome / DEG);
}

// ===== 9. Commands ============================================================
void startTraj(char c) {
  if (c == 'c') { RT1 = CIRCLE_th1; RT2 = CIRCLE_th2; RW1 = CIRCLE_w1; RW2 = CIRCLE_w2; shapeName = "circle"; }
  if (c == 'l') { RT1 = LINE_th1; RT2 = LINE_th2; RW1 = LINE_w1; RW2 = LINE_w2; shapeName = "line"; }
  if (c == 'i') { RT1 = INFINITY_th1; RT2 = INFINITY_th2; RW1 = INFINITY_w1; RW2 = INFINITY_w2; shapeName = "infinity"; }
  Serial.printf("# drawing %s (%s, ff=%d)\n", shapeName, ctrlMode ? "PID" : "SS", useFF);
  // backlash take-up: first go to a point 3 deg BEFORE the start (opposite to each joint's first motion),
  // then approach the start in the drawing direction, so the gear teeth are already loaded the right way
  float d1 = (RT1[40] > RT1[0]) ? 1.0f : -1.0f, d2 = (RT2[40] > RT2[0]) ? 1.0f : -1.0f;
  startMove(RT1[0] - 3 * DEG * d1, RT2[0] - 3 * DEG * d2, 2.0f); trPending = true; holdK = 0; preStage = 0;
  Serial.println("# keep the pen OFF the paper: moving to the start pose");
}

void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim();
  if (s.length() == 0) return;
  char c = s[0];
  if (c == 'x') { stopAll(); mode = IDLE; trPending = false; waitPen = false; Serial.println("# stopped"); return; }
  if (waitPen) {                                            // pen placed: start drawing now
    waitPen = false; trPending = false; trK = 0; nLog = 0; mode = TRAJ;
    Serial.println("# drawing...");
    return;
  }
  if (c == 'a') { Serial.printf("# theta1 = %.2f deg, theta2 = %.2f deg  (counts %ld, %ld)\n", thetaOf(0) / DEG, thetaOf(1) / DEG,
                                (long)ENC[0].getCount(), (long)ENC[1].getCount()); return; }
  if (c == 'm') { ctrlMode = 1 - ctrlMode; Serial.printf("# controller: %s\n", ctrlMode ? "PID" : "state feedback"); return; }
  if (c == 'f') { useFF = !useFF; Serial.printf("# feedforward %s\n", useFF ? "ON" : "OFF"); return; }
  if (c == 'o') {                                           // open-loop test: o J DUTY  (0.5 s pulse)
    int jn; float du;
    if (sscanf(s.c_str() + 1, "%d %f", &jn, &du) == 2 && (jn == 1 || jn == 2)) {
      int i = jn - 1; du = constrain(du, -0.6f, 0.6f);
      mode = IDLE; trPending = false; stopAll();
      long c0 = ENC[i].getCount();
      drive(i, du); delay(500); drive(i, 0); delay(200);
      long dc = ENC[i].getCount() - c0;
      Serial.printf("# open loop %s duty %+.2f: moved %ld counts = %+.1f deg\n", J[i].name, du, dc, dc / J[i].cpr / DEG);
      for (int k = 0; k < 2; k++) { resetState(k); r[k] = thetaOf(k); wr[k] = 0; }
      if (homed && !fault) mode = HOLD;
    }
    return;
  }
  if (c == 'h') {
    fault = false; mode = IDLE;
    homeJoint(1); homeJoint(0); homed = true;
    mode = HOLD; startMove(90 * DEG, 90 * DEG, 2.0f);
    return;
  }
  if (!homed || fault) { Serial.println("# home first: type h"); return; }
  if (mode != HOLD) { Serial.println("# busy: wait for the current motion to finish"); return; }
  if (c == 'c' || c == 'l' || c == 'i') { startTraj(c); return; }
  if (c == 'p') {
    int jn; float deg;
    if (sscanf(s.c_str() + 1, "%d %f", &jn, &deg) == 2 && (jn == 1 || jn == 2)) {
      int i = jn - 1; deg = constrain(deg, J[i].thMin / DEG, J[i].thMax / DEG);
      float t1 = r[0], t2 = r[1]; if (i == 0) t1 = deg * DEG; else t2 = deg * DEG;
      startMove(t1, t2, 1.5f); Serial.printf("# %s -> %.1f deg\n", J[i].name, deg);
    }
    return;
  }
  if (c == 's' || c == 'd') {
    int jn; float amp = 30;                                    // optional step size: "s 1 10" = 10 deg step
    int nr = sscanf(s.c_str() + 1, "%d %f", &jn, &amp);
    if (nr < 1 || (jn != 1 && jn != 2)) return;
    amp = constrain(amp, 2.0f, 60.0f);
    testJ = jn - 1; testK = 0; nLog = 0;
    if (c == 's') {
      float tgt = r[testJ] + amp * DEG;
      if (tgt > J[testJ].thMax) tgt = r[testJ] - amp * DEG;    // step down if there is no room above
      Serial.printf("# step %s by %.0f deg\n", J[testJ].name, amp);
      r[testJ] = tgt; testN = 200; mode = STEP;
    } else { testN = 400; mode = DIST; Serial.println("# push the link now (4 s)"); }
  }
}

// ===== 10. Setup and loop =====================================================
void setup() {
  Serial.begin(115200); Serial.setTimeout(20);
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  for (int i = 0; i < 2; i++) {
    ledcAttach(J[i].inA, PWM_FREQ, PWM_BITS); ledcWrite(J[i].inA, 0);
    ledcAttach(J[i].inB, PWM_FREQ, PWM_BITS); ledcWrite(J[i].inB, 0);
    pinMode(J[i].en, OUTPUT); digitalWrite(J[i].en, HIGH);
    ENC[i].attachFullQuad(J[i].encA, J[i].encB); ENC[i].setFilter(1023); ENC[i].clearCount();
  }
  Serial.println("# arm_control ready. Type h to home.");
}

void loop() {
  static unsigned long next = micros();
  handleSerial();
  if (printPending) { printResults(); next = micros(); }
  if ((long)(micros() - next) >= 0) {
    next += 10000;
    if ((long)(micros() - next) >= 0) next = micros() + 10000;   // fell behind (homing/printing blocked the loop): resync, never run catch-up ticks
    tick();
  }
}
