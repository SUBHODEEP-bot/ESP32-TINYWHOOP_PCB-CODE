/*
 * ============================================================================
 *  ESP32-C3 SUPER MINI  -  BRUSHED QUADCOPTER FLIGHT CONTROLLER   (v2.1)
 * ============================================================================
 *  Sensor : MPU6500 (I2C 0x68, AD0 = GND)          SDA = GPIO4, SCL = GPIO5
 *  Motors : SI2302 MOSFET gates (20 kHz PWM), APM Quad-X layout
 *             M1 Front-Right (CCW) = GPIO3     M2 Back-Left (CCW) = GPIO10
 *             M3 Front-Left  (CW)  = GPIO1     M4 Back-Right (CW) = GPIO0
 *  Control: Phone browser over WiFi  ->  http://192.168.4.1
 *
 *  CHANGES IN v2.1  (pin map / hardware config unchanged)
 *   1. Motor test power is adjustable (10..100 %, default 40 %) + "ALL" test.
 *      v2 used a fixed 25 % duty -> only 0.25 x Vbat on average.
 *   2. Mixer: yaw can no longer steal roll/pitch authority (priority mixer),
 *      integrator freezes while the mixer is saturated.
 *   3. IMU orientation wizard (3 captures): the firmware measures how the
 *      MPU is really mounted and builds the axis map itself (saved in flash).
 *      Default map = your drawing (X right, Y front, Z up).
 *   4. LEVEL button (trim roll/pitch to the current pose while disarmed).
 *   5. WiFi: runtime TX-power selector (apply, test, then save), HT20 channel
 *      width, automatic least-crowded channel (1/6/11), RSSI + RTT display,
 *      HTTP keep-alive (no TCP handshake per command), AP watchdog.
 *
 *   8. v2.3: control screen is always landscape (rotated inside the page when the phone stays
 *      portrait, button ROT R/L/OFF), LIGHT button flashes the LEDs on D8 / D9 alternately.
 *   7. v2.2: THR_MAX = 1.0 (full stick = full duty), Setup -> Mixer test (drives the 4
 *      motors through the flight mixer without sensors), duty numbers on the motor bars.
 *   6. Sensor tools (Setup -> IMU live data): raw/mapped accel+gyro, gyro-vs-accel
 *      check, manual gyro sign flip, bench preview of the motor demand.
 *
 *  ARDUINO IDE: Board "ESP32C3 Dev Module", USB CDC On Boot "Enabled".
 *  LED (GPIO8): fast blink = calibrating, heartbeat = ready, solid = ARMED,
 *               double blink = IMU not found / lost.
 *
 *  !!! FIRST TESTS WITH PROPELLERS REMOVED !!!
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <esp_wifi.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

// ============================================================================
//  USER SETTINGS
// ============================================================================
// ---- WiFi ----
#define AP_SSID        "ESP32C3-Drone"
#define AP_PASS        "12345678"            // minimum 8 characters
#define AP_CHANNEL     0                     // 0 = automatic (scan, pick least crowded of 1/6/11)
// Boot-time TX power level (index into PWR_LEVELS below). You can test other
// levels from the phone (Setup -> WiFi range) and press Save when stable.
#define WIFI_PWR_DEFAULT_IDX  0              // 0 = 8.5 dBm (known to connect on your board)

// ---- Pins ----
#define PIN_SDA   4
#define PIN_SCL   5
#define PIN_LED   8                          // onboard status LED (active LOW) - only used when STATUS_LED_ENABLE is 1
#define PIN_L8    8                          // flight light LED on D8 (GPIO8)
#define PIN_L9    9                          // flight light LED on D9 (GPIO9)
#define STATUS_LED_ENABLE 0                  // 0: D8 is used by the flight light only.  1: old status blink on GPIO8 (conflicts with the light)
// Mixer order is FR, BR, BL, FL. Test-sketch outputs map to APM motors
// GPIO0=M4, GPIO1=M3, GPIO3=M1, GPIO10=M2.
static const uint8_t MOTOR_PIN[4] = {3, 0, 10, 1};   // FR, BR, BL, FL
enum { M_FR = 0, M_BR = 1, M_BL = 2, M_FL = 3 };

// ---- PWM ----
#define PWM_FREQ  20000
#define PWM_RES   10
#define PWM_MAX   1023

// ---- IMU default mounting (your drawing) ----
// Sensor frame: X = right, Y = front, Z = up.   Body frame: X = front, Y = left, Z = up.
//   body X (front) = + sensor Y      body Y (left) = - sensor X      body Z (up) = + sensor Z
// If the real board is mounted differently, use Setup -> "IMU orientation wizard"
// instead of editing these numbers.
#define DEF_AX_X  1
#define DEF_SG_X  1
#define DEF_AX_Y  0
#define DEF_SG_Y  (-1)
#define DEF_AX_Z  2
#define DEF_SG_Z  1

// ---- Mixer direction fixes (leave at 1; verified by simulation and bench test) ----
#define ROLL_SIGN    1
#define PITCH_SIGN   1
#define YAW_SIGN     1

// ---- Safety / timing ----
#define LOOP_MS          2          // 500 Hz control loop
// Link-loss handling. Phones pause their WiFi for 0.3 - 1 s now and then (background scans), so the
// old "cut after 0.5 s" turned every such pause into a disarm.  Stages now:
#define LINK_FRESH_MS    500        // command older than this = "no link" (cannot arm, no motor test)
#define STALE_NEUTRAL_MS 150        // stall: roll/pitch/yaw go neutral (drone levels itself), throttle held
#define FADE_START_MS    500        // stall continues: throttle fades down from here ...
#define FAILSAFE_MS     4000        // ... and the motors are cut + disarmed here (set 500 for a hard, fast cut)
#define CRASH_ANGLE      75.0f      // deg, tilt above this -> disarm
#define ARM_MAX_TILT     20.0f      // deg, cannot arm if tilted more
#define ARM_MAX_THR      0.03f      // throttle must be at zero to arm
#define IDLE_DISARM_MS   8000       // armed + zero throttle this long -> disarm
#define TEST_DUTY_DEFAULT 0.40f     // motor test power (adjustable 10..100 % from phone)
#define TEST_MS          1500

// ---- Calibration ----
#define CAL_SAMPLES      500        // 1 second at 500 Hz
#define CAL_GYRO_P2P     4.0f       // max gyro peak-to-peak while still (dps)
#define CAL_MAX_TILT     12.0f      // max initial tilt (deg) for auto level
#define BIAS_TRACK       0.0015f    // slow gyro bias tracking while disarmed
#define ORI_SAMPLES      200        // orientation wizard capture length (0.4 s)
#define ORI_GYRO_P2P     10.0f      // hand-held tolerance (dps)

// ---- HTTP ----
#define HTTP_SLOTS       5

// ============================================================================
//  CORE (pure math - no Arduino calls, tested on a PC simulator)
// ============================================================================
// ==== CORE BEGIN ====
#define DEG2RAD 0.017453292519943295f
#define RAD2DEG 57.29577951308232f

#ifndef THR_MIN
#define THR_MIN        0.04f    // stick below this -> motors OFF
#endif
#ifndef MOTOR_IDLE
#define MOTOR_IDLE     0.06f    // motor duty when stick just above THR_MIN
#endif
#ifndef THR_MAX
#define THR_MAX        1.00f    // full stick = 100 % duty; the mixer only lowers the collective when attitude control needs the headroom
#endif
#ifndef AIRMODE_BOOST
#define AIRMODE_BOOST  0.08f    // max throttle lift to keep control authority
#endif
#ifndef MAX_RATE_RP
#define MAX_RATE_RP    220.0f   // dps, angle loop output limit
#endif
#ifndef MAX_RATE_YAW
#define MAX_RATE_YAW   130.0f   // dps, full yaw stick
#endif
#ifndef YAW_DEADBAND
#define YAW_DEADBAND   0.06f
#endif
#ifndef YAW_HOLD_KP
#define YAW_HOLD_KP    3.0f     // deg error -> dps
#endif
#ifndef YAW_HOLD_MAX
#define YAW_HOLD_MAX   60.0f
#endif
#ifndef I_LIMIT
#define I_LIMIT        0.12f    // integral limit (fraction of motor range)
#endif
#ifndef D_FC
#define D_FC           45.0f    // Hz, D-term low-pass
#endif
#ifndef AHRS_KP
#define AHRS_KP        1.5f
#endif

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float wrap180(float a) { while (a > 180.0f) a -= 360.0f; while (a < -180.0f) a += 360.0f; return a; }
static inline float expoCurve(float x, float e) { return (1.0f - e) * x + e * x * x * x; }
static inline float spanOf(const float v[4]) {
  float mn = v[0], mx = v[0];
  for (int i = 1; i < 4; i++) { if (v[i] < mn) mn = v[i]; if (v[i] > mx) mx = v[i]; }
  return mx - mn;
}

static inline bool tuneFinite(float v) { return v == v && fabsf(v) < 1.0e6f; }

struct Tune {
  float angleKp;   // (deg/s) per deg
  float rateKp;    // roll/pitch rate P  (motor fraction per dps)
  float rateKi;
  float rateKd;
  float yawKp;
  float yawKi;
  float maxAngle;  // deg at full stick
  float expo;      // 0..1
  Tune() : angleKp(4.5f), rateKp(0.0012f), rateKi(0.00450f), rateKd(0.000015f),
           yawKp(0.0025f), yawKi(0.0020f), maxAngle(25.0f), expo(0.30f) {}
  // keep every value finite and inside a safe range
  void clamp() {
  if (!tuneFinite(angleKp))  angleKp = 4.5f;
  if (!tuneFinite(rateKp))   rateKp = 0.0012f;
  if (!tuneFinite(rateKi))   rateKi = 0.0030f;
  if (!tuneFinite(rateKd))   rateKd = 0.000015f;
  if (!tuneFinite(yawKp))    yawKp = 0.0025f;
  if (!tuneFinite(yawKi))    yawKi = 0.0020f;
  if (!tuneFinite(maxAngle)) maxAngle = 25.0f;
  if (!tuneFinite(expo))     expo = 0.30f;
  angleKp  = clampf(angleKp, 1.0f, 12.0f);
  rateKp   = clampf(rateKp, 0.0002f, 0.0060f);
  rateKi   = clampf(rateKi, 0.0f, 0.0100f);
  rateKd   = clampf(rateKd, 0.0f, 0.00012f);
  yawKp    = clampf(yawKp, 0.0002f, 0.0080f);
  yawKi    = clampf(yawKi, 0.0f, 0.0060f);
  maxAngle = clampf(maxAngle, 8.0f, 45.0f);
  expo     = clampf(expo, 0.0f, 0.8f);
}
};

// ---- IMU axis map:  body[i] = sg[i] * sensor[ax[i]]   (i: 0 = front, 1 = left, 2 = up) ----
struct AxisMap {
  int8_t ax[3];
  int8_t sg[3];
  void setDefault() {                       // your drawing: X right, Y front, Z up
    ax[0] = DEF_AX_X; sg[0] = DEF_SG_X;
    ax[1] = DEF_AX_Y; sg[1] = DEF_SG_Y;
    ax[2] = DEF_AX_Z; sg[2] = DEF_SG_Z;
  }
  bool valid() const {
    for (int i = 0; i < 3; i++) {
      if (ax[i] < 0 || ax[i] > 2) return false;
      if (sg[i] != 1 && sg[i] != -1) return false;
    }
    if (ax[0] == ax[1] || ax[0] == ax[2] || ax[1] == ax[2]) return false;
    // physical sensors are right-handed: front x left must equal up
    int cr = ((ax[0] + 1) % 3 == ax[1]) ? 1 : -1;
    return (cr * sg[0] * sg[1] * sg[2]) == 1;
  }
  // Measure the mounting from 3 static poses (sensor-frame accelerometer averages, in g):
  //   lvl = drone flat,  nose = front edge lowered ~35 deg,  right = right edge lowered ~35 deg
  // returns 0 = ok (map stored in *this), 1 = axes unclear / not enough tilt,
  //         2 = inconsistent (left-handed), 3 = level pose not flat
  int solve(const float lvl[3], const float nose[3], const float right[3]) {
    float n = sqrtf(lvl[0] * lvl[0] + lvl[1] * lvl[1] + lvl[2] * lvl[2]);
    if (n < 0.7f) return 3;
    int zi = 0;
    for (int i = 1; i < 3; i++) if (fabsf(lvl[i]) > fabsf(lvl[zi])) zi = i;
    if (fabsf(lvl[zi]) < 0.9f * n) return 3;                 // level pose must be within ~25 deg of flat
    int sz = (lvl[zi] > 0.0f) ? 1 : -1;
    float dN[3], dR[3];
    for (int i = 0; i < 3; i++) { dN[i] = nose[i] - lvl[i]; dR[i] = right[i] - lvl[i]; }
    int xi = -1, yi = -1; float bx = 0, by = 0, ox = 0, oy = 0;
    for (int i = 0; i < 3; i++) {
      if (i == zi) continue;
      if (fabsf(dN[i]) > bx) { ox = bx; bx = fabsf(dN[i]); xi = i; } else if (fabsf(dN[i]) > ox) ox = fabsf(dN[i]);
      if (fabsf(dR[i]) > by) { oy = by; by = fabsf(dR[i]); yi = i; } else if (fabsf(dR[i]) > oy) oy = fabsf(dR[i]);
    }
    if (xi < 0 || yi < 0 || xi == yi) return 1;
    if (bx < 0.25f || by < 0.25f) return 1;
    if (ox > 0.6f * bx || oy > 0.6f * by) return 1;          // tilt was diagonal: ambiguous
    int sx = (dN[xi] < 0.0f) ? 1 : -1;     // nose down: "up" vector loses its front component
    int sy = (dR[yi] > 0.0f) ? 1 : -1;     // right down: "up" vector gains a left component
    AxisMap r;
    r.ax[0] = (int8_t)xi; r.ax[1] = (int8_t)yi; r.ax[2] = (int8_t)zi;
    r.sg[0] = (int8_t)sx; r.sg[1] = (int8_t)sy; r.sg[2] = (int8_t)sz;
    if (!r.valid()) return 2;
    *this = r;
    return 0;
  }
};

// ---- Mahony complementary AHRS (6-axis). q = body -> world rotation ----
struct Mahony {
  float q0, q1, q2, q3;
  float vx, vy, vz;            // estimated "up" direction in body frame
  Mahony() { setIdentity(); }
  void setIdentity() { q0 = 1; q1 = q2 = q3 = 0; vx = vy = 0; vz = 1; }
  void updateV() {
    vx = 2.0f * (q1 * q3 - q0 * q2);
    vy = 2.0f * (q0 * q1 + q2 * q3);
    vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
  }
  void initFromAccel(float ax, float ay, float az) {
    float n = sqrtf(ax * ax + ay * ay + az * az);
    if (n < 1e-3f) { setIdentity(); return; }
    ax /= n; ay /= n; az /= n;
    float roll  = atan2f(ay, az);
    float pitch = asinf(clampf(-ax, -1.0f, 1.0f));
    float cr = cosf(roll * 0.5f),  sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    q0 = cr * cp; q1 = sr * cp; q2 = cr * sp; q3 = -sr * sp;
    updateV();
  }
  // gx,gy,gz : rad/s    ax,ay,az : g
  void update(float gx, float gy, float gz, float ax, float ay, float az, float dt, float kp) {
    float n = sqrtf(ax * ax + ay * ay + az * az);
    if (n > 0.7f && n < 1.3f) {            // ignore accel during hard maneuvers
      ax /= n; ay /= n; az /= n;
      float ex = ay * vz - az * vy;
      float ey = az * vx - ax * vz;
      float ez = ax * vy - ay * vx;
      gx += kp * ex; gy += kp * ey; gz += kp * ez;
    }
    float h = 0.5f * dt;
    gx *= h; gy *= h; gz *= h;
    float qa = q0, qb = q1, qc = q2;
    q0 += (-qb * gx - qc * gy - q3 * gz);
    q1 += ( qa * gx + qc * gz - q3 * gy);
    q2 += ( qa * gy - qb * gz + q3 * gx);
    q3 += ( qa * gz + qb * gy - qc * gx);
    float nn = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (nn < 1e-6f) { setIdentity(); return; }
    nn = 1.0f / nn;
    q0 *= nn; q1 *= nn; q2 *= nn; q3 *= nn;
    updateV();
  }
  float yawDeg() const { return atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD2DEG; }
};

// ---- single-axis rate PID (derivative on measurement, filtered) ----
struct PidAxis {
  float i, prev, dF;
  PidAxis() : i(0), prev(0), dF(0) {}
  void reset(float meas) { i = 0; prev = meas; dF = 0; }
  float update(float kp, float ki, float kd, float sp, float meas, float dt, float iGain, float dAlpha) {
    float e = sp - meas;
    i += e * ki * iGain * dt;
    i = clampf(i, -I_LIMIT, I_LIMIT);
    float d = -(meas - prev) / dt;
    prev = meas;
    dF += dAlpha * (d - dF);
    return kp * e + i + kd * dF;
  }
};

// ---- X-quad mixer with axis priority --------------------------------------------------
// rOut+ (right side down): left motors up      pOut+ (nose down): back motors up
// yOut+ (CCW)            : CW motors (BR, FL) up
// Roll+pitch are mixed first. Yaw may only use the headroom that is left: it can never push a
// motor below zero (beyond what roll/pitch alone already need) and never lowers collective
// throttle (beyond what roll/pitch alone already need).  Returns true if anything was limited.
static bool mixMotors(float rOut, float pOut, float yOut, float base, float out[4]) {
  float rp[4], yw[4], mix[4];
  rp[0] = -rOut - pOut;  rp[1] = -rOut + pOut;  rp[2] =  rOut + pOut;  rp[3] =  rOut - pOut;
  yw[0] = -yOut;         yw[1] =  yOut;         yw[2] = -yOut;         yw[3] =  yOut;
  bool limited = false;
  float rpSpan = spanOf(rp);
  if (rpSpan > 1.0f) { float k = 1.0f / rpSpan; for (int i = 0; i < 4; i++) rp[i] *= k; limited = true; }
  float rpMin = rp[0], rpMax = rp[0];
  for (int i = 1; i < 4; i++) { if (rp[i] < rpMin) rpMin = rp[i]; if (rp[i] > rpMax) rpMax = rp[i]; }
  float lowLim  = fminf(rpMin, -(base + AIRMODE_BOOST));      // yaw may not go lower than this
  float highLim = fmaxf(rpMax, 1.0f - base);                  // yaw may not go higher than this
  float ys = 1.0f;
  for (int i = 0; i < 4; i++) mix[i] = rp[i] + yw[i];
  {
    float mn = mix[0], mx = mix[0];
    for (int i = 1; i < 4; i++) { if (mix[i] < mn) mn = mix[i]; if (mix[i] > mx) mx = mix[i]; }
    if ((mx - mn) > 1.0f || mn < lowLim || mx > highLim) {    // find the largest yaw share that fits
      float lo = 0.0f, hi = 1.0f;
      for (int k = 0; k < 10; k++) {
        float mid = 0.5f * (lo + hi);
        float a = 1.0e9f, b = -1.0e9f;
        for (int i = 0; i < 4; i++) { float v = rp[i] + mid * yw[i]; if (v < a) a = v; if (v > b) b = v; }
        if ((b - a) <= 1.0f && a >= lowLim && b <= highLim) lo = mid; else hi = mid;
      }
      ys = lo; limited = true;
    }
  }
  float mn = 1.0e9f, mx = -1.0e9f;
  for (int i = 0; i < 4; i++) { mix[i] = rp[i] + ys * yw[i]; if (mix[i] < mn) mn = mix[i]; if (mix[i] > mx) mx = mix[i]; }
  float lo = -mn, hi = 1.0f - mx;
  float b = base;
  if (b > hi) { b = hi; limited = true; }                     // top saturation: give up throttle
  float need = lo - b;
  if (need > 0.0f) { b += fminf(need, AIRMODE_BOOST); limited = true; }   // bottom: limited air-mode
  for (int i = 0; i < 4; i++) out[i] = clampf(b + mix[i], 0.0f, 1.0f);
  return limited;
}

// ---- gyro <-> accelerometer consistency check (done by turning the drone by hand, disarmed) -------------
// For roll and pitch the angle seen by the accelerometer must change in the SAME direction as the gyro
// rate. A negative correlation means that gyro axis has the wrong sign (or is mapped to the wrong axis).
struct ConsCheck {
  float sa[3], sgx, sgy, t;
  int   n;
  bool  have;
  float prevR, prevP;
  float sxy[2], sxx[2], syy[2];
  int   cnt[2];
  int   verdict[2];                // 0 = unknown, 1 = OK, 2 = INVERTED
  ConsCheck() { reset(); verdict[0] = verdict[1] = 0; }
  void clearWindow() { sa[0] = sa[1] = sa[2] = 0; sgx = sgy = 0; t = 0; n = 0; }
  void reset() {
    clearWindow(); have = false; prevR = prevP = 0;
    for (int k = 0; k < 2; k++) { sxy[k] = sxx[k] = syy[k] = 0; cnt[k] = 0; }
  }
  void accum(int k, float gm, float am) {
    if (fabsf(gm) < 25.0f) return;                           // only count real rotation
    sxy[k] += gm * am; sxx[k] += gm * gm; syy[k] += am * am;
    if (++cnt[k] >= 10) {                                    // about 0.5 s of motion
      float d = sqrtf(sxx[k] * syy[k]);
      float r = (d > 1.0e-6f) ? sxy[k] / d : 0.0f;
      if (fabsf(r) > 0.5f) verdict[k] = (r > 0.0f) ? 1 : 2;
      sxy[k] = sxx[k] = syy[k] = 0; cnt[k] = 0;
    }
  }
  // a: g (body)   g: dps (body, bias corrected)
  void update(const float a[3], const float g[3], float dt) {
    sa[0] += a[0]; sa[1] += a[1]; sa[2] += a[2]; sgx += g[0]; sgy += g[1]; t += dt;
    if (++n < 25) return;                                    // 25 samples = 50 ms windows
    float inv = 1.0f / n;
    float ax = sa[0] * inv, ay = sa[1] * inv, az = sa[2] * inv, gR = sgx * inv, gP = sgy * inv, T = t;
    clearWindow();
    float m = sqrtf(ax * ax + ay * ay + az * az);
    if (m < 0.85f || m > 1.15f) { have = false; return; }    // shaking: accelerometer angle not trustworthy
    float rAcc = atan2f(ay, az) * RAD2DEG;
    float pAcc = asinf(clampf(-ax / m, -1.0f, 1.0f)) * RAD2DEG;
    if (have && T > 0.01f) {
      accum(0, gR, wrap180(rAcc - prevR) / T);
      accum(1, gP, wrap180(pAcc - prevP) / T);
    }
    prevR = rAcc; prevP = pAcc; have = true;
  }
};

// ---- the flight core: attitude estimate + cascaded PID + mixer ----
struct FlightCore {
  Tune   tune;
  Mahony ahrs;
  PidAxis pidR, pidP, pidY;
  float roll, pitch, yaw;            // deg. roll+ = right side down, pitch+ = nose down, yaw+ = CCW
  float rollTrim, pitchTrim;
  float yawTarget; bool yawHold;
  bool  sat;                         // mixer was saturated last cycle -> freeze integrators
  float out[4];                      // motor duty 0..1  (FR, BR, BL, FL)
  FlightCore() : roll(0), pitch(0), yaw(0), rollTrim(0), pitchTrim(0), yawTarget(0), yawHold(true), sat(false) {
    for (int i = 0; i < 4; i++) out[i] = 0;
  }
  void computeAngles() {
    roll  = atan2f(ahrs.vy, ahrs.vz) * RAD2DEG - rollTrim;
    pitch = asinf(clampf(-ahrs.vx, -1.0f, 1.0f)) * RAD2DEG - pitchTrim;
    yaw   = ahrs.yawDeg();
  }
  void initAttitude(float ax, float ay, float az) { ahrs.initFromAccel(ax, ay, az); computeAngles(); }
  // a: g (body)   g: dps (body, bias corrected)
  void estimate(const float a[3], const float g[3], float dt) {
    ahrs.update(g[0] * DEG2RAD, g[1] * DEG2RAD, g[2] * DEG2RAD, a[0], a[1], a[2], dt, AHRS_KP);
    computeAngles();
  }
  void beginFlight(const float g[3]) {
    pidR.reset(g[0]); pidP.reset(g[1]); pidY.reset(g[2]);
    yawTarget = yaw; yawHold = true; sat = false;
    for (int i = 0; i < 4; i++) out[i] = 0;
  }
  void motorsOff() { for (int i = 0; i < 4; i++) out[i] = 0; }

  // sticks: thr 0..1, roll/pitch/yaw -1..1 (roll+ = right, pitch+ = forward, yaw+ = right/CW)
  void control(float thr, float rIn, float pIn, float yIn, const float g[3], float dt) {
    thr = clampf(thr, 0.0f, 1.0f);
    rIn = clampf(rIn, -1.0f, 1.0f); pIn = clampf(pIn, -1.0f, 1.0f); yIn = clampf(yIn, -1.0f, 1.0f);
    if (thr < THR_MIN) {                         // motors off on the ground
      pidR.reset(g[0]); pidP.reset(g[1]); pidY.reset(g[2]);
      yawTarget = yaw; yawHold = true; sat = false;
      motorsOff();
      return;
    }
    // --- outer loop: stick -> angle setpoint -> rate setpoint ---
    float rollSp  = expoCurve(rIn, tune.expo) * tune.maxAngle;
    float pitchSp = expoCurve(pIn, tune.expo) * tune.maxAngle;
    float rRate = clampf(tune.angleKp * (rollSp  - roll),  -MAX_RATE_RP, MAX_RATE_RP);
    float pRate = clampf(tune.angleKp * (pitchSp - pitch), -MAX_RATE_RP, MAX_RATE_RP);
    float yRate;
    if (fabsf(yIn) > YAW_DEADBAND) {
      yRate = -expoCurve(yIn, tune.expo) * MAX_RATE_YAW;   // stick right = clockwise
      yawHold = false;
    } else if (!yawHold) {
      yRate = 0.0f;
      if (fabsf(g[2]) < 15.0f) { yawTarget = yaw; yawHold = true; }
    } else {
      yRate = clampf(YAW_HOLD_KP * wrap180(yawTarget - yaw), -YAW_HOLD_MAX, YAW_HOLD_MAX);
    }
    // --- inner loop: rate PID ---
    float iGain  = clampf((thr - 0.10f) / 0.10f, 0.0f, 1.0f);   // integrate only when airborne
    if (sat) iGain = 0.0f;                                       // anti-windup while saturated
    float dAlpha = dt / (dt + 1.0f / (6.2831853f * D_FC));
    float rOut = ROLL_SIGN  * pidR.update(tune.rateKp, tune.rateKi, tune.rateKd, rRate, g[0], dt, iGain, dAlpha);
    float pOut = PITCH_SIGN * pidP.update(tune.rateKp, tune.rateKi, tune.rateKd, pRate, g[1], dt, iGain, dAlpha);
    float yOut = YAW_SIGN   * pidY.update(tune.yawKp,  tune.yawKi,  0.0f,        yRate, g[2], dt, iGain, dAlpha);
    // --- throttle: stick -> duty (linear, max THR_MAX) ---
    float tn   = (thr - THR_MIN) / (1.0f - THR_MIN);
    float base = MOTOR_IDLE + tn * (THR_MAX - MOTOR_IDLE);
    base /= clampf(ahrs.vz, 0.80f, 1.0f);                       // tilt compensation
    // --- X mixer with priority: roll+pitch first, yaw only gets what is left ---
    sat = mixMotors(rOut, pOut, yOut, base, out);
  }
};
// ==== CORE END ====

// ============================================================================
//  HTTP / WIFI UTILITIES (pure, tested on a PC)
// ============================================================================
// ==== HTTP-UTIL BEGIN ====
struct ReqParser {
  char     line[150];
  uint8_t  len;
  bool     lineDone, done;
  uint32_t tail;
  void reset() { len = 0; lineDone = false; done = false; tail = 0; line[0] = 0; }
  ReqParser() { reset(); }
  bool started() const { return len > 0 || lineDone; }
  void feed(char c) {
    if (done) return;
    tail = (tail << 8) | (uint8_t)c;
    if (!lineDone) {
      if (c == '\n') {
        lineDone = true;
        if (len && line[len - 1] == '\r') len--;
        line[len] = 0;
      } else if (len < sizeof(line) - 1) {
        line[len++] = c;
      }
    }
    if (tail == 0x0D0A0D0Au || (tail & 0xFFFFu) == 0x0A0Au) done = true;
  }
};

// "GET /path?query HTTP/1.1"  ->  path (copied) and query pointer (inside path buffer)
static bool splitRequest(const char *line, char *path, size_t pathMax, const char **query) {
  *query = nullptr;
  if (strncmp(line, "GET ", 4) != 0) return false;
  const char *p = line + 4;
  size_t n = 0;
  while (*p && *p != ' ' && n < pathMax - 1) path[n++] = *p++;
  path[n] = 0;
  if (n == 0) return false;
  char *qm = strchr(path, '?');
  if (qm) { *qm = 0; *query = qm + 1; }
  return true;
}

static bool queryInt(const char *q, const char *key, int *out) {
  if (!q) return false;
  size_t kl = strlen(key);
  const char *p = q;
  while (*p) {
    if (strncmp(p, key, kl) == 0 && p[kl] == '=') { *out = atoi(p + kl + 1); return true; }
    const char *amp = strchr(p, '&');
    if (!amp) break;
    p = amp + 1;
  }
  return false;
}

// pick the least loaded of the three non-overlapping 2.4 GHz channels (1, 6, 11)
static uint8_t pickChannel(const uint8_t *ch, const int8_t *rssi, int n) {
  static const uint8_t cand[3] = {1, 6, 11};
  float best = 1.0e30f;
  uint8_t bc = 1;
  for (int k = 0; k < 3; k++) {
    float load = 0.0f;
    for (int i = 0; i < n; i++) {
      int d = (int)ch[i] - (int)cand[k];
      if (d < 0) d = -d;
      if (d >= 5) continue;                                   // does not overlap
      float w = powf(10.0f, rssi[i] / 10.0f) * 1.0e9f;       // linear power
      load += w * (1.0f - 0.2f * d);
    }
    if (load < best) { best = load; bc = cand[k]; }
  }
  return bc;
}

// milliseconds since the last command (never negative, huge if no command yet)
static inline uint32_t cmdAge(uint32_t now, uint32_t last) {
  if (last == 0) return 0xFFFFFFFFu;
  int32_t d = (int32_t)(now - last);
  return d < 0 ? 0u : (uint32_t)d;
}
// throttle scale while the link is stalled: 1.0 until FADE_START_MS, then down to 0.4 at FAILSAFE_MS
static inline float fsThrScale(uint32_t age) {
  if (age <= (uint32_t)FADE_START_MS) return 1.0f;
  if (age >= (uint32_t)FAILSAFE_MS) return 0.4f;
  return 1.0f - 0.6f * (float)(age - FADE_START_MS) / (float)(FAILSAFE_MS - FADE_START_MS);
}
// ==== HTTP-UTIL END ====

// ============================================================================
//  GLOBAL STATE
// ============================================================================
enum { ST_NOIMU = 0, ST_CALIB = 1, ST_READY = 2, ST_ARMED = 3 };
enum { CAL_OK = 0, CAL_HOLD = 1, CAL_NOT_LEVEL = 2, CAL_ORIENT = 3, CAL_BADG = 4 };
enum { W_NONE = 0, W_THR = 1, W_NOTREADY = 2, W_NOLINK = 3, W_TILT = 4, W_LINK_LOST = 5,
       W_CRASH = 6, W_IMU = 7, W_IDLE = 8, W_USER = 9, W_STUCK = 10, W_LEVEL_FAIL = 11, W_LEVEL_OK = 12 };
enum { ORI_IDLE = 0, ORI_CAPTURING = 1, ORI_STEP_OK = 2, ORI_MOVED = 3, ORI_DONE = 4,
       ORI_FAIL_AXIS = 5, ORI_FAIL_HAND = 6, ORI_FAIL_LEVEL = 7 };
#define REQ_ARM     1
#define REQ_DISARM  2
#define REQ_CAL     4
#define REQ_LEVEL   8
#define TUNE_VER    3

struct Cmd { float thr, roll, pitch, yaw; };

static const wifi_power_t PWR_LEVELS[6] = { WIFI_POWER_8_5dBm, WIFI_POWER_11dBm, WIFI_POWER_13dBm,
                                            WIFI_POWER_15dBm, WIFI_POWER_17dBm, WIFI_POWER_19_5dBm };

static portMUX_TYPE gMux = portMUX_INITIALIZER_UNLOCKED;
static Cmd gCmd = {0, 0, 0, 0};
static volatile uint32_t gLastCmdMs = 0;
static volatile uint32_t gGapMax = 0, gGapShown = 0, gLoopMax = 0, gLoopShown = 0;   // link diagnostics
static volatile uint16_t gGapCnt = 0;
static volatile uint8_t  gReqFlags = 0;
static volatile int8_t   gTestMotor = -1;          // 0..3 single motor, 4 = all
static volatile float    gTestDuty = TEST_DUTY_DEFAULT;
static volatile uint32_t gTestUntil = 0;
static volatile int8_t   gMixTest = -1;            // mixer test pattern 0..5 (props OFF!)
static volatile uint32_t gMixUntil = 0;
static Tune gTuneShared;
static volatile bool gTuneDirty = false;

static FlightCore gCore;
static AxisMap gMap;
static volatile uint8_t gState = ST_NOIMU;
static volatile uint8_t gCalMsg = CAL_HOLD, gCalProg = 0, gWarn = W_NONE;
static volatile float gTelRoll = 0, gTelPitch = 0, gTelYaw = 0;
static volatile uint8_t gMotPct[4] = {0, 0, 0, 0};
static volatile uint16_t gHz = 0;
static volatile bool gLinkOk = false;
static ConsCheck gCons;
static volatile uint8_t gCheck[2] = {0, 0};                 // gyro/accel check result for roll, pitch
static volatile float gLiveSa[3], gLiveSg[3], gLiveA[3], gLiveG[3];
static volatile bool gPreview = false;                      // bench preview: show motor demand, motors stay OFF
static int8_t gGyroSign[3] = {1, 1, 1};                     // manual per-axis gyro sign (body frame)
static volatile int8_t gFlipReq = -1;
static volatile uint8_t gStaCount = 0;
static volatile uint8_t gWho = 0;
static volatile int8_t gRssi = 0;
static volatile uint8_t gPwrIdx = WIFI_PWR_DEFAULT_IDX;
static volatile bool    gLight = false;                     // flight light on/off (phone button)
static uint8_t gApChannel = 1;

static float gBias[3] = {0, 0, 0};
static uint32_t gWarnUntil = 0, gLastInitTry = 0, gIdleSince = 0, gLastSig = 0;
static uint16_t gSameCnt = 0;
static uint8_t gImuFail = 0;
static bool gNeedRecover = false;

struct CalData { uint16_t n; float sg[3], sa[3], gmin[3], gmax[3]; };
static CalData cal;

// orientation wizard
static volatile int8_t  gOriReq = -1;               // web -> flight task: 0..2 capture, 9 = reset to default
static volatile uint8_t gOriStatus = ORI_IDLE, gOriMask = 0;
static int8_t   gOriCur = -1;
static uint16_t gOriN = 0;
static float    gOriSum[3], gOriMin[3], gOriMax[3], gOriVec[3][3];

// ============================================================================
//  PWM / MOTORS
// ============================================================================
static void pwmBegin() {
  for (int i = 0; i < 4; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(MOTOR_PIN[i], PWM_FREQ, PWM_RES);
    ledcWrite(MOTOR_PIN[i], 0);
#else
    ledcSetup(i, PWM_FREQ, PWM_RES);
    ledcAttachPin(MOTOR_PIN[i], i);
    ledcWrite(i, 0);
#endif
  }
}

static void motorWriteF(int i, float v) {
  v = clampf(v, 0.0f, 1.0f);
  uint32_t d = (uint32_t)(v * PWM_MAX + 0.5f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_PIN[i], d);
#else
  ledcWrite(i, d);
#endif
  gMotPct[i] = (uint8_t)(v * 100.0f + 0.5f);
}

static void motorsOff() { for (int i = 0; i < 4; i++) motorWriteF(i, 0.0f); }

// ============================================================================
//  I2C / MPU6500
// ============================================================================
#define MPU_ADDR 0x68

static void i2cBegin() {
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(4);
}

static void i2cRecover() {            // free a stuck bus (slave holding SDA low)
  Wire.end();
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT);
  for (int i = 0; i < 9; i++) {
    digitalWrite(PIN_SCL, LOW);  delayMicroseconds(6);
    digitalWrite(PIN_SCL, HIGH); delayMicroseconds(6);
  }
  i2cBegin();
}

static bool i2cWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool i2cReadRegs(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static bool imuInit() {
  uint8_t who = 0;
  if (!i2cReadRegs(0x75, &who, 1)) return false;
  if (who == 0x00 || who == 0xFF) return false;
  gWho = who;
  i2cWriteReg(0x6B, 0x80);  delay(100);       // device reset
  i2cWriteReg(0x6B, 0x01);  delay(10);        // PLL clock
  i2cWriteReg(0x6C, 0x00);                    // all axes on
  i2cWriteReg(0x19, 0x00);                    // sample rate = 1 kHz
  i2cWriteReg(0x1A, 0x02);                    // gyro DLPF 92 Hz
  i2cWriteReg(0x1B, 0x08);                    // gyro +-500 dps
  i2cWriteReg(0x1C, 0x08);                    // accel +-4 g
  i2cWriteReg(0x1D, 0x03);                    // accel DLPF 44.8 Hz
  delay(50);
  uint8_t chk = 0;
  if (!i2cReadRegs(0x1B, &chk, 1)) return false;
  return chk == 0x08;
}

// raw SENSOR-frame accel (g) and gyro (dps)
static bool imuRead(float sa[3], float sg[3], uint32_t &sig) {
  uint8_t b[14];
  if (!i2cReadRegs(0x3B, b, 14)) return false;
  int16_t rax = (int16_t)((b[0] << 8) | b[1]);
  int16_t ray = (int16_t)((b[2] << 8) | b[3]);
  int16_t raz = (int16_t)((b[4] << 8) | b[5]);
  int16_t rgx = (int16_t)((b[8] << 8) | b[9]);
  int16_t rgy = (int16_t)((b[10] << 8) | b[11]);
  int16_t rgz = (int16_t)((b[12] << 8) | b[13]);
  sa[0] = rax / 8192.0f; sa[1] = ray / 8192.0f; sa[2] = raz / 8192.0f;
  sg[0] = rgx / 65.5f;   sg[1] = rgy / 65.5f;   sg[2] = rgz / 65.5f;
  uint32_t h = 2166136261u;                    // FNV hash of data bytes (no temperature)
  for (int i = 0; i < 14; i++) { if (i == 6 || i == 7) continue; h = (h ^ b[i]) * 16777619u; }
  sig = h;
  return true;
}

// sensor frame -> body frame (front, left, up) using the axis map
static void mapBody(const float sa[3], const float sg[3], float a[3], float g[3]) {
  for (int i = 0; i < 3; i++) {
    a[i] = (float)gMap.sg[i] * sa[gMap.ax[i]];
    g[i] = (float)gMap.sg[i] * sg[gMap.ax[i]];
  }
}

// ============================================================================
//  STATE HELPERS
// ============================================================================
static void setReq(uint8_t f) { portENTER_CRITICAL(&gMux); gReqFlags |= f; portEXIT_CRITICAL(&gMux); }
static uint8_t takeReq() { portENTER_CRITICAL(&gMux); uint8_t f = gReqFlags; gReqFlags = 0; portEXIT_CRITICAL(&gMux); return f; }

static void setWarn(uint8_t w) { gWarn = w; gWarnUntil = millis() + 4000; }

// Disarmed outputs: all zero, except the motor test (needs a live phone link)
static void outputsIdle(uint32_t nowMs) {
  int mk = gMixTest;                                       // mixer test: same mixer + sign table as in flight
  if (gLinkOk && mk >= 0 && mk <= 5 && (int32_t)(gMixUntil - nowMs) > 0) {
    float r = 0, p = 0, y = 0;
    switch (mk) {
      case 0: r = -0.20f; break;     // right side UP   (right motors faster)
      case 1: r =  0.20f; break;     // left side UP
      case 2: p = -0.20f; break;     // front UP        (front motors faster)
      case 3: p =  0.20f; break;     // rear UP
      case 4: y =  0.20f; break;     // yaw CCW         (CW motors BR, FL faster)
      default: y = -0.20f; break;    // yaw CW
    }
    float o[4];
    mixMotors(r, p, y, 0.50f, o);
    for (int i = 0; i < 4; i++) motorWriteF(i, o[i]);
    return;
  }
  int t = gTestMotor;
  bool testOn = gLinkOk && t >= 0 && t <= 4 && (int32_t)(gTestUntil - nowMs) > 0;
  float d = gTestDuty;
  for (int i = 0; i < 4; i++) motorWriteF(i, (testOn && (t == 4 || i == t)) ? d : 0.0f);
}

static void startCalibration() {
  memset(&cal, 0, sizeof(cal));
  for (int i = 0; i < 3; i++) { cal.gmin[i] = 1.0e9f; cal.gmax[i] = -1.0e9f; gBias[i] = 0; }
  gCalMsg = CAL_HOLD; gCalProg = 0;
  motorsOff();
  gState = ST_CALIB;
}

static void restartCalWindow(uint8_t msg) {
  cal.n = 0;
  for (int i = 0; i < 3; i++) { cal.sg[i] = 0; cal.sa[i] = 0; cal.gmin[i] = 1.0e9f; cal.gmax[i] = -1.0e9f; }
  gCalMsg = msg; gCalProg = 0;
}

static void calibStep(const float a[3], const float g[3]) {
  for (int i = 0; i < 3; i++) {
    cal.sg[i] += g[i]; cal.sa[i] += a[i];
    if (g[i] < cal.gmin[i]) cal.gmin[i] = g[i];
    if (g[i] > cal.gmax[i]) cal.gmax[i] = g[i];
  }
  cal.n++;
  float p2p = 0;
  for (int i = 0; i < 3; i++) p2p = fmaxf(p2p, cal.gmax[i] - cal.gmin[i]);
  if (p2p > CAL_GYRO_P2P) { restartCalWindow(CAL_HOLD); return; }       // it moved
  gCalProg = (uint8_t)(cal.n * 100UL / CAL_SAMPLES);
  if (cal.n < CAL_SAMPLES) return;

  float inv = 1.0f / cal.n;
  float ag[3], aa[3];
  for (int i = 0; i < 3; i++) { ag[i] = cal.sg[i] * inv; aa[i] = cal.sa[i] * inv; }
  float mag = sqrtf(aa[0] * aa[0] + aa[1] * aa[1] + aa[2] * aa[2]);
  if (mag < 0.85f || mag > 1.15f) { restartCalWindow(CAL_BADG); return; }
  if (aa[2] < 0.3f * mag)         { restartCalWindow(CAL_ORIENT); return; }   // upside-down / wrong mapping
  float tilt = acosf(clampf(aa[2] / mag, -1.0f, 1.0f)) * RAD2DEG;
  if (tilt > CAL_MAX_TILT)        { restartCalWindow(CAL_NOT_LEVEL); return; }

  for (int i = 0; i < 3; i++) gBias[i] = ag[i];
  gCore.rollTrim  = atan2f(aa[1], aa[2]) * RAD2DEG;
  gCore.pitchTrim = asinf(clampf(-aa[0] / mag, -1.0f, 1.0f)) * RAD2DEG;
  gCore.initAttitude(aa[0], aa[1], aa[2]);
  gCalMsg = CAL_OK; gCalProg = 100;
  gState = ST_READY;
}

static void disarm(uint8_t why) {
  motorsOff();
  gCore.motorsOff();
  gState = ST_READY;
  if (why != W_NONE) setWarn(why);
}

static void imuLost(uint8_t why) {
  motorsOff();
  gCore.motorsOff();
  gState = ST_NOIMU;
  setWarn(why);
  gImuFail = 0; gSameCnt = 0;
  gNeedRecover = true;
  gLastInitTry = millis();
}

static void ledUpdate(uint32_t nowMs) {
#if STATUS_LED_ENABLE
  bool on = false;
  uint32_t ph = nowMs % 1000;
  switch (gState) {
    case ST_NOIMU: on = (ph < 80) || (ph > 200 && ph < 280); break;
    case ST_CALIB: on = ((nowMs / 100) & 1); break;
    case ST_READY: on = (ph < 120); break;
    default:       on = true; break;
  }
  digitalWrite(PIN_LED, on ? LOW : HIGH);
#else
  (void)nowMs;
#endif
}

// ============================================================================
//  SETTINGS STORAGE
// ============================================================================
static void tuneLoad() {
  Preferences p;
  if (!p.begin("drone", true)) return;
  Tune t;
  size_t n = p.getBytes("tune", &t, sizeof(Tune));
  uint32_t ver = p.getUInt("ver", 0);
  uint8_t pw = p.getUChar("pwr", WIFI_PWR_DEFAULT_IDX);
  AxisMap m;
  size_t on = p.getBytes("orient", &m, sizeof(AxisMap));
  int8_t gs[3] = {1, 1, 1};
  size_t gn = p.getBytes("gsign", gs, 3);
  p.end();
  if (gn == 3 && (gs[0] == 1 || gs[0] == -1) && (gs[1] == 1 || gs[1] == -1) && (gs[2] == 1 || gs[2] == -1))
    for (int i = 0; i < 3; i++) gGyroSign[i] = gs[i];
  if (n == sizeof(Tune) && ver == TUNE_VER) { t.clamp(); gTuneShared = t; }
  if (pw < 6) gPwrIdx = pw;
  if (on == sizeof(AxisMap) && m.valid()) gMap = m;
}

static bool tuneSave() {
  Preferences p;
  if (!p.begin("drone", false)) return false;
  Tune t;
  portENTER_CRITICAL(&gMux); t = gTuneShared; portEXIT_CRITICAL(&gMux);
  p.putBytes("tune", &t, sizeof(Tune));
  p.putUInt("ver", TUNE_VER);
  p.end();
  return true;
}

static bool wifiPwrSave() {
  Preferences p;
  if (!p.begin("drone", false)) return false;
  p.putUChar("pwr", gPwrIdx);
  p.end();
  return true;
}

static bool orientSave() {
  Preferences p;
  if (!p.begin("drone", false)) return false;
  p.putBytes("orient", &gMap, sizeof(AxisMap));
  p.end();
  return true;
}

// ============================================================================
//  ORIENTATION WIZARD (runs in the flight task while disarmed)
// ============================================================================
static bool gyroSignSave() {
  Preferences p;
  if (!p.begin("drone", false)) return false;
  p.putBytes("gsign", gGyroSign, 3);
  p.end();
  return true;
}

static void oriStep(const float sa[3], const float sg[3]) {
  int8_t rq = gOriReq;
  if (rq >= 0) {
    gOriReq = -1;
    if (rq == 9) {                                        // back to the drawing default
      gMap.setDefault(); orientSave();
      for (int i = 0; i < 3; i++) gGyroSign[i] = 1;
      gyroSignSave();
      gOriMask = 0; gOriCur = -1; gOriStatus = ORI_IDLE;
      startCalibration();
      return;
    }
    if (rq <= 2) {
      gOriCur = rq; gOriN = 0; gOriStatus = ORI_CAPTURING;
      for (int i = 0; i < 3; i++) { gOriSum[i] = 0; gOriMin[i] = 1.0e9f; gOriMax[i] = -1.0e9f; }
    }
  }
  if (gOriCur < 0) return;
  for (int i = 0; i < 3; i++) {
    gOriSum[i] += sa[i];
    if (sg[i] < gOriMin[i]) gOriMin[i] = sg[i];
    if (sg[i] > gOriMax[i]) gOriMax[i] = sg[i];
  }
  if (++gOriN < ORI_SAMPLES) return;

  float p2p = 0;
  for (int i = 0; i < 3; i++) p2p = fmaxf(p2p, gOriMax[i] - gOriMin[i]);
  float v[3];
  for (int i = 0; i < 3; i++) v[i] = gOriSum[i] / gOriN;
  float mag = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  int8_t cur = gOriCur;
  gOriCur = -1;
  if (p2p > ORI_GYRO_P2P || mag < 0.85f || mag > 1.15f) { gOriStatus = ORI_MOVED; return; }
  for (int i = 0; i < 3; i++) gOriVec[cur][i] = v[i];
  gOriMask |= (uint8_t)(1 << cur);
  gOriStatus = ORI_STEP_OK;
  if (gOriMask == 7) {
    AxisMap m;
    int rc = m.solve(gOriVec[0], gOriVec[1], gOriVec[2]);
    gOriMask = 0;
    if (rc == 0) {
      gMap = m; orientSave();
      for (int i = 0; i < 3; i++) gGyroSign[i] = 1;      // new axis map: start from clean gyro signs
      gyroSignSave();
      gOriStatus = ORI_DONE;
      startCalibration();                                 // axes changed: calibrate again (keep still!)
    } else {
      gOriStatus = (rc == 3) ? ORI_FAIL_LEVEL : (rc == 2 ? ORI_FAIL_HAND : ORI_FAIL_AXIS);
    }
  }
}

// ============================================================================
//  FLIGHT STEP  (runs every LOOP_MS in its own task)
// ============================================================================
static void flightStep(float dt) {
  const uint32_t nowMs = millis();
  const uint8_t req = takeReq();

  if (gTuneDirty) {
    portENTER_CRITICAL(&gMux);
    gCore.tune = gTuneShared;
    gTuneDirty = false;
    portEXIT_CRITICAL(&gMux);
  }
  if (gWarn != W_NONE && (int32_t)(nowMs - gWarnUntil) > 0) gWarn = W_NONE;

  Cmd cmd;
  portENTER_CRITICAL(&gMux);
  cmd = gCmd;
  portEXIT_CRITICAL(&gMux);
  const uint32_t cmdAgeMs = cmdAge(nowMs, gLastCmdMs);      // computed once: no race with the web task
  const bool linkOk = cmdAgeMs < (uint32_t)LINK_FRESH_MS;
  gLinkOk = linkOk;
  ledUpdate(nowMs);

  // ---------------- no IMU: retry every second ----------------
  if (gState == ST_NOIMU) {
    outputsIdle(nowMs);
    if ((uint32_t)(nowMs - gLastInitTry) >= 1000) {
      gLastInitTry = nowMs;
      if (gNeedRecover) i2cRecover();
      if (imuInit()) { gNeedRecover = false; startCalibration(); }
      else gNeedRecover = true;
    }
    return;
  }

  // ---------------- read sensor ----------------
  float sa[3], sg[3], a[3], g[3];
  uint32_t sig;
  if (!imuRead(sa, sg, sig)) {
    if (++gImuFail >= 5) imuLost(W_IMU);
    return;
  }
  gImuFail = 0;
  if (sig == gLastSig) { if (++gSameCnt >= 150) { imuLost(W_STUCK); return; } }
  else gSameCnt = 0;
  gLastSig = sig;
  mapBody(sa, sg, a, g);
  for (int i = 0; i < 3; i++) g[i] *= (float)gGyroSign[i];           // optional manual gyro sign fix
  for (int i = 0; i < 3; i++) { gLiveSa[i] = sa[i]; gLiveSg[i] = sg[i]; gLiveA[i] = a[i]; gLiveG[i] = g[i]; }

  // ---------------- calibration ----------------
  if (gState == ST_CALIB) {
    if (req & REQ_CAL) startCalibration();
    calibStep(a, g);
    outputsIdle(nowMs);
    return;
  }

  // ---------------- attitude ----------------
  for (int i = 0; i < 3; i++) { g[i] -= gBias[i]; gLiveG[i] = g[i]; }
  gCore.estimate(a, g, dt);
  gTelRoll = gCore.roll; gTelPitch = gCore.pitch; gTelYaw = gCore.yaw;

  // ---------------- READY (disarmed) ----------------
  if (gState == ST_READY) {
    if (req & REQ_CAL) { startCalibration(); return; }
    int8_t fr = gFlipReq;
    if (fr >= 0 && fr < 3) {                              // manual gyro sign flip (Setup -> IMU live data)
      gFlipReq = -1;
      gGyroSign[fr] = (int8_t)(-gGyroSign[fr]);
      gBias[fr] = -gBias[fr];
      gCons.reset(); gCheck[0] = 0; gCheck[1] = 0;
      gyroSignSave();
      return;
    }
    gCons.update(a, g, dt);                               // hand-rotation check: gyro vs accelerometer
    gCheck[0] = (uint8_t)gCons.verdict[0]; gCheck[1] = (uint8_t)gCons.verdict[1];
    oriStep(sa, sg);                                      // orientation wizard (may start a calibration)
    if (gState != ST_READY) return;
    if (req & REQ_LEVEL) {
      bool still = fabsf(g[0]) < 3.0f && fabsf(g[1]) < 3.0f && fabsf(g[2]) < 3.0f;
      if (still && fabsf(gCore.roll) < 15.0f && fabsf(gCore.pitch) < 15.0f) {
        gCore.rollTrim += gCore.roll;                     // make the current pose the new zero
        gCore.pitchTrim += gCore.pitch;
        gCore.computeAngles();
        setWarn(W_LEVEL_OK);
      } else setWarn(W_LEVEL_FAIL);
    }
    float am = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (fabsf(g[0]) < 1.5f && fabsf(g[1]) < 1.5f && fabsf(g[2]) < 1.5f && am > 0.9f && am < 1.1f) {
      for (int i = 0; i < 3; i++) gBias[i] += BIAS_TRACK * g[i];     // slow drift correction
    }
    if (req & REQ_ARM) {
      if (!linkOk)                                              setWarn(W_NOLINK);
      else if (gOriCur >= 0)                                    setWarn(W_NOTREADY);
      else if (cmd.thr > ARM_MAX_THR)                           setWarn(W_THR);
      else if (fabsf(gCore.roll) > ARM_MAX_TILT || fabsf(gCore.pitch) > ARM_MAX_TILT) setWarn(W_TILT);
      else {
        gCore.beginFlight(g);
        gIdleSince = nowMs;
        gWarn = W_NONE;
        gTestMotor = -1;
        gMixTest = -1;
        gState = ST_ARMED;
        return;
      }
    }
    outputsIdle(nowMs);
    bool testActive = (gTestMotor >= 0 && (int32_t)(gTestUntil - nowMs) > 0) || (gMixTest >= 0 && (int32_t)(gMixUntil - nowMs) > 0);
    if (gPreview && linkOk && !testActive) {              // bench preview: show the demand, motors stay OFF
      gCore.control(0.40f, cmd.roll, cmd.pitch, cmd.yaw, g, dt);
      for (int i = 0; i < 4; i++) gMotPct[i] = (uint8_t)(gCore.out[i] * 100.0f + 0.5f);
    }
    return;
  }

  // ---------------- ARMED ----------------
  if (req & REQ_DISARM)  { disarm(W_USER); return; }
  if (cmdAgeMs >= (uint32_t)FAILSAFE_MS) { disarm(W_LINK_LOST); return; }
  if (fabsf(gCore.roll) > CRASH_ANGLE || fabsf(gCore.pitch) > CRASH_ANGLE) { disarm(W_CRASH); return; }
  if (cmd.thr >= THR_MIN) gIdleSince = nowMs;
  else if ((uint32_t)(nowMs - gIdleSince) > IDLE_DISARM_MS) { disarm(W_IDLE); return; }

  if (cmdAgeMs > (uint32_t)STALE_NEUTRAL_MS) { cmd.roll = 0; cmd.pitch = 0; cmd.yaw = 0; }   // stalled link: never keep a stale tilt command
  if (cmdAgeMs > (uint32_t)FADE_START_MS) cmd.thr *= fsThrScale(cmdAgeMs);                   // ... and ease the throttle down
  gCore.control(cmd.thr, cmd.roll, cmd.pitch, cmd.yaw, g, dt);
  for (int i = 0; i < 4; i++) motorWriteF(i, gCore.out[i]);
}

static void flightTask(void *) {
  TickType_t lastWake = xTaskGetTickCount();
  TickType_t period = pdMS_TO_TICKS(LOOP_MS);
  if (period < 1) period = 1;
  uint32_t lastUs = micros();
  uint32_t cnt = 0, tStat = millis();
  for (;;) {
    vTaskDelayUntil(&lastWake, period);
    uint32_t nowUs = micros();
    float dt = (uint32_t)(nowUs - lastUs) * 1.0e-6f;
    lastUs = nowUs;
    dt = clampf(dt, 0.0005f, 0.02f);
    flightStep(dt);
    cnt++;
    if ((uint32_t)(millis() - tStat) >= 1000) { gHz = (uint16_t)cnt; cnt = 0; tStat += 1000; }
  }
}

// ============================================================================
//  WEB UI
// ============================================================================
static const char PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<title>C3 Drone</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
:root{--W:100vw;--H:100vh}
#app{position:fixed;left:0;top:0;transform-origin:0 0;overflow:hidden;--s:min(calc(var(--H)*.44),calc(var(--W)*.32))}
#top button{padding:8px 10px;font-size:13px}
html,body{margin:0;height:100%;background:#0d1117;color:#e6edf3;font-family:system-ui,sans-serif;overflow:hidden;touch-action:none;user-select:none;-webkit-user-select:none;overscroll-behavior:none}
#top{display:flex;align-items:center;gap:8px;padding:8px 10px;font-size:14px}
.pill{padding:4px 12px;border-radius:99px;font-weight:700;font-size:13px;background:#444;white-space:nowrap}
.s0{background:#7a2a2a}.s1{background:#8a6d1a}.s2{background:#1f6f3a}.s3{background:#b3261e;animation:p 1s infinite}
@keyframes p{50%{opacity:.6}}
#tel{font-family:monospace;flex:1;font-size:12px}
#lk{width:12px;height:12px;border-radius:50%;background:#b3261e;flex:none}
#lk.ok{background:#2ea043}
button{border:0;border-radius:10px;color:#fff;background:#30363d;font-size:15px;padding:12px;font-weight:600}
button:active{filter:brightness(1.4)}
.sel{background:#1f6f3a}
#msg{padding:0 12px;min-height:22px;font-size:14px;color:#f2cc60;text-align:center}
#main{position:absolute;left:0;right:0;bottom:0;top:104px;display:flex;align-items:flex-end;justify-content:space-between;padding:0 calc(var(--W)*.03) calc(var(--H)*.04)}
.pad{position:relative;width:var(--s);height:var(--s);border-radius:50%;background:radial-gradient(#1c2330,#10151d);border:2px solid #3b4452;touch-action:none;flex:none}
.k{position:absolute;width:32%;height:32%;border-radius:50%;background:#4aa3ff;box-shadow:0 0 14px #4aa3ff88;pointer-events:none}
.lb{position:absolute;left:0;right:0;top:-20px;text-align:center;font-size:11px;color:#8b949e}
#mid{display:flex;flex-direction:column;gap:10px;width:calc(var(--W)*.28);max-width:260px}
#arm{background:#1f7a3a;font-size:20px;padding:18px}
#arm:disabled{background:#26332b;color:#6f7d73}
#dis{background:#b3261e;font-size:20px;padding:18px}
.bars{display:flex;gap:6px;height:44px}
.bars div{flex:1;background:#222b36;border-radius:4px;position:relative;overflow:hidden}
.bars i{position:absolute;bottom:0;left:0;right:0;background:#4aa3ff;height:0}
.bars b{position:absolute;top:2px;left:0;right:0;text-align:center;font-size:10px;font-weight:600;z-index:1}
#panel{position:absolute;inset:0;background:#0d1117f5;overflow:auto;padding:14px;display:none;touch-action:pan-y;z-index:5}
#panel h4{margin:16px 0 6px;color:#8b949e}
.row{display:flex;gap:8px;align-items:center;justify-content:space-between;margin:6px 0;flex-wrap:wrap}
.row button{flex:1;min-width:70px}
.tr{display:grid;grid-template-columns:34% 1fr 22%;gap:8px;align-items:center;margin:8px 0;font-size:14px}
.tr span{font-family:monospace;text-align:right}
input[type=range]{width:100%}
small{color:#8b949e}
#os{color:#f2cc60;font-size:13px;min-height:18px;margin-top:6px}
</style></head><body>
<div id="app">
<div id="top"><span id="pill" class="pill s0">...</span><span id="tel"></span><span id="lk"></span><button id="lgt" onclick="toggleLight()">LIGHT OFF</button><button id="rotb" onclick="rotCycle()">ROT R</button><button onclick="cmd('/level')">LEVEL</button><button onclick="panel(1)">&#9881;</button></div>
<div id="msg"></div>
<div id="dbg" style="padding:0 12px;font:11px monospace;color:#8b949e;min-height:14px;text-align:center"></div>
<div id="main">
 <div class="pad" id="L"><div class="lb">THROTTLE &#8597; &nbsp; YAW &#8596;</div><div class="k"></div></div>
 <div id="mid">
  <div class="bars"><div><b>FR</b><i></i></div><div><b>BR</b><i></i></div><div><b>BL</b><i></i></div><div><b>FL</b><i></i></div></div>
  <button id="arm" disabled>ARM</button>
  <button id="dis">DISARM</button>
 </div>
 <div class="pad" id="R"><div class="lb">PITCH &#8597; &nbsp; ROLL &#8596;</div><div class="k"></div></div>
</div>
<div id="panel">
 <div class="row"><b>SETUP</b><button onclick="rotCycle()">Rotate screen: <span id="rotl">R</span></button><button onclick="panel(0)">Close &#10005;</button></div>
 <h4>Calibration</h4>
 <div class="row"><button onclick="cmd('/cal')">Re-calibrate (still + level)</button><button onclick="cmd('/level')">LEVEL trim</button></div>
 <h4>Lights (LEDs on D8 and D9)</h4>
 <small>LIGHT button (top bar) flashes D8, then D9, again and again. OFF = both pins LOW; ON = the active pin HIGH.</small>
 <h4>Motor test (PROPS OFF!)</h4>
 <div class="tr"><label>Test power</label><input type="range" id="tp" min="10" max="100" value="40" oninput="$('tpv').textContent=this.value+'%'"><span id="tpv">40%</span></div>
 <div class="row"><button onclick="mt(0)">M1 FR</button><button onclick="mt(2)">M2 BL</button><button onclick="mt(3)">M3 FL</button><button onclick="mt(1)">M4 BR</button><button onclick="mt(4)">ALL</button></div>
 <div class="row"><select id="td" style="flex:1;padding:12px;border-radius:10px;background:#30363d;color:#fff;border:0"><option value="0">Run 1.5 s</option><option value="5">Run 5 s</option><option value="15">Run 15 s (for voltage measuring)</option></select><button style="background:#b3261e" onclick="cmd('/m?i=9')">STOP test</button></div>
 <small>APM Quad-X: M1 front-right CCW, M2 back-left CCW, M3 front-left CW, M4 back-right CW. Only while disarmed and phone connected. Use 15 s to read a multimeter (it needs 1-2 s to settle).</small>
 <h4>Mixer test (PROPS OFF!) - same mixer as in flight</h4>
 <div class="row"><button onclick="mx(0)">Right side UP</button><button onclick="mx(1)">Left side UP</button></div>
 <div class="row"><button onclick="mx(2)">Front UP</button><button onclick="mx(3)">Rear UP</button></div>
 <div class="row"><button onclick="mx(4)">Yaw CCW</button><button onclick="mx(5)">Yaw CW</button><button style="background:#b3261e" onclick="cmd('/mix?k=9')">STOP</button></div>
 <div id="mb" style="font-family:monospace;font-size:13px;margin:8px 0">FR - BR - BL - FL -</div>
 <small>Base 50% +/- 20% for 3 s. Right side UP: FR and BR must go faster, BL and FL slower. Front UP: FR and FL faster, BR and BL slower. Yaw CCW: BR and FL faster, FR and BL slower. If a motor does not follow its number above, that motor / driver / wiring / battery is the problem, not the sensors.</small>
 <h4>WiFi range</h4>
 <div class="row" id="wpb"></div>
 <small>Applies immediately. If the link stays stable at your test distance press Save. If it drops, power-cycle the drone: it returns to the saved level. Drone sees phone at <b id="rs">--</b> dBm.</small>
 <div class="row"><button onclick="cmd('/wifisave')">Save WiFi power</button></div>
 <h4>IMU orientation wizard (disarmed)</h4>
 <div class="row"><button id="o0" onclick="cmd('/ori?s=0')">1 LEVEL (flat)</button><button id="o1" onclick="cmd('/ori?s=1')">2 NOSE DOWN</button><button id="o2" onclick="cmd('/ori?s=2')">3 RIGHT DOWN</button></div>
 <small>Hold each pose still: 1 flat on table, 2 front edge lowered about 35&deg; (straight, no side tilt), 3 right edge lowered about 35&deg;. After step 3 the drone saves the axis map and recalibrates.</small>
 <div id="os"></div>
 <div class="row"><button onclick="cmd('/ori?s=9')">Reset to drawing default</button></div>
 <h4>IMU live data (gyro + accelerometer check)</h4>
 <pre id="imu" style="font-size:12px;background:#10151d;padding:8px;border-radius:8px;white-space:pre-wrap;margin:6px 0">waiting...</pre>
 <small>Tilt the RIGHT edge down: roll must become +. Lower the NOSE: pitch must become +. Turn the drone clockwise seen from above: body yaw rate must be negative. Rotate it by hand a few seconds: the gyro-vs-accel check must say OK.</small>
 <div class="row"><button onclick="cmd('/gyroflip?a=0')">Flip gyro ROLL</button><button onclick="cmd('/gyroflip?a=1')">Flip gyro PITCH</button><button onclick="cmd('/gyroflip?a=2')">Flip gyro YAW</button></div>
 <div class="row"><button id="pvb" onclick="togglePv()">Bench preview: OFF</button></div>
 <small>Bench preview (disarmed, motors stay OFF): the 4 motor bars show what each motor WOULD get at 40% throttle. Tilt the drone by hand: the LOW side motors must rise (right edge down: M1+M4, nose down: M1+M3).</small>
 <h4>PID tuning (live)</h4>
 <div id="tn"></div>
 <div class="row"><button onclick="cmd('/tunesave')">Save to flash</button><button onclick="resetTune()">Defaults</button></div>
</div>
</div>
<script>
var $=function(id){return document.getElementById(id)};
var S={t:0,y:0,p:0,r:0};
// ---- screen layout: the control screen is always landscape, even if the phone stays in portrait ----
// R: portrait -> rotate 90 deg clockwise (hold the phone with its TOP to the LEFT)
// L: portrait -> rotate the other way (TOP to the RIGHT)     N: never rotate
var rotMode='R',rotDeg=0;
try{var rm0=localStorage.getItem('rot');if(rm0==='R'||rm0==='L'||rm0==='N')rotMode=rm0}catch(e){}
function layout(){
 var w=window.innerWidth,h=window.innerHeight,app=$('app'),por=(h>w)&&rotMode!=='N';
 rotDeg=por?(rotMode==='L'?-90:90):0;
 var W=por?h:w,H=por?w:h;
 app.style.setProperty('--W',W+'px');app.style.setProperty('--H',H+'px');
 app.style.width=W+'px';app.style.height=H+'px';
 app.style.transform=rotDeg===90?'translateX('+w+'px) rotate(90deg)':(rotDeg===-90?'translateY('+h+'px) rotate(-90deg)':'none');
 var t=(rotMode==='N'?'OFF':rotMode);$('rotb').textContent='ROT '+t;$('rotl').textContent=t;
}
function rotCycle(){rotMode=(rotMode==='R'?'L':(rotMode==='L'?'N':'R'));try{localStorage.setItem('rot',rotMode)}catch(e){}layout()}
window.addEventListener('resize',layout);window.addEventListener('orientationchange',layout);
// pad rectangle b (screen coordinates) + finger position -> [x,y] in 0..1 inside the pad's OWN (rotated) axes
function padUV(b,cx,cy){
 if(rotDeg===90)return[(cy-b.top)/b.height,(b.right-cx)/b.width];
 if(rotDeg===-90)return[(b.bottom-cy)/b.height,(cx-b.left)/b.width];
 return[(cx-b.left)/b.width,(cy-b.top)/b.height];
}
var ST=['NO IMU','CALIBRATING','READY','ARMED'];
var CM=['','Keep the drone still and level','Not level - put it on a flat surface','Wrong orientation - run the orientation wizard','Gravity reading wrong - keep still'];
var WM=['','Throttle must be at zero to arm','Not ready','No link','Too tilted - level it to arm','DISARMED: link lost','DISARMED: tilt/crash','IMU error','DISARMED: idle timeout','','IMU data stuck','LEVEL failed: hold still and nearly level','LEVEL trim set'];
var OS=['','Capturing - hold still...','Step captured','Moved - hold still and retry','DONE - recalibrating, keep drone still','FAILED: axes unclear - tilt more (about 35 deg), straight','FAILED: steps inconsistent - repeat all 3','FAILED: LEVEL pose is not flat'];
var WP=['8.5','11','13','15','17','19.5'];
function cmd(u){fetch(u,{cache:'no-store'}).catch(function(){})}
var lightOn=false;
function setLightBtn(){var b=$('lgt');b.textContent='LIGHT '+(lightOn?'ON':'OFF');b.className=lightOn?'sel':''}
function toggleLight(){lightOn=!lightOn;setLightBtn();cmd('/light?v='+(lightOn?1:0))}
function mx(k){cmd('/mix?k='+k)}
function mt(i){cmd('/m?i='+i+'&d='+$('tp').value+'&t='+$('td').value)}
var padL;
function pad(id,isL){
 var e=$(id),k=e.querySelector('.k'),x=0,y=isL?-1:0;
 function draw(){k.style.left=((x+1)/2*68)+'%';k.style.top=((1-y)/2*68)+'%'}
 function upd(){if(isL){S.t=(y+1)/2;S.y=x}else{S.r=x;S.p=y}}
 function set(ev){var b=e.getBoundingClientRect();
  var uv=padUV(b,ev.clientX,ev.clientY);
  x=Math.max(-1,Math.min(1,uv[0]*2-1));
  y=Math.max(-1,Math.min(1,1-uv[1]*2));draw();upd()}
 e.addEventListener('pointerdown',function(ev){e.setPointerCapture(ev.pointerId);set(ev);ev.preventDefault()});
 e.addEventListener('pointermove',function(ev){if(e.hasPointerCapture(ev.pointerId))set(ev)});
 var end=function(){x=0;if(!isL)y=0;draw();upd()};
 e.addEventListener('pointerup',end);e.addEventListener('pointercancel',end);
 e.addEventListener('contextmenu',function(ev){ev.preventDefault()});
 draw();upd();
 return {zero:function(){x=0;y=isL?-1:0;draw();upd()}};
}
layout();
padL=pad('L',true);pad('R',false);
var wpb=$('wpb');
WP.forEach(function(n,i){var b=document.createElement('button');b.id='wp'+i;b.textContent=n+' dBm';b.onclick=function(){cmd('/wifipwr?v='+i)};wpb.appendChild(b)});
var bars=document.querySelectorAll('.bars i'),rtt=0,hist=[],loss=0,pgap=0,pgapShown=0,lastSend=0;
setInterval(function(){pgapShown=pgap;pgap=0},10000);
function note(ok){hist.push(ok?0:1);if(hist.length>50)hist.shift();var t=0;for(var i=0;i<hist.length;i++)t+=hist[i];loss=Math.round(t*100/hist.length)}
function ui(j){
 $('pill').textContent=ST[j.s];$('pill').className='pill s'+j.s;
 $('tel').textContent='R '+j.r.toFixed(1)+' P '+j.p.toFixed(1)+' THR '+Math.round(S.t*100)+'% '+j.hz+'Hz RSSI '+(j.rs?j.rs:'--')+' RTT '+Math.round(rtt)+'ms LOSS '+loss+'%';
 $('rs').textContent=j.rs?j.rs:'--';
 lightOn=!!j.lt;setLightBtn();
 $('lk').className='ok';
 $('arm').disabled=(j.s!=2);
 var m='';
 if(j.s==0)m='IMU not found - check MPU6500 wiring (SDA=GPIO4, SCL=GPIO5)';
 else if(j.s==1)m=CM[j.c]+' ('+j.cp+'%)';
 else if(j.s==2)m=j.pv?'BENCH PREVIEW: bars = motor demand, motors OFF':'Ready - throttle to zero, then press ARM';
 else m='ARMED - propellers can spin!';
 if(j.w&&WM[j.w])m=WM[j.w]+(m?'  |  ':'')+m;
 $('msg').textContent=m;
 var NM=['FR','BR','BL','FL'],bl=document.querySelectorAll('.bars b');
 for(var i=0;i<4;i++){bars[i].style.height=j.m[i]+'%';bl[i].textContent=NM[i]+' '+j.m[i]}
 $('mb').textContent='duty:  FR '+j.m[0]+'%   BR '+j.m[1]+'%   BL '+j.m[2]+'%   FL '+j.m[3]+'%';
 $('os').textContent=OS[j.os]||'';
 $('dbg').textContent='drone: cmd gap max '+j.gp+'ms, gaps>300ms x'+j.gc+', loop max '+j.lp+'ms, heap '+j.hp+'KB | phone: send gap max '+Math.round(pgapShown)+'ms';
 for(var i=0;i<3;i++)$('o'+i).className=((j.om>>i)&1)?'sel':'';
 for(var i=0;i<6;i++)$('wp'+i).className=(j.wp==i)?'sel':'';
}
var busy=false,miss=0;
function tick(){
 if(busy)return;busy=true;
 var t0=performance.now();
 if(lastSend){var dg=t0-lastSend;if(dg>pgap)pgap=dg}lastSend=t0;
 var ac=new AbortController(),to=setTimeout(function(){ac.abort()},1200);
 var q='/c?t='+Math.round(S.t*100)+'&y='+Math.round(S.y*100)+'&p='+Math.round(S.p*100)+'&r='+Math.round(S.r*100);
 fetch(q,{signal:ac.signal,cache:'no-store'}).then(function(r){return r.json()}).then(function(j){miss=0;note(true);rtt=rtt*0.8+(performance.now()-t0)*0.2;ui(j)})
 .catch(function(){note(false);miss++;if(miss>2){$('lk').className='';$('msg').textContent='NO LINK to drone - reconnecting...'}if(miss>5)padL.zero()})
 .finally(function(){clearTimeout(to);busy=false});
}
setInterval(tick,40);
$('arm').onclick=function(){cmd('/arm')};
$('dis').onclick=function(){cmd('/disarm')};
document.addEventListener('visibilitychange',function(){if(document.hidden)cmd('/disarm')});
var TN=[['ak','Angle P',10,120,10,1],['rp','Rate P (R/P)',2,60,1e4,4],['ri','Rate I (R/P)',0,100,1e4,4],['rd','Rate D (R/P)',0,120,1e6,6],['yp','Yaw P',2,80,1e4,4],['yi','Yaw I',0,60,1e4,4],['ma','Max angle',8,45,1,0]];
function buildTune(j){
 var box=$('tn');box.innerHTML='';
 TN.forEach(function(t){
  var k=t[0],row=document.createElement('div');row.className='tr';
  var lb=document.createElement('label');lb.textContent=t[1];
  var v=document.createElement('span');
  var inp=document.createElement('input');inp.type='range';inp.min=t[2];inp.max=t[3];inp.value=j[k];
  v.textContent=(j[k]/t[4]).toFixed(t[5]);
  inp.oninput=function(){v.textContent=(inp.value/t[4]).toFixed(t[5])};
  inp.onchange=function(){cmd('/tune?'+k+'='+inp.value)};
  row.appendChild(lb);row.appendChild(inp);row.appendChild(v);box.appendChild(row);
 });
}
var imuT=null,pvOn=false,CK=['--','OK','INVERTED'];
function f1(v){return (v>=0?' ':'')+v.toFixed(1)}
function pollImu(){
 fetch('/imu',{cache:'no-store'}).then(function(r){return r.json()}).then(function(j){
  pvOn=!!j.pv;$('pvb').textContent='Bench preview: '+(pvOn?'ON':'OFF');
  $('imu').textContent='SENSOR  accel g  X'+f1(j.sa[0])+' Y'+f1(j.sa[1])+' Z'+f1(j.sa[2])+'\n        gyro dps X'+f1(j.sg[0])+' Y'+f1(j.sg[1])+' Z'+f1(j.sg[2])+
   '\nBODY    accel g  front'+f1(j.a[0])+' left'+f1(j.a[1])+' up'+f1(j.a[2])+'\n        gyro dps roll'+f1(j.g[0])+' pitch'+f1(j.g[1])+' yaw'+f1(j.g[2])+
   '\nANGLES  roll '+f1(j.r)+'  pitch '+f1(j.p)+'\nCHECK   roll gyro vs accel: '+CK[j.cx]+'   pitch: '+CK[j.cy]+'\nGYRO SIGN overrides: '+j.gs.join(' ');
 }).catch(function(){});
}
function togglePv(){pvOn=!pvOn;cmd('/preview?v='+(pvOn?1:0));$('pvb').textContent='Bench preview: '+(pvOn?'ON':'OFF')}
function panel(on){
 $('panel').style.display=on?'block':'none';
 if(imuT){clearInterval(imuT);imuT=null}
 if(on){imuT=setInterval(pollImu,250);pollImu();fetch('/tuneget',{cache:'no-store'}).then(function(r){return r.json()}).then(buildTune).catch(function(){});}
}
function resetTune(){fetch('/tunereset',{cache:'no-store'}).then(function(r){return r.json()}).then(buildTune).catch(function(){})}
</script></body></html>)rawliteral";

// ============================================================================
//  MINI HTTP SERVER (non-blocking, keep-alive, idle sockets cannot stall it)
// ============================================================================
struct HttpConn { WiFiClient c; ReqParser rp; uint32_t last; bool used; bool ctrl; HttpConn() : last(0), used(false), ctrl(false) {} };
static HttpConn gConn[HTTP_SLOTS];
static WiFiServer gHttp(80);
static DNSServer gDns;
static bool gKeepReq = true;      // current request allows keep-alive
static bool gCloseNow = false;    // set when the current response closes the connection
static bool gWasCtrl = false;     // current request was the control stream (/c)

static void sendRaw(WiFiClient &c, int code, const char *type, const char *body, size_t blen) {
  static char tx[700];
  const char *st = (code == 200) ? "OK" : (code == 204 ? "No Content" : (code == 400 ? "Bad Request" : "Not Found"));
  bool keep = gKeepReq && code != 204;
  gCloseNow = !keep;
  int n = snprintf(tx, sizeof(tx),
                   "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %u\r\n"
                   "Cache-Control: no-store\r\nConnection: %s\r\n%s\r\n",
                   code, st, type, (unsigned)blen,
                   keep ? "keep-alive" : "close", keep ? "Keep-Alive: timeout=6\r\n" : "");
  if (n < 0 || n >= (int)sizeof(tx)) { gCloseNow = true; return; }
  if ((size_t)n + blen <= sizeof(tx)) {
    if (blen) memcpy(tx + n, body, blen);
    c.write((const uint8_t *)tx, n + blen);
  } else {
    c.write((const uint8_t *)tx, n);
    size_t off = 0;
    while (off < blen) {                         // send big bodies in chunks
      size_t chunk = blen - off; if (chunk > 1024) chunk = 1024;
      size_t w = c.write((const uint8_t *)(body + off), chunk);
      if (w == 0) { gCloseNow = true; break; }
      off += w;
    }
  }
}
static void sendText(WiFiClient &c, int code, const char *type, const char *body) {
  sendRaw(c, code, type, body, strlen(body));
}

static void sendTelemetry(WiFiClient &c) {
  char b[400];
  int n = snprintf(b, sizeof(b),
    "{\"s\":%u,\"r\":%.1f,\"p\":%.1f,\"yw\":%.0f,\"c\":%u,\"cp\":%u,\"w\":%u,\"hz\":%u,\"m\":[%u,%u,%u,%u],"
    "\"rs\":%d,\"os\":%u,\"om\":%u,\"wp\":%u,\"gp\":%u,\"gc\":%u,\"lp\":%u,\"hp\":%u,\"pv\":%u,\"lt\":%u}",
    (unsigned)gState, (double)gTelRoll, (double)gTelPitch, (double)gTelYaw,
    (unsigned)gCalMsg, (unsigned)gCalProg, (unsigned)gWarn, (unsigned)gHz,
    (unsigned)gMotPct[0], (unsigned)gMotPct[1], (unsigned)gMotPct[2], (unsigned)gMotPct[3],
    (int)gRssi, (unsigned)gOriStatus, (unsigned)gOriMask, (unsigned)gPwrIdx,
    (unsigned)gGapShown, (unsigned)gGapCnt, (unsigned)gLoopShown, (unsigned)(ESP.getFreeHeap() / 1024), (unsigned)gPreview, (unsigned)gLight);
  if (n < 0 || n >= (int)sizeof(b)) { sendText(c, 200, "application/json", "{}"); return; }
  sendRaw(c, 200, "application/json", b, (size_t)n);
}

static void sendImu(WiFiClient &c) {
  char b[420];
  int n = snprintf(b, sizeof(b),
    "{\"sa\":[%.2f,%.2f,%.2f],\"sg\":[%.1f,%.1f,%.1f],\"a\":[%.2f,%.2f,%.2f],\"g\":[%.1f,%.1f,%.1f],"
    "\"cx\":%u,\"cy\":%u,\"gs\":[%d,%d,%d],\"pv\":%u,\"r\":%.1f,\"p\":%.1f}",
    (double)gLiveSa[0], (double)gLiveSa[1], (double)gLiveSa[2], (double)gLiveSg[0], (double)gLiveSg[1], (double)gLiveSg[2],
    (double)gLiveA[0], (double)gLiveA[1], (double)gLiveA[2], (double)gLiveG[0], (double)gLiveG[1], (double)gLiveG[2],
    (unsigned)gCheck[0], (unsigned)gCheck[1], (int)gGyroSign[0], (int)gGyroSign[1], (int)gGyroSign[2], (unsigned)gPreview,
    (double)gTelRoll, (double)gTelPitch);
  if (n < 0 || n >= (int)sizeof(b)) { sendText(c, 200, "application/json", "{}"); return; }
  sendRaw(c, 200, "application/json", b, (size_t)n);
}

static void sendTune(WiFiClient &c) {
  Tune t;
  portENTER_CRITICAL(&gMux); t = gTuneShared; portEXIT_CRITICAL(&gMux);
  char b[200];
  int n = snprintf(b, sizeof(b),
    "{\"ak\":%ld,\"rp\":%ld,\"ri\":%ld,\"rd\":%ld,\"yp\":%ld,\"yi\":%ld,\"ma\":%ld,\"ex\":%ld}",
    lroundf(t.angleKp * 10.0f), lroundf(t.rateKp * 1.0e4f), lroundf(t.rateKi * 1.0e4f),
    lroundf(t.rateKd * 1.0e6f), lroundf(t.yawKp * 1.0e4f), lroundf(t.yawKi * 1.0e4f),
    lroundf(t.maxAngle), lroundf(t.expo * 100.0f));
  if (n < 0 || n >= (int)sizeof(b)) { sendText(c, 200, "application/json", "{}"); return; }
  sendRaw(c, 200, "application/json", b, (size_t)n);
}

static void httpHandle(WiFiClient &c, const char *line) {
  char path[120];
  const char *q = nullptr;
  if (!splitRequest(line, path, sizeof(path), &q)) { gKeepReq = false; sendText(c, 400, "text/plain", "bad"); return; }
  gWasCtrl = !strcmp(path, "/c");
  // only the page and the control stream may keep a socket open; phone background traffic
  // (connectivity probes, other apps hitting the wildcard DNS) is answered and closed at once
  if (!gWasCtrl && strcmp(path, "/")) gKeepReq = false;

  if (!strcmp(path, "/c")) {                                   // sticks + telemetry
    int t = 0, y = 0, p = 0, r = 0;
    queryInt(q, "t", &t); queryInt(q, "y", &y); queryInt(q, "p", &p); queryInt(q, "r", &r);
    Cmd n;
    n.thr = clampf(t / 100.0f, 0.0f, 1.0f);
    n.yaw = clampf(y / 100.0f, -1.0f, 1.0f);
    n.pitch = clampf(p / 100.0f, -1.0f, 1.0f);
    n.roll = clampf(r / 100.0f, -1.0f, 1.0f);
    portENTER_CRITICAL(&gMux); gCmd = n; portEXIT_CRITICAL(&gMux);
    uint32_t nowC = millis(), prevC = gLastCmdMs;
    if (prevC != 0) {
      uint32_t gap = nowC - prevC;
      if (gap > gGapMax) gGapMax = gap;
      if (gap > 300 && gGapCnt < 65000) gGapCnt++;
    }
    gLastCmdMs = nowC;
    sendTelemetry(c);
  } else if (!strcmp(path, "/")) {
    sendRaw(c, 200, "text/html; charset=utf-8", PAGE, sizeof(PAGE) - 1);
  } else if (!strcmp(path, "/arm")) {
    setReq(REQ_ARM); sendText(c, 200, "text/plain", "ok");
  } else if (!strcmp(path, "/disarm")) {
    setReq(REQ_DISARM); sendText(c, 200, "text/plain", "ok");
  } else if (!strcmp(path, "/cal")) {
    setReq(REQ_CAL); sendText(c, 200, "text/plain", "ok");
  } else if (!strcmp(path, "/level")) {
    setReq(REQ_LEVEL); sendText(c, 200, "text/plain", "ok");
  } else if (!strcmp(path, "/m")) {                            // motor test: i = 0..3 or 4 (all), d = power %
    int i = -1, d = (int)lroundf(TEST_DUTY_DEFAULT * 100.0f);
    queryInt(q, "d", &d);
    if (d < 10) d = 10;
    if (d > 100) d = 100;
    int ts = 0;                                                // t = test length in seconds (default 1.5 s, max 15 s)
    queryInt(q, "t", &ts);
    uint32_t dur = (ts > 0) ? (uint32_t)(ts > 15 ? 15 : ts) * 1000u : (uint32_t)TEST_MS;
    if (queryInt(q, "i", &i) && i == 9) {                      // i = 9: stop the test now
      gTestMotor = -1; gTestUntil = 0;
    } else if (i >= 0 && i <= 4 && gState != ST_ARMED) {
      gTestDuty = d / 100.0f;
      gTestMotor = (int8_t)i;
      gTestUntil = millis() + dur;
    }
    sendText(c, 200, "text/plain", "ok");
  } else if (!strcmp(path, "/light")) {                        // v = 1 / 0 (no v: toggle)
    int v = -1;
    if (queryInt(q, "v", &v)) gLight = (v != 0); else gLight = !gLight;
    sendText(c, 200, "text/plain", gLight ? "on" : "off");
  } else if (!strcmp(path, "/mix")) {                          // mixer test: k = 0..5 pattern, 9 = stop
    int k = -1, ts = 3;
    queryInt(q, "t", &ts);
    if (ts < 1) ts = 1;
    if (ts > 10) ts = 10;
    if (queryInt(q, "k", &k)) {
      if (k == 9) { gMixTest = -1; gMixUntil = 0; }
      else if (k >= 0 && k <= 5 && gState != ST_ARMED) { gMixTest = (int8_t)k; gMixUntil = millis() + (uint32_t)ts * 1000u; }
    }
    sendText(c, 200, "text/plain", "ok");
  } else if (!strcmp(path, "/ori")) {                          // orientation wizard
    int s = -1;
    if (queryInt(q, "s", &s) && (s == 0 || s == 1 || s == 2 || s == 9) && gState == ST_READY) gOriReq = (int8_t)s;
    sendText(c, 200, "text/plain", "ok");
  } else if (!strcmp(path, "/wifipwr")) {                      // apply TX power now (not saved)
    int v = -1;
    if (queryInt(q, "v", &v) && v >= 0 && v < 6) { gPwrIdx = (uint8_t)v; WiFi.setTxPower(PWR_LEVELS[v]); }
    sendText(c, 200, "text/plain", "ok");
  } else if (!strcmp(path, "/wifisave")) {
    bool ok = (gState != ST_ARMED) && wifiPwrSave();
    sendText(c, 200, "text/plain", ok ? "saved" : "not saved");
  } else if (!strcmp(path, "/imu")) {
    sendImu(c);
  } else if (!strcmp(path, "/gyroflip")) {
    int a = -1;
    if (queryInt(q, "a", &a) && a >= 0 && a < 3 && gState == ST_READY) gFlipReq = (int8_t)a;
    sendText(c, 200, "text/plain", "ok");
  } else if (!strcmp(path, "/preview")) {
    int v = 0;
    if (queryInt(q, "v", &v)) gPreview = (v != 0);
    sendText(c, 200, "text/plain", "ok");
  } else if (!strcmp(path, "/tuneget")) {
    sendTune(c);
  } else if (!strcmp(path, "/tune")) {
    Tune t;
    portENTER_CRITICAL(&gMux); t = gTuneShared; portEXIT_CRITICAL(&gMux);
    int v;
    if (queryInt(q, "ak", &v)) t.angleKp  = v / 10.0f;
    if (queryInt(q, "rp", &v)) t.rateKp   = v / 1.0e4f;
    if (queryInt(q, "ri", &v)) t.rateKi   = v / 1.0e4f;
    if (queryInt(q, "rd", &v)) t.rateKd   = v / 1.0e6f;
    if (queryInt(q, "yp", &v)) t.yawKp    = v / 1.0e4f;
    if (queryInt(q, "yi", &v)) t.yawKi    = v / 1.0e4f;
    if (queryInt(q, "ma", &v)) t.maxAngle = (float)v;
    if (queryInt(q, "ex", &v)) t.expo     = v / 100.0f;
    t.clamp();
    portENTER_CRITICAL(&gMux); gTuneShared = t; gTuneDirty = true; portEXIT_CRITICAL(&gMux);
    sendTune(c);
  } else if (!strcmp(path, "/tunesave")) {
    bool ok = (gState != ST_ARMED) && tuneSave();
    sendText(c, 200, "text/plain", ok ? "saved" : "not saved");
  } else if (!strcmp(path, "/tunereset")) {
    Tune d;
    portENTER_CRITICAL(&gMux); gTuneShared = d; gTuneDirty = true; portEXIT_CRITICAL(&gMux);
    sendTune(c);
  }
  // ---- connectivity-check URLs: make phones believe the network is fine ----
  else if (!strcmp(path, "/generate_204") || !strcmp(path, "/gen_204") || !strcmp(path, "/favicon.ico")) {
    sendRaw(c, 204, "text/plain", "", 0);
  } else if (!strcmp(path, "/hotspot-detect.html") || !strcmp(path, "/library/test/success.html")) {
    sendText(c, 200, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
  } else if (!strcmp(path, "/ncsi.txt")) {
    sendText(c, 200, "text/plain", "Microsoft NCSI");
  } else if (!strcmp(path, "/connecttest.txt")) {
    sendText(c, 200, "text/plain", "Microsoft Connect Test");
  } else if (!strcmp(path, "/success.txt")) {
    sendText(c, 200, "text/plain", "success\n");
  } else {
    sendText(c, 404, "text/plain", "not found");
  }
}

static int httpFindSlot() {
  for (int i = 0; i < HTTP_SLOTS; i++) if (!gConn[i].used) return i;
  int best = -1; uint32_t oldest = 0; bool bestCtrl = true;   // all busy: evict an idle socket, never a live control stream if avoidable
  uint32_t now = millis();
  for (int i = 0; i < HTTP_SLOTS; i++) {
    if (gConn[i].rp.started()) continue;
    uint32_t age = now - gConn[i].last;
    bool better = (best < 0) || (bestCtrl && !gConn[i].ctrl) || (bestCtrl == gConn[i].ctrl && age > oldest);
    if (better) { best = i; oldest = age; bestCtrl = gConn[i].ctrl; }
  }
  if (best >= 0) { gConn[best].c.stop(); gConn[best].used = false; }
  return best;
}

static void httpPoll() {
  WiFiClient nc = gHttp.available();
  if (nc) {
    int slot = httpFindSlot();
    if (slot < 0) {
      nc.stop();
    } else {
      gConn[slot].c = nc;
      gConn[slot].c.setNoDelay(true);
      gConn[slot].rp.reset();
      gConn[slot].last = millis();
      gConn[slot].ctrl = false;
      gConn[slot].used = true;
    }
  }
  for (int i = 0; i < HTTP_SLOTS; i++) {
    HttpConn &h = gConn[i];
    if (!h.used) continue;
    int guard = 0;
    while (!h.rp.done && h.c.available() && guard++ < 800) { h.rp.feed((char)h.c.read()); h.last = millis(); }
    if (h.rp.done) {
      gKeepReq = (strstr(h.rp.line, "HTTP/1.0") == nullptr);
      gCloseNow = false;
      gWasCtrl = false;
      httpHandle(h.c, h.rp.line);
      if (gWasCtrl) h.ctrl = true;
      if (gCloseNow || !gKeepReq) { h.c.stop(); h.used = false; }
      else { h.rp.reset(); h.last = millis(); }          // keep-alive: wait for the next command
    } else {
      uint32_t idle = (uint32_t)(millis() - h.last);
      uint32_t limit = h.rp.started() ? 2500 : (h.ctrl ? 3000 : 7000);
      if ((!h.c.connected() && !h.c.available()) || idle > limit) { h.c.stop(); h.used = false; }
    }
  }
}

// ============================================================================
//  WIFI + SETUP
// ============================================================================
static void onWiFiEvent(WiFiEvent_t e) {
  if (e == ARDUINO_EVENT_WIFI_AP_STACONNECTED) { if (gStaCount < 8) gStaCount++; }
  else if (e == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) { if (gStaCount) gStaCount--; }
}

static uint8_t scanBestChannel() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(50);
  int n = WiFi.scanNetworks(false, true, false, 110);
  uint8_t best = 1;
  if (n > 0) {
    if (n > 40) n = 40;
    uint8_t ch[40]; int8_t rs[40];
    for (int i = 0; i < n; i++) { ch[i] = (uint8_t)WiFi.channel(i); rs[i] = (int8_t)WiFi.RSSI(i); }
    best = pickChannel(ch, rs, n);
  }
  WiFi.scanDelete();
  return best;
}

static bool apStart(uint8_t ch) {
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  bool ok = false;
  for (int attempt = 0; attempt < 3 && !ok; attempt++) {
    ok = WiFi.softAP(AP_SSID, AP_PASS, ch, 0, 3);
    if (!ok) delay(300);
  }
  delay(200);
  esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);    // 20 MHz: better sensitivity than 40 MHz
  WiFi.setTxPower(PWR_LEVELS[gPwrIdx]);
  WiFi.setSleep(false);
  return ok;
}

static void wifiInit() {
  WiFi.onEvent(onWiFiEvent);
  uint8_t ch = AP_CHANNEL;
  if (ch == 0) ch = scanBestChannel();
  gApChannel = ch;
  bool ok = apStart(ch);
  if (Serial) Serial.printf("WiFi AP '%s' ch %u txpwr idx %u : %s   IP %s\n", AP_SSID, (unsigned)ch, (unsigned)gPwrIdx,
                            ok ? "OK" : "FAILED", WiFi.softAPIP().toString().c_str());
  if (!ok) { delay(500); ESP.restart(); }
  gDns.setErrorReplyCode(DNSReplyCode::NoError);
  gDns.start(53, "*", WiFi.softAPIP());
  gHttp.begin();
  gHttp.setNoDelay(true);
}

// Flight light: D8 flashes, then D9, again and again (period 0.5 s). OFF = LOW; ON = HIGH.
static void lightDrive(int pin, bool on) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, on ? HIGH : LOW);
}

static void lightUpdate(uint32_t now) {
  static uint8_t last = 255;
  uint8_t phase = 4;                                           // 4 = light off
  if (gLight) {
    uint32_t ph = now % 500;
    phase = (ph < 180) ? 0 : ((ph < 250) ? 1 : ((ph < 430) ? 2 : 3));   // D8 on, gap, D9 on, gap
  }
  if (phase == last) return;
  last = phase;
  lightDrive(PIN_L8, phase == 0);
  lightDrive(PIN_L9, phase == 2);
}

static void debugTask(void *) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(500));
    if (Serial) {
      Serial.printf("st:%u roll:%.1f pitch:%.1f yaw:%.0f hz:%u link:%d sta:%u rssi:%d pwr:%u warn:%u cal:%u/%u who:0x%02X mot:%u %u %u %u map:%d%d%d/%d%d%d\n",
                    (unsigned)gState, (double)gTelRoll, (double)gTelPitch, (double)gTelYaw, (unsigned)gHz,
                    (int)gLinkOk, (unsigned)gStaCount, (int)gRssi, (unsigned)gPwrIdx, (unsigned)gWarn,
                    (unsigned)gCalMsg, (unsigned)gCalProg, (unsigned)gWho,
                    (unsigned)gMotPct[0], (unsigned)gMotPct[1], (unsigned)gMotPct[2], (unsigned)gMotPct[3],
                    gMap.sg[0] * (gMap.ax[0] + 1), gMap.sg[1] * (gMap.ax[1] + 1), gMap.sg[2] * (gMap.ax[2] + 1),
                    gMap.ax[0], gMap.ax[1], gMap.ax[2]);
    }
  }
}

void setup() {
  Serial.begin(115200);
#if STATUS_LED_ENABLE
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);
#else
  pinMode(PIN_L8, OUTPUT);
  digitalWrite(PIN_L8, LOW);
  pinMode(PIN_L9, OUTPUT);
  digitalWrite(PIN_L9, LOW);
#endif
  pwmBegin();
  motorsOff();                                  // motors are OFF until you arm
  i2cBegin();
  gMap.setDefault();
  tuneLoad();                                   // PID, WiFi power index, saved IMU orientation
  gCore.tune = gTuneShared;
  xTaskCreate(flightTask, "flight", 8192, NULL, 10, NULL);   // IMU calibration runs while WiFi starts
  xTaskCreate(debugTask, "dbg", 4096, NULL, 1, NULL);
  wifiInit();
}

void loop() {
  static uint32_t tRssi = 0, tAp = 0, tLast = 0, tWin = 0;
  httpPoll();
  gDns.processNextRequest();
  uint32_t now = millis();
  lightUpdate(now);
  if (tLast != 0 && (now - tLast) > gLoopMax) gLoopMax = now - tLast;     // how long did one pass of this task take?
  tLast = now;
  if (now - tWin >= 10000) {                    // publish the 10 s statistics window
    tWin = now;
    gGapShown = gGapMax; gGapMax = 0;
    gLoopShown = gLoopMax; gLoopMax = 0;
  }
  if (now - tRssi >= 500) {                     // signal strength of the phone as seen by the drone
    tRssi = now;
    wifi_sta_list_t l;
    memset(&l, 0, sizeof(l));
    if (esp_wifi_ap_get_sta_list(&l) == ESP_OK && l.num > 0) gRssi = l.sta[0].rssi; else gRssi = 0;
  }
  if (now - tAp >= 3000) {                      // AP watchdog: bring the hotspot back if it ever drops
    tAp = now;
    if (!(WiFi.getMode() & WIFI_AP)) apStart(gApChannel);
  }
  delay(1);
}
