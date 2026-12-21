#include <Arduino.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

// Man hinh LCD 16x2 I2C (thu vien "hd44780" cua Bill Perry). Chua cai thi van bien dich duoc.
#if __has_include(<hd44780.h>)
  #include <Wire.h>
  #include <hd44780.h>
  #include <hd44780ioClass/hd44780_I2Cexp.h>
  #define HAVE_LCD 1
#else
  #define HAVE_LCD 0
#endif

// Mo hinh ML (sinh ra boi train.py). Neu chua co file thi van bien dich duoc.
#if __has_include("color_model.h")
  #include "color_model.h"
  #define HAVE_MODEL 1
#else
  #define HAVE_MODEL 0
#endif

// ====================================================================
//  ROBOT 3 BẬC: HOME + JOG + GẮP + NHẬP GÓC + NHẬP XYZ + WIFI + MÀU + ML
// ====================================================================

// ---------------- WIFI ----------------
const char* WIFI_SSID = "Tran Gia";
const char* WIFI_PASS = "trangiacamon";
const char* AP_SSID   = "Robot3DOF";
const char* AP_PASS   = "12345678";
const unsigned long WIFI_TIMEOUT_MS = 15000;
WebServer server(80);

// ---------------- CHÂN ----------------
const uint8_t PIN_STEP[3] = {4, 5, 6};
const uint8_t PIN_DIR[3]  = {7, 15, 16};
const uint8_t PIN_EN      = 17;
const uint8_t PIN_LIM[3]  = {18, 8, 9};
const uint8_t PIN_GRIP    = 10;

// ---------------- CẢM BIẾN MÀU TCS3200 ----------------
// S0 -> 3V3, S1 -> GND (thang tan so 20%), OE -> GND, VCC -> 3V3
const uint8_t PIN_S2 = 11, PIN_S3 = 12, PIN_COLOR = 13;
// Gia tri tho (us): cang sang cang NHO. Hieu chuan bang lenh w / u
float calW[3] = {50, 50, 50};      // R G B khi nhin giay trang
float calK[3] = {400, 400, 400};   // R G B khi nhin nen den

// ---------------- BĂNG TẢI (RELAY) + CẢM BIẾN QUANG NPN ----------------
// Relay IN -> GPIO14 (VCC relay 5V, GND chung). Cam bien NPN: OUT -> GPIO21, GND chung.
const uint8_t PIN_RELAY = 14, PIN_PHOTO = 21;
const bool  RELAY_ACTIVE = LOW;             // relay kich muc THAP (LOW = dong relay, bang tai chay)
const bool  RELAY_OPEN_DRAIN   = true;      // relay cap 5V, kich muc THAP: dung open-drain de muc "TAT" that su ngat (3,3V khong du de tat)
const bool  BELT_START_ON      = false;     // false: bang tai DUNG khi cap nguon, chi chay khi bam BAT DAU
const bool  AUTO_STOP_DEFAULT  = true;      // true: tu dung khi cam bien quang co vat (mac dinh BAT)
const bool  PHOTO_ACTIVE = LOW;             // NPN: co vat -> OUT keo xuong GND (LOW)
const unsigned long PHOTO_DEBOUNCE_MS = 30; // vat phai thay lien tuc chung nay ms
const unsigned long STOP_DELAY_MS     = 0;  // tre them truoc khi dung bang tai (ms)
bool beltOn = false, autoStop = AUTO_STOP_DEFAULT, stopPending = false;
unsigned long photoSince = 0, stopAt = 0;

// ---------------- CHU TRÌNH TỰ ĐỘNG ----------------
// Bam BAT DAU: bang tai chay -> vat toi cam bien mau (dung, doc mau)
//              -> toi cam bien quang: gap mau da nhan, cho mau la di qua
const unsigned long SEQ_TIMEOUT_MS  = 30000;  // qua thoi gian nay ma chua thay vat -> huy
const unsigned long SEQ_POLL_MS     = 20;     // chi doc Clear khi bang tai dang chay
const unsigned long COLOR_ADVANCE_MS = 80;    // tu mep vat den vung doc, can chinh theo toc do bang tai
const unsigned long COLOR_SETTLE_MS = 400;    // cho vat dung han roi moi doc mau
enum SeqState { SEQ_IDLE, SEQ_TO_COLOR, SEQ_CENTER, SEQ_READ, SEQ_TO_PICK, SEQ_PASS, SEQ_PASS_CLEAR, SEQ_PICK };
bool armBusy = false;          // true khi canh tay dang gap/phan loai (chi nhan lenh q)
int  seqCount = 0;             // so vat da phan loai

// ---------------- VỊ TRÍ ĐÃ DẠY (góc khớp, lưu vào flash) ----------------
const float Z_LIFT    = 60;    // mm: nang len cao hon diem gap/tha truoc khi di chuyen
const int   GRIP_HOLD = 15;    // goc gap khi kep vat (CHINH theo be rong vat, 0 = khep hoan toan)
const int   NBIN = 5;
const char* BIN_NAME[NBIN] = {"do", "xanhla", "xanhduong", "vang", "cam"};
struct Pose { float q[3]; bool set; };
Pose posePick;                 // vi tri gap tren bang tai (cho cam bien quang)
Pose binPose[NBIN];            // vi tri tha cho tung mau
Preferences prefs;

// ---------------- LCD 16x2 I2C ----------------
// SDA -> GPIO1, SCL -> GPIO2 (GPIO8/9 dang dung cho cong tac hanh trinh). VCC 5V, GND chung.
const uint8_t PIN_SDA = 1, PIN_SCL = 2;
#if HAVE_LCD
hd44780_I2Cexp lcd;                // tu dong tim dia chi I2C
#endif
bool lcdOk = false;
String lcdLine[2] = {"", ""};
unsigned long lcdLast = 0, lcdHoldUntil = 0;

void lcdRefresh();                 // khai bao truoc (PlatformIO khong tu tao prototype)
SeqState seqState = SEQ_IDLE;
bool testOneColor = false;  // dung sau khi doc mau, khong di chuyen tay may
unsigned long seqT0 = 0, seqPhotoSince = 0, seqLastPoll = 0;
String lastColor = "-";
#if HAVE_MODEL
float baseClear = CLEAR_BACKGROUND;  // trung vi nen train, lenh N do lai theo bang tai that
#else
const float OBJ_CLEAR_DELTA = 0.08f;
float baseClear = 0;
#endif
int nenIdx = -1;         // chi so lop "nen" trong mo hinh ML (-1 neu khong co)
bool camTrained = false;

// ---------------- CẤU HÌNH ĐỘNG CƠ ----------------
const bool  LIM_ACTIVE   = LOW;
const bool  MOTOR_INV[3] = {true, false, true};
const float MOTOR_STEPS  = 200;
const float MICROSTEP    = 1;                      // phải khớp jumper MS1-3
const float GEAR[3]      = {5.46, 6.65, 6.65};

const float  HOME_DEG[3] = {-84.8, 137, 20};       // góc tại công tắc
const int8_t HOME_DIR[3] = {  -1,  +1,  +1};       // chiều GÓC đi về công tắc
const float  DH_HOME[3]  = {0, 90, 0};             // tư thế home DH
const float  HOME_SEARCH_DEG = 200;

// Giới hạn góc (độ). q3 là góc khuỷu TUYỆT ĐỐI so với phương ngang
const float QMIN[3] = {-84.8,   0, -115};
const float QMAX[3] = {  90, 137,   20};

const float JOG_DEG = 5;

// ---------------- HÌNH HỌC (mm) ----------------
const float D1     = 125;      // độ cao vai so với mặt đế
const float L2     = 140;      // cánh tay trên
const float L3     = 140;      // cẳng tay
const float LGRIP  = 80;       // gắp (luôn nằm ngang)

// ---------------- TỐC ĐỘ ----------------
float HOME_SPEED_DEG = 60;
float MOVE_SPEED_DEG = 70;

// ---------------- GẮP ----------------
const int GRIP_CLOSE = 0;
const int GRIP_OPEN  = 90;
Servo grip;
int gripAngle = 45;

// ---------------- BIẾN ----------------
float SPD[3];
float posDeg[3] = {0, 0, 0};
bool  homed[3]  = {true, false, true};
String lastMsg = "San sang";

// ====================================================================
//  HÀM CƠ BẢN
// ====================================================================
bool pressed(uint8_t i) { return digitalRead(PIN_LIM[i]) == LIM_ACTIVE; }

bool pressedStable(uint8_t i) {
  for (uint8_t k = 0; k < 5; k++) {
    if (!pressed(i)) return false;
    delayMicroseconds(200);
  }
  return true;
}

void setDir(uint8_t i, int8_t dirAngle) {
  bool level = (dirAngle > 0);
  if (MOTOR_INV[i]) level = !level;
  digitalWrite(PIN_DIR[i], level ? HIGH : LOW);
  delayMicroseconds(20);
}

void pulse(uint8_t i, unsigned long halfUs) {
  digitalWrite(PIN_STEP[i], HIGH);
  delayMicroseconds(halfUs);
  digitalWrite(PIN_STEP[i], LOW);
  delayMicroseconds(halfUs);
}

unsigned long halfPeriodUs(uint8_t i, float degPerSec) {
  float stepsPerSec = degPerSec * SPD[i];
  if (stepsPerSec < 1) stepsPerSec = 1;
  return (unsigned long)(500000.0f / stepsPerSec);
}

void say(const String &s) {
  Serial.println(s);
  lastMsg = s;
}

// ====================================================================
//  ĐỘNG HỌC THUẬN / NGHỊCH
// ====================================================================
// q1 = góc đế, q2 = góc vai, q3 = góc cẳng tay tuyệt đối (độ)
void fk(const float q[3], float &x, float &y, float &z) {
  float t1 = q[0] * DEG_TO_RAD, t2 = q[1] * DEG_TO_RAD, t3 = q[2] * DEG_TO_RAD;
  float r = L2 * cosf(t2) + L3 * cosf(t3) + LGRIP;
  z = D1 + L2 * sinf(t2) + L3 * sinf(t3);
  x = r * cosf(t1);
  y = r * sinf(t1);
}

// Khuỷu hướng lên, gắp nằm ngang. Trả về false nếu ngoài tầm với.
bool ikSolve(float x, float y, float z, float q[3]) {
  float r = sqrtf(x * x + y * y);
  float t1 = (r < 1.0f) ? posDeg[0] : atan2f(y, x) * RAD_TO_DEG;

  float rw = r - LGRIP;                            // tới cổ tay
  float zw = z - D1;
  float d  = sqrtf(rw * rw + zw * zw);
  if (d > L2 + L3 - 0.01f) {
    char b[80];
    snprintf(b, sizeof(b), "IK: ngoai tam voi (cach vai %.0f mm, toi da %.0f)", d, L2 + L3);
    say(b);
    return false;
  }
  float h = acosf(d / (L2 + L3)) * RAD_TO_DEG;     // L2 = L3
  float m = atan2f(zw, rw) * RAD_TO_DEG;
  q[0] = t1;
  q[1] = m + h;
  q[2] = m - h;
  return true;
}

// ====================================================================
//  IN TRẠNG THÁI
// ====================================================================
void printPos() {
  float x, y, z;
  fk(posDeg, x, y, z);
  char b[128];
  snprintf(b, sizeof(b), "q1=%.1f q2=%.1f q3=%.1f | X=%.0f Y=%.0f Z=%.0f | gap=%d",
           posDeg[0], posDeg[1], posDeg[2], x, y, z, gripAngle);
  say(b);
}

void printLimits() {
  char b[64];
  snprintf(b, sizeof(b), "CT1=%d CT2=%d CT3=%d (1 = dang cham)",
           pressed(0), pressed(1), pressed(2));
  say(b);
}

void printSpeed() {
  char b[64];
  snprintf(b, sizeof(b), "Toc do: home %.0f, move %.0f do/s", HOME_SPEED_DEG, MOVE_SPEED_DEG);
  say(b);
}

void printIP() {
  if (WiFi.getMode() == WIFI_AP) {
    Serial.print("WiFi AP: "); Serial.print(AP_SSID);
    Serial.print("  |  http://"); Serial.println(WiFi.softAPIP());
  } else if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi: "); Serial.print(WIFI_SSID);
    Serial.print("  |  http://"); Serial.println(WiFi.localIP());
  } else {
    Serial.println("WiFi: chua ket noi");
  }
}

// ====================================================================
//  HOMING
// ====================================================================
bool homeAxis(uint8_t i) {
  Serial.printf("Home khop %d ...\n", i + 1);

  if (pressedStable(i)) {
    Serial.println("  Cong tac dang cham san");
  } else {
    setDir(i, HOME_DIR[i]);
    unsigned long us = halfPeriodUs(i, HOME_SPEED_DEG);
    long maxSteps = (long)(HOME_SEARCH_DEG * SPD[i]);
    long n = 0;
    while (!pressedStable(i)) {
      pulse(i, us);
      if (++n > maxSteps) {
        char b[96];
        snprintf(b, sizeof(b), "LOI: khop %d khong cham cong tac (xem day, HOME_DIR, MOTOR_INV)", i + 1);
        say(b);
        return false;
      }
    }
    Serial.printf("  Cham cong tac sau %ld buoc\n", n);
  }

  posDeg[i] = HOME_DEG[i];
  homed[i] = true;
  return true;
}

bool homeAll() {
  const uint8_t order[3] = {2, 1, 0};              // khuỷu -> vai -> đế
  for (uint8_t k = 0; k < 3; k++) {
    if (!homeAxis(order[k])) return false;
  }
  say("HOME XONG (dang o vi tri cong tac)");
  printPos();
  return true;
}

bool allHomed() {
  for (uint8_t i = 0; i < 3; i++) if (!homed[i]) return false;
  return true;
}

// ====================================================================
//  CHẠY ĐỒNG THỜI 3 KHỚP TỚI GÓC MỤC TIÊU
// ====================================================================
bool moveToAngles(float t1, float t2, float t3) {
  if (!allHomed()) { say("Chua home du 3 khop, bam Home ca 3 truoc"); return false; }

  float t[3] = {t1, t2, t3};
  for (uint8_t i = 0; i < 3; i++) {
    if (t[i] < QMIN[i] - 0.01f || t[i] > QMAX[i] + 0.01f) {
      char b[96];
      snprintf(b, sizeof(b), "Khop %d = %.1f ngoai gioi han [%.1f ; %.1f]", i + 1, t[i], QMIN[i], QMAX[i]);
      say(b);
      return false;
    }
  }

  long steps[3];
  int8_t dir[3];
  float maxDelta = 0;
  long N = 0;
  for (uint8_t i = 0; i < 3; i++) {
    float delta = t[i] - posDeg[i];
    steps[i] = lroundf(fabsf(delta) * SPD[i]);
    dir[i] = (delta >= 0) ? +1 : -1;
    setDir(i, dir[i]);
    if (fabsf(delta) > maxDelta) maxDelta = fabsf(delta);
    if (steps[i] > N) N = steps[i];
  }
  if (N == 0) { say("Da o dung vi tri"); return true; }

  // thời gian chạy = khớp quay nhiều nhất / tốc độ; chia đều cho N nhịp
  float T = maxDelta / MOVE_SPEED_DEG;
  float halfF = T * 1e6f / (float)N / 2.0f;
  unsigned long halfUs = (unsigned long)constrain(halfF, 60.0f, 20000.0f);

  long acc[3] = {0, 0, 0};
  long done[3] = {0, 0, 0};
  int stopped = -1;

  for (long k = 0; k < N && stopped < 0; k++) {
    bool fire[3] = {false, false, false};
    for (uint8_t i = 0; i < 3; i++) {
      if (steps[i] == 0) continue;
      acc[i] += steps[i];
      if (acc[i] >= N) {
        acc[i] -= N;
        if (dir[i] == HOME_DIR[i] && pressedStable(i)) { stopped = i; break; }
        fire[i] = true;
      }
    }
    if (stopped >= 0) break;
    for (uint8_t i = 0; i < 3; i++) if (fire[i]) { digitalWrite(PIN_STEP[i], HIGH); done[i]++; }
    delayMicroseconds(halfUs);
    for (uint8_t i = 0; i < 3; i++) if (fire[i]) digitalWrite(PIN_STEP[i], LOW);
    delayMicroseconds(halfUs);
  }

  for (uint8_t i = 0; i < 3; i++) posDeg[i] += dir[i] * (float)done[i] / SPD[i];

  if (stopped >= 0) {
    posDeg[stopped] = HOME_DEG[stopped];
    char b[64];
    snprintf(b, sizeof(b), "Khop %d cham cong tac, dung", stopped + 1);
    say(b);
    return false;
  }
  printPos();
  return true;
}

// Tới tọa độ XYZ (mm)
bool moveToXYZ(float x, float y, float z) {
  float q[3];
  if (!ikSolve(x, y, z, q)) return false;
  return moveToAngles(q[0], q[1], q[2]);
}

// Chỉ tính góc, không chạy
void previewXYZ(float x, float y, float z) {
  float q[3];
  if (!ikSolve(x, y, z, q)) return;
  char b[128];
  snprintf(b, sizeof(b), "IK (%.0f, %.0f, %.0f) -> q1=%.1f q2=%.1f q3=%.1f", x, y, z, q[0], q[1], q[2]);
  say(b);
  for (uint8_t i = 0; i < 3; i++) {
    if (q[i] < QMIN[i] - 0.01f || q[i] > QMAX[i] + 0.01f) {
      snprintf(b, sizeof(b), "  Canh bao: khop %d ngoai gioi han [%.1f ; %.1f]", i + 1, QMIN[i], QMAX[i]);
      say(b);
    }
  }
}

void goDH() { moveToAngles(DH_HOME[0], DH_HOME[1], DH_HOME[2]); }

// Nhích 1 khớp theo chiều góc
void jogAxis(uint8_t i, int8_t dirAngle) {
  setDir(i, dirAngle);
  unsigned long us = halfPeriodUs(i, MOVE_SPEED_DEG);
  long steps = (long)(JOG_DEG * SPD[i] + 0.5f);
  for (long s = 0; s < steps; s++) {
    if (dirAngle == HOME_DIR[i] && pressedStable(i)) {
      Serial.printf("Khop %d cham cong tac, dung\n", i + 1);
      break;
    }
    pulse(i, us);
    posDeg[i] += dirAngle / SPD[i];
  }
  printPos();
}

// ====================================================================
//  GẮP
// ====================================================================
void gripMove(int target) {
  target = constrain(target, GRIP_CLOSE, GRIP_OPEN);
  int stepDir = (target >= gripAngle) ? 1 : -1;
  while (gripAngle != target) {
    gripAngle += stepDir;
    grip.write(gripAngle);
    delay(12);
  }
  char b[32];
  snprintf(b, sizeof(b), "Gap = %d do", gripAngle);
  say(b);
}

void gripSweep() {
  say("Quet thu gap...");
  gripMove(GRIP_OPEN);  delay(300);
  gripMove(GRIP_CLOSE); delay(300);
  gripMove(GRIP_OPEN);
  say("Xong quet thu gap");
}

// ====================================================================
//  CẢM BIẾN MÀU TCS3200
// ====================================================================
uint32_t readChannel(bool s2, bool s3) {
  digitalWrite(PIN_S2, s2);
  digitalWrite(PIN_S3, s3);
  delay(5);                                         // cho bo loc on dinh
  uint32_t sum = 0;
  for (uint8_t k = 0; k < 5; k++) {
    uint32_t t = pulseIn(PIN_COLOR, LOW, 30000);
    if (t == 0) return 30000;  // khong tron xung timeout vao trung binh
    sum += t;
  }
  uint32_t v = sum / 5;
  return v < 1 ? 1 : v;                             // tranh chia cho 0
}

void readRaw(uint32_t raw[3]) {
  raw[0] = readChannel(LOW,  LOW);                  // do
  raw[1] = readChannel(HIGH, HIGH);                 // luc
  raw[2] = readChannel(LOW,  HIGH);                 // lam
}

void readRaw4(uint32_t raw[4]) {
  readRaw(raw);
  raw[3] = readChannel(HIGH, LOW);                  // clear
}

// --- Phan loai bang nguong HSV (khong can ML) ---
String classify(float r, float g, float b) {
  float mx = max(r, max(g, b)), mn = min(r, min(g, b));
  float d = mx - mn;
  if (mx < 0.25f) return "DEN";
  if (d < 0.15f)  return mx > 0.6f ? "TRANG" : "XAM";
  float h;
  if (mx == r)      h = 60.0f * fmodf((g - b) / d, 6.0f);
  else if (mx == g) h = 60.0f * ((b - r) / d + 2.0f);
  else              h = 60.0f * ((r - g) / d + 4.0f);
  if (h < 0) h += 360.0f;

  if (h < 20 || h >= 340) return "DO";
  if (h < 45)  return "CAM";
  if (h < 70)  return "VANG";
  if (h < 170) return "XANH LA";
  if (h < 260) return "XANH DUONG";
  return "TIM";
}

void readColor() {
  uint32_t raw[3];
  readRaw(raw);
  float n[3];
  for (uint8_t i = 0; i < 3; i++) {
    float span = calK[i] - calW[i];
    if (span < 1) span = 1;
    n[i] = constrain((calK[i] - raw[i]) / span, 0.0f, 1.0f);
  }
  char b[120];
  snprintf(b, sizeof(b), "Mau: %s | R=%.0f G=%.0f B=%.0f | raw %u %u %u",
           classify(n[0], n[1], n[2]).c_str(),
           n[0] * 255, n[1] * 255, n[2] * 255,
           (unsigned)raw[0], (unsigned)raw[1], (unsigned)raw[2]);
  say(b);
}

void calibrate(bool white) {
  uint32_t raw[3];
  readRaw(raw);
  for (uint8_t i = 0; i < 3; i++) (white ? calW[i] : calK[i]) = raw[i];
  char b[96];
  snprintf(b, sizeof(b), "Da luu %s: %u %u %u", white ? "TRANG" : "DEN",
           (unsigned)raw[0], (unsigned)raw[1], (unsigned)raw[2]);
  say(b);
}

// --- Thu du lieu de huan luyen: D <nhan> <n> ---
void collectData(const char* label, int n) {
  n = constrain(n, 1, 500);
  for (int k = 0; k < n; k++) {
    uint32_t r[4];
    readRaw4(r);
    Serial.printf("DATA,%s,%u,%u,%u,%u\n", label,
                  (unsigned)r[0], (unsigned)r[1], (unsigned)r[2], (unsigned)r[3]);
  }
  Serial.println("END");
  lastMsg = "Thu xong du lieu";
}

// --- Suy luan ML ---
// Nguong tren khoang cach toi lang gieng thu K, khong phai xac suat.
constexpr int UNKNOWN_COLOR = -1, INVALID_READING = -2;

bool clearDetectsObject(uint32_t clear) {
  return fabsf((float)clear - baseClear) >= OBJ_CLEAR_DELTA * baseClear;
}

#if HAVE_MODEL
int predictColor(const uint32_t raw[4]) {
  for (int j = 0; j < 4; j++)
    if (!raw[j] || raw[j] >= 30000) return INVALID_READING;
  if (!clearDetectsObject(raw[3])) return nenIdx;

  float z[3] = {1.0f / raw[0], 1.0f / raw[1], 1.0f / raw[2]};
  float total = z[0] + z[1] + z[2];
  for (int j = 0; j < 3; j++) z[j] = (z[j] / total - MEAN[j]) / SCALE[j];

  float dist[KNN_K];
  float nearest[NCLS];
  for (int c = 0; c < NCLS; c++) nearest[c] = 1e30f;
  int label[KNN_K];
  for (int i = 0; i < KNN_K; i++) {
    dist[i] = 1e30f;
    label[i] = UNKNOWN_COLOR;
  }
  for (const auto &point : POINTS) {
    float d2 = 0;
    for (int j = 0; j < 3; j++) {
      float dx = z[j] - point.z[j];
      d2 += dx * dx;
    }
    if (d2 < nearest[point.label]) nearest[point.label] = d2;
    for (int n = 0; n < point.count && d2 < dist[KNN_K - 1]; n++) {
      int i = KNN_K - 1;
      while (i > 0 && d2 < dist[i - 1]) {
        dist[i] = dist[i - 1];
        label[i] = label[i - 1];
        i--;
      }
      dist[i] = d2;
      label[i] = point.label;
    }
  }
  int k = label[0];
  for (int i = 1; i < KNN_K; i++) if (label[i] != k) return UNKNOWN_COLOR;
  if (k < 0 || k == nenIdx || raw[3] < CLEAR_MIN || raw[3] > CLEAR_MAX) return UNKNOWN_COLOR;
  float d5sq = dist[KNN_K - 1];
  if (d5sq > MAX_DIST[k] * MAX_DIST[k]) return UNKNOWN_COLOR;
  // Ngoai vung gan, yeu cau mau thang tach biet voi moi lop khac.
  if (d5sq > CORE_DIST * CORE_DIST) {
    for (int c = 0; c < NCLS; c++) {
      if (c != k && d5sq > RIVAL_RATIO * RIVAL_RATIO * nearest[c]) return UNKNOWN_COLOR;
    }
  }
  return k;
}
#endif

void readColorML() {
#if HAVE_MODEL
  uint32_t raw[4];
  readRaw4(raw);
  int k = predictColor(raw);
  if (k == INVALID_READING) say("Loi xung cam bien mau");
  else if (k == UNKNOWN_COLOR) say("Mau la / khong chac -> cho qua");
  else say(String("Mau ML: ") + CLS_NAME[k] + " | Clear=" + String(raw[3]) + " nen=" + String(baseClear, 1));
#else
  say("Chua co color_model.h, hay chay train.py roi dat file vao thu muc sketch");
#endif
}

// ====================================================================
//  BĂNG TẢI + CẢM BIẾN QUANG
// ====================================================================
bool objectRaw() { return digitalRead(PIN_PHOTO) == PHOTO_ACTIVE; }

void beltInit() {
  digitalWrite(PIN_RELAY, !RELAY_ACTIVE);          // dat muc TAT truoc khi thanh output (tranh xung glitch)
  pinMode(PIN_RELAY, (RELAY_ACTIVE == LOW && RELAY_OPEN_DRAIN) ? OUTPUT_OPEN_DRAIN : OUTPUT);
  digitalWrite(PIN_RELAY, !RELAY_ACTIVE);          // mac dinh TAT
  pinMode(PIN_PHOTO, PHOTO_ACTIVE == LOW ? INPUT_PULLUP : INPUT_PULLDOWN);
}

void beltSet(bool on) {
  beltOn = on;
  stopPending = false;
  photoSince = 0;
  digitalWrite(PIN_RELAY, on ? RELAY_ACTIVE : !RELAY_ACTIVE);
  say(on ? "Bang tai: CHAY" : "Bang tai: DUNG");
}

void printPhoto() {
  say(objectRaw() ? "Cam bien quang: CO VAT" : "Cam bien quang: KHONG CO VAT");
}

void toggleAuto() {
  autoStop = !autoStop;
  photoSince = 0;
  say(autoStop ? "Tu dung khi co vat: BAT" : "Tu dung khi co vat: TAT");
}

// Goi lien tuc trong loop(), khong chan
void beltUpdate() {
  if (seqState != SEQ_IDLE) return;             // chu trinh tu dong tu quan ly bang tai
  if (stopPending && millis() >= stopAt) {
    beltSet(false);
    say("Phat hien vat -> dung bang tai");
    return;
  }
  if (!autoStop || !beltOn || stopPending) return;

  if (objectRaw()) {
    if (photoSince == 0) photoSince = millis();
    else if (millis() - photoSince >= PHOTO_DEBOUNCE_MS) {
      photoSince = 0;
      if (STOP_DELAY_MS == 0) {
        beltSet(false);
        say("Phat hien vat -> dung bang tai");
      } else {
        stopPending = true;
        stopAt = millis() + STOP_DELAY_MS;
      }
    }
  } else {
    photoSince = 0;
  }
}

// ====================================================================
//  CHU TRÌNH TỰ ĐỘNG: BĂNG TẢI -> CẢM BIẾN MÀU -> VỊ TRÍ GẮP
// ====================================================================
bool captureBase() {
  if (beltOn || seqState != SEQ_IDLE) { say("Dung bang tai va lay vat ra truoc khi luu nen"); return false; }
  float sum = 0;
  for (int i = 0; i < 5; i++) {
    uint32_t c = readChannel(HIGH, LOW);
    if (!c || c >= 30000) { say("Loi xung Clear, giu nguyen nen"); return false; }
    sum += c;
  }
  baseClear = sum / 5.0f;
  char b[64];
  snprintf(b, sizeof(b), "Da luu nen (bang tai trong): clear=%.0f", baseClear);
  say(b);
  return true;
}

// KNN co the tu choi nen khi anh sang thay doi. Chi dung Clear de kich dung.
int objectUnderColor() {
  uint32_t c = readChannel(HIGH, LOW);
  if (!c || c >= 30000 || baseClear <= 0) return INVALID_READING;
  return clearDetectsObject(c);
}

// Chi chap nhan khi it nhat 4/5 lan do doc cung mot nhan.
String sampleColorName() {
  const int N = 5;
  String names[N];
  for (int i = 0; i < N; i++) {
    uint32_t raw[4];
    readRaw4(raw);
#if HAVE_MODEL
    int k = predictColor(raw);
    if (k == INVALID_READING) return "";
    names[i] = k < 0 ? "KHONG CHAC" : CLS_NAME[k];
#else
    float n[3];
    for (uint8_t j = 0; j < 3; j++) {
      if (raw[j] >= 30000) return "";
      float span = calK[j] - calW[j];
      if (span < 1) span = 1;
      n[j] = constrain((calK[j] - (float)raw[j]) / span, 0.0f, 1.0f);
    }
    names[i] = classify(n[0], n[1], n[2]);
#endif
  }
  for (int i = 0; i < N; i++) {
    int votes = 0;
    for (int j = 0; j < N; j++) if (names[i] == names[j]) votes++;
    if (votes >= 4) return names[i] + " (" + String(votes) + "/5)";
  }
  return "KHONG CHAC";
}

// Vat o cam bien quang on dinh du PHOTO_DEBOUNCE_MS
bool photoStableSeq(bool active = true) {
  if (objectRaw() == active) {
    if (seqPhotoSince == 0) seqPhotoSince = millis();
    else if (millis() - seqPhotoSince >= PHOTO_DEBOUNCE_MS) { seqPhotoSince = 0; return true; }
  } else {
    seqPhotoSince = 0;
  }
  return false;
}

void seqAbort(const char* why) {
  seqState = SEQ_IDLE;
  beltSet(false);
  say(why);
}

// ---------- Luu / doc vi tri ----------
void savePoses() {
  if (!prefs.begin("robot", false)) return;
  prefs.putBytes("pick", &posePick, sizeof(posePick));
  prefs.putBytes("binsV2", binPose, sizeof(binPose));
  prefs.end();
}

void loadPoses() {
  if (!prefs.begin("robot", true)) return;
  if (prefs.getBytesLength("pick") == sizeof(posePick)) prefs.getBytes("pick", &posePick, sizeof(posePick));
  if (prefs.getBytesLength("binsV2") == sizeof(binPose)) {
    prefs.getBytes("binsV2", binPose, sizeof(binPose));
  } else if (prefs.getBytesLength("bins") == sizeof(binPose)) {
    prefs.getBytes("bins", binPose, sizeof(binPose));
    binPose[4] = Pose{};  // Vi tri "khac" cu khong phai o cam.
  }
  prefs.end();
}

// Day vi tri: jog robot toi cho can luu roi goi  T <ten>
void teachPose(String n) {
  n.trim(); n.toLowerCase(); n.replace(" ", "");
  Pose* p = nullptr;
  if (n == "pick" || n == "gap") p = &posePick;
  else for (int i = 0; i < NBIN; i++) if (n == BIN_NAME[i]) p = &binPose[i];
  if (!p) { say("Ten sai. Dung: pick, do, xanhla, xanhduong, vang, cam"); return; }
  if (!allHomed()) { say("Chua home du 3 khop, khong the luu vi tri"); return; }
  for (int i = 0; i < 3; i++) p->q[i] = posDeg[i];
  p->set = true;
  savePoses();
  float x, y, z;
  fk(posDeg, x, y, z);
  char b[120];
  snprintf(b, sizeof(b), "Da luu '%s': q1=%.1f q2=%.1f q3=%.1f | X=%.0f Y=%.0f Z=%.0f",
           n.c_str(), posDeg[0], posDeg[1], posDeg[2], x, y, z);
  say(b);
}

void listPoses() {
  String m = String("pick:") + (posePick.set ? "ok" : "-");
  Serial.printf("pick: %s q=%.1f %.1f %.1f\n", posePick.set ? "ok" : "chua day", posePick.q[0], posePick.q[1], posePick.q[2]);
  for (int i = 0; i < NBIN; i++) {
    m += String(" ") + BIN_NAME[i] + ":" + (binPose[i].set ? "ok" : "-");
    Serial.printf("%s: %s q=%.1f %.1f %.1f\n", BIN_NAME[i], binPose[i].set ? "ok" : "chua day",
                  binPose[i].q[0], binPose[i].q[1], binPose[i].q[2]);
  }
  say(m);
}

// ---------- Gap va phan loai ----------
String colorKey(String k) {
  int p = k.indexOf('(');
  if (p >= 0) k = k.substring(0, p);
  k.trim(); k.toLowerCase(); k.replace(" ", "");
  return k;
}

int binIndexOf(const String &k) {
  for (int i = 0; i < NBIN; i++) if (k == BIN_NAME[i]) return i;
  return -1;  // khong tu dong gap mau khac
}

bool moveToPose(const float q[3]) { return moveToAngles(q[0], q[1], q[2]); }

// Di toi diem cao hon vi tri q mot doan Z_LIFT (bo qua neu IK/gioi han khong cho phep)
void moveHover(const float q[3]) {
  float x, y, z, h[3];
  fk(q, x, y, z);
  if (ikSolve(x, y, z + Z_LIFT, h)) moveToAngles(h[0], h[1], h[2]);
}

#define SEQ_CHECK() do { server.handleClient(); if (seqState != SEQ_PICK) { armBusy = false; say("Da huy chu trinh"); return; } } while (0)

void seqFail(const char* why) { armBusy = false; seqAbort(why); }

void pickAndSort() {
  int bi = binIndexOf(colorKey(lastColor));
  if (bi < 0) { seqAbort("Mau khong hop le, khong gap"); return; }
  if (!posePick.set) { seqAbort("Chua day vi tri gap: jog robot toi vat roi gui T pick"); return; }
  if (!binPose[bi].set) {
    String m = String("Chua day vi tri tha cho mau '") + BIN_NAME[bi] + "' (gui T " + BIN_NAME[bi] + ")";
    seqAbort(m.c_str());
    return;
  }

  armBusy = true;
  seqState = SEQ_PICK;
  lcdRefresh();
  say(String("Gap vat mau ") + lastColor + " -> o '" + BIN_NAME[bi] + "'");

  gripMove(GRIP_OPEN);                       SEQ_CHECK();
  moveHover(posePick.q);                     SEQ_CHECK();
  if (!moveToPose(posePick.q)) { seqFail("Loi: khong toi duoc vi tri gap"); return; }
  SEQ_CHECK();
  gripMove(GRIP_HOLD); delay(300);           SEQ_CHECK();
  moveHover(posePick.q);                     SEQ_CHECK();   // nhac vat len
  moveHover(binPose[bi].q);                  SEQ_CHECK();
  if (!moveToPose(binPose[bi].q)) { seqFail("Loi: khong toi duoc o tha"); return; }
  SEQ_CHECK();
  gripMove(GRIP_OPEN); delay(300);           SEQ_CHECK();   // tha vat
  moveHover(binPose[bi].q);                  SEQ_CHECK();
  goDH();                                    SEQ_CHECK();   // ve DH cho

  armBusy = false;
  seqCount++;
  seqState = SEQ_TO_COLOR;                   // vong tiep theo
  seqT0 = millis();
  seqPhotoSince = 0;
  seqLastPoll = 0;
  beltSet(true);
  say(String("Phan loai xong (") + String(seqCount) + "), ve DH, bang tai chay tiep");
}

void seqStart(bool testOnly = false) {
  if (seqState != SEQ_IDLE) { say("Chu trinh dang chay"); return; }
  if (testOnly && beltOn) { say("Dung bang tai truoc khi thu mau"); return; }
  if (objectRaw()) { say("Co vat o cam bien quang, hay lay vat ra truoc"); return; }
  if (!testOnly && !allHomed()) { say("Chua home du 3 khop, bam Home ca 3 truoc"); return; }
  if (!testOnly && !posePick.set) { say("Chua day vi tri gap: jog robot toi vat roi gui T pick (hoac nut Luu diem gap)"); return; }
  if (baseClear <= 0 && !captureBase()) return;
  testOneColor = testOnly;
  lastColor = "-";
  if (!testOnly) {
    seqCount = 0;
    goDH();
  }
  seqPhotoSince = 0;
  seqLastPoll = 0;
  seqState = SEQ_TO_COLOR;
  seqT0 = millis();
  beltSet(true);
  say(testOnly ? "THU: dung sau 1 vat, khong gap" : "BAT DAU: bang tai chay toi cam bien mau");
}

// Goi lien tuc trong loop(), khong chan (tru luc doc mau ~vai tram ms)
void seqUpdate() {
  if (seqState == SEQ_IDLE || seqState == SEQ_PICK) return;
  unsigned long now = millis();

  if (seqState == SEQ_TO_COLOR || seqState == SEQ_CENTER) {
    // Vat co the giong nen den muc TCS3200 khong phat hien.
    if (photoStableSeq()) {
      lastColor = "CHUA DOC";
      if (testOneColor) { seqAbort("Thu: vat da toi cam bien quang, chua doc duoc mau"); return; }
      seqState = SEQ_PASS_CLEAR;
      seqT0 = now;
      say("Vat chua doc duoc mau -> cho qua");
      return;
    }
    if (now - seqT0 > SEQ_TIMEOUT_MS) { seqAbort("Qua thoi gian: khong thay vat o cam bien mau"); return; }
    if (seqPhotoSince) return;
    if (seqState == SEQ_CENTER) {
      if (now - seqT0 < COLOR_ADVANCE_MS) return;
      beltSet(false);
      seqState = SEQ_READ;
      seqT0 = millis();
      say("Vat o cam bien mau, dang doc mau...");
      return;
    }
    if (now - seqLastPoll < SEQ_POLL_MS) return;
    seqLastPoll = now;
    int detected = objectUnderColor();
    if (detected == INVALID_READING) { seqAbort("Loi xung cam bien mau"); return; }
    if (detected) {
      seqState = SEQ_CENTER;
      seqT0 = millis();
    }
  }
  else if (seqState == SEQ_READ) {
    if (now - seqT0 < COLOR_SETTLE_MS) return;
    lastColor = sampleColorName();
    if (!lastColor.length()) { seqAbort("Loi xung cam bien mau"); return; }
    if (testOneColor) {
      seqState = SEQ_IDLE;
      say("Thu xong, bang tai da dung. Mau: " + lastColor);
      return;
    }
    String key = colorKey(lastColor);
    if (key == "nen") seqState = SEQ_TO_COLOR;
    else seqState = binIndexOf(key) >= 0 ? SEQ_TO_PICK : SEQ_PASS;
    seqT0 = millis();
    seqPhotoSince = 0;
    beltSet(true);
    if (seqState == SEQ_TO_COLOR) say("Chi thay nen, cho vat tiep theo");
    else say("Mau: " + lastColor + (seqState == SEQ_TO_PICK ? " -> toi vi tri gap" : " -> cho qua"));
  }
  else if (seqState == SEQ_PASS_CLEAR) {
    if (photoStableSeq(false)) {
      seqState = SEQ_TO_COLOR;
      seqT0 = now;
      seqLastPoll = 0;
      say("Da cho qua, cho vat tiep theo");
    } else if (now - seqT0 > SEQ_TIMEOUT_MS) seqAbort("Cam bien quang bi che qua lau");
  }
  else if (seqState == SEQ_TO_PICK || seqState == SEQ_PASS) {
    if (photoStableSeq()) {
      if (seqState == SEQ_PASS) {
        seqState = SEQ_PASS_CLEAR;
        seqT0 = now;
        return;
      }
      beltSet(false);
      say("Vat toi vi tri gap. Mau: " + lastColor);
      pickAndSort();
      return;
    }
    if (now - seqT0 > SEQ_TIMEOUT_MS) seqAbort("Qua thoi gian: vat chua toi cam bien quang");
  }
}

String seqBase() {
  switch (seqState) {
    case SEQ_PICK:     return "Cánh tay đang gắp và phân loại...";
    case SEQ_CENTER:
    case SEQ_TO_COLOR: return testOneColor ? "Đang thử một vật, không gắp..." : "Băng tải chạy tới cảm biến màu...";
    case SEQ_READ:     return "Đang đọc màu...";
    case SEQ_PASS:
    case SEQ_PASS_CLEAR: return "Cho vật đi qua, không gắp...";
    case SEQ_TO_PICK:  return "Băng tải chạy tới vị trí gắp...";
    default:           return beltOn ? "Chạy tay, không đọc màu" : "Sẵn sàng";
  }
}

String seqText() {
  String t = seqBase();
  if (seqCount > 0) t += " | Đã phân loại: " + String(seqCount);
  return t;
}

// ====================================================================
//  LCD 16x2 I2C (chi hien chu khong dau)
// ====================================================================
void lcdWrite(uint8_t row, String t) {
#if HAVE_LCD
  if (!lcdOk) return;
  for (size_t i = 0; i < t.length(); i++) if ((uint8_t)t[i] < 32 || (uint8_t)t[i] > 126) t[i] = '?';
  if (t.length() > 16) t = t.substring(0, 16);
  while (t.length() < 16) t += ' ';
  if (t == lcdLine[row]) return;                   // khong doi thi khong ghi lai
  lcdLine[row] = t;
  lcd.setCursor(0, row);
  lcd.print(t);
#endif
}

void lcdInit() {
#if HAVE_LCD
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  if (lcd.begin(16, 2) == 0) {
    lcdOk = true;
    lcd.clear();
    lcdWrite(0, "Robot 3DOF");
    lcdWrite(1, "Khoi dong...");
    lcdHoldUntil = millis() + 1500;
  } else {
    Serial.println("LCD: khong tim thay (kiem tra day SDA=1, SCL=2, nguon, dia chi I2C)");
  }
#else
  Serial.println("LCD: chua cai thu vien hd44780, bo qua");
#endif
}

// Hien thong bao tam trong holdMs (vd: dia chi IP luc khoi dong)
void lcdShow(String a, String b, unsigned long holdMs) {
  lcdWrite(0, a);
  lcdWrite(1, b);
  lcdHoldUntil = millis() + holdMs;
}

void lcdRefresh() {
  if (!lcdOk || millis() < lcdHoldUntil) return;
  String c = colorKey(lastColor);
  String l1, l2;
  switch (seqState) {
    case SEQ_CENTER:
    case SEQ_TO_COLOR: l1 = "Toi cam bien mau"; break;
    case SEQ_READ:     l1 = "Doc mau...";        break;
    case SEQ_PASS:
    case SEQ_PASS_CLEAR: l1 = "Cho vat di qua"; break;
    case SEQ_TO_PICK:  l1 = "Toi diem gap";      break;
    case SEQ_PICK:     l1 = "Gap/phan loai";     break;
    default:           l1 = "San sang SL:" + String(seqCount); break;
  }
  if (seqState == SEQ_IDLE) l2 = lastMsg;          // dong 2: thong bao moi nhat / loi
  else                      l2 = c + " SL:" + String(seqCount);
  lcdWrite(0, l1);
  lcdWrite(1, l2);
}

// Goi trong loop(): toi da 4 lan/giay
void lcdUpdate() {
  if (millis() - lcdLast < 250) return;
  lcdLast = millis();
  lcdRefresh();
}

// ====================================================================
//  HƯỚNG DẪN
// ====================================================================
void printHelp() {
  Serial.println("=========== LENH ===========");
  Serial.println("PHIM DON (go 1 ky tu roi Enter)");
  Serial.println("  h      : home ca 3 khop        1 2 3 : home rieng tung khop");
  Serial.println("  g      : ve tu the DH (0, 90, 0)");
  Serial.println("  a z    : khop 1 +/-   s x : khop 2 +/-   c v : khop 3 +/-");
  Serial.println("  o k m  : gap mo / dong / nua   n b : gap +10 / -10   t : quet thu");
  Serial.println("  + -    : tang / giam toc do");
  Serial.println("  l      : cong tac    p : vi tri (goc + XYZ)    i : dia chi WiFi");
  Serial.println("  d f    : bat / tat driver");
  Serial.println("  r      : doc mau (nguong)   e : doc mau (ML)");
  Serial.println("  w      : chinh TRANG        u : chinh DEN");
  Serial.println("  y q    : bang tai chay / dung   j : doc cam bien quang");
  Serial.println("  A      : bat/tat tu dung bang tai khi cam bien thay vat");
  Serial.println("  S      : BAT DAU chu trinh (bang tai -> doc mau -> toi vi tri gap)");
  Serial.println("  B      : chay bang tai, dung doc 1 vat, khong gap");
  Serial.println("  N      : do lai Clear khi bang tai dung va trong");
  Serial.println("  T      : liet ke vi tri da day");
  Serial.println("  T ten  : luu vi tri HIEN TAI (ten: pick, do, xanhla, xanhduong, vang, cam)");
  Serial.println("LENH CO THAM SO (Enter de gui)");
  Serial.println("  J q1 q2 q3 [g]  : chay toi goc (do), g = goc gap tuy chon");
  Serial.println("  X x y z         : chay toi toa do (mm)");
  Serial.println("  I x y z         : chi tinh goc, khong chay");
  Serial.println("  G g             : gap toi goc g (0 dong, 90 mo)");
  Serial.println("  D nhan n        : thu n mau tho de huan luyen ML");
  Serial.println("  Co the dung dau phay: J,0,90,0,45");
}

// ====================================================================
//  XỬ LÝ LỆNH
// ====================================================================
void handleCmd(char c) {
  if (armBusy && c != 'q') { say("Canh tay dang chay chu trinh, chi nhan lenh q (dung)"); return; }
  switch (c) {
    case 'h': homeAll();   break;
    case '1': homeAxis(0); printPos(); break;
    case '2': homeAxis(1); printPos(); break;
    case '3': homeAxis(2); printPos(); break;
    case 'g': goDH();      break;

    case 'a': jogAxis(0, +1); break;
    case 'z': jogAxis(0, -1); break;
    case 's': jogAxis(1, +1); break;
    case 'x': jogAxis(1, -1); break;
    case 'c': jogAxis(2, +1); break;
    case 'v': jogAxis(2, -1); break;

    case 'o': gripMove(GRIP_OPEN);  break;
    case 'k': gripMove(GRIP_CLOSE); break;
    case 'm': gripMove((GRIP_OPEN + GRIP_CLOSE) / 2); break;
    case 'n': gripMove(gripAngle + 10); break;
    case 'b': gripMove(gripAngle - 10); break;
    case 't': gripSweep(); break;

    case '+':
      HOME_SPEED_DEG = constrain(HOME_SPEED_DEG + 10, 10, 150);
      MOVE_SPEED_DEG = constrain(MOVE_SPEED_DEG + 10, 10, 200);
      printSpeed();
      break;
    case '-':
      HOME_SPEED_DEG = constrain(HOME_SPEED_DEG - 10, 10, 150);
      MOVE_SPEED_DEG = constrain(MOVE_SPEED_DEG - 10, 10, 200);
      printSpeed();
      break;

    case 'l': printLimits(); break;
    case 'p': printPos();    break;
    case 'i': printIP();     break;
    case 'd': digitalWrite(PIN_EN, LOW);  say("Driver BAT"); break;
    case 'f': digitalWrite(PIN_EN, HIGH); say("Driver TAT"); break;

    case 'r': readColor();      break;
    case 'e': readColorML();    break;
    case 'w': calibrate(true);  break;
    case 'u': calibrate(false); break;

    case 'y': seqState = SEQ_IDLE; beltSet(true);  break;   // chay tay, huy chu trinh
    case 'q': seqState = SEQ_IDLE; beltSet(false); break;   // dung, huy chu trinh
    case 'S': seqStart();       break;
    case 'B': seqStart(true);   break;
    case 'N': captureBase();    break;
    case 'T': listPoses();      break;
    case 'j': printPhoto();     break;
    case 'A': toggleAuto();     break;

    case '?': printHelp(); break;

    default: break;
  }
}

// Một dòng Serial: 1 ký tự = phím đơn; nhiều ký tự = lệnh có tham số
void handleLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  if (s.length() == 1) { handleCmd(s[0]); return; }

  s.replace(',', ' ');
  char cmd = toupper(s[0]);
  const char* a = s.c_str() + 1;
  float v[4];

  if (cmd == 'J') {
    int n = sscanf(a, "%f %f %f %f", &v[0], &v[1], &v[2], &v[3]);
    if (n < 3) { say("Cu phap: J q1 q2 q3 [g]"); return; }
    moveToAngles(v[0], v[1], v[2]);
    if (n == 4) gripMove((int)v[3]);
  }
  else if (cmd == 'X') {
    if (sscanf(a, "%f %f %f", &v[0], &v[1], &v[2]) != 3) { say("Cu phap: X x y z"); return; }
    moveToXYZ(v[0], v[1], v[2]);
  }
  else if (cmd == 'I') {
    if (sscanf(a, "%f %f %f", &v[0], &v[1], &v[2]) != 3) { say("Cu phap: I x y z"); return; }
    previewXYZ(v[0], v[1], v[2]);
  }
  else if (cmd == 'G') {
    if (sscanf(a, "%f", &v[0]) != 1) { say("Cu phap: G g"); return; }
    gripMove((int)v[0]);
  }
  else if (cmd == 'T') {
    if (armBusy) { say("Canh tay dang chay chu trinh"); return; }
    teachPose(String(a));
  }
  else if (cmd == 'D') {
    char label[16]; int n;
    if (sscanf(a, "%15s %d", label, &n) != 2) { say("Cu phap: D nhan n"); return; }
    collectData(label, n);
  }
  else {
    say("Lenh sai, go ? de xem huong dan");
  }
}

// ====================================================================
//  WEB
// ====================================================================
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot 3 bậc</title>
<style>
body{font-family:sans-serif;margin:12px;text-align:center}
h3{margin:16px 0 4px}
button{width:30%;padding:16px 0;margin:4px 1%;font-size:17px;border-radius:10px;border:1px solid #888}
button.w{width:46%}
button.f{width:96%}
input{width:27%;padding:12px 4px;margin:3px 1%;font-size:17px;text-align:center;border:1px solid #888;border-radius:8px}
#pos{margin-top:14px;font-size:15px;font-weight:bold}
#msg{margin-top:6px;font-size:14px;color:#555}
</style></head><body>
<h2>Robot 3 bậc</h2>

<h3>Chu trình tự động</h3>
<div>Cho vật màu lạ hoặc chưa chắc chắn đi qua điểm gắp.</div>
<div id="camStatus"></div>
<button class="f" style="background:#2e7d32;color:#fff;font-weight:bold" onclick="s('S')">▶ BẮT ĐẦU</button>
<button class="w" onclick="s('q')">■ Dừng</button><button class="w" onclick="s('N')">Lưu nền (băng tải trống)</button>
<button class="f" onclick="s('B')">Chạy thử 1 vật · Dừng đọc màu, không gắp</button>
<div id="seq" style="margin-top:8px;font-size:16px;font-weight:bold">Sẵn sàng</div>
<div style="margin-top:6px;font-size:16px">Màu vật: <span id="clr">-</span>
<span id="sw" style="display:inline-block;width:22px;height:22px;border-radius:50%;border:1px solid #888;vertical-align:middle;margin-left:6px"></span></div>

<h3>Dạy vị trí (jog robot tới nơi cần rồi bấm lưu)</h3>
<button onclick="t('pick')">Lưu điểm gắp</button><button onclick="t('do')">Lưu ô Đỏ</button><button onclick="t('xanhla')">Lưu ô Xanh lá</button>
<button onclick="t('xanhduong')">Lưu ô Xanh dương</button><button onclick="t('vang')">Lưu ô Vàng</button><button onclick="t('cam')">Lưu ô Cam</button>
<button class="f" onclick="s('T')">Xem vị trí đã lưu</button>

<h3>Nhập góc (độ)</h3>
<input id="q1" type="number" step="any" inputmode="decimal" placeholder="q1 đế">
<input id="q2" type="number" step="any" inputmode="decimal" placeholder="q2 vai">
<input id="q3" type="number" step="any" inputmode="decimal" placeholder="q3 khuỷu">
<input id="g"  type="number" step="any" inputmode="decimal" placeholder="gắp 0-90 (tuỳ chọn)" style="width:60%">
<button class="f" onclick="go('/ang',['q1','q2','q3','g'])">Chạy tới góc</button>

<h3>Nhập tọa độ (mm)</h3>
<input id="x" type="number" step="any" inputmode="decimal" placeholder="X">
<input id="y" type="number" step="any" inputmode="decimal" placeholder="Y">
<input id="z" type="number" step="any" inputmode="decimal" placeholder="Z">
<button class="w" onclick="go('/ik',['x','y','z'])">Chỉ tính góc</button>
<button class="w" onclick="go('/xyz',['x','y','z'])">Chạy tới XYZ</button>

<h3>Home</h3>
<button onclick="s('h')">Home cả 3</button><button onclick="s('g')">Về DH</button><button onclick="s('l')">Công tắc</button>
<button onclick="s('1')">Home 1</button><button onclick="s('2')">Home 2</button><button onclick="s('3')">Home 3</button>

<h3>Khớp 1 (đế)</h3>
<button class="w" onclick="s('z')">−</button><button class="w" onclick="s('a')">+</button>
<h3>Khớp 2 (vai)</h3>
<button class="w" onclick="s('x')">−</button><button class="w" onclick="s('s')">+</button>
<h3>Khớp 3 (khuỷu)</h3>
<button class="w" onclick="s('v')">−</button><button class="w" onclick="s('c')">+</button>

<h3>Gắp</h3>
<button onclick="s('o')">Mở</button><button onclick="s('m')">Nửa</button><button onclick="s('k')">Đóng</button>
<button onclick="s('b')">−10°</button><button onclick="s('n')">+10°</button><button onclick="s('t')">Quét thử</button>

<h3>Cảm biến màu</h3>
<button onclick="s('r')">Đọc màu</button><button onclick="s('e')">Đọc màu (ML)</button><button onclick="s('w')">Chỉnh trắng</button>
<button class="f" onclick="s('u')">Chỉnh đen</button>

<h3>Băng tải / Cảm biến quang</h3>
<button onclick="s('y')">Chạy tay</button><button onclick="s('q')">Dừng</button><button onclick="s('j')">Đọc cảm biến</button>
<button class="f" onclick="s('A')">Bật/tắt tự dừng khi có vật</button>

<h3>Tốc độ / Driver</h3>
<button onclick="s('-')">Chậm</button><button onclick="s('+')">Nhanh</button><button onclick="s('p')">Vị trí</button>
<button class="w" onclick="s('f')">Tắt driver</button><button class="w" onclick="s('d')">Bật driver</button>

<div id="pos">...</div>
<div id="msg"></div>

<script>
function s(k){fetch('/c?k='+encodeURIComponent(k)).then(upd).catch(()=>{})}
function t(n){fetch('/teach?n='+encodeURIComponent(n)).then(upd).catch(()=>{})}
function go(url,ids){
  let p=ids.map(i=>i+'='+encodeURIComponent(document.getElementById(i).value)).join('&');
  fetch(url+'?'+p).then(upd).catch(()=>{});
}
function upd(){
  fetch('/st').then(r=>r.json()).then(j=>{
    document.getElementById('pos').innerText=j.pos;
    document.getElementById('msg').innerText=j.msg;
    document.getElementById('seq').innerText=j.seq;
    document.getElementById('clr').innerText=j.color;
    document.getElementById('camStatus').innerText=j.camStatus;
    let k=(j.color||'').split('(')[0].trim().toLowerCase().replace(/\s/g,'');
    let m={do:'#e53935',cam:'#fb8c00',vang:'#fdd835',xanhla:'#43a047',xanhduong:'#1e88e5',tim:'#8e24aa',trang:'#fff',den:'#000',xam:'#9e9e9e'};
    document.getElementById('sw').style.background=m[k]||'transparent';
  }).catch(()=>{});
}
setInterval(upd,1000);upd();
</script></body></html>
)rawliteral";

void handleRoot() { server.send_P(200, "text/html", PAGE); }

// Bo dau " va \ de JSON khong bi vo
String jsonEscape(const String &s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if (c == '\n' || c == '\r') o += ' ';
    else o += c;
  }
  return o;
}

void handleStatus() {
  float x, y, z;
  fk(posDeg, x, y, z);
  char b[160];
  snprintf(b, sizeof(b), "q1=%.1f q2=%.1f q3=%.1f | X=%.0f Y=%.0f Z=%.0f | gap=%d",
           posDeg[0], posDeg[1], posDeg[2], x, y, z, gripAngle);
  const char* camStatus = !HAVE_MODEL ? "Đang dùng ngưỡng HSV." :
                          !camTrained ? "Mô hình chưa học màu cam." :
                          !binPose[4].set ? "Cần dạy vị trí ô Cam." : "Đã học màu cam và lưu ô Cam.";
  String j = "{\"pos\":\"" + jsonEscape(b) + "\",\"msg\":\"" + jsonEscape(lastMsg) +
             "\",\"seq\":\"" + jsonEscape(seqText()) + "\",\"color\":\"" + jsonEscape(lastColor) +
             "\",\"camStatus\":\"" + camStatus + "\"}";
  server.send(200, "application/json", j);
}

bool argF(const char* name, float &v) {
  if (!server.hasArg(name)) return false;
  String s = server.arg(name);
  s.trim();
  if (s.length() == 0) return false;
  v = s.toFloat();
  return true;
}

void handleWebCmd() {
  if (!server.hasArg("k") || server.arg("k").length() == 0) {
    server.send(400, "text/plain", "thieu k");
    return;
  }
  handleCmd(server.arg("k")[0]);
  handleStatus();
}

void handleAng() {
  if (armBusy) { say("Canh tay dang chay chu trinh"); handleStatus(); return; }
  float q1, q2, q3, g;
  if (!argF("q1", q1) || !argF("q2", q2) || !argF("q3", q3)) {
    say("Can nhap du q1, q2, q3");
  } else {
    moveToAngles(q1, q2, q3);
    if (argF("g", g)) gripMove((int)g);
  }
  handleStatus();
}

void handleXYZ() {
  if (armBusy) { say("Canh tay dang chay chu trinh"); handleStatus(); return; }
  float x, y, z;
  if (!argF("x", x) || !argF("y", y) || !argF("z", z)) say("Can nhap du X, Y, Z");
  else moveToXYZ(x, y, z);
  handleStatus();
}

void handleTeach() {
  if (armBusy) say("Canh tay dang chay chu trinh");
  else if (server.hasArg("n")) teachPose(server.arg("n"));
  handleStatus();
}

void handleIK() {
  float x, y, z;
  if (!argF("x", x) || !argF("y", y) || !argF("z", z)) say("Can nhap du X, Y, Z");
  else previewXYZ(x, y, z);
  handleStatus();
}

// ====================================================================
//  KẾT NỐI WIFI
// ====================================================================
void startWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Dang ket noi WiFi ");
  Serial.print(WIFI_SSID);

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_TIMEOUT_MS) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Khong vao duoc WiFi, chuyen sang che do AP");
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
  }
  printIP();
}

// ====================================================================
//  SETUP / LOOP
// ====================================================================
void setup() {
  Serial.begin(9600);
  beltInit();                                   // cau hinh chan, relay TAT
  loadPoses();                                  // doc vi tri da day tu flash
#if HAVE_MODEL
  for (int i = 0; i < NCLS; i++) {
    if (strcmp(CLS_NAME[i], "nen") == 0) nenIdx = i;
    if (strcmp(CLS_NAME[i], "cam") == 0) camTrained = true;
  }
#endif
  if (BELT_START_ON) beltSet(true);             // khoi dong: bang tai CHAY, se dung khi cam bien co vat

  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, LOW);

  for (uint8_t i = 0; i < 3; i++) {
    pinMode(PIN_STEP[i], OUTPUT);
    pinMode(PIN_DIR[i], OUTPUT);
    pinMode(PIN_LIM[i], LIM_ACTIVE == LOW ? INPUT_PULLUP : INPUT_PULLDOWN);
    SPD[i] = MOTOR_STEPS * MICROSTEP * GEAR[i] / 360.0f;
  }

  pinMode(PIN_S2, OUTPUT);
  pinMode(PIN_S3, OUTPUT);
  pinMode(PIN_COLOR, INPUT);

  grip.setPeriodHertz(50);
  grip.attach(PIN_GRIP, 500, 2400);
  grip.write(gripAngle);

  lcdInit();
  delay(500);
  printHelp();
  printSpeed();
#if HAVE_MODEL
  Serial.printf("Mo hinh ML: %d lop\n", NCLS);
  if (!camTrained) Serial.println("Chua co mau cam trong mo hinh. Thu mau cam va huan luyen lai.");
#else
  Serial.println("Mo hinh ML: chua co (dung lenh r de doc mau theo nguong)");
#endif

  lcdShow("Dang ket noi WiFi", WIFI_SSID, 0);
  startWiFi();
  lcdShow(WiFi.getMode() == WIFI_AP ? "WiFi AP" : "WiFi OK",
          WiFi.getMode() == WIFI_AP ? WiFi.softAPIP().toString() : WiFi.localIP().toString(), 4000);

  server.on("/", handleRoot);
  server.on("/c", handleWebCmd);
  server.on("/ang", handleAng);
  server.on("/xyz", handleXYZ);
  server.on("/ik", handleIK);
  server.on("/st", handleStatus);
  server.on("/teach", handleTeach);
  server.begin();
  Serial.println("Web server da chay. Go 'i' de xem lai dia chi.");
}

String serialLine;

void loop() {
  server.handleClient();
  beltUpdate();
  seqUpdate();
  lcdUpdate();

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { handleLine(serialLine); serialLine = ""; }
    else if (c != '\r' && serialLine.length() < 80) serialLine += c;
  }
}
