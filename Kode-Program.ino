/*
  SMART STOCK CONTROL - firmware ESP32 (DevKit 30 pin)  -- REVISI 2
  ----------------------------------------------------
  Kendali PID stok gudang dua ruangan + tracking RFID + MQTT.

  Library (Library Manager Arduino IDE):
    - PubSubClient            (Nick O'Leary)
    - HX711                   (Bogdan Necula / bogde)
    - ESP32Servo              (Kevin Harrington, versi 3.0.5 atau lebih baru)
    - MFRC522                 (Miguel Balboa, versi 1.4.10 atau lebih baru)
    - Adafruit SSD1306 + Adafruit GFX
  Board : "ESP32 Dev Module" (paket ESP32 by Espressif, versi 2.x atau 3.x)

  Perubahan di revisi ini:
    1. Self-test saat boot (HX711, ultrasonik, RC522, OLED) -> hasil tampil di Serial Monitor.
    2. Servo di-attach SEBELUM PWM motor (menghindari rebutan channel LEDC di core 3.x).
    3. Tare hanya dianggap sukses bila kedua load cell terbaca (dulu tetap "tared" walau gagal).
    4. bootMs diatur ulang di akhir setup() (dulu SENSOR_ERROR langsung muncul setelah tare lama).
    5. Alarm sensor error diberi debounce 2 detik, dan penyebabnya dicetak ke Serial.
    6. Preferences dibuka mode baca-tulis (tidak ada error NOT_FOUND saat boot pertama).
    7. WiFi sleep dimatikan, status IP dicetak, layout OLED dirapikan.

  Isi:
    Loop 1 (PID)    : PV stok A (unit)  -> servo gerbang A-B + PWM konveyor
    Loop 2 (PID)    : PV fill B (%)     -> servo pintu supplier
    Loop 3 (on-off) : stok B <= safety  -> alarm, event REORDER, isi ulang A ditahan
    Interlock       : A >= Max, B <= safety, fill B >= 90 %, sensor error
    Prioritas       : (1) interlock, (2) perintah manual, (3) PID pada mode AUTO
    Fail-safe       : MQTT putus atau 60 detik tanpa perintah manual -> kembali AUTO
    Jaringan        : berjalan di core 0 (task terpisah), kendali di core 1,
                      jadi PID dan interlock tetap jalan walau WiFi/MQTT putus.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <SPI.h>
#include <Wire.h>
#include <HX711.h>
#include <ESP32Servo.h>
#include <MFRC522.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <stdarg.h>
#include <strings.h>

// ======================= TIPE DATA (HARUS DI ATAS) =======================
struct Cell   { HX711 hx; int32_t buf[5]; uint8_t cnt = 0, idx = 0; int32_t avg = 0; uint32_t last = 0; };
struct Cmd    { char name[16]; char val[40]; };
struct RfidSt { String last; uint32_t t = 0; };
void motorWrite(uint8_t duty);   // dipakai doTare() sebelum definisinya

// ======================= KONFIGURASI (UBAH DI SINI) =======================
const char* WIFI_SSID = "eduroamer";            // WiFi 2,4 GHz
const char* WIFI_PASS = "wendygantengpoll";
const char* MQTT_HOST = "broker.hivemq.com";    // broker publik, tanpa login
const uint16_t MQTT_PORT = 1883;
const char* BASE      = "scm/smartstock/kelompok1";   // GANTI jadi unik per kelompok

// Naikkan angka ini setiap kali Anda mengubah nilai default setpoint/gain di bawah,
// supaya nilai lama di flash tidak menimpa default baru. Kalibrasi dan tare tidak terhapus.
#define PARAM_VER 2

// ----- Pin (sesuai panduan wiring v2, board 30 pin) -----
#define PIN_SS_SUPPLIER 4      // RC522 1: gerbang masuk supplier
#define PIN_SS_KELUAR   16     // RC522 2: gerbang keluar (tulisan RX2)
#define PIN_SCK  18
#define PIN_MISO 19
#define PIN_MOSI 23
#define PIN_HXA_DT  36         // tulisan VP
#define PIN_HXA_SCK 32
#define PIN_HXB_DT  39         // tulisan VN
#define PIN_HXB_SCK 33
#define PIN_TRIG_A 25
#define PIN_ECHO_A 34          // WAJIB lewat pembagi tegangan 1k / 2,2k
#define PIN_TRIG_B 26
#define PIN_ECHO_B 35          // WAJIB lewat pembagi tegangan 1k / 2,2k
#define PIN_SERVO_GATE 14      // servo gerbang A-B
#define PIN_SERVO_DOOR 27      // servo pintu supplier
#define PIN_ENA    13          // L298N ENA (PWM). IN1 ke +5V modul, IN2 ke GND.
#define PIN_BUZZER 2           // lewat resistor 100 ohm (GPIO2 strapping: jangan tahan HIGH saat boot)
#define PIN_LED_G 12           // WAJIB resistor 220 ohm - 1k ke GND (GPIO12 strapping: JANGAN HIGH saat boot)
#define PIN_LED_Y 15           // WAJIB resistor 220 ohm - 1k
#define PIN_LED_R 5            // WAJIB resistor 220 ohm - 1k
#define PIN_BTN_TARE 17        // tahan 2 detik = tare
#define PIN_BTN_MODE 0         // tombol BOOT bawaan board = ganti mode
#define PIN_SDA 21
#define PIN_SCL 22

// ----- Arah servo (tukar nilai bila terbalik saat dipasang) -----
#define GATE_CLOSED_DEG 0
#define GATE_OPEN_DEG   90
#define DOOR_CLOSED_DEG 0
#define DOOR_OPEN_DEG   90

// ----- Motor konveyor -----
#define MOTOR_MAX_PCT      30  // batas atas PWM agar konveyor tidak terlalu cepat
#define MOTOR_MIN_PCT      15  // PWM minimum agar motor mulai berputar (naikkan bila macet)
#define MOTOR_DEADBAND_PCT 3   // output PID di bawah ini dianggap 0

// ----- Waktu -----
#define PID_DT_MS          200      // periode PID tetap 200 ms
#define DATA_MS            2000     // telemetri tiap 2 detik
#define MANUAL_TIMEOUT_MS  60000UL  // 60 detik tanpa perintah manual -> AUTO
#define MQTT_LOST_AUTO_MS  5000UL   // MQTT putus lebih dari ini -> AUTO
#define SENSOR_BAD_MS      2000UL   // sensor harus bermasalah selama ini baru dianggap error

// ----- Toleransi verifikasi silang (TENTUKAN SAAT PENGUJIAN) -----
#define TAG_TOL        2.0f   // selisih jumlah tag vs load cell (unit)
#define XCHK_STOK      2.0f   // berat berubah >= ini dalam 4 detik ...
#define XCHK_FILL      1.0f   // ... tetapi tinggi berubah < ini (%) -> tidak konsisten
#define XCHK_FILL_BIG  15.0f  // tinggi berubah >= ini (%) ...
#define XCHK_STOK_SMALL 0.5f  // ... tetapi berat berubah < ini (unit) -> tidak konsisten

// ======================= PARAMETER (disimpan di flash) =======================
struct Params {
  float spA = 12, rop = 6, maxA = 18;          // loop 1, acuan stok A (unit)
  float safetyB = 4;                           // loop 3, safety stock B (unit)
  float spB = 40, fullB = 90;                  // loop 2, setpoint dan batas penuh fill B (%)
  float kpa = 3,   kia = 0.3f,  kda = 0;       // gain loop 1
  float kpb = 2,   kib = 0.05f, kdb = 0;       // gain loop 2 (perlu tuning)
  float calA = 420, calB = 420;                // hitungan HX711 per gram -> WAJIB dikalibrasi
  float unitG = 100;                           // berat per unit (gram) -> isi dengan berat 1 balok
  float hA = 30, hB = 30;                      // jarak sensor ke alas saat kosong (cm)
  long  offA = 0, offB = 0;                    // offset tare
  bool  tared = false;
} P;
Preferences pref;

void saveParams() {
  pref.begin("ssc", false);
  pref.putUChar("ver", PARAM_VER);
  pref.putFloat("spA", P.spA);   pref.putFloat("rop", P.rop);   pref.putFloat("maxA", P.maxA);
  pref.putFloat("safB", P.safetyB); pref.putFloat("spB", P.spB); pref.putFloat("fullB", P.fullB);
  pref.putFloat("kpa", P.kpa);   pref.putFloat("kia", P.kia);   pref.putFloat("kda", P.kda);
  pref.putFloat("kpb", P.kpb);   pref.putFloat("kib", P.kib);   pref.putFloat("kdb", P.kdb);
  pref.putFloat("calA", P.calA); pref.putFloat("calB", P.calB); pref.putFloat("unitG", P.unitG);
  pref.putFloat("hA", P.hA);     pref.putFloat("hB", P.hB);
  pref.putLong("offA", P.offA);  pref.putLong("offB", P.offB);  pref.putBool("tared", P.tared);
  pref.end();
}
void loadParams() {
  pref.begin("ssc", false);   // mode baca-tulis: namespace otomatis dibuat bila belum ada
  uint8_t ver = pref.getUChar("ver", 0);
  if (ver == PARAM_VER) {   // setpoint dan gain hanya dimuat bila versinya sama
    P.spA = pref.getFloat("spA", P.spA);     P.rop = pref.getFloat("rop", P.rop);
    P.maxA = pref.getFloat("maxA", P.maxA);  P.safetyB = pref.getFloat("safB", P.safetyB);
    P.spB = pref.getFloat("spB", P.spB);     P.fullB = pref.getFloat("fullB", P.fullB);
    P.kpa = pref.getFloat("kpa", P.kpa);     P.kia = pref.getFloat("kia", P.kia);   P.kda = pref.getFloat("kda", P.kda);
    P.kpb = pref.getFloat("kpb", P.kpb);     P.kib = pref.getFloat("kib", P.kib);   P.kdb = pref.getFloat("kdb", P.kdb);
  }
  // kalibrasi, offset, dan geometri selalu dipertahankan
  P.calA = pref.getFloat("calA", P.calA);  P.calB = pref.getFloat("calB", P.calB);
  P.unitG = pref.getFloat("unitG", P.unitG);
  P.hA = pref.getFloat("hA", P.hA);        P.hB = pref.getFloat("hB", P.hB);
  P.offA = pref.getLong("offA", 0);        P.offB = pref.getLong("offB", 0);
  P.tared = pref.getBool("tared", false);
  pref.end();
  if (ver != PARAM_VER) saveParams();
}

// ======================= PID =======================
struct PID {
  float kp = 0, ki = 0, kd = 0, sp = 0;
  float iTerm = 0, lastPv = 0, out = 0;
  bool  first = true;
  void  setGains(float p, float i, float d) { kp = p; ki = i; kd = d; }
  void  reset() { iTerm = 0; out = 0; first = true; }
  float step(float pv, float dt, float lo = 0, float hi = 100) {
    float err = sp - pv;
    if (first) { lastPv = pv; first = false; }
    float pTerm = kp * err;
    float dTerm = -kd * (pv - lastPv) / dt;
    lastPv = pv;
    float iNew  = iTerm + ki * err * dt;
    float uUns  = pTerm + iNew + dTerm;
    bool satHi = (uUns > hi && err > 0), satLo = (uUns < lo && err < 0);
    if (!satHi && !satLo) iTerm = iNew;
    iTerm = constrain(iTerm, lo, hi);
    out = constrain(pTerm + iTerm + dTerm, lo, hi);
    return out;
  }
};
PID pidA, pidB;

// ======================= OBJEK PERANGKAT =======================
Cell cA, cB;
Servo servoGate, servoDoor;
MFRC522 rcSup(PIN_SS_SUPPLIER, MFRC522::UNUSED_PIN);   // RST RC522 ke 3V3
MFRC522 rcOut(PIN_SS_KELUAR,   MFRC522::UNUSED_PIN);
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool oledOk = false;
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

// ======================= STATE =======================
bool  autoMode = true, manConv = false, manDoor = false;
uint32_t lastManualCmd = 0, lastMqttOk = 0;
float stokA = 0, stokB = 0, fillA = 0, fillB = 0, distA = 0, distB = 0;
bool  distInitA = false, distInitB = false;
uint32_t lastDA = 0, lastDB = 0;
float outA = 0, outB = 0;
bool  fA_max = false, fB_safety = false, fB_full = false, fSensor = false;
bool  konsisten = true, sensorOk = false;
int   lastGateDeg = -1, lastDoorDeg = -1; uint8_t motorDuty = 0;
long  tagMasuk = 0, tagKeluar = 0, tagBase = 0; bool tagBaseSet = false;
uint32_t tagBadSince = 0, xBadUntil = 0, bootMs = 0;
volatile bool netWifi = false, netMqtt = false, statusDirty = false;
uint32_t evSeq = 0;

struct Tele { char mode[8]; float sa, sb, fa, fb, oa, ob; bool conv, door, kons; char il[12]; } tele;
struct Evt  { char s[170]; };
SemaphoreHandle_t telMtx;
QueueHandle_t evq, cmdq;
char tData[64], tEvent[64], tStatus[64], tCmdAll[64];

// ======================= UTIL =======================
void emitEvent(const char* fmt, ...) {
  char body[130]; va_list ap; va_start(ap, fmt); vsnprintf(body, sizeof(body), fmt, ap); va_end(ap);
  Evt e; snprintf(e.s, sizeof(e.s), "{\"seq\":%lu,%s}", (unsigned long)(++evSeq), body);
  if (xQueueSend(evq, &e, 0) != pdTRUE) Serial.println(F("[evt] antrean penuh, event dibuang"));
  Serial.print(F("[evt] ")); Serial.println(e.s);
}
const char* interlockName() {
  if (fSensor)   return "sensor";
  if (fB_full)   return "B_penuh";
  if (fB_safety) return "B_safety";
  if (fA_max)    return "A_max";
  return "none";
}
bool anyInterlock() { return fSensor || fB_full || fB_safety || fA_max; }

// ======================= SENSOR =======================
void cellPoll(Cell& c) {
  if (c.hx.is_ready()) {
    c.buf[c.idx] = c.hx.read(); c.idx = (c.idx + 1) % 5; if (c.cnt < 5) c.cnt++;
    int64_t s = 0; for (uint8_t i = 0; i < c.cnt; i++) s += c.buf[i];
    c.avg = (int32_t)(s / c.cnt); c.last = millis();
  }
}
bool cellValid(const Cell& c) { return c.cnt >= 3 && millis() - c.last < 2000; }
bool usValid(bool init, uint32_t last) { return init && millis() - last < 3000; }
float avgRaw(Cell& c, int n) {
  double s = 0; int k = 0; uint32_t t0 = millis();
  while (k < n && millis() - t0 < 4000) { if (c.hx.is_ready()) { s += c.hx.read(); k++; } delay(5); }
  return k == n ? (float)(s / n) : NAN;
}
float readDist(int trig, int echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10); digitalWrite(trig, LOW);
  unsigned long d = pulseIn(echo, HIGH, 15000UL);
  if (d == 0) return -1;
  float cm = d * 0.0343f / 2.0f;
  return (cm < 2 || cm > 400) ? -1 : cm;
}
void readSensors() {
  if (cellValid(cA)) stokA = max(0.0f, (cA.avg - P.offA) / P.calA) / P.unitG;
  if (cellValid(cB)) stokB = max(0.0f, (cB.avg - P.offB) / P.calB) / P.unitG;
  float d = readDist(PIN_TRIG_A, PIN_ECHO_A);
  if (d > 0) { distA = distInitA ? 0.5f * d + 0.5f * distA : d; distInitA = true; lastDA = millis(); }
  delay(30);
  d = readDist(PIN_TRIG_B, PIN_ECHO_B);
  if (d > 0) { distB = distInitB ? 0.5f * d + 0.5f * distB : d; distInitB = true; lastDB = millis(); }
  fillA = constrain((P.hA - distA) / P.hA * 100.0f, 0, 100);
  fillB = constrain((P.hB - distB) / P.hB * 100.0f, 0, 100);
  sensorOk = cellValid(cA) && cellValid(cB) && usValid(distInitA, lastDA) && usValid(distInitB, lastDB);
}
void printSensorReason() {
  Serial.printf("[sensor] loadA=%s loadB=%s usA=%s usB=%s\n",
    cellValid(cA) ? "ok" : "TIDAK ADA DATA", cellValid(cB) ? "ok" : "TIDAK ADA DATA",
    usValid(distInitA, lastDA) ? "ok" : "TIDAK ADA ECHO", usValid(distInitB, lastDB) ? "ok" : "TIDAK ADA ECHO");
}
void doTare() {
  Serial.println(F("[tare] pastikan kedua ruang KOSONG..."));
  motorWrite(0);
  float a = avgRaw(cA, 10), b = avgRaw(cB, 10);
  if (isnan(a) || isnan(b)) {
    Serial.printf("[tare] GAGAL: HX711 %s%s tidak merespon. Cek kabel DT/SCK/VCC/GND.\n", isnan(a) ? "A " : "", isnan(b) ? "B" : "");
    return;   // tidak disimpan, supaya tare diulang pada boot berikutnya
  }
  P.offA = lroundf(a); P.offB = lroundf(b);
  P.tared = true; saveParams(); pidA.reset();
  Serial.printf("[tare] offA=%ld offB=%ld\n", P.offA, P.offB);
}
void doCal(Cell& c, long off, float& cal, float gram, const char* nm) {
  float a = avgRaw(c, 10);
  if (isnan(a) || gram <= 0 || fabsf(a - off) < 500) { Serial.println(F("[cal] gagal: pastikan beban diletakkan")); return; }
  cal = (a - off) / gram; saveParams();
  Serial.printf("[cal] %s = %.3f hitungan/gram\n", nm, cal);
}

// ======================= AKTUATOR =======================
void motorWrite(uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_ENA, duty);
#else
  ledcWrite(8, duty);
#endif
  motorDuty = duty;
}
void applyOutputs(float a, float b) {
  int gd = lroundf(GATE_CLOSED_DEG + (GATE_OPEN_DEG - GATE_CLOSED_DEG) * a / 100.0f);
  int dd = lroundf(DOOR_CLOSED_DEG + (DOOR_OPEN_DEG - DOOR_CLOSED_DEG) * b / 100.0f);
  if (abs(gd - lastGateDeg) >= 1) { servoGate.write(gd); lastGateDeg = gd; }
  if (abs(dd - lastDoorDeg) >= 1) { servoDoor.write(dd); lastDoorDeg = dd; }
  uint8_t duty = 0;
  if (a > MOTOR_DEADBAND_PCT) {
    float pct = a / 100.0f * MOTOR_MAX_PCT;
    pct = constrain(pct, (float)MOTOR_MIN_PCT, (float)MOTOR_MAX_PCT);
    duty = (uint8_t)lroundf(pct * 2.55f);
  }
  motorWrite(duty);
}

// ======================= FLAG, ALARM, INTERLOCK =======================
void updateFlags() {
  static uint32_t badSince = 0;
  if (!sensorOk) { if (!badSince) badSince = millis(); } else badSince = 0;
  if (!fSensor && badSince && millis() - badSince > SENSOR_BAD_MS && millis() - bootMs > 5000) {
    fSensor = true; emitEvent("\"jenis\":\"SENSOR_ERROR\",\"ruang\":\"AB\",\"nilai\":0");
  } else if (sensorOk && fSensor) fSensor = false;
  if (!sensorOk) return;
  if (!fA_max && stokA >= P.maxA) { fA_max = true; emitEvent("\"jenis\":\"A_MAX\",\"ruang\":\"A\",\"stok\":%.1f", stokA); }
  else if (fA_max && stokA < P.maxA - 0.5f) fA_max = false;
  if (!fB_safety && stokB <= P.safetyB) { fB_safety = true; emitEvent("\"jenis\":\"REORDER\",\"ruang\":\"B\",\"stok\":%.1f", stokB); }
  else if (fB_safety && stokB > P.safetyB + 0.5f) fB_safety = false;
  if (!fB_full && fillB >= P.fullB) { fB_full = true; emitEvent("\"jenis\":\"B_PENUH\",\"ruang\":\"B\",\"nilai\":%.1f", fillB); }
  else if (fB_full && fillB < P.fullB - 2.0f) fB_full = false;
}
void checkConsistency() {
  if (!sensorOk) return;
  if (!tagBaseSet && millis() - bootMs > 6000) { tagBase = lroundf(stokA + stokB); tagBaseSet = true; }
  bool tagBad = tagBaseSet && fabsf((stokA + stokB) - (float)(tagBase + tagMasuk - tagKeluar)) > TAG_TOL;
  if (tagBad) { if (!tagBadSince) tagBadSince = millis(); } else tagBadSince = 0;
  bool tagBadLong = tagBadSince && millis() - tagBadSince > 15000UL;
  static float rs[2] = {0, 0}, rf[2] = {0, 0}; static uint32_t rt = 0;
  if (millis() - rt >= 4000) {
    float s[2] = {stokA, stokB}, f[2] = {fillA, fillB}; bool bad = false;
    if (rt) for (int i = 0; i < 2; i++) {
      float ds = fabsf(s[i] - rs[i]), df = fabsf(f[i] - rf[i]);
      if ((ds >= XCHK_STOK && df < XCHK_FILL) || (df >= XCHK_FILL_BIG && ds < XCHK_STOK_SMALL)) bad = true;
    }
    if (bad) xBadUntil = millis() + 10000UL;
    for (int i = 0; i < 2; i++) { rs[i] = s[i]; rf[i] = f[i]; }
    rt = millis();
  }
  bool now = !(tagBadLong || millis() < xBadUntil);
  if (konsisten && !now) emitEvent("\"jenis\":\"TIDAK_KONSISTEN\",\"ruang\":\"AB\",\"nilai\":%.1f", fabsf((stokA + stokB) - (float)(tagBase + tagMasuk - tagKeluar)));
  konsisten = now;
}

// ======================= PERINTAH (dari MQTT) =======================
bool inRange(const char* v, float lo, float hi, float& o) {
  char* e; float f = strtof(v, &e); if (e == v || f < lo || f > hi) return false; o = f; return true;
}
void setMode(bool a) {
  if (a == autoMode) return;
  autoMode = a; manConv = manDoor = false; pidA.reset(); pidB.reset(); statusDirty = true;
  Serial.println(a ? F("[mode] AUTO") : F("[mode] MANUAL"));
}
void applyCmd(const Cmd& c) {
  float f; bool ok = true; bool save = true;
  Serial.printf("[cmd] %s = %s\n", c.name, c.val);
  if (!strcasecmp(c.name, "mode")) {
    save = false;
    if (!strcasecmp(c.val, "auto")) setMode(true);
    else if (!strcasecmp(c.val, "manual")) { setMode(false); lastManualCmd = millis(); }
    else ok = false;
  } else if (!strcasecmp(c.name, "konveyor")) {
    save = false;
    if (autoMode) ok = false; else { manConv = !strcasecmp(c.val, "on"); lastManualCmd = millis(); }
  } else if (!strcasecmp(c.name, "pintu")) {
    save = false;
    if (autoMode) ok = false; else { manDoor = !strcasecmp(c.val, "buka"); lastManualCmd = millis(); }
  }
  else if (!strcasecmp(c.name, "sp"))  { if ((ok = inRange(c.val, 0, P.maxA, f))) P.spA = f; }
  else if (!strcasecmp(c.name, "rop")) { if ((ok = inRange(c.val, 0, P.maxA, f))) P.rop = f; }
  else if (!strcasecmp(c.name, "max")) { if ((ok = inRange(c.val, P.spA, 100, f))) P.maxA = f; }
  else if (!strcasecmp(c.name, "spb")) { if ((ok = inRange(c.val, 0, 100, f))) P.spB = f; }
  else if (!strcasecmp(c.name, "kpa")) { if ((ok = inRange(c.val, 0, 1000, f))) P.kpa = f; }
  else if (!strcasecmp(c.name, "kia")) { if ((ok = inRange(c.val, 0, 1000, f))) P.kia = f; }
  else if (!strcasecmp(c.name, "kda")) { if ((ok = inRange(c.val, 0, 1000, f))) P.kda = f; }
  else if (!strcasecmp(c.name, "kpb")) { if ((ok = inRange(c.val, 0, 1000, f))) P.kpb = f; }
  else if (!strcasecmp(c.name, "kib")) { if ((ok = inRange(c.val, 0, 1000, f))) P.kib = f; }
  else if (!strcasecmp(c.name, "kdb")) { if ((ok = inRange(c.val, 0, 1000, f))) P.kdb = f; }
  else ok = false;
  if (!ok) Serial.println(F("[cmd] DITOLAK (nama/nilai tidak valid atau bukan mode MANUAL)"));
  else if (save) saveParams();
  statusDirty = true;
}

// ======================= RFID =======================
RfidSt stSup, stOut;
void rfidPoll(MFRC522& rc, RfidSt& st, const char* titik, const char* aksi, long& counter) {
  if (!rc.PICC_IsNewCardPresent() || !rc.PICC_ReadCardSerial()) return;
  String uid; for (byte i = 0; i < rc.uid.size; i++) { if (rc.uid.uidByte[i] < 0x10) uid += '0'; uid += String(rc.uid.uidByte[i], HEX); }
  uid.toUpperCase(); rc.PICC_HaltA(); rc.PCD_StopCrypto1();
  if (uid == st.last && millis() - st.t < 3000) return;
  st.last = uid; st.t = millis(); counter++;
  emitEvent("\"tag\":\"%s\",\"titik\":\"%s\",\"aksi\":\"%s\"", uid.c_str(), titik, aksi);
}
void rfidService() {
  static uint32_t t = 0; if (millis() - t < 150) return; t = millis();
  rfidPoll(rcSup, stSup, "pintu_supplier", "masuk", tagMasuk);
  rfidPoll(rcOut, stOut, "pengambilan_a", "keluar", tagKeluar);
}

// ======================= TOMBOL, BUZZER, LED =======================
void handleButtons() {
  static bool tareDown = false, tareDone = false, modeDown = false; static uint32_t tt = 0, tmm = 0;
  bool t = digitalRead(PIN_BTN_TARE) == LOW, m = digitalRead(PIN_BTN_MODE) == LOW;
  if (t && !tareDown) { tareDown = true; tareDone = false; tt = millis(); }
  if (t && tareDown && !tareDone && millis() - tt > 2000) { tareDone = true; doTare(); }   // tahan 2 detik
  if (!t) tareDown = false;
  if (m && !modeDown && millis() - tmm > 300) { modeDown = true; tmm = millis(); setMode(!autoMode); if (!autoMode) lastManualCmd = millis(); }
  if (!m) modeDown = false;
}
void buzzerService() {
  bool alarm = fB_safety || fB_full || fSensor;
  if (!alarm) { digitalWrite(PIN_BUZZER, LOW); return; }
  digitalWrite(PIN_BUZZER, (millis() % 1000) < 150 ? HIGH : LOW);
}
void ledService() {
  bool red = anyInterlock(), yel = (stokA <= P.rop) && sensorOk;
  digitalWrite(PIN_LED_R, red); digitalWrite(PIN_LED_Y, yel && !red);
  digitalWrite(PIN_LED_G, !red && !yel);
}

// ======================= OLED =======================
void oledService() {
  static uint32_t t = 0; if (!oledOk || millis() - t < 500) return; t = millis();
  char l[24]; oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);  snprintf(l, sizeof(l), "%s W:%s M:%s", autoMode ? "AUTO" : "MANUAL", netWifi ? "ok" : "--", netMqtt ? "ok" : "--"); oled.print(l);
  oled.setCursor(0, 9);  snprintf(l, sizeof(l), "A %4.1f/%.0f fill%3.0f%%", stokA, P.spA, fillA); oled.print(l);
  oled.setCursor(0, 18); snprintf(l, sizeof(l), "B %4.1f(>%.0f) fill%3.0f%%", stokB, P.safetyB, fillB); oled.print(l);
  oled.setCursor(0, 27); snprintf(l, sizeof(l), "OutA %3.0f%% OutB %3.0f%%", outA, outB); oled.print(l);
  oled.setCursor(0, 36); snprintf(l, sizeof(l), "Konv:%s Pintu:%s", motorDuty ? "on" : "off", lastDoorDeg > DOOR_CLOSED_DEG + 5 ? "buka" : "tutup"); oled.print(l);
  oled.setCursor(0, 45); snprintf(l, sizeof(l), "Intl:%s %s", interlockName(), konsisten ? "" : "TDK-KONS"); oled.print(l);
  oled.setCursor(0, 54); snprintf(l, sizeof(l), "Tag in:%ld out:%ld", tagMasuk, tagKeluar); oled.print(l);
  oled.display();
}

// ======================= SIKLUS KENDALI 200 ms =======================
void controlTick() {
  const float dt = PID_DT_MS / 1000.0f;
  Cmd c; while (xQueueReceive(cmdq, &c, 0) == pdTRUE) applyCmd(c);

  if (netMqtt) lastMqttOk = millis();
  if (!autoMode && (millis() - lastManualCmd > MANUAL_TIMEOUT_MS || millis() - lastMqttOk > MQTT_LOST_AUTO_MS)) {
    Serial.println(F("[failsafe] kembali ke AUTO")); setMode(true);
  }

  readSensors(); updateFlags(); checkConsistency();

  pidA.sp = P.spA; pidA.setGains(P.kpa, P.kia, P.kda);
  pidB.sp = P.spB; pidB.setGains(P.kpb, P.kib, P.kdb);

  bool blockA = fSensor || fB_safety || fA_max;
  bool blockD = fSensor || fB_full;
  float a = 0, b = 0;
  if (blockA) { pidA.reset(); a = 0; }
  else if (!autoMode) { pidA.reset(); a = manConv ? 100 : 0; }
  else a = pidA.step(stokA, dt);
  if (blockD) { pidB.reset(); b = 0; }
  else if (!autoMode) { pidB.reset(); b = manDoor ? 100 : 0; }
  else b = pidB.step(fillB, dt);
  outA = a; outB = b;
  applyOutputs(a, b);

  if (xSemaphoreTake(telMtx, 5) == pdTRUE) {
    strlcpy(tele.mode, autoMode ? "AUTO" : "MANUAL", sizeof(tele.mode));
    tele.sa = stokA; tele.sb = stokB; tele.fa = fillA; tele.fb = fillB; tele.oa = a; tele.ob = b;
    tele.conv = motorDuty > 0; tele.door = lastDoorDeg > DOOR_CLOSED_DEG + 5; tele.kons = konsisten;
    strlcpy(tele.il, interlockName(), sizeof(tele.il));
    xSemaphoreGive(telMtx);
  }
  static uint32_t ps = 0; if (millis() - ps >= 1000) { ps = millis();
    Serial.printf("[%s] A=%.1f B=%.1f fillA=%.0f fillB=%.0f outA=%.0f outB=%.0f duty=%u il=%s kons=%d\n",
      autoMode ? "AUTO" : "MAN", stokA, stokB, fillA, fillB, a, b, (unsigned)motorDuty, interlockName(), (int)konsisten);
    if (!sensorOk) printSensorReason();
    if (fB_safety) Serial.println(F("[info] stok B <= safety: konveyor ditahan (REORDER). Isi ruang B atau turunkan safB."));
  }
}

// ======================= SERIAL (kalibrasi dan diagnosa) =======================
void showStatus() {
  Serial.printf("spA=%.1f rop=%.1f max=%.1f safB=%.1f spB=%.1f fullB=%.1f\n", P.spA, P.rop, P.maxA, P.safetyB, P.spB, P.fullB);
  Serial.printf("loop1 Kp=%.2f Ki=%.3f Kd=%.2f | loop2 Kp=%.2f Ki=%.3f Kd=%.2f\n", P.kpa, P.kia, P.kda, P.kpb, P.kib, P.kdb);
  Serial.printf("calA=%.3f calB=%.3f unit=%.0fg offA=%ld offB=%ld hA=%.1f hB=%.1f distA=%.1f distB=%.1f\n", P.calA, P.calB, P.unitG, P.offA, P.offB, P.hA, P.hB, distA, distB);
  Serial.printf("rawA=%ld rawB=%ld tagBase=%ld masuk=%ld keluar=%ld wifi=%d mqtt=%d\n", (long)cA.avg, (long)cB.avg, tagBase, tagMasuk, tagKeluar, (int)netWifi, (int)netMqtt);
  printSensorReason();
}
void handleSerial() {
  static char buf[48]; static uint8_t n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch != '\n') { if (n < sizeof(buf) - 1) buf[n++] = ch; continue; }
    buf[n] = 0; n = 0; float v = 0; char w[12] = {0};
    int k = sscanf(buf, "%11s %f", w, &v);
    if (k < 1) continue;
    if (!strcasecmp(w, "help")) Serial.println(F("perintah: show | tare | calA <gram> | calB <gram> | unit <gram> | hA [cm] | hB [cm] | tagbase | spA <u> | ..."));
    else if (!strcasecmp(w, "show")) showStatus();
    else if (!strcasecmp(w, "tare")) doTare();
    else if (!strcasecmp(w, "calA") && k == 2) doCal(cA, P.offA, P.calA, v, "calA");
    else if (!strcasecmp(w, "calB") && k == 2) doCal(cB, P.offB, P.calB, v, "calB");
    else if (!strcasecmp(w, "unit") && k == 2 && v > 0) { P.unitG = v; saveParams(); Serial.println(F("[unit] tersimpan")); }
    else if (!strcasecmp(w, "hA")) { P.hA = k == 2 ? v : distA; saveParams(); Serial.printf("[hA] %.1f cm\n", P.hA); }
    else if (!strcasecmp(w, "hB")) { P.hB = k == 2 ? v : distB; saveParams(); Serial.printf("[hB] %.1f cm\n", P.hB); }
    else if (!strcasecmp(w, "tagbase")) { tagBase = lroundf(stokA + stokB); tagMasuk = tagKeluar = 0; tagBaseSet = true; Serial.println(F("[tag] titik awal diatur")); }
    else { Cmd c; strlcpy(c.name, w, sizeof(c.name)); snprintf(c.val, sizeof(c.val), "%g", v); if (k == 2) xQueueSend(cmdq, &c, 0); }
  }
}

// ======================= JARINGAN (core 0) =======================
void onMqtt(char* topic, byte* payload, unsigned int len) {
  const char* p = strstr(topic, "/cmd/"); if (!p) return; p += 5;
  Cmd c; strlcpy(c.name, p, sizeof(c.name));
  unsigned int n = min(len, (unsigned int)(sizeof(c.val) - 1)); memcpy(c.val, payload, n); c.val[n] = 0;
  xQueueSend(cmdq, &c, 0);
}
void mqttConnect() {
  char cid[24]; snprintf(cid, sizeof(cid), "ssc-%08lX", (unsigned long)ESP.getEfuseMac());
  if (mqtt.connect(cid, nullptr, nullptr, tStatus, 1, true, "offline")) {
    mqtt.publish(tStatus, "online", true);
    mqtt.subscribe(tCmdAll, 1);
    Serial.println(F("[mqtt] tersambung"));
  } else Serial.printf("[mqtt] gagal rc=%d\n", mqtt.state());
}
void publishData() {
  Tele t; if (xSemaphoreTake(telMtx, 20) != pdTRUE) return; t = tele; xSemaphoreGive(telMtx);
  char b[300];
  snprintf(b, sizeof(b), "{\"mode\":\"%s\",\"stok_a\":%.1f,\"stok_b\":%.1f,\"fill_a\":%.1f,\"fill_b\":%.1f,"
    "\"out_a\":%.1f,\"out_b\":%.1f,\"konveyor\":\"%s\",\"pintu\":\"%s\",\"interlock\":\"%s\",\"konsisten\":%s}",
    t.mode, t.sa, t.sb, t.fa, t.fb, t.oa, t.ob, t.conv ? "on" : "off", t.door ? "buka" : "tutup", t.il, t.kons ? "true" : "false");
  mqtt.publish(tData, b);
}
void netTask(void*) {
  uint32_t lw = 0, lm = 0, ld = 0; bool wasWifi = false;
  WiFi.persistent(false); WiFi.mode(WIFI_STA); WiFi.setSleep(false); WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(MQTT_HOST, MQTT_PORT); mqtt.setCallback(onMqtt);
  mqtt.setKeepAlive(30); mqtt.setBufferSize(512); mqtt.setSocketTimeout(3);
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      netWifi = netMqtt = false; wasWifi = false;
      if (millis() - lw > 15000UL) { lw = millis(); Serial.println(F("[wifi] mencoba menyambung...")); WiFi.disconnect(); WiFi.begin(WIFI_SSID, WIFI_PASS); }
      vTaskDelay(pdMS_TO_TICKS(250)); continue;
    }
    netWifi = true;
    if (!wasWifi) { wasWifi = true; Serial.print(F("[wifi] tersambung, IP ")); Serial.println(WiFi.localIP()); }
    if (!mqtt.connected()) { netMqtt = false; if (millis() - lm > 5000UL) { lm = millis(); mqttConnect(); } }
    else {
      netMqtt = true; mqtt.loop();
      Evt e; while (xQueueReceive(evq, &e, 0) == pdTRUE) mqtt.publish(tEvent, e.s);
      if (statusDirty || millis() - ld >= DATA_MS) { statusDirty = false; ld = millis(); publishData(); }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ======================= SELF TEST SAAT BOOT =======================
void bootSelfTest() {
  Serial.println(F("--- SELF TEST (cek wiring) ---"));
  for (int k = 0; k < 2; k++) {
    Cell& c = k ? cB : cA; uint32_t t0 = millis(); bool ok = false;
    while (millis() - t0 < 1500) { if (c.hx.is_ready()) { ok = true; break; } delay(10); }
    Serial.printf("HX711 %c   : %s\n", k ? 'B' : 'A', ok ? "OK" : "TIDAK MERESPON (cek DT/SCK/VCC/GND)");
  }
  for (int k = 0; k < 2; k++) {
    float d = -1;
    for (int i = 0; i < 3 && d < 0; i++) { d = k ? readDist(PIN_TRIG_B, PIN_ECHO_B) : readDist(PIN_TRIG_A, PIN_ECHO_A); delay(60); }
    if (d > 0) Serial.printf("Ultrasonik %c: OK (%.1f cm)\n", k ? 'B' : 'A', d);
    else       Serial.printf("Ultrasonik %c: TIDAK ADA ECHO (cek TRIG/ECHO, pembagi tegangan, VCC 5V, jarak >2 cm)\n", k ? 'B' : 'A');
  }
  byte v1 = rcSup.PCD_ReadRegister(MFRC522::VersionReg), v2 = rcOut.PCD_ReadRegister(MFRC522::VersionReg);
  Serial.printf("RC522 supplier: 0x%02X %s\n", v1, (v1 == 0x00 || v1 == 0xFF) ? "TIDAK TERDETEKSI (cek SPI/SS/3V3)" : "OK");
  Serial.printf("RC522 keluar  : 0x%02X %s\n", v2, (v2 == 0x00 || v2 == 0xFF) ? "TIDAK TERDETEKSI (cek SPI/SS/3V3)" : "OK");
  Serial.printf("OLED          : %s\n", oledOk ? "OK" : "tidak terdeteksi (alamat 0x3C / SDA-SCL)");
  Serial.println(F("------------------------------"));
}

// ======================= SETUP / LOOP =======================
void setup() {
  Serial.begin(115200); delay(500); bootMs = millis();   // jeda awal agar daya stabil
  Serial.println(F("\n=== Smart Stock Control (rev 2) ==="));
  pinMode(PIN_TRIG_A, OUTPUT); pinMode(PIN_ECHO_A, INPUT); pinMode(PIN_TRIG_B, OUTPUT); pinMode(PIN_ECHO_B, INPUT);
  pinMode(PIN_BUZZER, OUTPUT); pinMode(PIN_LED_G, OUTPUT); pinMode(PIN_LED_Y, OUTPUT); pinMode(PIN_LED_R, OUTPUT);
  pinMode(PIN_BTN_TARE, INPUT_PULLUP); pinMode(PIN_BTN_MODE, INPUT_PULLUP);
  digitalWrite(PIN_BUZZER, LOW);

  Wire.begin(PIN_SDA, PIN_SCL); Wire.setClock(400000);
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledOk) { oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE); oled.setCursor(0, 0); oled.print(F("Smart Stock Control")); oled.setCursor(0, 12); oled.print(F("memulai...")); oled.display(); }

  loadParams();

  // Servo di-attach lebih dulu, baru PWM motor, supaya channel LEDC tidak bentrok (core 3.x)
  ESP32PWM::allocateTimer(2); ESP32PWM::allocateTimer(3);
  servoGate.setPeriodHertz(50); servoDoor.setPeriodHertz(50);
  servoGate.attach(PIN_SERVO_GATE, 500, 2400); servoDoor.attach(PIN_SERVO_DOOR, 500, 2400);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, 5000, 8);
#else
  ledcSetup(8, 5000, 8); ledcAttachPin(PIN_ENA, 8);
#endif
  motorWrite(0);
  applyOutputs(0, 0);

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, -1);
  rcSup.PCD_Init(); rcOut.PCD_Init();
  rcSup.PCD_SetAntennaGain(rcSup.RxGain_max); rcOut.PCD_SetAntennaGain(rcOut.RxGain_max);

  cA.hx.begin(PIN_HXA_DT, PIN_HXA_SCK); cB.hx.begin(PIN_HXB_DT, PIN_HXB_SCK);
  bootSelfTest();
  if (!P.tared) { Serial.println(F("[tare] belum pernah tare, tare otomatis (ruang harus kosong)")); doTare(); }

  snprintf(tData, sizeof(tData), "%s/data", BASE);  snprintf(tEvent, sizeof(tEvent), "%s/event", BASE);
  snprintf(tStatus, sizeof(tStatus), "%s/status", BASE); snprintf(tCmdAll, sizeof(tCmdAll), "%s/cmd/#", BASE);
  telMtx = xSemaphoreCreateMutex(); evq = xQueueCreate(16, sizeof(Evt)); cmdq = xQueueCreate(8, sizeof(Cmd));
  strlcpy(tele.mode, "AUTO", sizeof(tele.mode)); strlcpy(tele.il, "none", sizeof(tele.il)); tele.kons = true;
  xTaskCreatePinnedToCore(netTask, "net", 8192, nullptr, 1, nullptr, 0);
  lastMqttOk = millis();
  bootMs = millis();   // hitung masa tenang (5 detik) dari SINI, setelah tare dan self-test selesai
  Serial.println(F("Siap. Ketik 'help' untuk perintah kalibrasi."));
}

void loop() {
  static uint32_t lastTick = 0;
  cellPoll(cA); cellPoll(cB);
  handleSerial(); handleButtons(); rfidService(); buzzerService(); ledService();
  uint32_t now = millis();
  if (now - lastTick >= PID_DT_MS) {
    lastTick = (now - lastTick > 3UL * PID_DT_MS) ? now : lastTick + PID_DT_MS;
    controlTick();
  }
  oledService();
}