// =====================================================================================
//  Spideresp - ESP32 kodunu simulasyonda calistiran Webots kontrolcusu
// =====================================================================================
//  src/main.cpp HIC DEGISTIRILMEDEN buraya dahil edilir. setup() bir kez, loop() surekli
//  cagrilir. Arduino fonksiyonlarinin karsiliklari:
//     Serial.print / readStringUntil  ->  "Spideresp Seri Monitor" konsol penceresi
//     delay(ms) / millis()            ->  simulasyon saati
//     pwm.writeMicroseconds(kanal,us) ->  donanim.h modeli -> simulasyondaki servo
// =====================================================================================

// Webots basliklari Arduino makrolarindan (HIGH, OUTPUT...) ONCE gelmeli
#include <webots/Motor.hpp>
#include <webots/Supervisor.hpp>

#include <cmath>
#include <cstdarg>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <cstdlib>
#include <deque>
#include <string>

#include "arduino/Arduino.h"
#include "arduino/Wire.h"
#include "arduino/Adafruit_PWMServoDriver.h"

// ------------------------------------------------------------------ SENIN KODUN
#include "../../../../src/main.cpp"
// ------------------------------------------------------------------------------

#include "donanim.h"

extern "C" void konsol_ac(const char *baslik);
extern "C" void konsol_yaz(const char *s);
extern "C" int konsol_al(char *hedef, int max);

static webots::Supervisor *g_robot = nullptr;
static int g_dt = 4;
static webots::Motor *g_motor[4][3];
static std::deque<char> g_giris;                 // Serial'e gelen karakterler
static std::deque<std::string> g_otomatik;       // SPIDER_KOMUTLAR (test icin)
static double g_sonraki_otomatik = 2.5;           // ilk otomatik komut zamani (s)
static double g_bitis = -1;                       // SPIDER_SURE (s), test icin

SimSerial Serial;
TwoWire Wire;

// ------------------------------------------------------------------ zaman
static void adim() {
  if (g_robot->step(g_dt) == -1) exit(0);

  // klavyeden (konsol penceresi) gelenler
  char buf[256];
  int n;
  while ((n = konsol_al(buf, sizeof buf)) > 0)
    for (int i = 0; i < n; i++) g_giris.push_back(buf[i]);

  // otomatik test komutlari
  double t = g_robot->getTime();
  if (!g_otomatik.empty() && t >= g_sonraki_otomatik) {
    std::string k = g_otomatik.front();
    g_otomatik.pop_front();
    // "bekle N": seriye gonderilmez, sonraki komutu N saniye geciktirir (test icin)
    if (k.rfind("bekle ", 0) == 0) {
      g_sonraki_otomatik = t + atof(k.c_str() + 6);
      printf("[sim] %s\n", k.c_str());
      fflush(stdout);
      return;
    }
    printf("> %s\n", k.c_str());
    fflush(stdout);
    for (char c : k) g_giris.push_back(c);
    g_giris.push_back('\n');
    g_sonraki_otomatik = t + 1.5;
  }
  static double g_sonraki_iz = 0;                   // SPIDER_IZ: 0.5 s'de bir govde konumu
  if (getenv("SPIDER_IZ") && t >= g_sonraki_iz) {
    const double *p = g_robot->getSelf()->getPosition();
    const double *R = g_robot->getSelf()->getOrientation();
    // egim: + = burun yukari (one dogru arka yere yakin), yana: + = sol yukari
    double egim = atan2(R[6], R[8]) * 180 / M_PI, yana = atan2(R[7], R[8]) * 180 / M_PI;
    // donme: + = burun Sol bacaklara dogru (Sol bacaklar sim -y'de)
    double donme = -atan2(R[3], R[0]) * 180 / M_PI;
    printf("[iz] t=%.2f x=%.1f y=%.1f z=%.1f mm  egim=%.1f yana=%.1f donme=%.1f\n", t, p[0] * 1000, p[1] * 1000,
           p[2] * 1000, egim, yana, donme);
    const char *aralik = getenv("SPIDER_IZ");
    g_sonraki_iz = t + (atof(aralik) > 0 ? atof(aralik) : 0.5);
  }
  if (g_bitis > 0 && t >= g_bitis) {
    const double *p = g_robot->getSelf()->getPosition();
    printf("[sim] govde konumu: x=%.1f y=%.1f mm\n", p[0] * 1000.0, p[1] * 1000.0);
    printf("[sim] govde yuksekligi: %.1f mm\n", p[2] * 1000.0);
    const double *Rb = g_robot->getSelf()->getOrientation();
    printf("[sim] govde donmesi: %.1f derece (+ = burun Sol bacaklara)\n", -atan2(Rb[3], Rb[0]) * 180 / M_PI);
    for (int b = 0; b < 4; b++)
      printf("[sim] bacak %d eklem hedefleri (derece): %.1f %.1f %.1f\n", b,
             g_motor[b][0]->getTargetPosition() * 180 / M_PI, g_motor[b][1]->getTargetPosition() * 180 / M_PI,
             g_motor[b][2]->getTargetPosition() * 180 / M_PI);
    fflush(stdout);
    g_robot->simulationQuit(0);
    g_robot->step(g_dt);
    exit(0);
  }
}

void delay(unsigned long ms) {
  double hedef = g_robot->getTime() + ms / 1000.0;
  do { adim(); } while (g_robot->getTime() + 1e-9 < hedef);
}
void delayMicroseconds(unsigned int) {}
unsigned long millis() { return (unsigned long)(g_robot->getTime() * 1000.0); }
unsigned long micros() { return (unsigned long)(g_robot->getTime() * 1e6); }

// ------------------------------------------------------------------ Serial
void SimSerial::out(const char *s) {
  fputs(s, stdout);            // Webots konsolu
  fflush(stdout);
  konsol_yaz(s);               // Seri Monitor penceresi
}
int SimSerial::available() { return (int)g_giris.size(); }
int SimSerial::read() {
  if (g_giris.empty()) return -1;
  char c = g_giris.front(); g_giris.pop_front(); return (unsigned char)c;
}
int SimSerial::peek() { return g_giris.empty() ? -1 : (unsigned char)g_giris.front(); }
String SimSerial::readStringUntil(char term) {
  // Arduino gibi: ayirac gelene kadar ya da 1 sn zaman asimina kadar bekler
  std::string s;
  double son = g_robot->getTime() + 1.0;
  while (true) {
    while (!g_giris.empty()) {
      char c = g_giris.front(); g_giris.pop_front();
      if (c == term) return String(s);
      s += c;
      son = g_robot->getTime() + 1.0;
    }
    if (g_robot->getTime() >= son) return String(s);
    adim();
  }
}
size_t SimSerial::printf(const char *fmt, ...) {
  char b[512];
  va_list a;
  va_start(a, fmt);
  int n = vsnprintf(b, sizeof b, fmt, a);
  va_end(a);
  out(b);
  return n > 0 ? (size_t)n : 0;
}

// ------------------------------------------------------------------ PCA9685 -> servolar
// darbe (us) -> servo mil acisi -> donanim modeli (ofset, yon) -> mantiksal eklem acisi
void simKanalaMikrosaniyeYaz(uint8_t kanal, double us) {
  using namespace donanim;
  for (int b = 0; b < 4; b++)
    for (int e = 0; e < 3; e++) {
      if (KANAL[b][e] != kanal) continue;
      double servo = (us - SERVO_MIN_US) * 180.0 / (SERVO_MAX_US - SERVO_MIN_US);
      servo = servo < 0 ? 0 : (servo > 180 ? 180 : servo);
      double mantiksal = 90.0 + YON[b][e] * (servo - OFSET[b][e] - 90.0);
      double sapma = (mantiksal - 90.0) * M_PI / 180.0;
      bool sol = (b == 1 || b == 3);        // simulasyonun +y tarafi (On Sag, Arka Sag)
      // simulasyon eklem yonleri (spider_gui ile ayni)
      double rad = (e == 0) ? (sol ? -sapma : sapma) : -sapma;
      g_motor[b][e]->setPosition(rad);
    }
}

// ------------------------------------------------------------------ main
int main() {
  g_robot = new webots::Supervisor();
  g_dt = (int)g_robot->getBasicTimeStep();
  const char *ad[3] = {"coxa", "femur", "tibia"};
  for (int b = 0; b < 4; b++)
    for (int e = 0; e < 3; e++) {
      g_motor[b][e] = g_robot->getMotor(std::string(ad[e]) + "_" + std::to_string(b));
      g_motor[b][e]->setPosition(0);        // guc verilmeden once servolar notrde varsayilir
    }

  if (const char *k = getenv("SPIDER_KOMUTLAR")) {          // ornek: "standby;servo 0 1 120"
    std::string s = k, p;
    for (char c : s) { if (c == ';') { if (!p.empty()) g_otomatik.push_back(p); p.clear(); } else p += c; }
    if (!p.empty()) g_otomatik.push_back(p);
  } else {
    konsol_ac("Spideresp Seri Monitor (komut yaz + Enter)");
  }
  if (const char *s = getenv("SPIDER_SURE")) g_bitis = atof(s);

  setup();
  while (true) {
    loop();
    adim();
  }
  return 0;
}
