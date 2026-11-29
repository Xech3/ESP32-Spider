// Spideresp simulasyon katmani: ESP32 Arduino fonksiyonlarinin Webots karsiliklari.
// src/main.cpp hic degistirilmeden bu basliklarla bilgisayarda derlenir.
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <cmath>
#include <string>

typedef uint8_t byte;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define DEC 10
#define HEX 16
#define BIN 2

#include <algorithm>
using std::min;
using std::max;

#ifndef PI
#define PI 3.1415926535897932384626433832795
#endif
#define HALF_PI 1.5707963267948966192313216916398
#define TWO_PI 6.283185307179586476925286766559
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105
#define radians(deg) ((deg) * DEG_TO_RAD)
#define degrees(rad) ((rad) * RAD_TO_DEG)
#define sq(x) ((x) * (x))

#ifndef constrain
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
#endif

inline long map(long x, long in_min, long in_max, long out_min, long out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// Zaman: simulasyon saatine bagli (spider_esp32.cpp icinde tanimli)
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);
unsigned long millis();
unsigned long micros();

// GPIO: simulasyonda etkisi yok (ornegin power-hold pini)
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return LOW; }

// ---------------------------------------------------------------- String
class String {
 public:
  String() {}
  String(const char *s) : s_(s ? s : "") {}
  String(const std::string &s) : s_(s) {}
  String(char c) : s_(1, c) {}
  String(int v) : s_(std::to_string(v)) {}
  String(unsigned int v) : s_(std::to_string(v)) {}
  String(long v) : s_(std::to_string(v)) {}
  String(unsigned long v) : s_(std::to_string(v)) {}
  String(float v, int d = 2) { fmt(v, d); }
  String(double v, int d = 2) { fmt(v, d); }

  const char *c_str() const { return s_.c_str(); }
  unsigned int length() const { return (unsigned int)s_.size(); }
  char charAt(unsigned int i) const { return i < s_.size() ? s_[i] : 0; }
  char operator[](unsigned int i) const { return charAt(i); }
  char &operator[](unsigned int i) { return s_[i]; }

  void trim() {
    size_t a = 0, b = s_.size();
    while (a < b && isspace((unsigned char)s_[a])) a++;
    while (b > a && isspace((unsigned char)s_[b - 1])) b--;
    s_ = s_.substr(a, b - a);
  }
  void toLowerCase() { for (auto &c : s_) c = (char)tolower((unsigned char)c); }
  void toUpperCase() { for (auto &c : s_) c = (char)toupper((unsigned char)c); }
  bool startsWith(const String &p) const { return s_.compare(0, p.s_.size(), p.s_) == 0; }
  bool endsWith(const String &p) const {
    return s_.size() >= p.s_.size() && s_.compare(s_.size() - p.s_.size(), p.s_.size(), p.s_) == 0;
  }
  int indexOf(char c, unsigned int from = 0) const {
    size_t i = s_.find(c, from); return i == std::string::npos ? -1 : (int)i;
  }
  int indexOf(const String &t, unsigned int from = 0) const {
    size_t i = s_.find(t.s_, from); return i == std::string::npos ? -1 : (int)i;
  }
  String substring(unsigned int a) const { return a < s_.size() ? String(s_.substr(a)) : String(); }
  String substring(unsigned int a, unsigned int b) const {
    if (a > b) std::swap(a, b);
    if (a >= s_.size()) return String();
    return String(s_.substr(a, b - a));
  }
  long toInt() const { return atol(s_.c_str()); }
  float toFloat() const { return (float)atof(s_.c_str()); }
  bool equals(const String &o) const { return s_ == o.s_; }
  bool equalsIgnoreCase(const String &o) const {
    if (s_.size() != o.s_.size()) return false;
    for (size_t i = 0; i < s_.size(); i++)
      if (tolower((unsigned char)s_[i]) != tolower((unsigned char)o.s_[i])) return false;
    return true;
  }
  void replace(const String &a, const String &b) {
    if (a.s_.empty()) return;
    size_t p = 0;
    while ((p = s_.find(a.s_, p)) != std::string::npos) { s_.replace(p, a.s_.size(), b.s_); p += b.s_.size(); }
  }

  bool operator==(const String &o) const { return s_ == o.s_; }
  bool operator==(const char *o) const { return s_ == (o ? o : ""); }
  bool operator!=(const String &o) const { return s_ != o.s_; }
  bool operator!=(const char *o) const { return !(*this == o); }
  String &operator+=(const String &o) { s_ += o.s_; return *this; }
  String &operator+=(const char *o) { s_ += o; return *this; }
  String &operator+=(char c) { s_ += c; return *this; }
  String &operator+=(int v) { s_ += std::to_string(v); return *this; }
  friend String operator+(const String &a, const String &b) { return String(a.s_ + b.s_); }
  friend String operator+(const String &a, const char *b) { return String(a.s_ + b); }
  friend String operator+(const char *a, const String &b) { return String(std::string(a) + b.s_); }
  friend String operator+(const String &a, int b) { return String(a.s_ + std::to_string(b)); }

  const std::string &std() const { return s_; }

 private:
  void fmt(double v, int d) { char b[64]; snprintf(b, sizeof b, "%.*f", d, v); s_ = b; }
  std::string s_;
};

// ---------------------------------------------------------------- Serial
class SimSerial {
 public:
  void begin(unsigned long) {}
  void end() {}
  operator bool() const { return true; }
  int available();
  int read();
  int peek();
  String readStringUntil(char term);
  String readString() { return readStringUntil('\n'); }
  void flush() {}
  void setTimeout(unsigned long) {}

  size_t print(const char *s) { out(s); return strlen(s); }
  size_t print(const String &s) { out(s.c_str()); return s.length(); }
  size_t print(char c) { char b[2] = {c, 0}; out(b); return 1; }
  size_t print(unsigned char v, int base = DEC) { return num((unsigned long)v, base); }
  size_t print(int v, int base = DEC) { return snum((long)v, base); }
  size_t print(unsigned int v, int base = DEC) { return num((unsigned long)v, base); }
  size_t print(long v, int base = DEC) { return snum(v, base); }
  size_t print(unsigned long v, int base = DEC) { return num(v, base); }
  size_t print(double v, int d = 2) { char b[64]; snprintf(b, sizeof b, "%.*f", d, v); out(b); return strlen(b); }

  template <typename T> size_t println(T v) { size_t n = print(v); out("\n"); return n + 1; }
  template <typename T> size_t println(T v, int f) { size_t n = print(v, f); out("\n"); return n + 1; }
  size_t println() { out("\n"); return 1; }
  size_t printf(const char *fmt, ...);
  size_t write(uint8_t c) { return print((char)c); }

 private:
  size_t num(unsigned long v, int base) {
    char b[70];
    if (base == HEX) snprintf(b, sizeof b, "%lX", v);
    else if (base == BIN) { int i = 0; char t[65]; do { t[i++] = char('0' + (v & 1)); v >>= 1; } while (v); int j = 0; while (i) b[j++] = t[--i]; b[j] = 0; }
    else snprintf(b, sizeof b, "%lu", v);
    out(b); return strlen(b);
  }
  size_t snum(long v, int base) {
    if (base != DEC) return num((unsigned long)v, base);
    char b[32]; snprintf(b, sizeof b, "%ld", v); out(b); return strlen(b);
  }
  void out(const char *s);
};

extern SimSerial Serial;
