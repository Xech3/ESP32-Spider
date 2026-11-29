// Spideresp simulasyon katmani: PCA9685. Kanallara giden darbe genisligi simulasyondaki
// servolara aktarilir (donanim.h icindeki kablolama/ofset/yon modeli uzerinden).
#pragma once
#include "Arduino.h"
#include "Wire.h"

void simKanalaMikrosaniyeYaz(uint8_t kanal, double mikrosaniye);   // spider_esp32.cpp

class Adafruit_PWMServoDriver {
 public:
  Adafruit_PWMServoDriver() {}
  Adafruit_PWMServoDriver(const uint8_t addr) : addr_(addr) {}
  Adafruit_PWMServoDriver(const uint8_t addr, TwoWire &) : addr_(addr) {}

  bool begin(uint8_t prescale = 0) { (void)prescale; return addr_ == 0x40; }
  void reset() {}
  void sleep() {}
  void wakeup() {}
  void setOscillatorFrequency(uint32_t f) { osc_ = f; }
  uint32_t getOscillatorFrequency() { return osc_; }
  void setPWMFreq(float f) { freq_ = f > 0 ? f : 50; }
  void setOutputMode(bool) {}

  uint8_t setPWM(uint8_t num, uint16_t on, uint16_t off) {
    if (num > 15) return 1;
    on_[num] = on & 4095; off_[num] = off & 4095;
    if (off == 0 && on == 0) return 0;                         // sinyal kesildi: servo serbest
    double periyot_us = 1e6 / freq_;
    int genislik = (int)off_[num] - (int)on_[num];
    if (genislik < 0) genislik += 4096;
    simKanalaMikrosaniyeYaz(num, genislik * periyot_us / 4096.0);
    return 0;
  }
  void setPin(uint8_t num, uint16_t val, bool invert = false) {
    val = val > 4095 ? 4095 : val;
    if (invert) val = 4095 - val;
    setPWM(num, 0, val);
  }
  uint16_t getPWM(uint8_t num, bool off = false) { return num > 15 ? 0 : (off ? off_[num] : on_[num]); }
  void writeMicroseconds(uint8_t num, uint16_t us) {
    if (num > 15) return;
    double periyot_us = 1e6 / freq_;
    on_[num] = 0; off_[num] = (uint16_t)(us * 4096.0 / periyot_us);
    simKanalaMikrosaniyeYaz(num, us);
  }

 private:
  uint8_t addr_ = 0x40;
  uint32_t osc_ = 25000000;
  float freq_ = 50;
  uint16_t on_[16] = {0};
  uint16_t off_[16] = {0};
};
