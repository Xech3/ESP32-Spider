// Spideresp simulasyon katmani: I2C. Simulasyonda tek cihaz var: PCA9685 (0x40, all-call 0x70).
#pragma once
#include "Arduino.h"

class TwoWire {
 public:
  bool begin() { return true; }
  bool begin(int sda, int scl, uint32_t freq = 100000) { (void)sda; (void)scl; (void)freq; return true; }
  void setClock(uint32_t) {}
  void beginTransmission(uint8_t adres) { adres_ = adres; }
  size_t write(uint8_t) { return 1; }
  uint8_t endTransmission(bool stop = true) {
    (void)stop;
    return (adres_ == 0x40 || adres_ == 0x70) ? 0 : 2;   // 0 = cihaz cevap verdi, 2 = NACK
  }
  uint8_t requestFrom(uint8_t, uint8_t) { return 0; }
  int available() { return 0; }
  int read() { return -1; }

 private:
  uint8_t adres_ = 0;
};

extern TwoWire Wire;
