// Spideresp simulasyon katmani: ESP32 BLE kutuphanesinin BOS karsiligi.
// Simulasyonda bluetooth yok; bu siniflar sadece src/main.cpp'nin derlenmesi icin var.
// Hicbir sey yapmazlar (baglanti hic gelmez, onWrite hic cagrilmaz).
#pragma once
#include "Arduino.h"
#include <cstdint>

class BLEServer;
class BLECharacteristic;

class BLEUUID {
public:
  BLEUUID() {}
  BLEUUID(const char *) {}
  BLEUUID(uint16_t) {}
};

class BLECharacteristicCallbacks {
public:
  virtual ~BLECharacteristicCallbacks() {}
  virtual void onRead(BLECharacteristic *) {}
  virtual void onWrite(BLECharacteristic *) {}
  virtual void onNotify(BLECharacteristic *) {}
};

class BLEServerCallbacks {
public:
  virtual ~BLEServerCallbacks() {}
  virtual void onConnect(BLEServer *) {}
  virtual void onDisconnect(BLEServer *) {}
};

class BLEDescriptor {
public:
  virtual ~BLEDescriptor() {}
};
class BLE2902 : public BLEDescriptor {
public:
  void setNotifications(bool) {}
};

class BLECharacteristic {
public:
  static const uint32_t PROPERTY_READ = 1 << 0, PROPERTY_WRITE = 1 << 1, PROPERTY_NOTIFY = 1 << 2,
                        PROPERTY_BROADCAST = 1 << 3, PROPERTY_INDICATE = 1 << 4, PROPERTY_WRITE_NR = 1 << 5;
  void setCallbacks(BLECharacteristicCallbacks *) {}
  void addDescriptor(BLEDescriptor *) {}
  String getValue() const { return String(deger_.c_str()); }
  void setValue(const char *s) { deger_ = s ? s : ""; }
  void setValue(const String &s) { deger_ = s.c_str(); }
  void setValue(const std::string &s) { deger_ = s; }
  void setValue(uint8_t *d, size_t n) { deger_.assign((const char *)d, n); }
  void setValue(int v) { deger_ = std::to_string(v); }
  void notify(bool = true) {}
  void indicate() {}
private:
  std::string deger_;
};

class BLEService {
public:
  BLECharacteristic *createCharacteristic(const char *, uint32_t) { return new BLECharacteristic(); }
  BLECharacteristic *createCharacteristic(BLEUUID, uint32_t) { return new BLECharacteristic(); }
  void start() {}
  void stop() {}
};

class BLEAdvertising {
public:
  void addServiceUUID(const char *) {}
  void addServiceUUID(BLEUUID) {}
  void setScanResponse(bool) {}
  void setMinPreferred(uint16_t) {}
  void setMaxPreferred(uint16_t) {}
  void start() {}
  void stop() {}
};

class BLEServer {
public:
  BLEService *createService(const char *) { return new BLEService(); }
  BLEService *createService(BLEUUID) { return new BLEService(); }
  void setCallbacks(BLEServerCallbacks *) {}
  BLEAdvertising *getAdvertising();
  void startAdvertising();
  uint32_t getConnectedCount() { return 0; }
};

class BLEDevice {
public:
  static void init(const char *) { printf("[sim] BLE yok: BLEDevice::init cagrildi, simde bluetooth calismaz\n"); }
  static void init(const String &s) { init(s.c_str()); }
  static BLEServer *createServer() { return new BLEServer(); }
  static BLEAdvertising *getAdvertising() { static BLEAdvertising a; return &a; }
  static void startAdvertising() {}
  static void stopAdvertising() {}
  static void deinit(bool = false) {}
};

inline BLEAdvertising *BLEServer::getAdvertising() { return BLEDevice::getAdvertising(); }
inline void BLEServer::startAdvertising() {}
