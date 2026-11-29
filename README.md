# Spideresp

ESP32-C3 ve PCA9685 ile sürülen, 12 adet SG90 servolu dört bacaklı örümcek robot.

<!-- TODO: robotun fotografi veya yururken kisa bir GIF -->

## Özellikler

- 3B ters kinematik (bacak başına coxa / femur / tibia)
- Creep yürüyüş: ileri, geri, iki yana
- Yerinde dönme
- BLE kumanda (Nordic UART servisi) ve tarayıcıdan çalışan web kumanda sayfası
- Webots simülasyonu

<!-- TODO: her ozelligi kisaca anlat -->

## Donanım

| Parça | Adet |
|---|---|
| ESP32-C3 (0.42" OLED'li) | 1 |
| PCA9685 servo sürücü | 1 |
| SG90 servo | 12 |
| <!-- TODO: pil, buck donusturucu, govde --> | |

<!-- TODO: baglanti semasi, kanal tablosu, besleme -->

## Derleme ve yükleme

[PlatformIO](https://platformio.org/) ile:

```
pio run -t upload
```

## Kullanım

<!-- TODO: seri komutlar listesi -->

### Web kumanda

`docs/index.html` sayfası Web Bluetooth ile robota bağlanır (Android Chrome veya masaüstü Chrome/Edge).

<!-- TODO: GitHub Pages adresi -->

## Simülasyon

`sim/webots/` klasöründe Webots simülasyonu bulunur. `src/main.cpp` hiç değiştirilmeden simülasyonda çalışır.
Simülasyon altyapısı Claude (Anthropic) yardımıyla hazırlanmıştır.

<!-- TODO: nasil calistirilir -->

## Lisans

MIT, ayrıntılar için [LICENSE](LICENSE) dosyasına bakın.
