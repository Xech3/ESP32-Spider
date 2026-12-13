> [!WARNING]
> Bu proje Kırklareli Üniversitesi Mekatronik Mühendisliği öğrencisi Ahmed Kaan Uyan tarafından bizzat yapılmış proje sayfasıdır. Projedeki örümcekle ilgili tüm kod, gövdenin 3d baskıları ve 3d tasarımları kendisi tarafından yapılmış olup yalnızca webots simulasyonunu hazırlamada Claude yardımı alınmıştır.

# ESP32 Spider

ESP32-C3 tabanlı, kendi ters kinematiği ve creep yürüyüşü olan, telefondan gamepad ile kontrol edilen 12 servolu dört bacaklı örümcek robot.

![ESP32 Spider yürürken](media/yuruyus.gif)

![Webots Simulasyonu](media/webotssim.gif)

![3d Tasarım Ekran Görüntüsü](media/3dtasarim.png)

**Web kumanda:** https://xech3.github.io/ESP32-Spider/

---
Eklem açıları gerçek örümcek biyolojik eklemlerinden ilham alındı. Gövdeye bağlı olan eklem Coxa, ayak ile gövdeyi birleştiren Femur, ayağı femura birleştiren eklem de tibia olarak adlandırıldı.

## Özellikler

- **3B ters kinematik:** her bacak için coxa / femur / tibia eklem açıları ayak konumundan hesaplanır
- **Creep yürüyüş:** her an üç ayak yerde; ileri, geri ve iki yana
- **Yerinde dönme:** tur başına 15° (25°'ye kadar denendi)
- **Sürekli kontrol:** bir durum makinesi ile yürürken yön değiştirme ve turun ortasında güvenli durma
- **BLE kumanda:** Nordic UART servisi üzerinden metin komutları
- **Web kumanda sayfası:** Web Bluetooth + Gamepad API (Logitech F710 ile test edildi)
- **Webots simülasyonu:** `src/main.cpp` üzerindeki kod derlenerek anında simulasyon testi sağlanır

## Nasıl çalışıyor
İlk olarak servoların kalibrasyonları sağlandı. Her servonun kendine özgü dönüş yönü ve açıları bulunduktan sonra bunlar kod bloğunda kaydedilerek her servonun doğru yere gittiğinden emin olundu. PCA9685 modülü ile I2C aracılığıyla servolar başarıyla doğru yönlerde sürüldüğünden emin olunduktan sonra ilk olarak kalkma ve oturma fonksiyonları yazıldı. Oturma ve kalkma fonksiyonlarında yürüme aşamasında geçildiğinde bacağın uzanabileceği maksimum uzaklık gözetilerek en optimal yükseklik seçildi. Ardından 2 farklı yürüme metodu denendi. İlk denenen yöntem trot yürüyüşü denilen yürüyüş yöntemiydi. Bu yöntemde çapraz bacaklar aynı anda öne doğru giderken diğer iki bacak yerde kalıyordu. Bazı interpolasyon denemeleriyle hareket yumuşatılmaya çalışılsa da bu yöntemde örümceğin ayaklarının yere temas noktalarının çok küçük olması sebebiyle büyük sarsılmalar ve denge kayıpları yaşandı. Bu nedenle creepwalk adı verilen diğer yürüme yöntemine geçildi. Bu yöntemde önce örümceğe göre arka sağ bacaktan başlanarak aynı taraftaki ön ayak, ardından diğer taraftaki arka ve ön bacaklar sırayla öne atılması denendi. Bunun yapılabilmesi için de her ayağın konumunun bilinmesi gerekiyordu bu da ters kinematik hesaplamalarıyla bulundu. Creepwalk yönteminde adım atılıyorken yerde üç ayak temas etmekteydi ancak yine denge kayıpları olduğu tespit edildi. Bu sebeple ağırlık merkezini atılan ayağın tam zıt tarafına kaydıran bir gövde kaydırma fonksiyonu yazıldı. Bu fonksiyonda atılan ayakların sırası önceden bilindiğinden o ayağın gövdeye göre ters köşesine doğru diğer bacaklarla gövde itildi ve bu şekilde denge sağlanmaya çalışıldı. AdimAt, govdekaydir ve bacakadim fonksiyonları tam bir creepwalk yapılmadan önceki test fonksiyonlarıydı ve sonradan creepwalk fonksiyonunun içerisinde kullanıldı. Yürüme tamamlandıktan sonra yan yürüme kısmına geçildi. Yan yürüme için de yine creepwalk fonksiyonu kullanıldı ancak farklı bacak sıraları verildi bu şekilde yana doğru bir yürüme sağlanmış oldu. Ardından kendi etrafında dönme kısmına gelindi ve burada gövdeyi de döndürmek gerektiğinden öncelikle govdeDondur fonksiyonu yazıldı ve buna interpolasyon eklenerek govdeDondurYumusak haline getirildi. Bu adımdan sonra ayakların pozisyonlarını gövdenin merkezine göre konumları bilinmesi gerektiğinden bacakDonmeAdimi fonksiyonu yazıldı. Ardından yürüme esnasında hareketin durdurulmasını sağlamak amacıyla dönme fonksiyonu ve creepwalk fonksiyonu üç parçaya bölündü. Sonraki adım da html ve javascript kullanarak basit bir web sayfası yazılıp bluetooth ile kontrol denemeleri yapıldı. Bu aşamadan sonra da Nordic UART servisi üzerinden oyun kontrolcüsü ile bluetooth komutları gönderilmesi sağlandı. En son olarak da kontrolcüden gönderilen komutların gecikmesi azaltılmak için özel bir durma algoritması yazılarak "dur" komutu geldiğinde tur bitmesi beklenmeden ayaklar bulundukları yerden nötr konuma adımlanması sağlandı. Bu sayede daha tepkisel bir kontrol oluşmuş oldu.




### Ters kinematik

Bacak üstten ve yandan iki ayrı düzlemde çözülür.

**Üstten (coxa):** Ayağın coxa eksenine göre konumu `(ileri, dışarı)` ise:

$$\varphi = \mathrm{atan2}(\text{ileri},\ \text{dışarı}), \qquad h = \sqrt{\text{ileri}^2 + \text{dışarı}^2}$$

**Yandan (femur + tibia):** Coxa uzunluğu çıkarıldıktan sonra kalan yatay mesafe `r = h − 27.9 mm` ve yükseklik `z` ile iki bağlantılı kol (L1 = 50 mm, L2 = 81 mm) kosinüs teoremiyle çözülür:

$$\cos\theta_{tibia} = \frac{r^2 + z^2 - L_1^2 - L_2^2}{2 L_1 L_2}$$

### Neden trot değil de creep?

İlk denemede çapraz bacak çiftlerinin birlikte adım attığı **trot** yürüyüşünü yazdım. Bu boyutta ve hızda bir robot dar alana sahip ayak tasarımı sebebiyle her adımda iki ayak üstünde kalıyor ve **±10°** devriliyordu.

**Creep** yürüyüşte aynı anda sadece bir bacak kalkıyor, diğer üçü bir destek üçgeni oluşturuyor. Bacak kalkmadan önce gövde o bacaktan 10 mm uzağa kaydırılır, böylece ağırlık merkezi üçgenin içinde kalır.
Webots simulasyonu sayesinde gövde kaydırılmadan önce ve sonraki gövde maks eğim değerleri hesaplandı:

| | Maks eğim |
|---|---|
| Gövde kaydırmadan | 8.9° |
| Gövde kaydırarak | **0.2°** |

Bacakların sırası da yöne göre değişir: harekete göre en arkada kalan bacak önce adım atar. Yanlış sırada eğim 7–9°'ye çıkıyordu.

### Yerinde dönme

Dönerken her ayağın konumu üç adımda hesaplanır:

1. Coxa'ya göre koordinattan **gövde merkezine göre** koordinata geç
2. Noktayı merkez etrafında `α` kadar döndür (`R` sabit, `θ' = θ + α`)
3. Tekrar coxa'ya göre koordinata dön

Ayak havadayken gövde kaydırılmış olduğu için hedef, kaydırmadan **önce** hesaplanır. Aksi hâlde ayaklar her turda biraz kayıyor, 3 turda coxa'lar 90° yerine 84°/96°'de kalıyordu.

### Durum makinesi ve güvenli durma

Komutlar sadece **istenen** hareketi değiştirir; robot, şu an yaptığı hareketi (**çalışan**) güvenli bir anda değiştirir.

```mermaid
stateDiagram-v2
    [*] --> DUR
    DUR --> YURUYOR: git <yön> → BAŞLAT
    YURUYOR --> YURUYOR: bir bacak adımı, komut var mı?
    YURUYOR --> DUR: dur → ayakları adım adım nötre getir
    YURUYOR --> YURUYOR: yön değişti → önce BİTİR, sonra BAŞLAT
```

Robot her bacak adımından sonra komutları kontrol eder. Turun ortasında durulduğunda her ayak nötr konumuna tek tek adımlanır; bunu yaparken **ters yönün bacak sırası** kullanılır. 30 farklı durma senaryosunda maks eğim ≤ 0.5°.

| | Önce | Sonra |
|---|---|---|
| `dur` komutundan tam duruşa | ~9 s | ~3.6 s |

Güvenlik: BLE bağlantısı koparsa ya da gamepad çıkarılırsa robot kendiliğinden durur. Yürürken gelen `kalk` / `otur` gibi komutlar reddedilir.

## Donanım

| Parça | Adet |
|---|---|
| ESP32-C3 (0.42" OLED'li) | 1 |
| PCA9685 16 kanal servo sürücü | 1 |
| SG90 servo | 12 |
| Voltaj düşürücü XL4005 | 1 |
| 18650 Lityum Ion Pil | 2 |


**Bağlantılar**
- I2C: SDA = GPIO 5, SCL = GPIO 6
- Güç: 2 adet 18650 pil seri olarak birbirine bağlandı ve XL4005 regülatöre girildi. Regülatörün 5v sabit çıkışı PCA9685 modülünün girişine verildi. Esp32-c3, regülatör ve PCA9685 ortak GND hatlarını paylaşıyor. 

> [!WARNING]
> ESP32'yi aynı anda hem USB'den hem pilden besleme. Kartta koruma diyotu olmayabilir. Pil bağlıyken USB ile çalışacaksan ESP'nin 5V kablosunu sök, GND'yi bırak.

**Servo kanalları (PCA9685)**

| Bacak | Coxa | Femur | Tibia |
|---|---|---|---|
| 0 Ön Sol | 6 | 5 | 4 |
| 1 Ön Sağ | 9 | 8 | 7 |
| 2 Arka Sol | 12 | 11 | 10 |
| 3 Arka Sağ | 15 | 14 | 13 |

Sol / sağ, robota **önden bakan** kişiye göredir.

## Kurulum

[PlatformIO](https://platformio.org/) ile derle ve yükle:

```
pio run -t upload
```

## Kullanım

### Web kumanda (gamepad)

1. Android Chrome ya da masaüstü Chrome/Edge ile [kumanda sayfasını](https://xech3.github.io/ESP32-Spider/) aç (iOS Safari Web Bluetooth desteklemiyor)
2. **Bağlan** → listeden robotu seç
3. Gamepad'i bağla (F710: arkadaki anahtar **X** konumunda olmalı) ve bir tuşa bas

| Gamepad | Komut |
|---|---|
| Sol çubuk | ileri / geri / yana yürü (bırakınca durur) |
| LB / RB | yerinde dön |
| LT | kalk |
| RT | otur |

### Seri / BLE komutları

<details>
<summary>Tüm komutlar</summary>

| Komut | Açıklama |
|---|---|
| `kalk` / `otur` | Ayağa kalk / otur |
| `yukseklik <z>` | Gövde yüksekliği (-60 … -115 mm) |
| `git ileri` / `git geri` / `git sol` / `git sag` | Sürekli yürü |
| `don sol` / `don sag` | Sürekli dön |
| `dur` | Dur, ayakları nötre getir |
| `ileri <n>` / `geri <n>` | n tur yürü (1–5) |
| `sol_yana <n>` / `sag_yana <n>` | n tur yana yürü |
| `don_sol <n> <açı>` / `don_sag <n> <açı>` | n tur dön |
| `3b_ayak <bacak> <ileri> <dışarı> <z>` | Tek ayağı 3B konuma götür |
| `bacak <bacak> <coxa> <femur> <tibia>` | Eklem açılarını doğrudan yaz |
| `bacaklar` | Tüm eklem açılarını göster |
| `standby` | Bütün servolar 90° |
| `yardim` | Komut listesi |

</details>

## Simülasyon

`sim/webots/` klasöründe [Webots](https://cyberbotics.com/) simülasyonu var. Arduino fonksiyonlarının bilgisayar karşılıkları sayesinde `src/main.cpp` hiç değiştirilmeden simülasyonda çalışır; yürüyüş, eğim ve mesafe ölçümleri burada yapıldı.

```
sim\webots\derle.bat
```
Sonra Webots'ta `sim/webots/worlds/spider_esp32.wbt` dünyasını aç.

Simülasyon altyapısı Claude (Anthropic) yardımıyla hazırlanmıştır. Robot kodu (`src/main.cpp`) ve web kumanda sayfası bana aittir.

## Neler öğrendim

- Ters-3B kinematik hesaplamaları
- Simulasyon ile birlikte açıları gerçekten ölçerek deneme-yanılma yerine hatasız hesaplamalarla ilerlemek
- Ağırlık merkezini kaydırarak yürümeyi kusursuzlaştırmak
- Coxa ve gövde merkezi arasındaki gibi kinematik açı dönüşümleri
- BLE geri çağrısı ile loop arasında bayrakla haberleşme
- Robotun tüm hareketlerinin farkında olarak bir durum makinesi kodlanması ve bu sayede kontrol esnasında daha düşük gecikme elde edilmesi.
- İlk kez html ve jss kodlanması

## Sonraki adımlar

- [ ] Yürürken dönme (yürüyüş + dönmeyi aynı adımda birleştirmek)
- [ ] Daha hızlı yürüyüş
- [ ] BLE bağlantısına basit bir güvenlik önlemi
- [ ] Emote'lar
- [ ] Attack modu
- [ ] Denge kaydırma modu
- [ ] Esp32 CYD ekran

## Lisans

MIT, ayrıntılar için [LICENSE](LICENSE) dosyasına bakın.
