#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include <U8g2lib.h>

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>


#define SERVIS_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define RX_UUID     "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define TX_UUID "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

String bleKomut = "";
volatile bool bleYeniKomut = false;

BLECharacteristic *tx = nullptr;
volatile bool bleBagli = false;

int sonAcilar[16];
const int servominus = 500; 
const int servomaxus = 2400;   

const int test_alt = 70;
const int test_ust = 110;


const float L1 = 50.0;   // femur: femur ekseni -> tibia ekseni (mm)
const float L2 = 81.0;   // tibia: tibia ekseni -> ayak ucu (mm)

const float NOTR_R = 50.0; // ayagin mesafesi (mm)
const float STANDBY_Z = -81.0;
const float AYAKTA_Z = -90.0;
float mevcutZ = STANDBY_Z;

const float STANDBY_COXA = 90.0;
float mevcutCoxa = STANDBY_COXA;

const float ADIM_YUKSEKLIK = 30.0; // ayak ne kadar kalkacak
const int ADIM_ACI = 20; // adim sirasında coxa acisi

const float COXA_L = 27.9; 
const float NOTR_ILERI = (COXA_L + NOTR_R) * cos(45* DEG_TO_RAD);
const float NOTR_DISARI = (COXA_L + NOTR_R) * cos(45* DEG_TO_RAD);

float ayakDisari[4];    // Her ayagin su anki disari degeri
float ayakIleri[4];     // Her ayagin su anki ileri degeri
float ayakZ[4];         // Her ayagin su anki z degeri
const int taraf[4] = {+1, -1, +1, -1};   // Sol bacaklar +1, Sag bacaklar -1
const int on[4] = {+1, +1, -1, -1};   // on bacaklar +1, arka bacaklar -1


const float KAYMA = 10.0;       // govde kaydirma (mm)
const float ADIM_BOYU = 40.0;   // ayagin öne gidecegi mesafe (mm)

const int YUMUSAKLIK = 7; // her hareket kac parcaya bolunsun


const int siraIleri[4] = {3, 1, 2, 0};      // creepwalk yon siralari
const int siraGeri[4]  = {1, 3, 0, 2};
const int siraSol[4]   = {1, 0, 3, 2};
const int siraSag[4]   = {0, 1, 2, 3};

const int siradonme[4] = {0,3,2,1}; //donmeyuru yon siralari

const float DONME_ACI = 15.0;

const int DUR = 0, ILERI = 1, GERI = 2, SOL = 3, SAG = 4, DON_SOL = 5, DON_SAG = 6;

int istenen = DUR;   // kullanıcının istediği (komutlar bunu değiştirir)
int calisan = DUR;   // robotun şu an yaptığı

void komutKontrol(); 

//ekran
U8G2_SSD1306_72X40_ER_F_HW_I2C ekran(U8G2_R0, U8X8_PIN_NONE, 6, 5);


const uint8_t kanallar[4][3] = {
//Coxa Femur Tibia    
  {6,   5,   4}, // bacak 0: on sol
  {9,   8,   7}, // bacak 1: on sag
  {12,   11,   10}, // bacak 2: arka sol
  {15,   14,  13} // bacak 3:  arka sag
};


const int ofsetler[4][3] = {
//   coxa femur tibia
    {+20,    0,    0},   // bacak 0: on sol
    {0,    +5,    0},   // bacak 1: on sag
    {0,    0,    0},   // bacak 2: arka sol
    {+10,    0,    0}    // bacak 3: arka sag

};


const int yonler[4][3] = {
//   coxa femur tibia
    { +1,  -1,  +1 },   // bacak 0: on sol
    { -1,  +1,  -1 },   // bacak 1: on sag
    { +1,  +1,  -1 },   // bacak 2: arka sol
    { -1,  -1,  +1 }    // bacak 3: arka sag
};


const char* bacakAdlari[4] = {"On Sol", "On Sag", "Arka Sol", "Arka Sag"};

const char* eklemAdlari[3] = {"Coxa", "Femur", "Tibia"};

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire);

void ekranaYaz(String metin){
    ekran.clearBuffer();
    ekran.setFont(u8g2_font_6x10_tf);
    ekran.drawStr(0, 10, "Komut:");
    ekran.drawStr(0, 28, metin.c_str());
    ekran.sendBuffer();

}




int aciyiMikrosaniyeye(int aci)
{
  aci = constrain(aci, 0, 180);  
  int mikrosaniye = map(aci, 0, 180, servominus, servomaxus);
  return mikrosaniye;
}

void servoyaAciYaz(int kanal, int aci){
  aci = constrain(aci, 0, 180);  
  int mikrosaniye = aciyiMikrosaniyeye(aci);
  pwm.writeMicroseconds(kanal, mikrosaniye);
  sonAcilar[kanal] = aci;
}

void eklemeAciYaz(int bacak, int eklem, int aci){

    int kanal = kanallar[bacak][eklem];
    int fizikselAci = 90 + yonler[bacak][eklem] * (aci - 90) + ofsetler[bacak][eklem];
    servoyaAciYaz(kanal, fizikselAci);


}

bool bacakKonumla(int bacak, float r, float z){
    float D2 = r*r + z*z;
    float c = (D2 - L1*L1 - L2*L2) /  (2*L1*L2);
    if (c > 1.0 || c < -1.0) {
        Serial.println("Ulasilamaz konum: c = " + String(c));
        return false;
    } 
    
    float q = -acos(c); // radyan olarak dönüyor!!

    float alfa = atan2(z , r) - atan2(L2*sin(q), L1 + L2*cos(q)); // radyan olarak dönüyor!!
    float alfaderece = alfa * RAD_TO_DEG; // radyan dereceye cevrildi
    float qderece = q * RAD_TO_DEG;
    int femur = round(90 + alfaderece);
    int tibia = round(180 + qderece);

    eklemeAciYaz(bacak, 1, femur);
    eklemeAciYaz(bacak, 2, tibia);
    
    return true;

}

bool ayakKonumla3b(int bacak, float ileri, float disari, float z){
    
    float h = sqrt(ileri*ileri + disari*disari);
    float r = h - COXA_L;
    float fi = atan2(ileri, disari); // radyan olarak donuyor
    float fiderece = fi * RAD_TO_DEG;
    const float fi_notr_on = 45;
    const float fi_notr_arka = -45;
    

    if (!bacakKonumla(bacak, r, z)){
        return false;
    
    }

    if (bacak >= 0 && bacak < 2){
        float coxa = round(90 + (fiderece - fi_notr_on));
        eklemeAciYaz(bacak, 0, coxa);
    }
    else{
        float coxa = round(90 + (fiderece - fi_notr_arka));
        eklemeAciYaz(bacak, 0, coxa);
        
    }

    ayakIleri[bacak] = ileri;
    ayakDisari[bacak] = disari;
    ayakZ[bacak] = z;

    return true;

}


void ayaklariNotrle(){
     for (int b=0; b<4; b++){
        if (b==0 || b==1){
        ayakIleri[b] = NOTR_ILERI;
        }
        else{
            ayakIleri[b] = -NOTR_ILERI;
        }
       
        ayakDisari[b] = NOTR_DISARI;
        ayakZ[b] = mevcutZ;

    }
 
}


void yukseklikAyarla(float hedefZ){
    float baslangic = mevcutZ; // su an neredeyim
    float yol = hedefZ - baslangic;
    int n = (int)abs(yol);
    for (int i=1; i<=n; i++){
        float t = float(i) / n;
        float z = baslangic + yol * t;

        for (int bacak=0; bacak<4; bacak++){
            bacakKonumla(bacak, NOTR_R, z);
        }
        delay(20);
    }
    mevcutZ = hedefZ;

    ayaklariNotrle();



}

void testservolar() {

    for (int i=0; i<4; i++){
        Serial.print(bacakAdlari[i]);
        Serial.println(" bacak hareket ediyor...");
        for (int j=0; j<3; j++){
            Serial.print("  ");
            Serial.print(eklemAdlari[j]);
            Serial.print(" - kanal ");
            Serial.println(kanallar[i][j]);
            eklemeAciYaz(i, j, test_alt);
            delay(1000);
            eklemeAciYaz(i, j, test_ust);
            delay(1000);
            eklemeAciYaz(i, j, 90);
            delay(1000);
        }
    } 
    Serial.println("Tur tamamlandi");
    delay(3000);

}

void adimAt(int bacak){
        bacakKonumla(bacak, NOTR_R, mevcutZ + ADIM_YUKSEKLIK);
        delay(150);
        eklemeAciYaz(bacak, 0, 90 + ADIM_ACI);
        delay(150);
        bacakKonumla(bacak, NOTR_R, mevcutZ);
        delay(150);

}

void trotwalk(int adim_sayisi){
    // A Cifti = On Sol + Arka Sag
    // B Cifti = On Sag + Arka Sol
    int n = 20;
    float coxaA = 90;   // A ciftinin su anki coxa acisi
    float coxaB = 90;   // B ciftinin su anki coxa acisi
    float hedefA = 90 + ADIM_ACI;          
    float hedefB = 90 - ADIM_ACI;
 
    for (int j=0; j < adim_sayisi; j++){
        bacakKonumla(0, NOTR_R, mevcutZ + ADIM_YUKSEKLIK); //Faz 1: A kalkar
        bacakKonumla(3, NOTR_R, mevcutZ + ADIM_YUKSEKLIK); //Faz 1: A kalkar
        delay(150);

        // interpolasyon   
        

        //Faz 2: A havada coxa'yı ÖNE çevirir  |  aynı anda B yerde coxa'yı GERİ çevirir (gövde öne itilir)
        for (int i=1; i<=n; i++){
        float t = float(i) / n;
        float a = coxaA + (hedefA - coxaA) * t;
        float b = coxaB + (hedefB - coxaB) * t;
        
        eklemeAciYaz(0, 0, round(a));
        eklemeAciYaz(3, 0, round(a));
        eklemeAciYaz(1, 0, round(b));
        eklemeAciYaz(2, 0, round(b));

        delay(20);
        }    
        coxaA = hedefA;
        coxaB = hedefB;
        delay(100);
        //Faz 3: A iner
        bacakKonumla(0, NOTR_R, mevcutZ);       
        bacakKonumla(3, NOTR_R, mevcutZ);
        delay(100);
        //Faz 4: B kalkar
        bacakKonumla(1, NOTR_R, mevcutZ + ADIM_YUKSEKLIK);
        bacakKonumla(2, NOTR_R, mevcutZ + ADIM_YUKSEKLIK);
        delay(100);
        
        //Faz 5: B havada ÖNE  |  aynı anda govde geri
        float hedefa = 90 - ADIM_ACI;
        float hedefb = 90 + ADIM_ACI;
        for (int i=1; i<=n; i++){
            float t = float(i) / n;
            float a = coxaA + (hedefa - coxaA) * t;
            float b = coxaB + (hedefb - coxaB) * t;
            
            eklemeAciYaz(0, 0, round(a));
            eklemeAciYaz(3, 0, round(a));
            eklemeAciYaz(1, 0, round(b));
            eklemeAciYaz(2, 0, round(b));

            delay(20);
        }    
        coxaA = hedefa;
        coxaB = hedefb;

        //Faz 6: B iner
        delay(100);
        bacakKonumla(1, NOTR_R, mevcutZ);    
        bacakKonumla(2, NOTR_R, mevcutZ);
        delay(100);
        }
  

}

void govdeKaydir(float ileriD, float solD){
   
    for (int b=0; b < 4; b++){
        float yeniIleri = ayakIleri[b] - ileriD;
        float yeniDisari = ayakDisari[b] - taraf[b] * solD;
        ayakKonumla3b(b, yeniIleri, yeniDisari, ayakZ[b]);

    }
}

void govdeKaydirYumusak(float ileriD, float solD, int n){
    for (int k=0; k<n; k++){
        govdeKaydir(ileriD / n, solD / n);
        delay(20);
    }
 }

void ayakGotur(int b, float hedefIleri, float hedefDisari, float hedefZ, int n){
    float basIleri = ayakIleri[b];
    float basDisari = ayakDisari[b];
    float basZ = ayakZ[b];

    for (int k=1; k<=n; k++){
        float t = float(k) / n;
        float ileri = basIleri + (hedefIleri - basIleri) * t;
        float disari = basDisari + (hedefDisari - basDisari) * t;
        float z = basZ + (hedefZ - basZ) * t;
        ayakKonumla3b(b, ileri, disari, z);
        delay(20);
    }

}

void bacakAdim(int b, float boyIleri, float boySol){
    float yerZ = ayakZ[b];    // kaldirmadan once!
    // Faz 1: gövdeyi bacak b den uzaga kaydir
    govdeKaydirYumusak(-on[b]* KAYMA , -taraf[b] * KAYMA, YUMUSAKLIK);
    //delay(300);
    // Faz 2: bacagi kaldir
    ayakGotur(b, ayakIleri[b], ayakDisari[b], yerZ + ADIM_YUKSEKLIK, YUMUSAKLIK);
    //delay(300);
    // Faz 3: Ayagi havada ADIM_BOYU kadar one gotur
    ayakGotur(b, ayakIleri[b] + boyIleri, ayakDisari[b] + taraf[b] * boySol, yerZ + ADIM_YUKSEKLIK, YUMUSAKLIK);
   // delay(300);
    // Faz 4: Ayagi yere indir
    ayakGotur(b, ayakIleri[b], ayakDisari[b], yerZ, YUMUSAKLIK);
    //delay(300); 
    // Faz 5: Govdeyi ortaya geri kaydir
    govdeKaydirYumusak(on[b] * KAYMA, taraf[b] * KAYMA, YUMUSAKLIK);
    //delay(300);
}

void creepwalkbaslat(float yonIleri, float yonSol){
    govdeKaydirYumusak(yonIleri / 2, yonSol/ 2, YUMUSAKLIK);
}

void creepwalkTur(float yonIleri, float yonSol, const int sira[4]){
        for (int j = 0; j < 4; j++){
            bacakAdim(sira[j], yonIleri, yonSol);  
            komutKontrol();
            if(istenen != calisan){
                return;
            }

        }
        govdeKaydirYumusak(yonIleri, yonSol, YUMUSAKLIK);    
    }

void creepwalkBitir(float yonIleri, float yonSol, const int sira[4]){
    for (int k = 0; k < 4; k++){
        bacakAdim(sira[k], yonIleri/2, yonSol/2);
            
    }

}

void creepwalk(int adimsayisi, float yonIleri, float yonSol, const int sira[4]){
    creepwalkbaslat(yonIleri,  yonSol);
    for (int k = 0; k < adimsayisi; k++){
        creepwalkTur(yonIleri,  yonSol, sira);
      }
    creepwalkBitir(yonIleri,  yonSol, sira);

}



void ayakDondur(int b, float aci){
    //Faz 1 
    float X = on[b] * 38.1 + ayakIleri[b];
    float Ys= taraf[b] * (39.4 + ayakDisari[b]);
    // Faz 2
    float R = sqrt(X*X + Ys*Ys);
    float theta = atan2(Ys,X); // Radyan!!
    float acirad = aci * DEG_TO_RAD;
    //Faz 2.1
    float theta2 = theta + acirad;
    float X2 = R*(cos(theta2));
    float Ys2 = R*(sin(theta2));
    // Faz 3 
    float yeniIleri =  X2 - (on[b] * 38.1 );
    float yeniDisari = taraf[b] * Ys2 - 39.4;

    ayakKonumla3b(b, yeniIleri, yeniDisari, ayakZ[b]);

}


void ayakDondurYumusak(int b, float aci, int n){

    for(int k=0; k<n; k++){
        ayakDondur(b, aci / n);
        delay(20);
    }
}

void govdeDondur(float aci){

    for(int b=0; b<4; b++){
        ayakDondur(b, -aci);
    }
}

void govdeDondurYumusak(float aci, int n){
    for(int k=0; k<n; k++){
        govdeDondur(aci / n);
        delay(20);
    }
}

void bacakDonmeAdimi(int b, float aci){

    // Faz 0: Govde Konumu belirleme
    float X = on[b] * 38.1 + ayakIleri[b];
    float Ys= taraf[b] * (39.4 + ayakDisari[b]);
    float R = sqrt(X*X + Ys*Ys);
    float theta = atan2(Ys,X); // Radyan!!
    float acirad = aci * DEG_TO_RAD;
    float theta2 = theta + acirad;
    float X2 = R*(cos(theta2));
    float Ys2 = R*(sin(theta2));
    float hedefIleri =  X2 - (on[b] * 38.1 );
    float hedefDisari = taraf[b] * Ys2 - 39.4;
    

    float yerZ = ayakZ[b];    // kaldirmadan once!
    // Faz 1: gövdeyi bacak b den uzaga kaydir
    govdeKaydirYumusak(-on[b]* KAYMA , -taraf[b] * KAYMA, YUMUSAKLIK);
    //delay(300);
    // Faz 2: bacagi kaldir
    ayakGotur(b, ayakIleri[b], ayakDisari[b], yerZ + ADIM_YUKSEKLIK, YUMUSAKLIK);
    //delay(300);
    // Faz 3: Ayagi havada aci kadar dondur
    ayakGotur(b, hedefIleri + on[b]*KAYMA, hedefDisari + KAYMA, yerZ + ADIM_YUKSEKLIK, YUMUSAKLIK);
    // delay(300);
    // Faz 4: Ayagi yere indir
    ayakGotur(b, ayakIleri[b], ayakDisari[b], yerZ, YUMUSAKLIK);
    //delay(300); 
    // Faz 5: Govdeyi ortaya geri kaydir
    govdeKaydirYumusak(on[b] * KAYMA, taraf[b] * KAYMA, YUMUSAKLIK);
    //delay(300);
}

void donmeBaslat(float aci){
    govdeDondurYumusak(aci/2, YUMUSAKLIK);
}

void donmeTur(float aci, const int sira[4]){
    for (int j=0; j<4; j++){
            bacakDonmeAdimi(sira[j], aci);
            komutKontrol();
            if(istenen != calisan){
                return;
            }
        }
        govdeDondurYumusak(aci, YUMUSAKLIK);
}

void donmeBitir(float aci, const int sira[4]){
    for (int k=0; k<4; k++){
        bacakDonmeAdimi(sira[k], aci/2);
    }

}


void donmeYuru(int turSayisi, float aci, const int sira[4]){
    donmeBaslat(aci);
    for (int i=0; i<turSayisi; i++){
        donmeTur(aci, sira);    
    
    }
    donmeBitir(aci, sira);
}



void hareketBaslat(int h){
    if (h == ILERI){
    creepwalkbaslat(ADIM_BOYU, 0);
    }
        else if (h == GERI){
        creepwalkbaslat(-ADIM_BOYU, 0);
        } 
        else if (h == SOL){
        creepwalkbaslat(0, ADIM_BOYU);    
        }
        else if (h == SAG){
        creepwalkbaslat(0, -ADIM_BOYU);
        }
        else if (h == DON_SOL){
        donmeBaslat(-DONME_ACI);    
        }
        else if (h == DON_SAG){
        donmeBaslat(DONME_ACI);
        }
    

    
}


void hareketTur(int h){
    
    if (h == ILERI){
    creepwalkTur(ADIM_BOYU, 0, siraIleri);
    }
        else if (h == GERI){
        creepwalkTur(-ADIM_BOYU, 0, siraGeri);
        } 
        else if (h == SOL){
        creepwalkTur(0, ADIM_BOYU, siraSol);    
        }
        else if (h == SAG){
        creepwalkTur(0, -ADIM_BOYU, siraSag);
        }
        else if (h == DON_SOL){
        donmeTur(-DONME_ACI, siradonme);    
        }
        else if (h == DON_SAG){
        donmeTur(DONME_ACI, siradonme);
        }
}



void hareketBitir(int h){
    const int *sira = siradonme;
    
    if (h == ILERI){
        sira = siraGeri;   
        }
        else if (h == GERI){
        sira = siraIleri;
        } 
        else if (h == SOL){
        sira = siraSag;
        }
        else if (h == SAG){
        sira = siraSol;
        }
        else if (h == DON_SOL){
        sira = siradonme;
        }
        else if (h == DON_SAG){
        sira = siradonme;
        }

   
    for(int j= 0; j<4; j++){
       
        int b = sira[j];
        float farkIleri = on[b] * NOTR_ILERI - ayakIleri[b];
        float boySol = (NOTR_DISARI - ayakDisari[b]) * taraf[b];
        if (fabs(farkIleri) < 1 && fabs(boySol) < 1){
            continue;
        }
        bacakAdim(b, farkIleri, boySol);
        

    }

    
}


//void elSalla(int )



void yardimGoster() {
    Serial.println("Komutlar:");
    Serial.println("  test: Servolarin test edilmesi");
    Serial.println("  bacak <bacak_no> <aci1> <aci2> <aci3>: Belirli bir bacak icin aci ayarlama");
    Serial.println("  bacaklar: Tum bacaklarin acilarini gosterir");
    Serial.println("  yardim: Bu yardim mesajini gosterir");
    Serial.println("  standby: Tum bacaklari 90 dereceye getirir");
    Serial.println("  servo <bacak_no> <eklem_no> <aci>: Belirli bir bacak ve eklem icin aci ayarlama");
    Serial.println("  Bacak: 0=On Sol 1=On Sag 2=Arka Sol 3=Arka Sag");
    Serial.println("  Eklem: 0=Coxa 1=Femur 2=Tibia");
    Serial.println("  ham <kanal_no> <aci>: Ham servo aci ayarlama");
    Serial.println("  Kanal: 0-15");
    Serial.println("  aci: 0-180");
    Serial.println("  ayak <bacak_no> <r> <z>: Ters Kinematik ayak konumlandirma");
    Serial.println("  kalk: Robotu ayaga kaldirir.");
    Serial.println("  otur: Robotu oturma pozisyonuna alir.");
    Serial.println("  yukseklik <z>: -60 ile -115 arasindaki Z degerlerine goturur");
    Serial.println("  adim <bacak>: secilen bacakla adim atar.");
    Serial.println("  trotwalk <adimsayisi>: 1 ile 4 adim arasinda yürür");
    Serial.println("  creepwalk <adimsayisi>: 1 ile 4 adim arasinda yürür");
    Serial.println("  3b_ayak <bacak_no> <ileri> <disari> <z>: 3B Kinematik ayak konumlandirma");
    Serial.println("  cikis: Seri portu kapatir");
}



class RxGeriCagri : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *c) override {
    bleKomut = c->getValue();
    bleYeniKomut = true;
    }

};

class SunucuGeriCagri : public BLEServerCallbacks {
    void onConnect(BLEServer *s) override {
        Serial.println("BLE Baglandi!");
        bleBagli = true;
    }
    void onDisconnect(BLEServer *s) override {
        BLEDevice::startAdvertising();
        Serial.println("BLE Baglantisi Koptu!");
        bleBagli = false;
        istenen = DUR;
    }
};

void bleKur(){
    BLEDevice::init("KaanSpider");
    BLEServer *sunucu = BLEDevice::createServer();
    sunucu->setCallbacks(new SunucuGeriCagri());
    BLEService *servis = sunucu->createService(SERVIS_UUID);
    BLECharacteristic *rx = servis->createCharacteristic(
        RX_UUID,
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
    );
    tx = servis->createCharacteristic(
        TX_UUID,
        BLECharacteristic::PROPERTY_NOTIFY
    );



    rx->setCallbacks(new RxGeriCagri());
    servis->start();


    BLEAdvertising *reklam = BLEDevice::getAdvertising(); 
    reklam->addServiceUUID(SERVIS_UUID);
    BLEDevice::startAdvertising();

    
    

}



void bleYaz(String metin){
    if (bleBagli && tx != nullptr){
        tx->setValue(metin); //kutuya koy
        tx->notify();   //zili cal
    }

}


void komutIsle(String komut) {
    if (komut == "test") {
            testservolar();
        } 
        else if (komut.startsWith("bacak ")) {
            int bacak_no, aci1, aci2, aci3;
            int parsed = sscanf(komut.c_str(), "bacak %d %d %d %d", &bacak_no, &aci1, &aci2, &aci3);
            if (parsed == 4 && bacak_no >= 0 && bacak_no < 4){
                eklemeAciYaz(bacak_no, 0, aci1);
                eklemeAciYaz(bacak_no, 1, aci2);
                eklemeAciYaz(bacak_no, 2, aci3);
                Serial.print(bacakAdlari[bacak_no]);
                Serial.println(" bacak icin acilar ayarlandi: ");    

            } else {
                Serial.println("Gecersiz bacak komutu. Ornek: bacak 0 90 90 90");

            }

        }
    
        else if (komut == ("bacaklar")) {
             for (int i=0; i<4; i++){
                Serial.print(bacakAdlari[i]);
                Serial.print(": ");
                for (int j=0; j<3; j++){
                    Serial.print(eklemAdlari[j]);
                    Serial.print("=");
                    int yon      = yonler[i][j];
                    int ofset    = ofsetler[i][j];
                    int fiziksel = sonAcilar[kanallar[i][j]];
                    int aci = 90 + yon * (fiziksel - ofset - 90);
                    Serial.print(aci);
                    if (j < 2) Serial.print(", ");

                }
                Serial.println();
            }
        }
        else if (komut == "yardim") {
            yardimGoster();

        }
        


        else if (komut.startsWith("servo ")) {
        int bacak, eklem, aci;
        int parsed = sscanf(komut.c_str(), "servo %d %d %d", &bacak, &eklem, &aci);
        if (parsed == 3 && bacak >= 0 && bacak < 4 && eklem >= 0 && eklem < 3) {
                eklemeAciYaz(bacak, eklem, aci);
                Serial.print(bacakAdlari[bacak]);
                Serial.print(" ");
                Serial.print(eklemAdlari[eklem]);
                Serial.print(" -> ");
                Serial.println(aci);
        }
        else {
            Serial.println("Gecersiz servo komutu. Ornek: servo 0 1 90");
        }

    }
        else if (komut.startsWith("ham ")) {
        int kanal, aci;
        int parsed = sscanf(komut.c_str(), "ham %d %d", &kanal, &aci);
        if (parsed == 2 && kanal >= 0 && kanal < 16) {
                servoyaAciYaz(kanal, aci);
                Serial.print("Ham kanal ");
                Serial.print(kanal);
                Serial.print(" -> ");
                Serial.println(sonAcilar[kanal]);

                
        }
        else {
            Serial.println("Gecersiz ham komutu. Ornek: ham 6 90");
        }

    }    
    
       else if (komut.startsWith("ayak ")) {
            float r, z;
            int bacak;
            int parsed = sscanf(komut.c_str(), "ayak %d %f %f", &bacak, &r, &z);
            if (parsed == 3 && bacak >= 0 && bacak < 4 ){
                if (bacakKonumla(bacak, r, z)){
                    Serial.println("ayak konumlandirildi.");
                }
                          
            }

            else{
                Serial.println("gecersiz ayak komutu ornek: ayak 0 50 -55 ");
            }    


        }


        else if (komut.startsWith("3b_ayak ")) {
            float ileri, disari;
            float z;
            int bacak;
            int parsed = sscanf(komut.c_str(), "3b_ayak %d %f %f %f", &bacak, &ileri, &disari, &z);
            if (parsed == 4 && bacak >= 0 && bacak < 4 ){
                if (ayakKonumla3b(bacak, ileri, disari, z)){
                    Serial.println("ayak 3b konumlandirildi.");
                }
                          
            }

            else{
                Serial.println("gecersiz ayak komutu ornek: ayak 0 50 -55 ");
            }    


        }

        else if (komut.startsWith("bacakadim ")) {
            int bacak;
            int parsed = sscanf(komut.c_str(), "bacakadim %d", &bacak);
            if (parsed == 1 && bacak >= 0 && bacak < 4 ){
                bacakAdim(bacak, ADIM_BOYU, 0);
                Serial.println("bacak konumlandirildi.");
                
                          
            }

            else{
                Serial.println("gecersiz bacakadim komutu ornek: bacak 0");
            }    


        }

        else if (komut.startsWith("govde ")) {
            float ileri, solD;
            int parsed = sscanf(komut.c_str(), "govde %f %f", &ileri, &solD);
            if (parsed == 2){
                govdeKaydir(ileri, solD);
                          
            }

            else{
                Serial.println("gecersiz govde komutu ornek: govde 15 0");
            }    


        }

        else if (komut == "kalk"){
            if (calisan != DUR){
                bleYaz("once dur");             
            }else{
                yukseklikAyarla(AYAKTA_Z);
            }
            
        }


        else if (komut == "otur"){
            if (calisan != DUR){
                bleYaz("once dur");             
            }else{
                yukseklikAyarla(STANDBY_Z);
            }
        }

         else if (komut == "standby"){
            if (calisan != DUR){
                bleYaz("once dur");             
            }else{
                for (int i=0; i<4; i++) {
                    for (int j=0; j<3; j++) {
                    eklemeAciYaz(i, j, 90);
                    delay(500);
                
                }
            }
            mevcutZ = STANDBY_Z;
            ayaklariNotrle();
            }
        }

        else if (komut.startsWith("yukseklik ")){
            float z;
            int parsed = sscanf(komut.c_str(), "yukseklik %f", &z);
            if (parsed == 1 && z <= -60 && z >= -115){
                yukseklikAyarla(z);
            }

            else {
                Serial.println("gecersiz z degeri girdiniz. -60 ile -115 araliginda girilmelidir.");
            }    

        }

        else if (komut.startsWith("adim ")){
            int bacak;
            int parsed = sscanf(komut.c_str(), "adim %d", &bacak);
            if (parsed == 1 && bacak <= 3 && bacak >= 0){
                adimAt(bacak);
            }
            else{
                Serial.println(" gecersiz bacak numarasi girdiniz. 0-3 araliginda olmali");
            }


        }

        else if (komut.startsWith("trotwalk ")){
            int adimsayisi;
            int parsed = sscanf(komut.c_str(), "trotwalk %d", &adimsayisi);
            if (parsed == 1 && adimsayisi <= 4 && adimsayisi > 0){
                trotwalk(adimsayisi);
            }
            else{
                Serial.println("1 ile 4 adim arasinda secebilirsiniz");
            }

        }

        else if (komut.startsWith("ileri ")){
            int adimsayisi;
            int parsed = sscanf(komut.c_str(), "ileri %d", &adimsayisi);
            if (parsed == 1 && adimsayisi <= 5 && adimsayisi > 0){
                if (calisan != DUR){
                   bleYaz("once dur");
                }
                else{
                    creepwalk(adimsayisi, ADIM_BOYU, 0, siraIleri);
                }
            }
            else{
                Serial.println("1 ile 5 adim arasinda secebilirsiniz");
            }

        }

        else if (komut.startsWith("geri ")){
            int adimsayisi;
            int parsed = sscanf(komut.c_str(), "geri %d", &adimsayisi);
            if (parsed == 1 && adimsayisi <= 5 && adimsayisi > 0){
                if (calisan != DUR){
                    bleYaz("once dur");
                }
                else{
                    creepwalk(adimsayisi, -ADIM_BOYU, 0, siraGeri);
                }
            }

            else{
                Serial.println("1 ile 5 adim arasinda secebilirsiniz");
            }
        }
        
       
        else if (komut.startsWith("don_sag ")){
            int tursayisi;
            float aci;
            int parsed = sscanf(komut.c_str(), "don_sag %d %f", &tursayisi, &aci);
            if (parsed == 2 && tursayisi <= 5 && tursayisi > 0){
                if (calisan != DUR){
                    bleYaz("once dur");
                }
                else{
                    donmeYuru(tursayisi, aci, siradonme);  
                }
            }
            else{
                Serial.println("1 ile 5 adim arasinda secebilirsiniz");
            }

        }

        else if (komut.startsWith("don_sol ")){
            int tursayisi;
            float aci;
            int parsed = sscanf(komut.c_str(), "don_sol %d %f", &tursayisi, &aci);
            if (parsed == 2 && tursayisi <= 5 && tursayisi > 0){
                if (calisan != DUR){
                    bleYaz("once dur");
                }
                else{
                    donmeYuru(tursayisi, -aci, siradonme);
                }
            }
            else{
                Serial.println("1 ile 5 adim arasinda secebilirsiniz");
            }

        }



        else if (komut.startsWith("sag_yana ")){
            int adimsayisi;
            int parsed = sscanf(komut.c_str(), "sag_yana %d", &adimsayisi);
            if (parsed == 1 && adimsayisi <= 5 && adimsayisi > 0){
                if (calisan != DUR){
                    bleYaz("once dur");
                }
                else{
                    creepwalk(adimsayisi, 0, -ADIM_BOYU, siraSag);
                }
                
            }
            else{
                Serial.println("1 ile 5 adim arasinda secebilirsiniz");
            }

        }

         else if (komut.startsWith("sol_yana ")){
            int adimsayisi;
            int parsed = sscanf(komut.c_str(), "sol_yana %d", &adimsayisi);
            if (parsed == 1 && adimsayisi <= 5 && adimsayisi > 0){
                if (calisan != DUR){
                    bleYaz("once dur");
                }
                else{
                    creepwalk(adimsayisi, 0, ADIM_BOYU, siraSol);
                }
                
            }
            else{
                Serial.println("1 ile 5 adim arasinda secebilirsiniz");
            }

        }


        else if (komut.startsWith("ayakdondur ")) {
            int bacak;
            float aci;
            int parsed = sscanf(komut.c_str(), "ayakdondur %d %f", &bacak, &aci);
            if (parsed == 2){
                ayakDondur(bacak, aci);
                          
            }

            else{
                Serial.println("gecersiz ayakdondur komutu ornek: ayakdondur 0 10");
            }    


        }

        else if (komut.startsWith("govdedondur ")) {
            float aci;
            int parsed = sscanf(komut.c_str(), "govdedondur %f", &aci);
            if (parsed == 1 && aci <= 30 && aci >= -30){
                govdeDondurYumusak(aci, YUMUSAKLIK);
                          
            }

            else{
                Serial.println("aci degeri -30 ile +30 arasinda olmalidir");
            }    


        }

        else if (komut.startsWith("donmeadim ")) {
            int bacak;
            float aci;
            int parsed = sscanf(komut.c_str(), "donmeadim %d %f", &bacak, &aci);
            if (parsed == 2){
                bacakDonmeAdimi(bacak, aci);
                          
            }

            else{
                Serial.println("gecersiz donmeadim komutu ornek: donmeadim 0 10");
            }    


        }

        else if (komut == "git ileri") {
            istenen = ILERI;
        }

        else if (komut == "git geri") {
            istenen = GERI;
        }

        else if (komut == "git sag") {
            istenen = SAG;
        }

        else if (komut == "git sol") {
            istenen = SOL;
        }

        else if (komut == "don sag") {
            istenen = DON_SAG;
        }

        else if (komut == "don sol") {
            istenen = DON_SOL;
        }

        else if (komut == "dur") {
            istenen = DUR;
        }

        else if (komut == "cikis") {
            Serial.println("Seri port kapatiliyor...");
            Serial.end();
            while (true) {delay(1000);}
            }   

        
        else{
            Serial.println("Gecersiz komut. 'yardim' yazarak komutlari gorebilirsiniz...");
        }
  
    }

 
void setup(){
    Serial.begin(115200);
    delay(2000);
    Serial.println("Esp32 Spider Baslatiliyor...");

    bleKur();

    Wire.begin(5,6);
    if (!pwm.begin()) {
        Serial.println("PCA9685 bulunamadi!");
        while (true) {delay(1000); }
    } 
    else {
        Serial.println("PCA9685 bulundu!");
    }

    ekran.begin();
    ekranaYaz("hazir");
    

    pwm.setOscillatorFrequency(27000000);
    pwm.setPWMFreq(50);
    delay(10);
    for (int i=0; i<4; i++){
        for (int j=0; j<3; j++){
            eklemeAciYaz(i, j, 90);
            delay(500);
        }
    }

    


}    


void otomatikBaslangic(){
    ayaklariNotrle();
    delay(5000);
    yukseklikAyarla(AYAKTA_Z);    // kalk: dizileri de doldurur
    delay(5000);
    creepwalk(3, ADIM_BOYU, 0, siraIleri); // ileri
    delay(15000);
    creepwalk(3, -ADIM_BOYU, 0, siraGeri); // geri
    delay(15000);
    creepwalk(3, 0, -ADIM_BOYU, siraSag); // saga
    delay(15000);
    creepwalk(3, 0, ADIM_BOYU, siraSol); // sola
}

void komutKontrol(){
    if (Serial.available() > 0) {
        String komut = Serial.readStringUntil('\n');
        komut.trim();
        komutIsle(komut);
        
    }
    if (bleYeniKomut){
        bleYeniKomut = false;
        String komutKopya = bleKomut;
        komutKopya.trim();
        ekranaYaz(komutKopya);
        bleYaz("alindi: " + komutKopya);
        komutIsle(komutKopya);
        bleYaz("bitti");

    }
}


void loop(){
    komutKontrol();

    if(istenen != calisan  && calisan != DUR){
        hareketBitir(calisan);
        calisan = DUR;

    }

    if(istenen != calisan  && istenen != DUR){
        hareketBaslat(istenen);
        calisan = istenen;
        
    }

    if(calisan != DUR){
        hareketTur(calisan);
    }    

    
}
