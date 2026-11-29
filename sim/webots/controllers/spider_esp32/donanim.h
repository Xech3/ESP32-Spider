// =====================================================================================
//  Spideresp - GERCEK ROBOTUN DONANIM MODELI
// =====================================================================================
//  Bu dosya senin KODUNU degil, robotun FIZIKSEL halini tarif eder:
//    - hangi servo hangi PCA9685 kanalina takili (kablolama)
//    - servo kolu mile kac derece kayik takilmis (kalibrasyonda olctugun ofsetler)
//    - servo ters yone mi monte edilmis (110 derece testinde cizdigin yon tablosu)
//
//  Simulasyon, src/main.cpp'nin PCA9685'e gonderdigi darbeyi bu modelden gecirip
//  bacagin gercekte nereye gidecegini gosterir. Yani kodundaki ofset / yon tablosu
//  yanlissa simulasyonda da gercek robottaki gibi yanlis hareket gorursun.
//
//  Robotta bir seyi degistirirsen (kablo, servo kolu, servo) burayi da guncelle.
// =====================================================================================
#pragma once

// Bacak: 0=On Sol 1=On Sag 2=Arka Sol 3=Arka Sag   Eklem: 0=Coxa 1=Femur 2=Tibia
namespace donanim {

// PCA9685 kanallari (servolari sagdan sola taktin: CH15 = arka sag coxa)
const int KANAL[4][3] = {
  //Coxa Femur Tibia
  {  6,   5,   4 },   // On Sol
  {  9,   8,   7 },   // On Sag
  { 12,  11,  10 },   // Arka Sol
  { 15,  14,  13 },   // Arka Sag
};

// Servo kolunun mile gore kaykligi (derece). Mantiksal 90 icin servoya 90+ofset gitmeli.
const int OFSET[4][3] = {
  { 20,  0,  0 },
  {  0,  5,  0 },
  {  0,  0,  0 },
  { 10,  0,  0 },
};

// Montaj yonu: +1 = servo acisi artinca eklem mantiksal yonde gider
// (coxa ONE, femur YUKARI, tibia DISARI), -1 = ters gider.
// Bacak adlari: robota ONDEN bakan kisiye gore (On Sol = onden bakinca solda kalan bacak).
// Femur/tibia: 110 derece testindeki tablodan.
// Coxa: 110 derecede hepsi (ustten bakinca) saat yonunun tersine donuyor ->
//       On Sol ve Arka Sol bacak one, On Sag ve Arka Sag bacak arkaya gidiyor.
const int YON[4][3] = {
  //Coxa Femur Tibia
  { +1,  -1,  +1 },   // On Sol
  { -1,  +1,  -1 },   // On Sag
  { +1,  +1,  -1 },   // Arka Sol
  { -1,  -1,  +1 },   // Arka Sag
};

// SG90 darbe -> aci (main.cpp'deki servominus / servomaxus ile ayni varsayim)
const double SERVO_MIN_US = 500.0;
const double SERVO_MAX_US = 2400.0;

}  // namespace donanim
