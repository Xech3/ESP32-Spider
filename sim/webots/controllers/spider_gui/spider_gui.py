"""Spideresp - Webots kontrol paneli

Acilar ESP32 kodundaki MANTIKSAL acilarla birebir ayni:
    Coxa  : 90 = capraz (notr),  artinca bacak ONE gider
    Femur : 90 = yatay,          artinca bacak YUKARI kalkar
    Tibia : 90 = femura dik,     artinca uc DISARI acilir

Bacak : 0=On Sol 1=On Sag 2=Arka Sol 3=Arka Sag
Eklem : 0=Coxa 1=Femur 2=Tibia

Komut kutusu ESP32 seri komutlarini anlar:
    servo <bacak> <eklem> <aci>
    bacak <bacak> <coxa> <femur> <tibia>
    standby
"""
import math
import os
from controller import Supervisor

BACAK_ADLARI = ["On Sol", "On Sag", "Arka Sol", "Arka Sag"]
EKLEM_ADLARI = ["Coxa", "Femur", "Tibia"]
# Simulasyonun +y tarafindaki bacaklar (On Sag ve Arka Sag: robota onden bakinca sagda)
SOL_BACAK = [False, True, False, True]


def mantiksal_aci_radyan(bacak, eklem, aci):
    """Mantiksal aci (derece, 90 = notr) -> simulasyondaki eklem acisi (radyan).

    Simulasyonda her eklem dogrudan 'mantiksal' yonde calisir; fiziksel robottaki
    ofset ve yon tablolari (ofsetler / yonler) burada gerekmez.
    """
    aci = max(0, min(180, aci))
    sapma = math.radians(aci - 90)
    if eklem == 0:
        # Sol bacaklarda one gitmek saat yonu (negatif), sag bacaklarda saat yonunun tersi
        return -sapma if SOL_BACAK[bacak] else sapma
    # Femur ve tibia: eklem ekseni bacagin soluna bakiyor; yukari/disari = negatif donus
    return -sapma


class Orumcek:
    def __init__(self):
        self.robot = Supervisor()
        self.dt = int(self.robot.getBasicTimeStep())
        self.motorlar = [[None] * 3 for _ in range(4)]
        self.sensorler = [[None] * 3 for _ in range(4)]
        for b in range(4):
            for e, ad in enumerate(("coxa", "femur", "tibia")):
                m = self.robot.getDevice(f"{ad}_{b}")
                self.motorlar[b][e] = m
                sn = self.robot.getDevice(f"{ad}_{b}_sensor")
                sn.enable(self.dt)
                self.sensorler[b][e] = sn
        self.acilar = [[90, 90, 90] for _ in range(4)]
        self.kendim = self.robot.getSelf()

    def eklem_aci_yaz(self, bacak, eklem, aci):
        aci = int(max(0, min(180, aci)))
        self.acilar[bacak][eklem] = aci
        self.motorlar[bacak][eklem].setPosition(mantiksal_aci_radyan(bacak, eklem, aci))

    def standby(self):
        for b in range(4):
            for e in range(3):
                self.eklem_aci_yaz(b, e, 90)

    def komut(self, satir):
        """ESP32'deki seri komutlarin aynisi. Ekrana yazilacak metni dondurur."""
        p = satir.strip().lower().split()
        if not p:
            return ""
        try:
            if p[0] == "standby":
                self.standby()
                return "Tum eklemler 90 derece"
            if p[0] == "servo" and len(p) == 4:
                b, e, a = map(int, p[1:])
                if 0 <= b < 4 and 0 <= e < 3:
                    self.eklem_aci_yaz(b, e, a)
                    return f"{BACAK_ADLARI[b]} {EKLEM_ADLARI[e]} -> {self.acilar[b][e]}"
            if p[0] == "bacak" and len(p) == 5:
                b, a1, a2, a3 = map(int, p[1:])
                if 0 <= b < 4:
                    for e, a in enumerate((a1, a2, a3)):
                        self.eklem_aci_yaz(b, e, a)
                    return f"{BACAK_ADLARI[b]}: {self.acilar[b]}"
            if p[0] == "bacaklar":
                return "\n".join(f"{BACAK_ADLARI[b]}: Coxa={a[0]}, Femur={a[1]}, Tibia={a[2]}"
                                 for b, a in enumerate(self.acilar))
        except ValueError:
            pass
        return "Gecersiz komut. Ornek: servo 0 1 110 | bacak 0 90 110 90 | standby | bacaklar"

    def adim(self):
        return self.robot.step(self.dt) != -1

    def govde_yuksekligi_mm(self):
        return self.kendim.getPosition()[2] * 1000


def test_modu(o):
    """SPIDER_TEST=1 ile panel acmadan kisa bir kontrol yapar (gelistirme icin)."""
    def bekle(sn):
        for _ in range(int(sn * 1000 / o.dt)):
            o.adim()
    o.standby(); bekle(2.0)
    print(f"[test] standby govde yuksekligi: {o.govde_yuksekligi_mm():.1f} mm")
    print("[test]", o.komut("bacak 0 90 130 90")); bekle(1.0)
    print(f"[test] on sol femur yukarida, govde: {o.govde_yuksekligi_mm():.1f} mm")
    print("[test]", o.komut("standby")); bekle(1.0)
    for b in range(4):
        o.komut(f"bacak {b} 90 70 110")   # femur asagi, tibia dikey kalsin -> govde yukselir
    bekle(1.5)
    print(f"[test] femur 70 + tibia 110 (ayaga kalk), govde: {o.govde_yuksekligi_mm():.1f} mm")
    print("[test] femur sensorleri (derece):",
          [round(math.degrees(o.sensorler[b][1].getValue()), 1) for b in range(4)])
    bekle(0.5)
    o.robot.simulationQuit(0)


def panel(o):
    import tkinter as tk

    kok = tk.Tk()
    kok.title("Spideresp - Eklem Paneli")
    kok.attributes("-topmost", True)
    kayicilar = [[None] * 3 for _ in range(4)]
    surukleniyor = {"aktif": False}

    def kaydirici_degisti(b, e, deger):
        if not surukleniyor["aktif"]:
            o.eklem_aci_yaz(b, e, int(float(deger)))

    ust = tk.Frame(kok, padx=8, pady=6)
    ust.pack(fill="x")
    for b in range(4):
        kutu = tk.LabelFrame(ust, text=f"{b} - {BACAK_ADLARI[b]}", padx=6, pady=4)
        kutu.grid(row=b // 2, column=b % 2, padx=6, pady=4, sticky="nsew")
        for e in range(3):
            tk.Label(kutu, text=f"{e} {EKLEM_ADLARI[e]}", width=8, anchor="w").grid(row=e, column=0)
            s = tk.Scale(kutu, from_=0, to=180, orient="horizontal", length=220,
                         command=lambda v, b=b, e=e: kaydirici_degisti(b, e, v))
            s.set(90)
            s.grid(row=e, column=1)
            kayicilar[b][e] = s

    def kaydiricilari_guncelle():
        surukleniyor["aktif"] = True
        for b in range(4):
            for e in range(3):
                kayicilar[b][e].set(o.acilar[b][e])
        surukleniyor["aktif"] = False

    alt = tk.Frame(kok, padx=8, pady=4)
    alt.pack(fill="x")
    tk.Label(alt, text="Komut:").pack(side="left")
    giris = tk.Entry(alt, width=34)
    giris.pack(side="left", padx=4)
    cikti = tk.Label(kok, text="servo 0 1 110  |  bacak 2 90 120 90  |  standby  |  bacaklar",
                     justify="left", anchor="w", padx=8, fg="#444")
    cikti.pack(fill="x")
    durum = tk.Label(kok, text="", anchor="w", padx=8, fg="#226")
    durum.pack(fill="x", pady=(0, 6))

    def calistir(_=None):
        cikti.config(text=o.komut(giris.get()))
        giris.delete(0, "end")
        kaydiricilari_guncelle()

    def standby_tusu():
        o.standby()
        kaydiricilari_guncelle()
        cikti.config(text="Tum eklemler 90 derece")

    giris.bind("<Return>", calistir)
    tk.Button(alt, text="Gonder", command=calistir).pack(side="left")
    tk.Button(alt, text="Standby", command=standby_tusu).pack(side="left", padx=4)

    acik = {"devam": True}
    kok.protocol("WM_DELETE_WINDOW", lambda: acik.update(devam=False))

    sayac = 0
    while acik["devam"] and o.adim():
        sayac += 1
        if sayac % 10 == 0:
            durum.config(text=f"Govde yuksekligi: {o.govde_yuksekligi_mm():.0f} mm")
            kok.update()
    try:
        kok.destroy()
    except tk.TclError:
        pass
    # panel kapandiysa simulasyon calismaya devam etsin
    while o.adim():
        pass


if __name__ == "__main__":
    orumcek = Orumcek()
    orumcek.standby()
    if os.environ.get("SPIDER_TEST") == "1":
        test_modu(orumcek)
    else:
        panel(orumcek)
