#!/usr/bin/env python3
"""Viraj alma + duz yol 1.5 m serit takibi.

Bu dosya SahiOtonom projesinden BAGIMSIZDIR. ROS, ZED, Arduino gerekmez.
Simulasyonda her karede `VirajKontrol.guncelle(...)` cagrilir.

Calistirma (ornek senaryo):
    python viraj_kontrol.py

Birimler
    mesafe     : metre
    aci        : derece (ic hesap), direksiyon cikisi radyan
    direksiyon : + saga kir, - sola kir   (mevcut aracin fiziksel kurali)

Durumlar
    DUZ           yol duz -> sag cizgiden 1.5 m korunur
    SOLA_DONUS    serit sola yatik -> 1.5 m kurali durur, egime gore sola donulur
    SAGA_DONUS    serit saga yatik -> 1.5 m kurali durur, egime gore saga donulur
    KAVSAK        cizgiler uzun sure kayip -> direksiyon kademeli duzlenir

Esikler (konusulan baslangic degerleri)
    donuse giris : |d_theta| >= 6 deg, 3 kare ust uste
    duze donus   : |d_theta| <= 3 deg, 5 kare ust uste
    egim ort.    : son 5 kare
    kayip        : 12 kare (~0.6 s @ 20 FPS) sonra KAVSAK
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from enum import Enum
from math import atan2, degrees, radians
from typing import Deque, Iterable, List, Optional, Sequence, Tuple

Nokta = Tuple[float, float]  # (x, y); goruntude x saga, y asagi artar


class Durum(str, Enum):
    DUZ = "DUZ"
    SOLA_DONUS = "SOLA_DONUS"
    SAGA_DONUS = "SAGA_DONUS"
    KAVSAK = "KAVSAK"


@dataclass
class KontrolCikti:
    durum: Durum
    direksiyon_rad: float
    theta_deg: Optional[float]
    theta_ref_deg: Optional[float]
    delta_theta_deg: Optional[float]
    kaynak: str
    sag_mesafe_m: Optional[float]
    aciklama: str


@dataclass
class VirajKontrol:
    """Akis diyagramindaki egim + durum hafizasi algoritmasi."""

    # --- 1.5 m kurali (yalniz DUZ) ---
    hedef_sag_mesafe_m: float = 1.5
    mesafe_hata_olcegi_m: float = 2.5
    kp_mesafe: float = 0.8

    # --- viraj ---
    giris_esik_deg: float = 6.0
    cikis_esik_deg: float = 3.0
    giris_kare: int = 3
    cikis_kare: int = 5
    ortalama_kare: int = 5
    kp_egim: float = 1.2  # rad direksiyon / rad sapma

    # --- kayip / kavsak ---
    kayip_kavsak_kare: int = 12
    cizgi_yakinlik_px: float = 80.0

    # --- direksiyon ---
    max_direksiyon_rad: float = 0.5
    max_adim_rad: float = 0.04
    kavsak_duzleme_adim_rad: float = 0.03

    # --- referans ---
    theta_ref_deg: Optional[float] = None
    ref_ogrenme_kare: int = 8

    # --- ic hafiza ---
    durum: Durum = Durum.DUZ
    _son_direksiyon: float = 0.0
    _son_theta_deg: Optional[float] = None
    _son_cizgi_x: Optional[float] = None
    _son_kaynak: str = "-"
    _kayip_kare: int = 0
    _giris_sayaci: int = 0
    _cikis_sayaci: int = 0
    _delta_gecmis: Deque[float] = field(default_factory=lambda: deque(maxlen=5))
    _ref_adaylari: List[float] = field(default_factory=list)

    def __post_init__(self) -> None:
        self._delta_gecmis = deque(maxlen=self.ortalama_kare)

    def sifirla(self) -> None:
        self.durum = Durum.DUZ
        self._son_direksiyon = 0.0
        self._son_theta_deg = None
        self._son_cizgi_x = None
        self._son_kaynak = "-"
        self._kayip_kare = 0
        self._giris_sayaci = 0
        self._cikis_sayaci = 0
        self._delta_gecmis.clear()
        self._ref_adaylari.clear()

    def guncelle(
        self,
        sag_noktalar: Optional[Sequence[Nokta]] = None,
        sol_noktalar: Optional[Sequence[Nokta]] = None,
        sag_mesafe_m: Optional[float] = None,
        sol_mesafe_m: Optional[float] = None,
    ) -> KontrolCikti:
        """Bir kare isle.

        sag_noktalar / sol_noktalar:
            Izlenen cizgi uzerinden en az 2, tercihen 3 nokta (alt, orta, ust).
            Simulasyon bunlari kendi serit tespitinden verir.
        sag_mesafe_m:
            Aracin orta cizgisi ile sag cizgi arasi mesafe. DUZ modda kullanilir.
        """
        secim = self._cizgi_sec(sag_noktalar, sol_noktalar)
        theta = None if secim is None else cizgi_egimi_deg(secim[1])

        if theta is None:
            return self._kayip_kare_isle(sag_mesafe_m)

        self._kayip_kare = 0
        kaynak, noktalar = secim
        self._son_kaynak = kaynak
        self._son_cizgi_x = _temsil_x(noktalar)
        self._son_theta_deg = theta

        self._referansi_ogren(theta)
        if self.theta_ref_deg is None:
            # Referans yokken ham egimle viraj karari verilmez.
            # Duz yol perspektifte bile yatik gorunur; aksi halde DUZ yol
            # yanlislikla SOLA_DONUS / SAGA_DONUS olur.
            hedef = self._duz_direksiyon(sag_mesafe_m, sol_mesafe_m, kaynak)
            direksiyon = self._yumusat(hedef)
            return KontrolCikti(
                durum=Durum.DUZ,
                direksiyon_rad=direksiyon,
                theta_deg=theta,
                theta_ref_deg=None,
                delta_theta_deg=None,
                kaynak=kaynak,
                sag_mesafe_m=sag_mesafe_m,
                aciklama="DUZ: referans egim ogreniliyor, 1.5 m kurali aktif",
            )

        delta = self._ortalama_delta(theta)
        self._durumu_guncelle(delta)

        if self.durum is Durum.DUZ:
            hedef = self._duz_direksiyon(sag_mesafe_m, sol_mesafe_m, kaynak)
            aciklama = "DUZ: 1.5 m kurali aktif"
        elif self.durum is Durum.SOLA_DONUS:
            hedef = self._viraj_direksiyon(delta)
            aciklama = "SOLA_DONUS: 1.5 m durdu, egime gore sola"
        else:
            hedef = self._viraj_direksiyon(delta)
            aciklama = "SAGA_DONUS: 1.5 m durdu, egime gore saga"

        direksiyon = self._yumusat(hedef)
        return KontrolCikti(
            durum=self.durum,
            direksiyon_rad=direksiyon,
            theta_deg=theta,
            theta_ref_deg=self.theta_ref_deg,
            delta_theta_deg=delta,
            kaynak=kaynak,
            sag_mesafe_m=sag_mesafe_m,
            aciklama=aciklama,
        )

    # ------------------------------------------------------------------
    # Cizgi secimi: ilk gordugun cizgiye atlama yok
    # ------------------------------------------------------------------
    def _cizgi_sec(
        self,
        sag: Optional[Sequence[Nokta]],
        sol: Optional[Sequence[Nokta]],
    ) -> Optional[Tuple[str, Sequence[Nokta]]]:
        sag_ok = _yeterli_nokta(sag)
        sol_ok = _yeterli_nokta(sol)

        if sag_ok and self._konum_yakin_mi(sag):
            return "sag", sag  # type: ignore[return-value]

        # Sag cizgi yok veya eski konumdan uzak: kor kayma yapma.
        if sol_ok:
            return "sol", sol  # type: ignore[return-value]

        if sag_ok and self._son_cizgi_x is None:
            # Ilk kare: henuz hafiza yok, sag cizgiyi baslatmak serbest.
            return "sag", sag  # type: ignore[return-value]

        return None

    def _konum_yakin_mi(self, noktalar: Sequence[Nokta]) -> bool:
        if self._son_cizgi_x is None:
            return True
        return abs(_temsil_x(noktalar) - self._son_cizgi_x) <= self.cizgi_yakinlik_px

    # ------------------------------------------------------------------
    # Egim
    # ------------------------------------------------------------------
    def _referansi_ogren(self, theta_deg: float) -> None:
        if self.theta_ref_deg is not None:
            return
        if self.durum is not Durum.DUZ:
            return
        self._ref_adaylari.append(theta_deg)
        if len(self._ref_adaylari) >= self.ref_ogrenme_kare:
            sirali = sorted(self._ref_adaylari)
            self.theta_ref_deg = sirali[len(sirali) // 2]
            self._delta_gecmis.clear()

    def _ortalama_delta(self, theta_deg: float) -> float:
        ref = 0.0 if self.theta_ref_deg is None else self.theta_ref_deg
        self._delta_gecmis.append(theta_deg - ref)
        return sum(self._delta_gecmis) / len(self._delta_gecmis)

    def _durumu_guncelle(self, delta_deg: float) -> None:
        if self.durum is Durum.KAVSAK:
            self.durum = Durum.DUZ
            self._cikis_sayaci = 0
            self._giris_sayaci = 0

        if self.durum is Durum.DUZ:
            if abs(delta_deg) >= self.giris_esik_deg:
                self._giris_sayaci += 1
            else:
                self._giris_sayaci = 0
            if self._giris_sayaci >= self.giris_kare:
                self.durum = (
                    Durum.SAGA_DONUS if delta_deg > 0.0 else Durum.SOLA_DONUS
                )
                self._giris_sayaci = 0
                self._cikis_sayaci = 0
            return

        # Virajdayken: serit tekrar duzlesince DUZ'e don, 1.5 m yeniden acilir.
        if abs(delta_deg) <= self.cikis_esik_deg:
            self._cikis_sayaci += 1
        else:
            self._cikis_sayaci = 0
            # Viraj icinde yon degisirse durumu guncelle.
            if abs(delta_deg) >= self.giris_esik_deg:
                self.durum = (
                    Durum.SAGA_DONUS if delta_deg > 0.0 else Durum.SOLA_DONUS
                )
        if self._cikis_sayaci >= self.cikis_kare:
            self.durum = Durum.DUZ
            self._cikis_sayaci = 0
            self._giris_sayaci = 0

    # ------------------------------------------------------------------
    # Direksiyon
    # ------------------------------------------------------------------
    def _duz_direksiyon(
        self,
        sag_mesafe_m: Optional[float],
        sol_mesafe_m: Optional[float],
        kaynak: str,
    ) -> float:
        mesafe = sag_mesafe_m
        if mesafe is None and kaynak == "sol" and sol_mesafe_m is not None:
            # Sol cizgi izleniyorsa ayni 1.5 m kurali: sol mesafe kucukse saga kac.
            hata = self.hedef_sag_mesafe_m - sol_mesafe_m
        elif mesafe is None:
            return self._son_direksiyon
        else:
            # mesafe > 1.5 -> arac fazla solda -> saga kir (pozitif).
            hata = mesafe - self.hedef_sag_mesafe_m

        sapma = max(-1.0, min(hata / max(self.mesafe_hata_olcegi_m, 1e-3), 1.0))
        return _kirp(self.kp_mesafe * sapma, self.max_direksiyon_rad)

    def _viraj_direksiyon(self, delta_deg: float) -> float:
        # +delta = cizgi saga yatik = saga don.
        return _kirp(self.kp_egim * radians(delta_deg), self.max_direksiyon_rad)

    def _kayip_kare_isle(self, sag_mesafe_m: Optional[float]) -> KontrolCikti:
        self._kayip_kare += 1

        if self.durum in (Durum.SOLA_DONUS, Durum.SAGA_DONUS):
            if self._kayip_kare >= self.kayip_kavsak_kare:
                # Uzun kayip: virajda da KAVSAK'a gec, direksiyonu duzle.
                self.durum = Durum.KAVSAK
                hedef = _yaklas(
                    self._son_direksiyon, 0.0, self.kavsak_duzleme_adim_rad
                )
                aciklama = "KAVSAK: virajda cizgiler uzun sure kayip, direksiyon duzleniyor"
                durum = Durum.KAVSAK
            else:
                # Diyagram: virajda kisa sure cizgi giderse aciyi koru.
                hedef = self._son_direksiyon
                aciklama = "Virajda cizgi kayip: son direksiyon acisi korunuyor"
                durum = self.durum
        elif self._kayip_kare >= self.kayip_kavsak_kare:
            self.durum = Durum.KAVSAK
            hedef = _yaklas(self._son_direksiyon, 0.0, self.kavsak_duzleme_adim_rad)
            aciklama = "KAVSAK: cizgiler uzun sure kayip, direksiyon duzleniyor"
            durum = Durum.KAVSAK
        else:
            hedef = self._son_direksiyon * 0.85
            aciklama = "Kisa kayip: son egim/komut korunuyor"
            durum = self.durum

        direksiyon = self._yumusat(hedef)
        return KontrolCikti(
            durum=durum,
            direksiyon_rad=direksiyon,
            theta_deg=self._son_theta_deg,
            theta_ref_deg=self.theta_ref_deg,
            delta_theta_deg=None,
            kaynak="kayip",
            sag_mesafe_m=sag_mesafe_m,
            aciklama=aciklama,
        )

    def _yumusat(self, hedef: float) -> float:
        hedef = _kirp(hedef, self.max_direksiyon_rad)
        yeni = _yaklas(self._son_direksiyon, hedef, self.max_adim_rad)
        self._son_direksiyon = yeni
        return yeni


# ----------------------------------------------------------------------
# Yardimcilar
# ----------------------------------------------------------------------
def cizgi_egimi_deg(noktalar: Sequence[Nokta]) -> float:
    """Alt-orta-ust noktalardan cizgi egimi (derece).

    0  = goruntude dikey
    +  = uzak nokta saga kaymis  -> saga yatik
    -  = uzak nokta sola kaymis  -> sola yatik

    Perspektifte duz yolda sag cizgi genelde eksi egimlidir; bu yuzden
    karar ham theta ile degil, theta - theta_ref ile verilir.
    """
    pts = sorted(noktalar, key=lambda p: p[1], reverse=True)  # alt -> ust
    alt, ust = pts[0], pts[-1]
    dx = ust[0] - alt[0]
    dy = alt[1] - ust[1]
    if abs(dy) < 1e-6:
        dy = 1e-6
    return degrees(atan2(dx, dy))


def _yeterli_nokta(noktalar: Optional[Sequence[Nokta]]) -> bool:
    return noktalar is not None and len(noktalar) >= 2


def _temsil_x(noktalar: Sequence[Nokta]) -> float:
    pts = sorted(noktalar, key=lambda p: p[1], reverse=True)
    return float(pts[0][0])  # araca en yakin (en alttaki) nokta


def _kirp(deger: float, limit: float) -> float:
    return max(-limit, min(deger, limit))


def _yaklas(simdiki: float, hedef: float, adim: float) -> float:
    fark = hedef - simdiki
    if abs(fark) <= adim:
        return hedef
    return simdiki + (adim if fark > 0.0 else -adim)


# ----------------------------------------------------------------------
# Ornek simulasyon: duz -> saga viraj -> duz -> sola viraj -> duz
# ----------------------------------------------------------------------
def _sahte_cizgi(theta_deg: float, x_alt: float = 900.0) -> List[Nokta]:
    """Verilen egimde 3 noktali sahte serit cizgisi uretir."""
    dy = 80.0
    dx = dy * atan2_inv(theta_deg)
    alt = (x_alt, 500.0)
    orta = (x_alt + dx, 420.0)
    ust = (x_alt + 2.0 * dx, 340.0)
    return [alt, orta, ust]


def atan2_inv(theta_deg: float) -> float:
    from math import tan

    return tan(radians(theta_deg))


def _senaryo() -> Iterable[Tuple[str, float, float]]:
    """(etiket, theta_deg, sag_mesafe_m) kareleri.

    theta_ref ~ -12 deg kabul edildi (perspektif). Duzde delta ~ 0.
    """
    duz = -12.0
    for _ in range(12):
        yield "duz", duz, 1.50
    for i in range(18):
        yield "saga_giris", duz + 0.6 * (i + 1), 1.55  # +10.8 deg'e kadar
    for _ in range(10):
        yield "saga_viraj", duz + 12.0, 1.70
    for i in range(12):
        yield "saga_cikis", duz + 12.0 - 1.0 * (i + 1), 1.52
    for _ in range(12):
        yield "duz", duz, 1.48
    for i in range(18):
        yield "sola_giris", duz - 0.6 * (i + 1), 1.45
    for _ in range(10):
        yield "sola_viraj", duz - 12.0, 1.30
    for i in range(12):
        yield "sola_cikis", duz - 12.0 + 1.0 * (i + 1), 1.50
    for _ in range(10):
        yield "duz", duz, 1.50
    for _ in range(16):
        yield "kayip", duz, 1.50


def ornek_simulasyon() -> None:
    kontrol = VirajKontrol()
    print(
        f"{'kare':>4}  {'etiket':<12}  {'durum':<12}  "
        f"{'d_theta':>8}  {'direksiyon':>10}  kaynak"
    )
    for i, (etiket, theta, mesafe) in enumerate(_senaryo(), start=1):
        if etiket == "kayip":
            cikti = kontrol.guncelle()
        else:
            cikti = kontrol.guncelle(
                sag_noktalar=_sahte_cizgi(theta),
                sag_mesafe_m=mesafe,
            )
        dlt = (
            "   yok"
            if cikti.delta_theta_deg is None
            else f"{cikti.delta_theta_deg:+7.2f}"
        )
        print(
            f"{i:4d}  {etiket:<12}  {cikti.durum.value:<12}  "
            f"{dlt:>8}  {cikti.direksiyon_rad:+10.3f}  {cikti.kaynak}"
        )


if __name__ == "__main__":
    ornek_simulasyon()
