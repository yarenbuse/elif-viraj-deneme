# Elif — viraj deneme

Bu repo, otonom araçta **viraj alma algoritmasını simülasyonda denemek** içindir.

SahiOtonom projesine, ROS’a, ZED kameraya veya Arduino’ya bağlı değildir. Tek dosya yeter: `viraj_kontrol.py`.

Senin işin: kendi simülasyonundan her karede şerit bilgisini bu koda vermek, çıkan direksiyon komutuyla aracı çevirmek ve sonucu gözlemlemek.

## 1. Repoyu al

```bash
git clone https://github.com/yarenbuse/elif-viraj-deneme.git
cd elif-viraj-deneme
```

Python 3 yeterli. Ek paket kurmana gerek yok.

## 2. Önce örnek senaryoyu çalıştır

```bash
python viraj_kontrol.py
```

Ekranda kare kare durum, eğim farkı ve direksiyon görünür. Beklenen sıra:

1. `DUZ` — düz yol, 1.5 m kuralı
2. `SAGA_DONUS` — sağ viraj
3. `DUZ` — viraj bitti, tekrar 1.5 m
4. `SOLA_DONUS` — sol viraj
5. `DUZ`
6. `KAVSAK` — çizgiler uzun süre kayıp

Bu çıktıyı görürsen kod sende çalışıyor demektir.

## 3. Kendi simülasyonuna bağla

Simülasyon döngünde **bir kez** kontrolcüyü oluştur:

```python
from viraj_kontrol import VirajKontrol

kontrol = VirajKontrol()
```

**Her karede** şerit tespitinden gelen noktaları ver:

```python
cikti = kontrol.guncelle(
    sag_noktalar=sag_cizgi_noktalari,  # örn. [(x, y), (x, y), (x, y)]
    sol_noktalar=sol_cizgi_noktalari,  # yoksa None
    sag_mesafe_m=sag_mesafe,           # metre; yoksa None
    sol_mesafe_m=sol_mesafe,           # metre; yoksa None
)

direksiyon = cikti.direksiyon_rad
# direksiyonu simülasyondaki araca uygula
```

Çizgi o karede yoksa nokta gönderme:

```python
cikti = kontrol.guncelle()
```

Yeni bir denemeye başlarken:

```python
kontrol.sifirla()
```

## 4. Senden beklenen girdiler

Noktalar görüntü koordinatındadır:

- `x` sağa artar
- `y` aşağı artar
- her çizgi için en az 2, tercihen 3 nokta: alt, orta, üst
- örnek: `[(900, 500), (880, 420), (860, 340)]`

Mesafeler metre cinsindendir:

- `sag_mesafe_m`: aracın orta çizgisi ile sağ şerit çizgisi arası
- düz yolda hedef **1.5 m**

Şerit tespiti sende kalır. Bu kod görüntü işlemez; sadece senin verdiğin nokta ve mesafeyle karar üretir.

## 5. Kodun döndürdüğü çıktı

| Alan | Anlamı |
| --- | --- |
| `cikti.durum` | `DUZ`, `SOLA_DONUS`, `SAGA_DONUS` veya `KAVSAK` |
| `cikti.direksiyon_rad` | Direksiyon açısı, radyan. **`+` sağa kır, `-` sola kır** |
| `cikti.theta_deg` | İzlenen çizginin ham eğimi |
| `cikti.theta_ref_deg` | Düz yol referans eğimi |
| `cikti.delta_theta_deg` | `theta - theta_ref`. Karar buna göre verilir |
| `cikti.kaynak` | `sag`, `sol` veya `kayip` |
| `cikti.aciklama` | O karede ne yapıldığının kısa açıklaması |

Simülasyonda direksiyon işareti ters ise aracı uygulamadan önce bana yaz. Bu dosyada işaret **`+` sağ, `-` sol** kabul edildi.

## 6. Algoritma ne yapıyor

- Düz yolda sağ çizgiden **1.5 m** korunur.
- İlk 8 düz karede referans eğim öğrenilir. Kamera perspektifi yüzünden düz yol bile yatık görünebilir; bu yüzden karar ham eğimle değil, referansa göre sapmayla verilir.
- `|delta_theta| >= 6°` üç kare sürerse dönüşe girilir. Bu sırada 1.5 m kuralı durur, direksiyon eğime göre kırılır.
- `|delta_theta| <= 3°` beş kare sürerse şerit tekrar düz kabul edilir ve 1.5 m kuralı yeniden açılır.
- Kısa çizgi kaybında son komut korunur.
- Çizgiler 12 kare kayıp kalırsa `KAVSAK` olur ve direksiyon kademeli düzlenir.
- Sağ çizgi eski konumundan uzaksa, ilk görülen uzak çizgiye atlanmaz.

## 7. Simülasyonda denemen gerekenler

Sırayla şunları dene:

1. Düz yol: araç sağ çizgiden yaklaşık 1.5 m gitmeli.
2. Sağa viraj: durum `SAGA_DONUS` olmalı, araç sağa dönmeli.
3. Viraj bitince: durum tekrar `DUZ` olmalı, 1.5 m kuralı geri gelmeli.
4. Sola viraj: durum `SOLA_DONUS` olmalı, araç sola dönmeli.
5. Viraj içinde kısa süre çizgi kaybı: direksiyon bir anda sıfırlanmamalı.
6. Uzun çizgi kaybı: bir süre sonra `KAVSAK` olmalı, direksiyon düzlenmeli.

Her denemede mümkünse şunları kaydet:

- durum geçişleri (`DUZ` / `SAGA_DONUS` / `SOLA_DONUS` / `KAVSAK`)
- `delta_theta_deg`
- `direksiyon_rad`
- kısa bir video veya ekran kaydı
- araç şeritten çıktıysa hangi karede / hangi virajda çıktığı

## 8. Eşikler

Başlangıç değerleri kodun içinde:

- dönüşe giriş: `6°`, 3 kare
- düze dönüş: `3°`, 5 kare
- eğim ortalaması: son 5 kare
- kayıp sonrası kavşak: 12 kare
- düz yol hedefi: `1.5 m`

Simülasyonda erken veya geç dönüyorsa bu sayıları değiştirip tekrar dene. Değiştirdiğin değeri ve sonucu not et.

## 9. Takılırsan

Şunları gönderirsen bakması kolay olur:

- çalıştırdığın komut
- hata mesajı
- `guncelle()` çağrısına verdiğin örnek noktalar
- o karedeki `cikti` değerleri
