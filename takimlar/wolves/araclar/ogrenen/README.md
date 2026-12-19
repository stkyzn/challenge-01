# Çalışırken öğrenen model (C7x + DMPAC-DOF + MCU R5F)

Segmentasyon modeli eğitildikten sonra donmuştur; yeni bir mekânda hata yaparsa hep aynı hatayı yapar. Burada model
**kartta, çalışırken, etiketsiz** olarak o mekâna uyarlanır. Öğretmen geometridir: düz zemin optik akışta 8 parametreli
düzlem akışı modeline uyar, engeller uymaz. Bu, modelin kendi kararından bağımsız bir sinyaldir. O kareden çıkan
"kesin zemin / kesin engel" hücreleri, modelin son katmanını küçük adımlarla düzeltir.

| Çekirdek | Ne yapar | Kod |
|---|---|---|
| **C7x/MMA (TIDL)** | Segmentasyon + **ağırlıkları çalışma anında girdi olarak alan** başlık: `fark = Conv_birler(F ⊙ w) + b`. Ek çıktılar: 2×2 havuzlu özellikler (304×36×64; tam boy 11 MB her karede A53'e taşınınca uygulama 29 → 16 FPS düşüyordu) ve orijinal logitler. Hepsi C7x'te, CPU 0 düğüm | `grafik_yap.py`, `tidl_derle_ogren.py` → `model/kroki_seg_ogren.onnx`, `model/artifacts_ogren2/` |
| **DMPAC-DOF** | Ardışık karelerin yoğun optik akışı (uygulamada; `kart_ogren.py` ölçümünde DOF yerine OpenCV DIS) | `src/kroki/sources/video.py`, `ogrenen.dof_hucre_akisi` |
| **A53** | 72×128 hücrede düzlem akışı kestirimi, artık → sahte etiket; özellikleri int8'e çevirip R5F'e yollar | `src/kroki/ogrenen.py` (`sahte_etiket`, `CanliOgrenme`) |
| **MCU R5F (kendi firmware'imiz)** | Çevrimiçi öğrenici: lojistik kayıp, SGD, ilk ağırlığa L2 bağ, izdüşüm (kayma freni), kendini denetleme. IMU görevinin altında öncelikte, aynı firmware'de | `mcu/r5f_imu/r5f_ogren.c`, protokol `r5f_ogren_protokol.h` (RPMsg uç noktası 15) |

Jüri değerlendirmesi (`degerlendir.sh`) bu sistemi **kullanmaz**: orijinal `model/kroki_seg.onnx` + `model/artifacts/` değişmez.
Uygulamada: `python3 -m kroki.app --source file:… --imu kart --ogren r5f` (önce `sudo bash mcu/r5f_imu/r5f.sh yukle`).

## Kurallar (hepsi kodda; benzetim ve R5F birebir aynı)
- Sahte etiket: model zemin dediği hücrelerde sağlam en küçük karelerle 8 parametre → artık `r`, beklenen akış `bek`.
  Eşik `t = 0,6 + 0,35·bek`. Yeterli paralakslı (`bek > 1,5`) hücrelerde `r < 0,5·t` → zemin, `r > 2·t` → engel.
  Robot neredeyse duruyorsa (`medyan bek < 0,3`) etiket yok.
- Kare başına en çok 128 örnek, karar sınırına yakın (|logit farkı| küçük) hücreler öncelikli; özellikler satır başına int8.
- R5F'te güncelleme: `w ← w − 0,002·(∇lojistik + 0,01·(w − w0))`, ardından `|w − w0| ≤ 0,5·|w0|` izdüşümü.
- Önce tahmin, sonra öğren: her kare, yalnız önceki karelerden öğrenilmiş ağırlıkla tahmin edilir (dürüst ölçüm).
- Kendini denetleme: R5F, güncellemeden önce yeni (henüz öğrenmediği) örneklerde hem `w` hem `w0` isabetini ölçüp yollar.

## Sonuçlar

**Ayar ve sınama ayrı:** hiperparametreler TUM pioneer_360'ta seçildi (eğitimde yok, yalnız doğrulamada). Sınama
fr1_floor'da (eğitimde yok) tek bir ayarla yapıldı. Etiketler yalnız ölçümde kullanıldı.

| Dizi | Model mIoU | Çalışırken öğrenen | Tehlikeli (engel→zemin) |
|---|---|---|---|
| fr1_floor, 607 kare (PC benzetimi, DIS akışı) | 0,8387 | **0,8433** (+0,0046; dizinin 2. yarısında +0,0073) | %3,09 → %3,52 |
| test-seti, 304 kare (fr1_floor'un 2 karede biri) | 0,8354 | **0,8436** (+0,0082) | %2,92 → %3,76 |
| pioneer_360, 831 kare (ayar dizisi; model zaten 0,997) | 0,9969 | 0,9968 (±0) | %0,21 → %0,28 |
| üst sınır: gerçek etiketle öğrenme (fr1_floor) | 0,8387 | 0,858–0,879 | artıyor |

**Kartta, MCU R5F (19 Ara 2026):** fr1_floor sahte etiketli örnek akışı (59 güncelleme × 128 örnek) gerçek R5F'e
oynatıldı (`r5f_dogrula.py`). R5F ağırlıkları Python sürümüyle göreli **1,5·10⁻⁸** içinde aynı. R5F'in öğrendiği
ağırlıklarla fr1_floor mIoU **0,8387 → 0,8433** (benzetimle aynı). SGD süresi **2,2 ms** (128 × 304, R5F 800 MHz,
float32). Linux'tan gidiş-dönüş (128 örnek yolla + SGD + ağırlığı al) 13,7 ms. Öğrenme sırasında aynı firmware'deki
1 kHz IMU örneklemesinde en büyük sapma 6 µs, >50 µs sapma 0. Kendini denetleme: yeni örneklerde isabet `w` 0,733,
`w0` 0,718.

**Kartta uçtan uca (19 Ara 2026, `kart_ogren.py`, test-seti 304 kare, C7x TIDL 8 bit + MCU R5F):**

| | mIoU | Tehlikeli |
|---|---|---|
| Uyarlanan başlık, öğrenme kapalı (w = w0; kontrol) | 0,8421 | %3,74 |
| **Çalışırken öğrenen (78 R5F güncellemesi)** | **0,8499** (+0,0078) | %5,18 |
| (Aynı derlemenin kendi ArgMax çıktısı) | 0,8257 | %2,58 |
| (Jüri modeli, ayrı derleme, `olcum/calistir.py`) | 0,8442 | — |

Öğrenmenin kartta kattığı +0,0078, PC'deki +0,0082 ile aynı. Kontrol satırıyla ArgMax satırı arasındaki fark
öğrenmeden gelmiyor: logit farkı büyütülüp eşiklenince (ArgMax yerine) böyle çıkıyor. Kare başına C7x 25,4 ms (öğrenme
modelinin tüm çıktılarıyla). Bu betikte akış DIS ile A53'te hesaplanıyor (127 ms); sahte etiket 55 ms, R5F gidiş-dönüş 22 ms.

**Uygulamada (DMPAC-DOF, `--ogren r5f`, fr1_floor videosu, 25 s):** öğrenmesiz model 26,9 FPS. Öğrenme modeli yüklü
ama öğrenme yokken 22,6 FPS. Öğrenme 2 Hz'de açıkken 16,1 FPS; 36 güncelleme, R5F SGD 2,2 ms. Özellikler tam boy
çıkarken (11 MB) bu değerler 16,5 / 11,3 FPS idi; 2×2 havuzla düzeldi.

**Kartta bulunan hatalar:** (1) R5F FreeRTOS'ta FPU yazmaçları yalnız `portTASK_USES_FLOATING_POINT()` çağıran
görevlerde saklanır. Çağrılmadığı için IMU görevi (AHRS) araya girince öğrenicinin float hesabı bozuluyordu: R5F ile
Python arasındaki ağırlık farkı %290'dı, düzeltmeden sonra 1,5·10⁻⁸. (2) Bu grafikte TIDL'in 16 bit katman listesi
(`output_feature_16bit_names_list`) derleyiciyi çökertiyor (çıkış 139); başlık 8 bitte kaldı. TIDL ile float
arasında karar uyumu %98,3–99,5. (3) Uygulamada IMU geçmişi (deque) üzerinde yarış vardı (eski hata, yükte ortaya
çıktı); düzeltildi.

## Sınırlar (dürüstçe)
- Kazanç küçük: yaklaşık +0,005–0,008 mIoU. Tehlikeli hata PC'de 0,4–0,8 puan, kartta (8 bit) 1,4 puan artıyor;
  öğrenen başlık daha çok "kaçan zemini" geri kazanıyor. Robot güvenliği öncelikliyse engel etiketlerine daha
  büyük ağırlık vermek gerekir (benzetimde denendi, tamponsuz durumda etkisi küçük). Model zaten çok iyiyse (pioneer_360) kazanç yok, zarar da yok.
- Sahte etiket isabeti fr1_floor'da 0,89, pioneer_360'ta 0,77; darboğaz bu. Tekrar tamponu (eski örneklerle
  yeniden eğitim) yanlış etiketleri ezberleyip modeli bozdu (tehlikeli %19), bu yüzden kullanılmadı.
- `kart_ogren.py` ölçümünde akış DOF değil DIS (A53). Uygulamada (`--ogren`) DOF kullanılır, ama DOF ile etiketli
  mIoU ölçümü henüz yok (test-seti video değil, tek tek kareler).
- Öğrenme uygulamayı 26,9 → 16,1 FPS'e düşürüyor (A53'te sahte etiket ve özellik taşıma); bu yüzden varsayılan kapalı.

## Yeniden üretme
```bash
P=~/Projects/egitim-venv/bin/python
$P cikar.py ~/Projects/veri/test_tum/fr1_floor --atla 455:530 --cikti /tmp/ogren/kare     # özellik + akış + artık
$P benzet.py /tmp/ogren/kare --secim sinir --oran 0.002 --r5f-kurali --akis-yaz /tmp/akis_fr1.npz
$P grafik_yap.py                                                                           # C7x modeli
TIDL_TOOLS_PATH=~/Projects/tidl_tools_11_00_06_00/tidl_tools ~/Projects/tidl-venv/bin/python tidl_derle_ogren.py
# kartta (root + /opt/t3-edgeai-env, r5f.sh yukle sonrası):
python3 araclar/ogrenen/r5f_dogrula.py /tmp/akis_fr1.npz --cikti /tmp/r5f_agirlik.npz
python3 araclar/ogrenen/kart_ogren.py test-seti --artifacts model/artifacts_ogren2
```
