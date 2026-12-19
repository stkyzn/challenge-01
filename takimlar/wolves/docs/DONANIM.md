# KROKİ — Donanım Kullanım Rehberi (T3-GEM-O1 / TI AM67A)

Amaç: Kartın her birimini **ölçülebilir bir faydası olduğu yerde** kullanmak ve her kararı sayıyla göstermek.
Kural: Bir işi donanıma taşıdıysan, önce/sonra ölçümünü `docs/olcumler.md`'ye yaz (README'deki "Donanım kullanım haritası" buradan çıkacak).

---

## 1. Donanım haritası

| Birim | Görev | GStreamer / API | Öncelik | Durum |
|---|---|---|---|---|
| **VPU** | H.264 çözme | `v4l2h264dec` | Şimdi | ✅ (H1) |
| **VPAC-MSC** | 512×288'e ölçekleme | `tiovxmultiscaler` | Şimdi | ✅ (H1) |
| **DL ön işleme** | Normalizasyon, tensör | `tiovxdlpreproc` | Segmentasyonla | ➖ Gerek kalmadı: normalizasyon ONNX'e gömülü (tidlOnnxModelOptimize), uint8 girdi; TIDL ağının içinde C7x'te (add_data_convert_ops 3) |
| **C7x+MMA #1** | Zemin segmentasyonu | onnxruntime + `TIDLExecutionProvider` | Segmentasyonla | ✅ 19,9 ms/kare (H3, 5 Ara) |
| **C7x+MMA #2** | 2. model ya da paralel çıkarım | TIDL çok çekirdek seçenekleri (belgeden doğrula) | 14–15 Ara | ⬜ |
| **VPAC-LDC** | Lens bozulması düzeltme | `tiovxldc` | Kalibrasyondan sonra | ⬜ |
| **DMPAC-DOF** | Optik akış → zemin odometrisi | `tiovxpyramid` + `tiovxdelay` + `tiovxdof` | 14–15 Ara | ✅ 8 Ara: odometri akışı 22 ms (LK) → 1,4 ms; ATE 0,95 → 0,50 m (olcumler.md) |
| **VPU (kodlama)** | Pano kaydı H.264 | `tiovxdlcolorconvert` + `v4l2h264enc` + `mpegtsmux` (`src/kroki/kayit.py`) | Demo | ✅ 12 Ara: 1088×576 MPEG-TS (v4l2h264enc EOS iletmiyor → mp4 dizini yazılmıyordu) |
| **Mosaic** | Kamera / maske / kroki panellerini birleştirme | `tiovxmosaic` | Arayüz aşamasında | ⬜ |
| **4× A53** | Çekirdek sabitleme (bkz. bölüm 3) | `os.sched_setaffinity`, `SCHED_FIFO` | IMU ile | ⬜ |
| **SPI + ICM-20948** | Kart IMU'su: eğim/yön (canlı) | `imu/imu-udp` (C, 100 Hz, Mahony AHRS) → UDP 127.0.0.1 → `KartImu` | Canlı düzenek | ✅ 8 Ara: kartta 100,0 Hz, paket yaşı ≤ 10 ms, durgun eğim gürültüsü en çok 0,14° (olcumler.md) |
| **MCU R5F** | IMU'yu Linux'tan bağımsız okuma (1 kHz) + AHRS + RPMsg | Kendi FreeRTOS firmware'imiz `mcu/r5f_imu/` (MCU+ SDK 10.01, MCU_MCSPI0 CS3), köprü `imu/r5f_kopru` → aynı UDP | Teslim | ✅ 19 Ara: kartta çalışıyor; 1000 Hz, sapma en çok 1 µs (yükte de); Linux'ta aynı iş yükte 8,2 ms (FIFO ile 127 µs). Yalnız Linux IPC (haritada 0xA5000000 kullanımı 0). CS0–CS2 EPOL düzeltmesi gerekti (`docs/olcumler.md`) |
| **MCU R5F — öğrenici** | Çalışırken öğrenme: segmentasyon başlığının SGD ile uyarlanması | Aynı firmware, `r5f_ogren.c` (RPMsg uç nokta 15), Linux `src/kroki/ogrenen.py`, C7x tarafı `kroki_seg_ogren` (ağırlık TIDL girdisi) | Teslim | ✅ 19 Ara: kartta R5F = Python (göreli 1,5·10⁻⁸), SGD 2,2 ms/128 örnek, öğrenirken IMU sapması ≤ 6 µs; ayrıntı `araclar/ogrenen/README.md` |
| **GPU** | Kroki çizimi | OpenGL ES (sürücü varsa) | Final | ⬜ |

### Bilerek kullanılmayanlar (README'de gerekçesiyle yaz)
- `tiovxisp`: RAW sensör verisi işler; yalnızca CSI kamerayla anlamlı. Girdimiz işlenmiş H.264.
- `tiovxsde`: Stereo derinlik motoru; iki kamera gerektirir.
- `jpegdec`: Yazılım (CPU) çözücü. Video her zaman H.264 olmalı, MJPEG kullanma.

---

## 2. Hatlar

### 2.1 Video girişi (VPU + MSC) — `VideoSource` `gst` arka ucu ✅ (1 Ara, `src/kroki/sources/video.py`)
```
filesrc ! qtdemux ! h264parse ! v4l2h264dec
  ! tiovxmultiscaler ! video/x-raw,format=NV12,width=512,height=288
  ! tiovxdlcolorconvert ! video/x-raw,format=RGB
  ! appsink name=sink max-buffers=1 drop=true sync=false
```
- `url:` (telefon RTSP): kaynak `rtspsrc location=... latency=100 ! rtph264depay ! h264parse ! v4l2h264dec`
- `tiovxdlcolorconvert` NV12→RGB'yi reddederse geçici olarak `videoconvert` (CPU) kullan ve not düş.
- Python'dan PyGObject `appsink` ile okunur (pip OpenCV'de GStreamer yok).

### 2.2 Segmentasyon ön işleme (hedef)
```
... ! tiovxmultiscaler ! tiovxdlpreproc (mean/scale/RGB/tensör) ! appsink → onnxruntime-TIDL
```
`tiovxdlpreproc` parametrelerini modelin eğitimdeki normalizasyonuyla birebir eşle; TI `edgeai-gst-apps` örneklerinden doğrula.

### 2.3 Optik akış (DOF) (bonus)
```
... ! tiovxpyramid ! tee name=t
t. ! queue ! tiovxdelay ! dof.delayed_sink
t. ! queue ! dof.current_sink
tiovxdof name=dof ! appsink        (görselleştirme: tiovxdofviz)
```
Pad adları ve parametreler sürüme göre değişebilir: `gst-inspect-1.0 tiovxdof` ile doğrula.

**Kartta denendi (8 Ara 2026, SDK 11):** TI öğelerinin hiçbiri GRAY8 üretmiyor (tiovxmultiscaler/tiovx(dl)colorconvert); NV12 →
`videoconvert` → GRAY8 (yalnızca Y düzlemi) → `tiovxpyramid`. Piramit kendiliğinden `levels=1` anlaşıyor; `levels=4` filtresi
tiovxdelay → `dof.delayed_sink` bağlantısında reddediliyor (nedeni açık). 512x288'de çözme+ölçek+piramit+DOF ~93 FPS (`fakesink`).
Çıktı: `application/x-dof-tiovx`, VX_DF_IMAGE_U32, satır dolgusu yok (W*H*4 bayt). Yorum ve doğruluk: `araclar/dof_dogrula.py`, olcumler.md.

**Uyarı:** DOF/TIOVX kullanan süreç `os._exit` ya da `kill -KILL` ile bitirilirse TIOVX kilitlenir: sonraki süreçler
"Unable to init TIOVX module" alır, VPU dmesg'de "result not ready" verir → kart yeniden başlatılmalı. Hattı yarıda NULL'a almak
da takılabiliyor; güvenli yol EOS'a kadar boşaltıp kapatmak.
Kullanım: Zemin bölgesindeki akış vektörlerinden ileri öteleme tahmini + jiroskop yönü → kroki biriktirme.

### 2.4 Tek ekran (Mosaic) (arayüz)
Kamera, maske, kroki panelleri `tiovxmosaic` ile donanımda tek kareye birleştirilir; CPU'da `np.hstack`/`cv2.resize` yapılmaz.

---

## 3. A53 çekirdek planı

| Çekirdek | İş |
|---|---|
| 0 | Linux, ekran / arayüz |
| 1 | Görüntü alma + ana döngü (segmentasyon çağrısı) |
| 2 | IMU süreci (C, `timerfd`, `SCHED_FIFO`, UDP → Python) |
| 3 | Occupancy grid + A* (gerekirse C, `ctypes`) |

- Sabitleme: Python'da `os.sched_setaffinity(0, {n})`, C'de `sched_setaffinity`.
- Ölçüm: Sabitleme açık / kapalı iken IMU örnekleme aralığının jitter'ı (histogram) ve uçtan uca gecikme.

---

## 4. Ölçüm planı (her satır README'de bir tablo/grafik)

| # | Karşılaştırma | Ölçüt |
|---|---|---|
| H1 | Video girişi: VPU+MSC vs `avdec_h264`+`videoscale` (CPU) | FPS, A53 yükü |
| H2 | Ön işleme: `tiovxdlpreproc` vs NumPy/OpenCV | ms/kare |
| H3 | Segmentasyon: TIDL vs `CPUExecutionProvider` | ms/kare, FPS |
| H4 | C7x tek çekirdek vs iki çekirdek | FPS |
| H5 | Lens düzeltme: LDC vs `cv2.remap` | ms/kare |
| H6 | Çekirdek sabitleme açık vs kapalı | IMU jitter, uçtan uca gecikme |
| H7 | Uçtan uca hat: aşama aşama gecikme dökümü | ms |

Araçlar: `fpsdisplaysink` (GStreamer FPS), `top`/`mpstat -P ALL 1` (çekirdek yükü), TI edgeai ortamındaki performans istatistik araçları (C7x / DDR yükü; adını ve kullanımını SDK belgesinden doğrula), Python'da `time.perf_counter()`.

---

## 5. Kurallar
- Değerlendirme (`degerlendir.sh`) internetsiz çalışır ve sadece `test-seti/` görüntülerini okur; donanım hattı orada da kullanılabilir ama kamera/IMU kullanılmaz.
- Donanım eklentisi çalışmazsa **CPU yedeğiyle devam et**, hatayı not et; hattı asla tamamen kırma.
- TI eklenti parametrelerini tahmin etme: `gst-inspect-1.0 <eklenti>` çıktısına bak.
