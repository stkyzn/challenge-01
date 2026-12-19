# Donanım ölçümleri

## H1 — Video girişi: VPU+MSC vs CPU (2026-12-01)

Video: `pioneer_360.mp4` (640×480, H.264 High, 30 FPS, 40,8 s ≈ 1225 kare). Çıktı: 512×288 RGB.
Betik: `araclar/h1_olc.py` (`hw` / `cpu`). Her hat 3 kez, **sırayla** (aynı anda tek GStreamer/VPU süreci), `sync=false` (hız sınırı yok).

| Hat | FPS (ort.) | Süreç CPU (A53, %; 100 = 1 çekirdek) | Sistem A53 yükü (%) | A53 ms/kare | 30 FPS'te A53 yükü (türetilmiş) |
|---|---|---|---|---|---|
| **Donanım:** `v4l2h264dec` (VPU) → `tiovxmultiscaler` (MSC) → `tiovxdlcolorconvert` | 133,5 (`fpsdisplaysink`) | 86 | 104 | 6,4 | ~%19 (1 çekirdeğin) |
| **CPU:** OpenCV FFmpeg `VideoCapture` → `cv2.resize` → `cvtColor` (4 iş parçacığı) | 150,6 | 364 | 367 | 24,2 | ~%73 (1 çekirdeğin) |

Sonuç: Kare başına A53 maliyeti donanım hattında **~3,8× daha düşük** (6,4'e karşı 24,2 ms). Ham FPS'te CPU hattı biraz önde, ama bunun için 4 çekirdeğin hepsini dolduruyor. Donanım hattında A53'ün ~%75'i boşta kalıyor ve bu pay segmentasyon/planlama için kullanılabilir.

Notlar:
- **CPU karşılaştırmasında plandaki `avdec_h264`+`videoscale` kullanılamadı:** kartta `gst-libav` yok, GStreamer'da yazılım H.264 çözücü bulunmuyor. Sistem paketi kurmamak için CPU tarafında, `VideoSource` `cv` arka ucunun kullandığı OpenCV/FFmpeg yolu ölçüldü.
- Tek başına `v4l2h264dec ! fakesink` 1,5 s sürüyor (~800 FPS). `tiovxmultiscaler` eklenince süre 7,7 s'ye çıkıyor. Donanım hattındaki ~%86'lık A53 yükü büyük olasılıkla VPU ile TIOVX arasındaki tampon kopyasından geliyor (doğrulanmadı). Sıfır kopya (dmabuf) seçenekleri `gst-inspect-1.0` ile incelenecek.
- 30 FPS sütunu ölçülmedi; ms/kare × 30 ile hesaplandı.
- "Sistem" sütunu `/proc/stat` farkı, "Süreç" sütunu süreç (ve alt süreçleri) için user+sys süresidir. C7x/MSC/VPU yükü bu sütunlara dahil değildir.

## VideoSource `gst` arka ucu — kartta uçtan uca (2026-12-01)

`python3 -m kroki.tools.show --source file:/home/gemstone/videolar/pioneer_360.mp4 --headless --sure 20` (`auto` → `gst`; VPU → MSC → `tiovxdlcolorconvert` → appsink `sync=true`, PyGObject).

| Ölçüt | Değer |
|---|---|
| Kaynak / işlenen FPS | 30,0 / 30,0 (ilk saniye hat açılışı hariç) |
| Atlanan kare | 0 (566 kare) |
| Kare yaşı (appsink → tüketici) | ort. 2,3–2,5 ms, maks. 3,7 ms |
| Kapanış | `--sure` ile ve `timeout -s INT 30` (SIGINT) ile temiz; geride süreç kalmıyor |

Karşılaştırma: PC'de cv arka ucu (`file:`) 30 FPS, kare yaşı ort. ~2 ms.

## CsvImu — TUM ivmesinin karelere hizalanması (2026-12-01)

Zincir: medya zamanı (gst: buffer PTS, cv: `POS_MSEC`) → kare no = round(t·30) → `rgb.txt` damgası → `accelerometer.txt` enterpolasyonu (`src/kroki/sources/imu.py`).

| Ölçüt | Değer |
|---|---|
| mp4 kare = `rgb.txt` satırı | 1225 = 1225. Örnek karelerde (0, 300, 612, 900, 1224) mp4 karesi beklenen PNG ile eşleşti. Kare 1'de sahne durağan olduğu için komşu kareler ayırt edilemiyor |
| İvmeölçer satır hızı | ~492 Hz (35 825 satır). Değerler ise ~200 Hz'de değişiyor (aşağıya bkz.) |
| Kare ↔ en yakın IMU örneği | ort. 0,73 ms, maks. 2,74 ms |
| Kartta, gst, kare atlatmalı (`--gecikme 0.07`, 76 kare atlandı) | Kare no her zaman PTS ile tutarlı (ör. 2,167 s → kare 65) |

**Dikkat (çözüldü, aşağıdaki VFR bölümüne bkz.):** TUM kareleri ~17 Hz'de çekilmiş (aralık ort. 58,9 ms), mp4 ise 30/1 kodlanmış. Video gerçek zamandan **~1,77× hızlı** oynuyor (40,8 s ↔ 72,1 s, son karede +31 s). Bu yüzden hizalama medya zamanıyla değil kare no ile yapılmalı. Gerçek zamanlı demo ya da tutum filtresinin Δt'si için TUM damgaları kullanılmalı.

### accelerometer.txt: birim, hız, eksenler (kaynaklı doğrulama, 1 Ara)

| Özellik | Resmi kaynak | Veriden ölçülen |
|---|---|---|
| Biçim | Dosya başlığı: `# timestamp ax ay az`. [file_formats](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/file_formats) sayfası accelerometer.txt'yi tanımlamıyor; yalnızca bag için "/imu (sensor_msgs/Imu), contains the accelerometer data from the Kinect" diyor | — |
| Birim | `sensor_msgs/Imu.msg`: "Accelerations should be in m/s^2 (not in g's)" | \|a\| medyan 9,49, ort. 9,54 m/s² → m/s² ile tutarlı. Nicem adımı 0,048 m/s² |
| Örnekleme hızı | **Belgelenmemiş.** Ana sayfa yalnızca görüntü için "full frame rate (30 Hz)" diyor | Satırlar ~492 Hz (dt medyan 1,2 ms), değer değişimi ~200 Hz (medyan 4,6 ms). Satırların çoğu tekrar |
| Görüntü hızı | "30 Hz" (nominal) | `rgb.txt` ort. 58,9 ms (~17 Hz) → Kinect kare düşürmüş. Süre 72,1 s (download sayfası: 72,75 s) |
| Eksenler | **Belgelenmemiş** (bag'deki `header.frame_id` txt'ye aktarılmamış) | Durgun vektör ≈ (0,04; 0,98; −0,15): kamera optik çerçevesinin +y'si yönünde (y görüntüde aşağı; file_formats'taki Y = (v−cy)·Z/fy). Groundtruth'taki dünya-aşağı (gt z ekseni dikey: z aralığı 0,056 m, kamera yüksekliği +0,56 m) ile medyan 14,7° fark var, fark büyük ölçüde y–z düzleminde (gt +5,5°, ivme −8,6°) |
| x/z işaretleri | — | **Belirlenemedi:** dizide eğim değişimi <1°. 1 s ortalamalı korelasyonlar +0,23 / +0,17 / −0,18 |

Sonuç: Birim kesin. Hız ve eksenler belgelenmemiş, yukarıdakiler ölçüm. İvme çerçevesi kamera optik çerçevesiyle aynı varsayılamaz. Tutum aşamasında sabit sapma (~15°) groundtruth'a göre kalibre edilmeli.

## Test videosu gerçek hıza çevrildi: VFR (2026-12-01)

Eski `pioneer_360.mp4` 30/1 sabit hızla kodlanmıştı. Kinect ~17 Hz'de kayıt yaptığı (kare düşürdüğü) için video ~1,77× hızlı oynuyordu. Bu dosyanın yeni adı `pioneer_360_cfr30.mp4` (H1 ölçümü onunla yapıldı). Yeni `pioneer_360.mp4`, `araclar/tum_vfr_mp4.py` ile üretildi: ffmpeg concat + kare başına `duration`, `option framerate 90000`, `-fps_mode passthrough`, libx264 High, **B-kare yok** (`-bf 0`), zaman tabanı 1/90000.

| Ölçüt | PC (ffprobe / OpenCV) | Kart (`v4l2h264dec` → MSC → colorconvert) |
|---|---|---|
| Kare sayısı | 1225 = `rgb.txt` | 1225 |
| \|PTS[i] − (t[i] − t[0])\| | maks. 0,006 ms | maks. 0,05 ms, PTS'ler sıralı |
| Kare i ↔ PNG i | 1225 karenin hepsinde `frame_of` = i. Ort. mutlak fark 1,47 / 255 | — |
| `show --imu`, gst | — | Kare 0'dan başlıyor, `pts_hata` ≤ 0,005 ms, kayıttaki gibi değişken 15–25 FPS. `--gecikme 0.1` ile 65 kare atlandı, hizalama doğru kaldı |

Karşılaşılan iki sorun ve çözümleri:
1. Concat, PNG'leri varsayılan 25 FPS image2 olarak açıyor ve PTS 40 ms'nin katlarına yuvarlanıyordu (hata ≤ 20 ms). Çözüm: dosya başına `option framerate 90000`.
2. B-kareli dosyada kartta PTS'ler +69 ms kaymıştı (mp4 edit list, ≈ 2 kare) ve hattın başında tekrarlı/sırasızdı. Çözüm: `-bf 0`. Ayrıca `GstVideoSource` PTS'yi `segment.to_stream_time` ile akış zamanına çeviriyor.

`CsvImu` artık sabit FPS varsaymıyor: kare no = PTS'ye en yakın `t[i] − t[0]`. Fark, en kısa kare aralığının yarısını (5,5 ms) aşarsa uyarı veriyor; eski 30 FPS'lik dosya bu yüzden uyarı üretir. cv arka ucu da dosyayı PTS'ye göre gerçek zamanlı oynatıyor (OpenCV `POS_MSEC` VFR'de gerçek PTS'yi veriyor, doğrulandı).

## Kamera–IMU kalibrasyonu (2026-12-01)

Amaç: ham ivmeyi kamera optik çerçevesine çeviren sabit dönüş `R_cam_imu`. Sonuç `config/kroki.yaml` → `imu_kalibrasyon`, betik `araclar/kamera_imu_kalib.py`.

**Yöntem**
1. Referans: `groundtruth.txt` (mocap, 100 Hz). Kamera çerçevesindeki dünya-aşağı yönü: `R_wcᵀ·(0, 0, −1)`.
   Dünya z'nin dikey ve yukarı olduğunun dayanakları:
   - Hareket düzlemsel (z aralığı 0,056 m).
   - Kamera yüksekliği +0,56 m.
   - Görüntü dik: zemin altta, duvar dibi görüntü merkezinin üstünde, yani kamera aşağı bakıyor; gt de +5,5° aşağı diyor.
   Kamera çerçevesi: x sağ, y görüntüde aşağı (file_formats'taki Y = (v−cy)·Z/fy), z ileri. Yinelenen 3 gt damgası atıldı.
2. İvme her gt anında 0,5 s pencereyle ortalandı.
3. Durağana yakın anlar seçildi: \|\|a\| − g_medyan\| < 0,3 m/s² ve gt'den türetilen kamera ivmesi < 0,3 m/s². 21 559 anın 19 837'si kaldı.
4. Ortalama ivme yönünü ortalama dünya-aşağı yönüne çeviren **en küçük dönüş** (Rodrigues; eksen a×b) hesaplandı.

**Sonuçlar**

| Ölçüt | Değer |
|---|---|
| Dönüş açısı | **14,13°**. Kamera çerçevesindeki ekseni (0,993; −0,018; 0,117), yani neredeyse tamamen x etrafında: öne/arkaya eğim sapması |
| İvme ↔ gt-aşağı açısı, öncesi | medyan 14,26°, %95 16,02° |
| İvme ↔ gt-aşağı açısı, sonrası | medyan **1,14°**, %95 **2,71°** |
| Kararlılık: ilk yarı ile ikinci yarı dönüşleri arasındaki fark | 0,39° |
| Eğim (z/y, x/y açısı) | ham ivme −8,54° / 2,06°; gt 5,50° / 0,41°. Düzeltilmiş ivme tanım gereği gt ortalamasına eşit, yani bu satır doğrulama değil |
| İvme–gt saat ofseti | **Belirlenemedi.** −0,5…+0,5 s taramasında kalan açı 1,13–1,17° arasında, belirgin bir minimum yok (eğim değişimi çok küçük) |

**Sınırlar (açıkça)**
- **2 serbestlik derecesi:** Yalnızca ivme yönünü yerçekimine çeviren eğim kısmı kalibre edildi. Yerçekimi ekseni etrafındaki 3. bileşen **0 kabul edildi**, çünkü pioneer_360'ta eğim <1° değiştiği için gözlenemiyor (3B Kabsch denemesi anlamsız 128° vermişti). Gerçek montajda bu eksen etrafında bir dönme varsa, kamera eğildiğinde eğim ile yuvarlanma birbirine karışır ve eğim açısıyla orantılı ek hata oluşur. pioneer_360'ta eğim neredeyse sabit olduğundan bu dizi için etkisi küçük.
- Kalan 1,1° medyan açı büyük ölçüde titreşim ve gürültü (0,5 s ortalamada). gt eğiminin kendi std'si de ~0,7°.
- Kalibrasyon, mocap'in kamera optik merkezi kalibrasyonunun doğru olduğunu varsayar (TUM'un sağladığı `/Kinect → /openni_camera` dönüşümü).
- 3 serbestlik dereceli doğrulama (ör. `fr2/rpy`): isteğe bağlı, final aşaması (`ILERLEME.md`).

## Açık konular
- **VPU→MSC tampon kopyası (ertelendi, 1 Ara):** Donanım hattı 30 FPS'te sorunsuz, ancak A53 yükü ~%86 (1 çekirdek, `sync=false`). Olası neden: `v4l2h264dec` ile `tiovxmultiscaler` arasındaki kopya. Sıfır kopya (dmabuf) seçenekleri `gst-inspect-1.0` ile incelenecek. Acil değil, optimizasyon.

## TIDL zemin modeli kartta (5 Ara 2026)
- Model: `model/kroki_seg.onnx` (deeplabv3plus_mobilenetv2_tv_edgeailite, 512×288, uint8 girdi/çıktı) + `model/artifacts/`.
- Derleme: edgeai-tidl-tools **11_00_06_00** (AM67A), 12 kalibrasyon karesi × 5 tekrar (zaman baskısı; kural 50–100 kare → yeniden derlenecek). 124/124 düğüm C7x/MMA, CPU 0.
- 11_00_08_00 ile derlenen ağ kartta açılmadı (`TIVX_CMD_NODE_CREATE failed`, kernel com.ti.tidl). Kart C7x yazılımı RTOS 11_00_00_06; ağ başlığı tarihi kart model_zoo'sunda 0x20250429 (11_00_06_00), bizimkinde 0x20250630. 11_00_06_00 ile uyumlu.
- PC öykünmesi (10 doğrulama karesi): float 99,37 % / TIDL 99,34 % mIoU.
- Kartta `canli.py` (gst kaynağı pioneer_360.mp4, 10 sn): **TIDL model 19,9 ms/kare** (maks 20,4), kare işi 20,9 ms, kaynak hızında 15–25 FPS, atlanan 0. Aynı model yalnız ARM CPU: 750–820 ms/kare (1,3 FPS) → ~38× hızlanma.
- Not: kart bir açılışta virtio2 (c7x_2) rpmsg_chrdev kanalını oluşturmadı → TIOVX IPC init hatası, gst hattı takıldı; güç kesip açınca düzeldi.

## Kuş bakışı (IPM) mesafe doğrulaması (7 Ara 2026)

Araç: `araclar/ipm_dogrula.py` (D4'ün veri seti sürümü). Otomatik etikette zemin olan ve Kinect derinliği olan her piksel için
gerçek yatay uzaklık (derinlik → 3B nokta, IMU aşağı yönüne dik bileşen) ile IPM tahmini (`geometry.KusBakisi.zemine`,
yalnızca IMU eğimi + h = 0,60 m) karşılaştırıldı. Her dizide eşit aralıklı 60 kare, ROS iç parametreleri (525, 525, 319,5, 239,5).

| Durum (pioneer_slam2) | 1–2 m | 2–3 m | 3–4 m | 4–5 m | |hata| medyanı |
|---|---|---|---|---|---|
| Eğim derinlik düzleminden (IPM kodunun üst sınırı) | 0,5 % | 0,6 % | 0,9 % | 1,3 % | → geometri kodu doğru |
| IMU, tau 0,1 s | 6,6 % | 11,7 % | 18,0 % | 23,2 % | sistematik + (uzak tahmin) |
| IMU, tau 1 s | 4,9 % | 8,3 % | 11,9 % | 14,1 % | |
| IMU, tau 1 s + zemin düzeltmesi | 3,2 % | 5,3 % | 8,0 % | 9,1 % | |

- IMU aşağı yönü ile derinlikten oturtulan zemin normali arasında dört dizide de aynı eksende (kamera x, öne eğilme) ~0,6–1,0° sabit kayıklık var. 1 Ara kalibrasyonu mocap dikeyine göre yapılmıştı; zemin normali mocap dikeyinden ~1° farklı (otomatik_etiket.py de "düzlem–gt dikeyi medyan 1,2°" bulmuştu).
- Düzeltme yalnızca **pioneer_360**'tan ölçüldü (0,98°, `config/kroki.yaml → zemin_duzeltme`) ve diğer üç dizide sınandı (4–5 m |hata| medyanı): slam 10,4 → 7,9 %, slam2 14,1 → 9,1 %, slam3 9,7 → 7,9 %. 1–2 m'de 2,5–3,2 %.
- Kalan hata: robot hızlanırken ivmeölçerin yerçekimi dışı ivmeyi eğim sanması (jiroskop yok). tau taraması (0,1/0,5/1/2/4 s): 1 s'den sonra kazanç küçük → `Tutum` varsayılanı tau = 1 s.
- Hedef (KROKI_TALIMATLAR bölüm 5: 1–4 m'de ≤ %10) bu veride sağlanıyor. Gerçek şeritmetre deneyi (D4) değil; kart/telefon düzeneğinde ayrıca ölçülmeli.
- Görsel: `src/kroki/tools/kusbakisi.py` → `~/Projects/videolar/pioneer_360_kusbakisi.mp4` (kamera + maske + ayak izi | 5 cm grid). pioneer_360'ta eğim medyan +6,5° (p5 +5,0, p95 +7,3), yuvarlanma ~0°.

## Zemin düzlemi görsel odometrisi — ilk prototip (7 Ara 2026)

`src/kroki/odometry.py` + `araclar/odometri_dogrula.py`. Zemin maskesindeki köşe noktaları → OpenCV LK optik akış (ileri–geri süzgeç)
→ IMU eğimiyle zemine izdüşüm (h = 0,60 m, ölçek gerçek) → RANSAC 2B katı dönüşüm → fiziksel süzgeç (vmax 1,2 m/s, wmax 120°/s,
iç nokta ≥ 12 ve ≥ %50; reddedilirse sabit hız). Kareler 512x288 (kart geometrisi), maske model/kroki_seg.onnx (CPU).
Gerçek: TUM mocap kamera konumu; ATE = 2B katı hizalama (ölçeksiz) sonrası konum RMSE. Döngü kapatma yok.

| Dizi | Kare (Hz) | Gerçek yol | Toplam dönüş | ATE RMSE | ATE / yol | Son yaw hatası |
|---|---|---|---|---|---|---|
| pioneer_360 | 1225 (17) | 16,3 m | 937° | 0,82 m | 5,0 % | +13,6° |
| pioneer_slam | 2921 (19) | 41,1 m | 2240° | 0,84 m | **2,0 %** | +34,6° |
| pioneer_slam2 | 2113 (18) | 21,8 m | 1498° | 1,10 m | 5,1 % | +82,6° |
| pioneer_slam3 | 2544 (23) | 18,8 m | 1502° | 1,47 m | 7,8 % | −77,1° |

- Baskın hata **yaw sürüklenmesi** (dönüşler çok: 900–2200°). TUM'da jiroskop yok; kart IMU'sunda (ICM-20948) jiroskop var → canlı düzenekte yaw jiroskopla birleştirilmeli.
- Tahmini yol uzunluğu gerçekten %27–80 fazla: kare başı küçük titreşimler toplanıyor (ATE'yi etkilemiyor; ölçek hatası değil).
- Reddedilen adım %10–18 (çoğu hızlı dönüşte zemin dokusu bulanık).
- Çizimler: `~/Projects/videolar/odometri_<dizi>.png`.
- Sonraki iyileştirmeler: anahtar kareye göre izleme (ardışık kare yerine), kartta DMPAC-DOF ile yoğun akış, jiroskop füzyonu.

## Kroki hafızası + A* — ilk uçtan uca çalıştırma (7 Ara 2026, PC)

`src/kroki/occupancy.py` (log-odds, 20×20 m, 5 cm, boş −0,4 / dolu +0,85, ±4; boş hücre menzili 4 m), `src/kroki/planner.py`
(mesafe dönüşümü, r_robot 0,25 m, c = 1 + 10·exp(−d/0,3), bilinmeyen ×4 pahalı ya da yasak, 8 komşulu A*, bilinen bölge + 1 m
pay ile kırpma; keşif hedefi; yön önerisi), `src/kroki/tools/kroki_demo.py` (pano video).

- Sentetik oda (6×6 m, duvarda 75 cm kapı): yol kapıdan geçiyor, engele en yakın 0,40 m, 77 ms; kapı kapalıyken "yol yok".
- pioneer_slam (2921 kare, hedef = başlangıç noktası): PC ortalamaları — model 22–24 ms (CPU), odometri + IPM + kroki 4,6–25 ms,
  A* 87–109 ms (her 10 karede bir). Kartta A* ARM'da birkaç kat yavaş olacak → app.py'de ayrı iş parçacığı ya da 10 cm planlama gridi.
- Görsel: `~/Projects/videolar/kroki_slam_odo.mp4` (zemin odometrisi) ve `kroki_slam_gt.mp4` (mocap, karşılaştırma). Mocap'li
  krokide kasalar keskin; odometrili krokide yaw sürüklenmesi nedeniyle engeller bulanık/çift, ama yol planı tutarlı.

## A* C çekirdeği ve app.py (7 Ara 2026, PC)

- `src/kroki/c/astar.c` (ctypes; `araclar/c_derle.sh`, .so git dışında, yoksa Python'a düşer). 300×300 sentetik grid (engel + %15 bilinmeyen),
  aynı yol ve maliyet (908,564): **Python 250 ms → C 7,1 ms (35×)**, maliyet haritası dahil. Kartta (A53) ölçülecek.
- `src/kroki/app.py` PC'de (CPU modeli, pioneer_360.mp4 + TUM ivme): kaynak hızında 16–18 FPS, model 8–10 ms, tutum+IPM+odometri+kroki
  13–22 ms, pano 7 ms, A* (ayrı iş parçacığı) 4–14 ms. Kartta ölçülecek (TIDL + ARM).

## app.py kartta ilk uçtan uca ölçüm (7 Ara 2026, T3-GEM-O1)

pioneer_360.mp4 (17 FPS kaynak) + TUM ivme, `--yayin 8080` (pano dahil), 60 sn; model TIDL (124/124 C7x, yeni artifacts).
Aşama süreleri ms/kare (1 sn ortalamaları, kararlı bölge). Darboğazlar kartta `python3 -m cProfile` ile bulundu.

| Adım | FPS | model | kroki (tutum+odometri+IPM+grid) | pano | A* (ayrı iş parçacığı) |
|---|---|---|---|---|---|
| İlk hâl | 0,3 | 20 | ~3000 | 65–80 | 35–60 (Python!) |
| `CsvImu.accel_at` kare başına tek vektörel çağrı (önce her 5 ms IMU adımında 3× `np.interp`, ~1,4 ms/çağrı; kare atlandıkça adım sayısı büyüyüp kendini besliyordu) | 0,6–1,9 | 20–36 | 230–1200 | 75–500 | 2800–5200 |
| aarch64 `.so` geri (rsync `--delete` siliyordu → A* Python'a düşüp GIL'i tutuyordu) | 2,4–6,4 | 20 | 60–310 | 80 | 75–280 |
| RANSAC (`odometry.katı_2b`) vektörel: 200 aday tek (200×N) matrisle (Python döngüsü ~250 ms/çağrı) | **5,2–5,9** | 20 | **70–90** | 80 | 55–70 |

- RANSAC değişikliği doğruluğu değiştirmedi: pioneer_360 ATE 0,821 → 0,826 m (örnekleme farkı); sentetik %30 aykırıda dönüşüm tam bulundu.
- Kalan: kroki 70–90 ms (cProfile: goodFeaturesToTrack ~19 ms, LK ~12 ms, izdüşüm/grid), pano 80 ms (yalnızca görüntüleme).

8 Ara, iş parçacıklarına bölme + seyreltme (aynı video, 60 sn, `--yayin 8080`): model ayrı iş parçacığında (n+1. kare n. kare işlenirken),
pano ayrı iş parçacığında en çok 8 Hz, izdüşüm+grid+plan girdisi 3 karede bir, köşe araması %34 karede (995 karede 341).

| | FPS | atlanan (60 sn) | model | odo (IMU+odometri) | kroki (3 karede bir) | pano (ayrı iş p.) | A* |
|---|---|---|---|---|---|---|---|
| 7 Ara (sıralı) | 5,2–5,9 | 652 | 20 | (kroki içinde) | 70–90 | 80 | 55–70 |
| **8 Ara** | **12,6–15,7** | **88** | 23–25 | 51–72 | 22–29 | 104–125 | 54–86 |

- Ana döngü artık odometriyle sınırlı (~60 ms; PC'de ~4 ms). Paralel iş parçacıkları (pano, A*) A53 çekirdekleri/GIL için yarıştığından
  odometri ve pano tek başına ölçülenden yavaş. Sonraki adım: optik akışı DMPAC-DOF'a taşımak.

### Odometri: köşe noktası araması her karede değil (8 Ara 2026, PC, `araclar/odometri_dogrula.py`)

İzlenen noktalar sonraki adımın başlangıcı; hâlâ aşındırılmış zemin maskesinde olanlar tutulur. Sayıları **son aramada bulunanın**
`yenile_oran` katının altına düşünce `goodFeaturesToTrack` yeniden çalışır (sabit 300×oran eşiği dokusuz zeminde her karede tetikleniyordu:
arama 300 nokta bulamıyor).

| yenile_oran | pioneer_slam ATE | arama | pioneer_360 ATE | arama |
|---|---|---|---|---|
| izleme yok | 0,840 m | %100 | 0,811 m* | %100 |
| 0,5 | 1,414 m | %15 | – | – |
| 0,7 | 0,880 m | %24 | 1,074 m | %23 |
| **0,8 (varsayılan)** | 0,951 m | %35 | 0,794 m | %33 |

\* RANSAC vektörel sürümle 0,826 m (örnekleme farkı). Sonuçlar diziden diziye oynak (izleme kaymayı rastgele etkiliyor);
0,8'de iki dizinin toplam ATE'si +%6, köşe aramalarının ~%65'i kalkıyor.

## 8 Ara 2026: odometri DMPAC-DOF'a taşındı, kapasite 30 FPS kaynakta tavanda

**Darboğaz dökümü (kartta, LK, aşama sayaçları `ZeminOdometri.sure`):** IMU 2,9 · hazırlık 9,8 (köşe arama yapılan karede 20) · LK ileri+geri 20,5 ·
zemine 3,9 · RANSAC 7,4 ms. Kartta tek başına: LK 100 nokta tek yön 5 ms (piramit kurma 2,4 ms/görüntü), goodFeaturesToTrack 17,7 ms.
OpenCV 4.5.4 Python bağlaması hazır piramit almıyor (piramit yeniden kullanımı ancak C++'ta; kazanç ≤ ~6 ms → yapılmadı).

**Pano:** kroki_ciz 31 + pano 51 + JPEG 26 ms. Ayrı süreç (spawn) denendi: 30 FPS kaynakta ~20 → ~17,8 FPS (daha kötü) → geri alındı;
darboğaz GIL değil A53 çekirdekleri. `cv2.setNumThreads` -1/1/2: 19,6 / 19,2 / 19,2 FPS (fark yok).

**DOF doğrulaması (`araclar/dof_dogrula.py`, LK ile karşılaştırma):** U32 piksel, satır dolgusu yok; yön f = sonraki − önceki konum.
fr1_room (dikey hareket var): DOF/LK oranı x 0,955 y 0,921, korelasyon x 0,957 y 0,923; LK ve DOF |d_y| yüzdelikleri örtüşüyor.
pioneer_360'ta dikey hareket ~0,5 px olduğu için y oranı gürültüde kalıyordu (çözme hatası değil). Nokta başına fark medyan ~2,5 px.

**Odometri DOF ile** (zemin maskesinde 10 px ızgara, en çok 300 nokta, güven ≥ 8; atlanan karelerde aradaki tüm DOF kareleri zincirlenir):
pioneer_360 tamamı, kartta, yayın kapalı, poz `--poz-kayit` → PC'de `odometri_dogrula.py --poz-csv`:

| | akış ms | atlanan / 1224 | ATE RMSE | ATE/yol | son yaw hatası |
|---|---|---|---|---|---|
| LK (kart) | 22,2 (+ köşe arama 20 ms, karelerin %34'ünde) | 51 | 0,949 m | %5,8 | +38,3° |
| **DOF (kart)** | **1,4** | **2** | **0,501 m** | **%3,1** | −15,0° |
| LK (PC, her kare) | – | 0 | 0,794 m | %4,9 | +18,5° |

**Kapasite (30 FPS `pioneer_360_cfr30.mp4`, `--imu sabit:-15,0` — yalnızca hız; bu dosya IMU ile hizalı değil, odometri çoğu adımı reddetti):**

| | LK | DOF |
|---|---|---|
| yayın açık | ~19,6 FPS | **29,8 FPS** (27,7–31,3) |
| yayın yok | ~23 FPS | **30,0 FPS** |

**Kayıt (VPU H.264):** `--kayit` artık `appsrc → tiovxdlcolorconvert → v4l2h264enc → mp4mux`; 1088×576, varsayılan bit hızı ~320 kbit/s,
ffmpeg ile hatasız çözülüyor, metin okunaklı. Pano çizimi ~110 ms olduğundan kayıt ~8 kare/sn (`--pano-hz 15` istense de).

**TIOVX kilitlenmesi:** DOF hattını kullanan süreci `os._exit` ile bitirmek TIOVX'i kilitledi ("Unable to init TIOVX module", VPU
"result not ready") → kart yeniden başlatıldı. Güvenli kapanış: EOS gönder, appsink'leri boşaltırken bekle, sonra NULL (~0,1 sn).

## Kart IMU'su (ICM-20948, SPI) canlı (8 Ara 2026, T3-GEM-O1)

`imu/imu-udp --no-calibrate -u 127.0.0.1` (C, Mahony AHRS) + `KartImu` (Python, aynı kartta UDP dinler); kart masada durgun.

| | Değer |
|---|---|
| Örnekleme (ODR) / alınan paket | 102,3 Hz / **100,0 Hz** (kayıp yok) |
| Paket yaşı (uygulama okuduğunda) | ort. 5,1 ms, en çok 10,2 ms |
| Durgun eğim gürültüsü (20 sn) | medyan 0,000°, p99 0,125°, **en çok 0,135°** |
| Durgun yaw kayması (manyetometre kalibrasyonsuz) | +0,46° / 10 sn, +0,49° / 10 sn (~0,05°/sn) |
| Jiroskop sıfır kayması (açılışta ölçülüp çıkarılır) | x +0,30, y +0,75, z +0,06 °/sn |

- AHRS ilk paketlerde birim dördeyden ölçülen yöne sıçrıyor (bu denemede ~180°): `KartImu.bekle()` ilk paketten sonra 1 sn bekliyor.
- Kart masada roll ≈ +179° okundu: kart ters duruyordu ya da sensör kartın alt yüzünde (ahrs.h "düzken +Z'de +1 g" diyor). Fark etmez: `araclar/kart_imu_kalib.py` takılış yönünü ölçüp düzeltiyor.
- Bağlam: 0,135° eğim hatası h = 0,5 m'de 4 m uzaklıkta ~%2 mesafe hatası demek (1° → %17).

## Odometride dönüş jiroskoptan (8 Ara 2026)

`ZeminOdometri.guncelle(..., dyaw=)`: dönüş jiroskoptan (kart IMU'su AHRS'i), görüntüden yalnızca öteleme (`oteleme_2b`,
tek noktalı RANSAC); görsel adım reddedilince de dönüş jiroskoptan. `app.py --imu kart --jiro 1` (varsayılan):
`KartImu.baslik()` = kamera ileri ekseninin yatay açısı, kare çekildiği andaki IMU örneğinden (2 sn geçmiş).

**BENZETİM (TUM'da jiroskop yok):** `araclar/odometri_dogrula.py --jiro 0.05`: jiroskop = mocap yaw farkı
+ 0,05 °/sn sabit kayma (kart IMU'sunda durgun ölçülen) + adım başına 0,02° gürültü. LK akışı, PC, CPU modeli.
İşaret: TUM dünyasında z yukarı (kamera +y'nin dünya z'si ort. −0,995); `--jiro-isaret -1` ile ATE 0,14 → 1,53 m (ilk 300 kare) → +1 doğru.

| Dizi | Dönüş kaynağı | ATE RMSE | Yolun %'si | Yaw hatası en büyük | Reddedilen adım |
|---|---|---|---|---|---|
| pioneer_360 (16,3 m, 937° dönüş) | görüntü | 0,794 m | %4,9 | 29,3° | 165 |
| | **jiroskop (benzetim)** | **0,628 m** | **%3,9** | **2,8°** | 186 |
| pioneer_slam2 (21,8 m, 1498° dönüş) | görüntü | 1,106 m | %5,1 | 82,3° | 320 |
| | **jiroskop (benzetim)** | **0,720 m** | **%3,3** | **4,7°** | 335 |

- Tahmini yol uzunluğu gerçeğin 1,36–1,67 katı (adım gürültüsü toplanınca şişiyor; jiroskopla artıyor). Sıradaki zayıf
  nokta öteleme: menzil/eşik ayarı ve DOF'lu kart sürümünde aynı karşılaştırma (gerçek kamera + kart IMU'su ile).
- Kartta duman testi (pioneer_360_cfr30.mp4 + gerçek kart IMU'su, kart masada): 20 sn, 555 poz, çökme yok; yaw 0,5° (video dönse de
  dönüş jiroskoptan). Konum anlamsız (kamera ve IMU aynı gövdede değil).

## TUM kodu uygulamadan ayrıldı — kartta yeniden ölçüm (8 Ara 2026)

`araclar/app_tum.py` (TumEgim + K_TUM → `kroki.app.main`), pioneer_360.mp4, TIDL + DOF, 80 sn: 1224 kare, atlanan 1,
reddedilen 165, akış 1,4 ms; **ATE 0,388 m (%2,4)**, yaw hatası en büyük 26,7°. Önceki ölçüm (aynı hesap yolu) 0,501 m →
çalıştırmalar arası değişkenlik (zamanlamaya göre işlenen kareler değişiyor); README'de temkinli değer 0,50 m kaldı.

## Zemin modeli hata analizi — NYU test (8 Ara 2026)

`araclar/hata_analizi.py` (136 kare, eğitimde olmayan sahneler; model 7 Ara ince ayarı): mIoU %88,93 (engel %97,4, zemin %80,5).
Sahte zemin (engel → "zemin", tehlikeli) 212 797 px ≈ kaçan zemin (zemin → "engel", güvenli) 202 615 px.

| Sahte zemin, sınıf | Hataların payı | O sınıfın kaçta kaçı |
|---|---|---|
| table | %15,5 | %7,2 |
| otherprop | %15,1 | %3,4 |
| counter | %15,0 | %9,9 |
| wall | %14,5 | %0,7 |
| chair | %13,2 | %3,8 |
| night stand | %2,2 | %9,9 |

| Kaçan zemin | Oran | Zeminin payı |
|---|---|---|
| karanlık (gri < 60) | **%21,4** | %26,5 |
| normal | %6,0 | %67,3 |
| parlak (≥ 180) | %14,4 | %6,2 |

Satır bandı (üstten alta, 4 bant): kaçan zemin %0 / **%32,5** / %16,8 / %8,7 → uzak zemin ve mobilya diplerinde.

Gözlem (en çok hatalı 8 kare): (1) üstten görülen büyük yatay yüzeyler (yemek masası, sehpa, tezgâh) zemin sanılıyor — NYU kamerası
~1,5 m'de; bizim düzenekte (~0,5 m) masa üstleri çoğunlukla görünmez, bu hatanın payı bizim kullanımda küçük olmalı.
(2) Desenli halı, koyu zemin (yatak arası), yansımalı parlak fayans kaçırılıyor. (3) Bir kısım etiket belirsizliği: banyo paspası /
sehpa çevresi (NYU etiketi engel, görüntüde zemin). Sonuç: NYU testi bizim kullanımı tam temsil etmiyor; asıl ölçü kendi
mekânlarımızdan ~0,5 m yükseklikte çekilen test seti.

## Pano kaydı: mp4 → MPEG-TS (12 Ara 2026, T3-GEM-O1)

Belirti: `--kayit demo.mp4` dosyası açılmıyor ("moov atom not found"). Kartta ayrı denemeler (appsrc 1088×576, 20–40 kare, sonra EOS):

| Hat | EOS hat sonuna ulaştı mı | Dosya |
|---|---|---|
| tiovxdlcolorconvert → v4l2h264enc → mp4mux | hayır (10 sn) | moov yok, açılmıyor |
| videoconvert (CPU) → v4l2h264enc → mp4mux | hayır | moov yok |
| tiovxdlcolorconvert → fakesink | **evet** | — |
| tiovxdlcolorconvert → v4l2h264enc → fakesink | hayır | — |
| … v4l2h264enc → mp4mux fragment-duration=1000 | hayır | 31/40 kare okunuyor |
| … v4l2h264enc → **mpegtsmux** | hayır | **40/40 kare okunuyor** |

Sonuç: EOS'u VPU kodlayıcısı iletmiyor (8 Ara'da mp4 çalışmıştı; neden değiştiği bilinmiyor, kart yeni açılmıştı).
`Kayit` artık MPEG-TS yazıyor (.mp4 istenirse .ts'ye çevrilir; PC'de `ffmpeg -i x.ts -c copy x.mp4`). Demo (pioneer_360,
`--hedef kesif`, TIDL + DOF): 1224 kare işlendi, atlanan 15, ~17 FPS (kaynak gerçek hızda ~17 Hz VFR), kayıtta 433 pano
karesi (~6 kare/sn; pano çizimi ~100 ms). Canlı yayın `--yayin 8080` aynı koşulda PC'den alındı (4 sn'de 24 kare).

## Zemin modeli ince ayarı: SUN RGB-D eklendi (14 Ara 2026, PC)
6 tur (egitim + egitim_nyu + egitim_sun, 7 Ara modelinden başlangıç, loş ortam çoğaltması), CPU i5-13500, ~31 dk/tur.
Doğrulama karelerinin tamamı, ONNX (CPU), zemin / mIoU %:

| Set | Kare | Eski zemin | Yeni zemin | Eski mIoU | Yeni mIoU |
|---|---|---|---|---|---|
| dogrulama (salon, TUM) | 277 | 99,8 | 99,8 | 99,7 | 99,7 |
| dogrulama_nyu | 136 | 80,5 | 84,0 | 88,9 | 90,9 |
| dogrulama_sun | 587 | 77,2 | 83,7 | 85,4 | 89,6 |

Hata analizi (NYU, `araclar/hata_analizi.py`): sahte zemin 212 797 → 150 035 piksel (−%29,5), kaçan zemin 202 615 → 180 884;
masa piksellerinin zemin sanılan payı %7,2 → %3,0. TIDL derlemesi (11_00_06_00, kalibrasyon 50 kare egitim+nyu+sun × 10):
124/124 düğüm C7x, CPU 0. PC öykünmesi 40'ar kare float → TIDL mIoU: salon 99,69 → 99,66; NYU 90,78 → 89,95; SUN 88,37 → 87,42.

Kartta (T3-GEM-O1, TIDL + DOF, canlı yayın açık): pioneer_360 17,5–18,6 FPS, model 22–23,5 ms, atlanan 8 / 1224 kare;
fr1_room (görülmemiş oda, `--h 1.4`) 28–31 FPS, model 24–27 ms, atlanan 19–23 / ~1240 kare.
Odometri: reddedilen adımlarda sabit hız modeli artık en çok 0,5 sn sürüyor (`hiz_omru`); fr1_room'daki 15 m'lik sahte kayma
kalktı (poz ~0,7 m içinde kaldı), pioneer_360 ATE değişmedi (PC, LK: 0,702 m önce ve sonra).

## Bağımsız test fr1_floor ve ince ayar 2 (14 Ara 2026)
fr1_floor: TUM fr1 ofisi (eğitimde yok), elde kamera ~0,61 m, derinlik + RANSAC otomatik etiket, insanlı kareler çıkarıldı,
683 kare. CPU ONNX, tüm kareler (TEHLİKELİ = engel piksellerinin zemin sanılan payı; kaçan = zeminin engel sanılan payı):

| Model | fr1_floor mIoU | fr1 tehlikeli / kaçan | NYU mIoU | NYU tehlikeli / kaçan | SUN mIoU | SUN tehlikeli / kaçan |
|---|---|---|---|---|---|---|
| SUN'lu (20261214-091511) | 74,4 | 2,99 / 8,69 | 90,9 | 0,97 / 9,43 | 89,6 | 2,10 / 11,45 |
| + fr3 + yakın bakış (20261214-134826) | 84,0 | 5,22 / 3,91 | 90,0 | 1,27 / 9,22 | 89,2 | 2,37 / 11,67 |
| aynı + engel payı 0,5 (**kartta**) | 82,4 | 3,04 / 4,92 | 89,8 | 0,93 / 11,90 | 88,6 | 1,85 / 14,34 |

(SUN tehlikeli/kaçan oranları 3 karede bir örnekle.) Engel payı b: zemin ⇔ puan(zemin) − puan(engel) > b; b = 1,0'da
fr1_floor tehlikeli %1,63 / kaçan %6,0, b = 2,0'da %0,41 / %8,6 (ileride daha temkinli ayar için). TIDL (kalibrasyon
egitim+nyu+sun+fr3, 50 × 10): 124/124 C7x; PC öykünmesi float → TIDL: salon 99,63 → 99,61, NYU 89,63 → 89,57,
SUN 86,60 → 87,75, fr1_floor (80 kare) 82,31 → 83,31. Kartta: pioneer_360 14,5–17,4 FPS, model 20,6–21,2 ms;
fr1_floor 29–30 FPS, model 22,5–23,8 ms.

## 3D simülasyon kartta (14 Ara 2026)
Tarayıcı (headless, yazılım çizimi ~5 kare/sn) → PC sunucusu → SSH ters tüneli → kart `app_sim.py`: model TIDL 19,9–20,1 ms,
odometri (LK) ~21 ms, kroki ~21 ms, A* ~25 ms, pano ~68 ms; ARM CPU %29, en yüksek sıcaklık 62,5 °C, bellek 408 MB; atlanan 0.

## Simülasyon ölçüm seti ve ince ayar 3: simülasyon verisi (15 Ara 2026)
**Ölçüm seti `sim_ev`** (yalnız ölçüm, eğitime girmez): simülasyon evinin değiştirilmemiş görünümü, `sim.js ?veri=400&tohum=1`,
çarpışmasız rastgele pozlar, eğim 5–30°, h 0,5 m. Etiket kusursuz: zemin meshleri beyaz, geri kalan siyah çizilir (kenar
yumuşatma pikselleri 255). 400 kare, ortalama zemin payı 0,55. Tüm modeller (CPU ONNX):

| Model | sim_ev mIoU | tehlikeli % | kaçan % |
|---|---|---|---|
| eski_20261207 | 49,3 | 1,58 | 58,07 |
| model_20261214a (SUN'lu) | 61,2 | 2,08 | 41,36 |
| 20261214-134826 + engel payı 0,5 (kartta) | 66,5 | 3,65 | 33,27 |

En kötü kareler: kamera duvara yakın, alttaki zemin şeridi %100 engel → krokide temkinli sahte duvar (sim kilitlenmesinin kökü).

**Eğitim verisi `egitim_sim`:** aynı ev, rastgele görünüm (domain randomization): 20 karede bir zemin dokusu (parke/fayans/halı) ve
tonu, diğer malzemelerin tonları, ışık ×0,35–1,55, 4–11 rastgele kutu/silindir (%30'u zemin dokulu); eğim 0–35°, h 0,35–0,7 m.
`?veri=1600&tohum=2&rastgele=1`, 1600 kare (309 sn), `araclar/sim/sunucu.py --veri-dizin`.

**İnce ayar 3:** başlangıç 20261214-134826, 3 tur × ~44 dk, egitim + nyu + sun + fr3 + sim (10351 kare; sim %15) →
`20261215-121315`. Doğrulama ortalaması 92,7 → 93,1. Engel payı taraması (CPU, SUN/salon 3 karede bir):

| Set | şu anki (payı 0,5) mIoU / tehlikeli / kaçan | yeni (payı 0,5) mIoU / tehlikeli / kaçan |
|---|---|---|
| fr1_floor (bağımsız) | 82,4 / 3,04 / 4,92 | **84,4 / 3,01 / 4,15** |
| NYU test | 89,8 / 0,93 / 11,90 | 90,3 / **0,69** / 12,57 |
| SUN test | 87,3 / 1,85 / 14,34 | 87,0 / **1,70** / 15,35 |
| salon | 99,7 / 0,19 / 0,12 | 99,7 / 0,18 / 0,09 |
| sim_ev | 66,5 / 3,65 / 33,27 | 97,9 / 1,10 / 0,96 |

Karar: tehlikeli hata hiçbir gerçek sette artmadı, fr1_floor +2,0; SUN mIoU −0,3 (kaçan zemin +1 puan, güvenli yönde) → yeni
model alındı, engel payı 0,5 korundu (0,25'te fr1_floor tehlikeli %3,95 > 3,04). **Dikkat:** sim_ev'deki büyük sıçrama bağımsız
değil: eğitim simülasyonu aynı evin geometrisinden (görünüm değişik) üretildi; gerçek genelleme ölçüsü fr1_floor/NYU/SUN.
Önceki model: `~/Projects/veri/egitim/model_20261215a_onceki/`.

## test-seti/ ve geometri denetimi gerçek veride (19 Ara 2026)
**test-seti/**: TUM fr1_floor'dan 304 kare (iki karede bir; ayak/bacak görünen 455–530 ve önceden çıkarılan insanlı kareler yok;
görüntüler JPEG q95, maskeler derinlikten otomatik). `degerlendir.sh --cpu` (PC, egitim-venv onnxruntime): **mIoU 0,8354**,
zemin IoU 0,9472, engel IoU 0,7235, piksel doğruluğu 0,9536; 166,8 FPS (PC işlemcisi). Kart bağlı değildi → TIDL değeri ölçülmedi.
`olcum/kontrol.py --takim wolves`: 0 hata.

**Geometri denetimi** (`araclar/c7x_geometri/gercek_dogrula.py`, fr1_floor, DOF yerine DIS akışı, 128×72 hücre, 297 kare çifti):
artık AUC tüm hücrelerde 0,82; model "zemin" dediği hücrelerde hatalıyı ayırma 0,68, "engel" dediği hücrelerde 0,74.
Eşik taraması: yalnız model mIoU 0,8406 (tehlikeli %2,89, kaçan %4,75); sahte zemin düzeltmesi en iyi 0,8402 (tehlikeli %2,85,
yakalama %1,3, isabet %18); sahte engel düzeltmesi en iyi 0,8410 (yakalama %0,5, isabet %74), gevşek eşikte isabet %24 ve mIoU 0,75.
Sonuç: tek karede piksel düzeltmesi kazanç getirmiyor → uygulamaya katılmadı.

### MCU R5F IMU firmware'i — kartta (19 Ara 2026)
`mcu/r5f_imu/` firmware'i + `imu/r5f_kopru --istat`; Linux karşılaştırması `imu/jitter_linux` (aynı sürücü, 1 kHz, mutlak zamanlı uyku).
Yük: 4 meşgul döngü + `dd` bellek + `dd conv=fsync` disk; her ölçüm 10 s.

| Nerede | Yük | En büyük sapma | >50 µs | >500 µs |
|---|---|---|---|---|
| MCU R5F | boş | 1 µs | 0 | 0 |
| MCU R5F | yük | 1 µs | 0 / 23 760 | 0 |
| Linux | boş | 2159 µs | %0,18 | %0,04 |
| Linux | yük | 8164 µs | %17,3 | %10,8 |
| Linux SCHED_FIFO 80 | yük | 127 µs | %4,0 | 0 |

SPI 23 B okuma 97–107 µs (4 MHz), AHRS 1 µs; RPMsg düşen paket 0, Linux alış aralığı yükte en çok 26 ms.
Sorun ve çözüm: MCSPI_open modülü sıfırlayınca CS0–CS2 EPOL=0'a dönüyor → diğer aygıtlar IMU ile birlikte seçilip MISO'da
çakışıyordu (jiroskop 500 °/s okunuyordu). Linux'un yazmaç değerleri `/dev/mem` ile okundu (dört kanal EPOL=1); firmware CS0–CS2'ye
EPOL=1 yazıyor → SPI hatası 0, manyetometre bulunuyor. Jiroskop kalibrasyonu bir kez 7,5 °/s yayılımla düştü → 3 deneme eklendi.

### Resmî ölçüm kartta (19 Ara 2026)
`olcum/calistir.py --takim wolves` (TIDL C7x/MMA, test-seti 304 kare): mIoU **0,8442**, engel IoU 0,7369, zemin IoU 0,9515,
piksel doğruluğu 0,9573, **48,86 FPS**, gecikme ort. 20,47 ms (p95 20,66), model 19,86 ms, kurulum 0,37 s, çalıştırma 24,2 s.

### Çalışırken öğrenen model — kartta (19 Ara 2026)
`araclar/ogrenen/kart_ogren.py test-seti` (TIDL `artifacts_ogren2`, 8 bit, 129/129 C7x; MCU R5F öğrenici; akış DIS):
öğrenme kapalı (w = w0) mIoU 0,8421 (tehlikeli %3,74) → R5F ile öğrenen **0,8499** (%5,18), 78 güncelleme, son kayma 0,0069.
Aynı derlemenin ArgMax çıktısı 0,8257. Süreler: C7x 25,4 ms, DIS 127 ms, sahte etiket 55 ms, R5F gidiş-dönüş 22 ms (SGD 2,2 ms).
R5F akış oynatma (`r5f_dogrula.py`, 59 güncelleme): R5F = Python, göreli 1,5·10⁻⁸; R5F ağırlıklarıyla fr1_floor 0,8387 → 0,8433;
öğrenirken IMU sapması en çok 6 µs.
Uygulama (`--ogren r5f`, DOF, fr1_floor.mp4, 25 s): öğrenmesiz 26,9 FPS; öğrenme modeli + öğrenme yok 22,6; öğrenme 2 Hz 16,1
(tam boy özellik çıktısıyla 16,5 / 11,3 idi → 2×2 havuz).

### 1 kHz IMU zamanlaması — tam uygulama yükünde (19 Ara 2026, kart yeniden başlatıldıktan sonra)
Yük: `araclar/app_tum.py` pioneer_360, TIDL (öğrenme modeli) + DOF + kroki + A* + pano + VPU H.264 kaydı + çalışırken öğrenme.
| | örnek | en büyük sapma | >50 µs | >500 µs |
|---|---|---|---|---|
| MCU R5F (`r5f_kopru --istat`, öğrenici R5F'te) | 64 840 | **50 µs** | 0 | 0 |
| Linux kullanıcı alanı (`jitter_linux`, öğrenici Python) | 39 999 | 11 639 µs | %41,3 | %19,9 |
| Linux SCHED_FIFO 80 (`jitter_linux --rt`) | 39 999 | 692 µs | %8,7 | %0,015 |
R5F tarafı: SPI hatası 0, R5F'te düşen paket 0, kayıp 0; öğrenme 71 güncelleme (SGD 2,26 ms). Uygulama bu yükte 13–14 FPS.
Açılıştan sonra manyetometre (AK09916) Linux'ta ve R5F'te yeniden bulundu (takılma güç döngüsüyle geçti).
