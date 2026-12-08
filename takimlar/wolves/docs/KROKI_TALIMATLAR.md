# KROKİ — GPS'siz Kuş Bakışı Haritalama ve Navigasyon

**T3 Gemstone Challenge · Edge AI · Takım: `wolves`**
Bu dosya projenin teknik şartnamesi ve yol haritasıdır. Kodu yazarken referans al; her bölümün sonunda "Bitti sayılır" ölçütü var.

---

## 0. Tek cümlede proje

Deprem sonrası enkaz gibi internetin, GPS'in ve haritanın olmadığı bir ortamda, robota takılı T3-GEM-O1 kamerada gördüğü sahneden **metre ölçekli kuş bakışı bir kroki** çıkarır ve hedefe giden **en güvenli yolu** gerçek zamanlı olarak planlar. Bütün hesaplama kartın üzerinde yapılır.

## 1. Sistem özeti

```
 Video kaynağı ──► Segmentasyon (TIDL) ──► Zemin maskesi ─┐
 (dosya / loopback / ağ akışı)                              ├─► Kuş bakışı projeksiyon ──► Occupancy grid ──► A* ──► Ekran
 Kart IMU'su ──► Tutum filtresi (eğim, yuvarlanma, yön) ────┘        (homografi)          (log-odds)        (yol)
```

| Aşama | Nerede çalışır | Not |
|---|---|---|
| Segmentasyon (zemin / engel) | **TIDL hızlandırıcısı** | Kendi verinle ince ayar yapılmış model, INT8 |
| Ön/son işleme (resize, argmax) | CPU | numpy / OpenCV |
| IMU okuma + tutum filtresi | CPU (ayrı thread) | 100 Hz |
| Kuş bakışı projeksiyon + grid | CPU | `cv2.warpPerspective` |
| A* yol planlama | CPU | Mesafe dönüşümüyle güvenlik maliyeti |

README'de "hızlandırıcıda / CPU'da çalışan kısım" sorusunun cevabı bu tablodur.

---

## 2. Kamera meselesi: video girişi stratejisi

Kartta kamera yok. Kodu **kaynaktan bağımsız** yaz; `VideoSource` üç kaynağı da aynı arayüzle desteklesin:

| Mod | Kaynak | Ne için |
|---|---|---|
| `file` | `video.mp4` | Geliştirme, hata ayıklama |
| `v4l2` | `/dev/video10` (v4l2loopback) | Kamera gibi davranan akış |
| `url` | `http://<telefon-ip>:8080/video` | **Önerilen canlı mod:** telefon ağ kamerası |

> **Karar (1 Ara):** Telefon kamerası kullanılmayacak; `url:` modu kapsam dışı. Video kaynağı kartta `file:` (`gst` arka ucu: VPU+MSC), PC'de `v4l2:/dev/video10` (loopback). Aşağıdaki telefon düzeneği bölümleri artık geçerli değil.

### Önerilen düzenek: telefon + kart
Telefonu kartın üstüne **sıkıca bantla** (ikisi tek bir rijit gövde olacak, kamera ileri baksın). Telefonda bir "IP Webcam" uygulaması çalışsın. Kart, telefonun akışını ağ üzerinden okusun; kartın IMU'su aynı gövdenin eğimini ölçsün.
- Böylece **kart IMU'su ile görüntü gerçekten aynı fiziksel hareketi** görür. Füzyon anlamlı kalır, demo da canlı olur.
- Kart PC üzerinden ağa çıkıyor (`apt update` çalıştı). Telefon PC ile aynı Wi-Fi'deyse kart da telefona ulaşabilmeli. İlk test: `curl -I http://<telefon-ip>:8080/video`
- Gecikme 100–300 ms civarında olur; demo için sorun değil.

### Sadece loopback / dosya modu (yedek)
Kayıt sırasında kartın IMU'sunu CSV'ye yazdır (`tools/record_imu.py`), aynı anda telefonla video çek. Senkronizasyon için başta **masaya 3 kez sert vur**: vuruşlar IMU'da tepe olarak, videonun ses kanalında da sesli olarak görünür. `CsvImu` sınıfı bu ofsetle IMU'yu videoya hizalayarak oynatır.

```bash
# Loopback (kartta modül varsa)
sudo modprobe v4l2loopback devices=1 video_nr=10 card_label="kroki" exclusive_caps=1
ffmpeg -re -stream_loop -1 -i kayit.mp4 -f v4l2 -pix_fmt yuyv422 /dev/video10
```
TI kernelinde modül yoksa loopback'e gerek yok: `file` modu ile aynı işi yaparsın.

> **2 Aralık 20:00 soru-cevap oturumunda sorulacaklar:**
> 1. Kamerası olmayan takım için telefonun ağ akışı (ya da loopback) "çevre birimi" sayılır mı?
> 2. Telefon akışının PC üzerinden yönlendirilmesi "başka bilgisayar kullanılamaz" kuralına takılır mı? (Çıkarım tamamen kartta.)

**Bitti sayılır:** `python3 -m kroki.app --source file:kayit.mp4` ve `--source url:...` aynı kodla görüntü alıyor, ekranda FPS yazıyor.

---

## 3. IMU ve tutum (eğim / yuvarlanma / yön)

> **Karar (1 Ara):** Eğim düzeltmesi kartın IMU'sundan değil, TUM dizisinin `accelerometer.txt` kaydından yapılacak. `CsvImu` bu kaydı okur ve zaman damgasıyla görüntü karelerine hizalar.
>
> **Güncelleme (8 Ara):** Bu karar yalnızca kamera düzeneği yokken geçerliydi. Canlı sistemde eğim ve dönüş kartın IMU'sundan (`imu/imu-udp` → `KartImu`). TUM kodu `araclar/tum.py`'ye taşındı.

Kartta ICM-20948 (ivmeölçer, jiroskop, manyetometre) var. Okuma yolunu `t3gemstone/examples` içindeki imu örneğinden al. Önce `ls /sys/bus/iio/devices/` ile IIO sürücüsü olup olmadığına bak, yoksa örnekteki I2C yöntemini kullan.

### Eksen hizalama (bir kerelik)
Gövde çerçevesi: $x$ ileri, $y$ sola, $z$ yukarı. Kartı düz koy, sonra burnu aşağı eğ, sonra sağa yatır. Her seferinde hangi ham eksenin ve hangi işaretle değiştiğini gözle, `config/kroki.yaml` içindeki `imu_axes` eşlemesini buna göre yaz.

### Eğim ve yuvarlanma (ivmeölçerden)
Durgun haldeyken ivmeölçer yerçekimini ölçer:

$$
\theta_{acc} = \operatorname{atan2}\!\left(-a_x,\ \sqrt{a_y^2 + a_z^2}\right), \qquad
\phi_{acc} = \operatorname{atan2}(a_y,\ a_z)
$$

### Tamamlayıcı filtre (titreşime dayanıklı hale getirmek için)

$$
\theta_k = \alpha\left(\theta_{k-1} + \omega_y\,\Delta t\right) + (1-\alpha)\,\theta_{acc}, \qquad \alpha \approx 0.98
$$

Aynı formül $\phi$ için $\omega_x$ ile uygulanır.

### Yön (yaw), sadece 360° modu için
Açılışta 2 saniye hareketsiz bekle, jiroskop sapmasını $b_z$ olarak ortalamayla ölç:

$$
\psi_k = \psi_{k-1} + (\omega_z - b_z)\,\Delta t
$$

**Bitti sayılır:** Kartı 10° ve 20° eğdiğinde filtre çıktısı ±1° içinde doğru değeri veriyor. Bunu telefonun su terazisi uygulamasıyla karşılaştırarak kontrol et.

---

## 4. Segmentasyon modeli

### Sınıflar (`siniflar.txt`)
```
engel
zemin
```
- Piksel `0` = engel (zemin olmayan her şey: duvar, eşya, kutu…)
- Piksel `1` = zemin (geçilebilir alan)
- Piksel `255` = yok sayılır (emin olunmayan kenarlar)

### Veri
- **Kaynak:** Kendi videoların. İTÜ koridorları, laboratuvarlar, ev. Telefon düzenekte, **sabit yükseklikte** ($h$ ölç ve not et). Farklı ışık koşulları, farklı zemin türleri, yere konmuş kutu, sandalye, çanta gibi engeller.
- **Kişisel veri kuralı:** Karede insan olmasın. Varsa o kareyi at. Repo ve video kimseyi tanıtmamalı.
- **Kare çıkarma:** Videodan her 0,5–1 saniyede bir kare (`tools/extract_frames.py`).
- **Etiketleme:** CVAT'ın SAM destekli maskesiyle zemini birkaç tıkta işaretle.
- **Bölme (çok önemli):** Test setindeki **mekânlar eğitimde hiç olmayacak.** Örneğin eğitim için A, B, C koridorlarını, test için D koridorunu ve E odasını kullan. Demo videosunda "test verisi avantaj sağlamadı" maddesini bu kanıtlar.
- **Hedef:** En az 300 eğitim, 100–150 test karesi. Test seti en fazla 500 örnek olmalı (şartname önerisi).

### Model
- TIDL dostu bir segmentasyon modeli seç: TI `edgeai-modelzoo` içinde AM67A için listelenen segmentasyon modellerinden (DeepLabV3-lite / FPN-lite / UNet-lite ailesi) birini al. Desteklenmeyen katman CPU'ya düşer, hızlandırıcı puanı da gider.
- Giriş boyutu: **288×512** (16:9). Önce bununla başla, FPS yeterliyse büyüt.
- İnce ayar: TI'ın `edgeai-torchvision` deposu ya da kendi PyTorch kodun. Ön-eğitimli ağırlıklarla başla, kendi verinle fine-tune et.
- Dışa aktarma: ONNX (opset'i `edgeai-tidl-tools` belgesine göre seç).

### TIDL derleme (PC'de, x86)
- `edgeai-tidl-tools` deposunu **SDK 11_00_00'a karşılık gelen sürümde** kur. Derlenmiş dosyalar SDK sürümüne bağlı.
- Kalibrasyon için eğitim setinden 50–100 temsilî kare ver (INT8 kuantizasyonu bunlarla yapılıyor).
- Çıktı: `model/artifacts/` (TIDL dosyaları) + `model/kroki_seg.onnx`. Repo için büyükse HuggingFace'e koy, `model/indir.txt` dosyasına SHA256 özetiyle yaz.

### Kartta çıkarım (TI örnek kalıbı; `edgeai-tidl-tools` örnekleriyle doğrula)
```python
import onnxruntime as ort
so = ort.SessionOptions()
providers = ["TIDLExecutionProvider", "CPUExecutionProvider"]
provider_options = [{"artifacts_folder": "model/artifacts"}, {}]
sess = ort.InferenceSession("model/kroki_seg.onnx", providers=providers,
                            provider_options=provider_options, sess_options=so)
```

**Bitti sayılır:** Kartta 288×512 girişte segmentasyon ≥ 15 FPS çalışıyor ve test setinde mIoU ölçülmüş.

---

## 5. Kuş bakışı projeksiyon (IPM)

### Koordinatlar
- Dünya $W$: zemin üzerinde, kameranın altında; $x$ ileri, $y$ sola, $z$ yukarı. Kamera merkezi $C = (0, 0, h)$.
- Kamera (OpenCV): $x$ sağa, $y$ aşağı, $z$ ileri.
- Kamera düz dururken eksen dönüşümü:

$$
R_0 = \begin{bmatrix} 0 & 0 & 1 \\ -1 & 0 & 0 \\ 0 & -1 & 0 \end{bmatrix}, \qquad
R_{wc} = R_y(\theta)\,R_x(\phi)\,R_0, \qquad R_{cw} = R_{wc}^{\top}
$$

### Zemin → görüntü homografisi
Zemindeki bir nokta $X = (x, y, 0)$ için $X - C = (x,\, y,\, -h)$ olduğundan:

$$
\mathbf{p} \sim K\,R_{cw}\,M \begin{bmatrix} x \\ y \\ 1 \end{bmatrix}, \qquad
M = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & -h \end{bmatrix}, \qquad
H = K\,R_{cw}\,M
$$

Grid hücresinden metreye geçiş matrisi $S$ ise (hücre boyutu $s$, orijin ofseti), maske doğrudan şu şekilde griddeki yerine bükülür:

```python
H_img2grid = S @ np.linalg.inv(H)
bev = cv2.warpPerspective(mask, H_img2grid, (grid_w, grid_h), flags=cv2.INTER_NEAREST)
```

$H$ her karede IMU'dan gelen $\theta, \phi$ ile yeniden hesaplanır. **Füzyonun kalbi burası.**

### Kamera iç parametreleri $K$
Bir satranç tahtası deseni yazdır, akış çözünürlüğünde 15–20 kare çek, `cv2.calibrateCamera` ile $K$ ve bozulma katsayılarını bul (`tools/calibrate_camera.py`). Maskeyi bükmeden önce `cv2.undistort` uygula ya da harita önceden hesaplansın.

### Kritik ayrıntı: engellerin "ayak izi"
Düz zemin varsayımı sadece **zemin pikselleri** için geçerli. Bir sandalyenin üst kısmını yere yansıtırsan sandalye metrelerce uzağa uzanmış gibi görünür. Doğrusu şu:
- **Serbest hücreler** = projeksiyonu yapılan zemin pikselleri.
- **Dolu hücreler** = her görüntü sütununda alttan yukarı tararken **zeminden engele ilk geçiş** noktası. Engelin yere değdiği yer burası. Sadece bu noktayı yansıt.

**Bitti sayılır:** Yere şeritmetreyle 1, 2, 3 ve 4 m işaretleri koy, işaretteki kutunun tahmini mesafesi hatası ≤ %10 olsun.

---

## 6. Occupancy grid

- Hücre boyutu: **5 cm**. Alan: ileri 0,3–5 m, yanlara ±3 m. 360° modunda 10×10 m.
- Her hücrede log-odds değeri tutulur: $\ell = \log\frac{p}{1-p}$
- Güncelleme: $\ell \leftarrow \operatorname{clip}(\ell + \ell_{ölçüm},\ \ell_{min},\ \ell_{max})$; serbest için $\ell_{ölçüm} \approx -0.4$, dolu için $\approx +0.85$.
- Gözlenmeyen hücreler "bilinmiyor" ($\ell = 0$) kalır ve ekranda gri gösterilir.

### Modlar
1. **Canlı ileri görüş:** Grid her karede robot gövdesine göre yeniden hesaplanır (kısa hafızalı).
2. **360° tarama (bonus):** Robot olduğu yerde döner. Her dilim jiroskop yönü $\psi$ ile döndürülüp ortak gride işlenir. Odanın tam krokisi böyle çıkar. Konum değişmediği için SLAM gerekmez.

**Bitti sayılır:** 360° taramayla çıkan krokide oda kenar uzunlukları şeritmetre ölçümüyle ±%10 içinde.

---

## 7. Yol planlama

- **Şişirme:** Mesafe dönüşümü $d(n)$ = hücrenin en yakın engele uzaklığı (`cv2.distanceTransform`). $d(n) < r_{robot}$ (örn. 25 cm) olan hücreler yasak.
- **Güvenlik maliyeti:** Engellere yakın geçmek pahalı olsun:

$$
c(n) = 1 + \lambda\, e^{-d(n)/\sigma}
$$

- **A\*:** 8 komşuluk, sezgisel fonksiyon olarak Öklid uzaklığı. Bilinmeyen hücreler ya yasak ya da yüksek maliyetli (`config` içinde seçilebilsin).
- **Hedef:** Ekranda kuş bakışı görünüme tıklanan nokta. Tıklanmazsa ileri ±30° içinde ulaşılabilen en uzak serbest hücre (keşif modu).
- **Çıktı:** Yol çizgisi + "şu yöne dön, x m ilerle" önerisi.

**Bitti sayılır:** Yere canlı olarak bir engel konduğunda yol 1 saniye içinde engelin etrafından yeniden çiziliyor.

---

## 8. Kod yapısı

```
takimlar/wolves/
├── README.md
├── degerlendir.sh            # test-seti → mIoU → $CIKTI_DIZINI/sonuc.json
├── kurulum.sh                # (gerekirse) ek kurulum
├── requirements.txt          # sürümleri SABİTLE; numpy/opencv ortamla uyumlu olsun
├── apt.txt
├── config/kroki.yaml         # h, K, imu_axes, grid, planlayıcı parametreleri
├── model/                    # kroki_seg.onnx, artifacts/ ya da indir.txt
├── test-seti/                # siniflar.txt, goruntuler/, maskeler/
├── training/                 # train_seg.py, export_onnx.py, compile_tidl (config + not)
├── docs/                     # duzenek.jpg, grafikler
└── src/
    ├── kroki/
    │   ├── config.py
    │   ├── sources/video.py  # VideoSource: file | v4l2 | url
    │   ├── sources/imu.py    # LiveImu, CsvImu (aynı arayüz)
    │   ├── attitude.py       # tamamlayıcı filtre, yaw
    │   ├── segmentation.py   # ORT+TIDL oturumu, ön/son işleme
    │   ├── geometry.py       # K, R, H, IPM, ayak izi çıkarma
    │   ├── occupancy.py      # log-odds grid, 360° birleştirme
    │   ├── planner.py        # mesafe dönüşümü, A*
    │   ├── viz.py            # kamera + maske + kroki + yol paneli
    │   └── app.py            # ana döngü (thread'ler)
    ├── evaluate.py           # degerlendir.sh'ın çağırdığı mIoU betiği
    └── tools/
        ├── record_imu.py
        ├── extract_frames.py
        ├── calibrate_camera.py
        └── benchmark.py      # TIDL vs CPU, aşama aşama gecikme
```

### Thread yapısı (`app.py`)
- **Görüntü thread'i:** Her zaman sadece **en son kareyi** tutar (kuyruk birikmesin).
- **IMU thread'i:** 100 Hz, tutum filtresini günceller, en son $(\theta, \phi, \psi)$ değerini paylaşır.
- **Ana döngü:** son kare → segmentasyon → $H$(son tutum) → grid → (gerekirse) A* → ekran.
- Ekran: VNC üzerinden `cv2.imshow`, ya da PC tarayıcısından izlemek için küçük bir MJPEG HTTP sunucusu.

### Performans hedefleri

| Ölçüt | Hedef |
|---|---|
| Segmentasyon (TIDL) | ≥ 15 FPS |
| Uçtan uca hat | ≥ 10 FPS |
| Engel → yeni yol tepki süresi | < 1 s |

---

## 9. Yarışma paketlemesi

- `degerlendir.sh`: `test-seti/goruntuler/` içindeki her görüntüyü modelden geçirir, `maskeler/` ile karşılaştırıp mIoU hesaplar (255 yok sayılır) ve `$CIKTI_DIZINI/sonuc.json` dosyasını yazar. **`sonuc.json` alanlarının kesin adlarını `olcum/README.md` dosyasından al.** Metrik adı ve değeri zorunlu, FPS ve gecikme isteğe bağlı ama yaz.
  ```json
  { "metrik": "mIoU", "deger": 0.0, "fps": 0.0, "gecikme_ms": 0.0 }
  ```
  (Alan adlarını şablona göre düzelt.)
- Değerlendirme **internetsiz** ve **süre sınırlı** çalışıyor. Telefon akışına ya da IMU'ya bağımlı olma, sadece dosyadan oku.
- `requirements.txt`: Ortamda NumPy 2.2.6 ve OpenCV 5.1 var. Sürümleri sabitle, sanal ortamda da aynı çalıştığını `calistir.py` ile doğrula.
- Her büyük adımdan sonra: `python3 olcum/kontrol.py --takim wolves` ve `sudo python3 olcum/calistir.py --takim wolves`. Sonuç **`basarili`** olmalı.
- Teslimden önce bir kez **Minimal v2026.1 imajında** dene.
- README'deki "yapay zekâ asistanları" bölümünü dürüstçe doldur.

---

## 10. Finalist katmanı: deneyler ve kanıt

Son haftayı bu tabloya ayır. Sonuçlar README'de grafiklerle yer alacak.

| # | Deney | Ne gösterir |
|---|---|---|
| D1 | Test setinde mIoU (eğitimde görülmeyen mekânlarda) | Genelleme |
| D2 | Aynı ONNX: TIDL vs sadece CPU, aşama aşama gecikme | Hızlandırıcının katkısı |
| D3 | FP32 (PC) vs INT8 (TIDL) mIoU | Kuantizasyon maliyeti |
| D4 | 1/2/3/4 m işaretlerinde mesafe hatası | Kroki doğruluğu (cm) |
| D5 | Gövde 0°/5°/10°/15° eğikken mesafe hatası, **IMU düzeltmesi açık / kapalı** | Füzyonun değeri (ana ablation) |
| D6 | 360° kroki oda ölçüleri vs şeritmetre | Haritalama doğruluğu |
| D7 | Hata analizi: modelin yanıldığı 5 örnek ve nedeni | Olgunluk |

D5 projenin en güçlü kanıtı: "IMU olmadan eğik kamerada hata %X, IMU ile %Y."

---

## 11. Takvim

| Tarih | İş | Bitti sayılır |
|---|---|---|
| 1–2 Ara | VideoSource (3 mod), IMU okuma + kayıt, telefon–kart düzeneği, kamera kalibrasyonu. **2 Ara 20:00 soru-cevap.** | Canlı akış + IMU açıları ekranda |
| 3–5 Ara | Kayıt turu, kare çıkarma, CVAT ile etiketleme | ≥300 eğitim + ≥100 test maskesi |
| 6–9 Ara | Fine-tune → ONNX → TIDL derleme → kartta FPS. **Paralel:** geometri/IPM'i elle etiketlenmiş maskelerle geliştir (model beklemeden) | ≥15 FPS, D1 ölçülmüş |
| 10–13 Ara | Ayak izi, occupancy grid, A*, viz, `app.py` | Canlı kroki + yol |
| 14–15 Ara | 360° tarama modu (bonus; yetişmezse atla) | D6 |
| 16–17 Ara | `degerlendir.sh`, `evaluate.py`, `calistir.py` → `basarili`, Minimal imaj testi | Kontrol temiz |
| 18–19 Ara | D2–D7 deneyleri, README, demo videosu (30–90 s, kesintisiz) | Her şey repoda |
| 20 Ara | Yedek gün → teslim (23:59'dan önce) | Form gönderildi |

### Demo videosu senaryosu (30–90 s, tek çekim, kurgusuz)
1. Kart ve telefon düzeneği yakın plan (kart, sensör, ekran görünsün).
2. Koridor: ekranda kamera, maske, kroki ve yol yan yana.
3. Canlı olarak yola bir kutu konur, yol etrafından yeniden çizilir.
4. Gövde eğilir, kroki bozulmaz (IMU düzeltmesi).
5. (Bonus) Yerinde 360° dönüş ve odanın krokisi oluşur.

---

## 12. Riskler

| Risk | Önlem |
|---|---|
| Telefon akışı / loopback kural dışı sayılır | 2 Ara'da sor; olmazsa ucuz USB webcam ya da Pi Camera V2 al, kod değişmez |
| Segmentasyon modeli TIDL'e uymaz | Modelzoo'dan, AM67A için listelenmiş bir model seç; erken derle (6 Ara) |
| Düz zemin varsayımı (merdiven, rampa) | README'de sınır olarak belirt |
| IMU eksen/işaret hatası | Bölüm 3'teki hizalama testini atlama |
| Telefon–kart gecikmesi | Kareye zaman damgası ekle, IMU'yu o ana göre seç |
| Zaman | 360° modu bonus; ana hat 13 Ara'da çalışıyor olmalı |
