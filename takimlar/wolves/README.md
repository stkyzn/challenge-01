# KROKİ

Tek kamera ve kartın kendi ivmeölçeriyle, iç mekânda yürünebilir zemini bulup kuş bakışı bir harita (kroki) çıkaran ve bu haritada engellerden kaçan yolu, tamamen T3 Gemstone O1 kartının üzerinde, gerçek zamanlı hesaplayan sistem.

## Problem ve kullanım senaryosu

**Problem.** İç mekânda hareket eden bir sistemin (küçük bir robot ya da bir kişinin yanında taşınan yardımcı cihaz) üç soruyu sürekli cevaplaması gerekir: *Önümde nereye basabilirim? Şimdiye kadar gördüğüm yer neye benziyor? Hedefe hangi yoldan, neye çarpmadan giderim?* Bunun alışılmış çözümü lazer tarayıcı (lidar) ve güçlü bir bilgisayardır; ikisi de pahalı, ağır ve enerji ister. KROKİ aynı soruları **tek bir kamera ve kartın üzerindeki ivmeölçerle** cevaplar:

1. Her karede derin öğrenme modeli her pikseli *yürünebilir zemin* ya da *engel* olarak ayırır (hızlandırıcıda).
2. İvmeölçerden kameranın eğimi bulunur; zemin maskesi bu eğim ve bilinen kamera yüksekliğiyle metre ölçekli kuş bakışı görünüme çevrilir.
3. Zeminin kareden kareye kayması (kartın optik akış donanımı) cihazın ne kadar ilerleyip döndüğünü verir; kuş bakışı görünümler bu konuma göre üst üste eklenerek kroki birikir.
4. Krokide A* algoritması engellerden güvenli uzaklıkta kalan yolu bulur ve "sola 30° dön, 1 m ilerle" biçiminde yön önerisi üretir.

Model senaryodan bağımsız tek bir şeyi öğrenir: *bu piksel yürünebilir düz zemin mi?* Bu yüzden sistemin geçerli olduğu yer **düz zeminli iç mekânlardır** (koridor, oda, ofis, okul, hastane). Moloz yığını gibi düz olmayan zeminler kapsam dışıdır: kuş bakışı dönüşümü düz zemin varsayar.

**Neden bulutta ya da bilgisayarda değil, kartta (uçta)?**

- **Gecikme:** Hareket ederken engelden kaçmak kapalı bir döngüdür. Kartta kare başına model 20 ms, tüm hat 30 kare/sn çalışıyor (aşağıdaki Sonuçlar). Görüntüyü buluta gönderip yanıt beklemek hem ağ gecikmesini hem kesinti riskini döngüye sokar.
- **Bağlantı:** İç mekânda (bodrum, merdiven boşluğu, büyük binaların iç kısımları) ağ çoğu zaman zayıftır ya da yoktur. KROKİ kurulumdan sonra internetsiz çalışır.
- **Mahremiyet:** Kamera evlerin, okulların, hastanelerin içini görür. Görüntü karttan hiç çıkmaz; dışarıya gerekirse yalnızca kroki ve yön önerisi verilir.
- **Maliyet, boyut ve enerji:** Lidar ve dizüstü bilgisayar yerine tek kamera ve avuç içi bir kart. Kartın özel birimleri (C7x/MMA, VPU, MSC, DMPAC) işi CPU'dan alır: aynı model kartın ARM çekirdeklerinde ~800 ms/kare sürüyor, hızlandırıcıda 20 ms (~38×).

## Donanım düzeneği

- **Kart:** T3 Gemstone O1 (TI AM67A), T3 Gemstone OS + Edge AI SDK 11.0.
- **IMU:** Kartın üzerindeki ICM-20948 (SPI; jiroskop + ivmeölçer + manyetometre). `imu/imu-udp` (C) sensörü 100 Hz'de okur, Mahony AHRS filtresiyle yönü hesaplar ve kart içinde (127.0.0.1, ağ yok) uygulamaya gönderir. Kameranın eğimi ve yuvarlanması buradan gelir; kuş bakışı harita bu eğimle kurulur.
- **Kamera:** Karta rijit bağlı USB kamera (`v4l2:` kaynağı). Kamera ile IMU arasındaki açı takıldıktan sonra bir kez ölçülür (`araclar/kart_imu_kalib.py`).
- **Taşıma ve güç:** Kart, kamera ve powerbank birlikte taşınır; çalışırken PC ya da internet gerekmez. Ekran kaydı kartta VPU ile alınır (`--kayit`). Geliştirmede arayüz USB-C kablosu üzerinden (yerel bağlantı, internet değil) PC tarayıcısında izlendi.
- **Geliştirme ve ölçüm (canlı sistemin parçası değil):** TUM RGB-D veri seti üç iş için kullanıldı: eğitim verisi (`training/`), doğruluk ölçümü (gerçek konum ve derinlik kayıtlı olduğu için; `araclar/odometri_dogrula.py`, `ipm_dogrula.py`) ve kamera düzeneği yokken uygulamayı kayıtlı videoyla çalıştırma (`araclar/app_tum.py`). TUM'a özgü kodun tamamı `araclar/tum.py`'dedir; `src/kroki/` yalnızca canlı sistemi (kamera + kart IMU'su) içerir.

![Kartta çalışan KROKİ arayüzü](docs/kroki_arayuz.jpg)

*Kartta VPU ile kaydedilmiş arayüz (TUM pioneer_360 kaydıyla, kamera düzeneği yokken): sol üst segmentasyon (yeşil zemin, kırmızı engel; TIDL 20,4 ms), sol alt kuş bakışı, sağda biriken kroki, mavi izlenen yol, yeşil A* yolu ve yön önerisi.*

## Kurulum ve çalıştırma

Referans ortam: T3 Gemstone OS Minimal v2026.1 (Ubuntu 22.04) + t3-gem-o1-edgeai 11.0.

Kurulum tamamlandıktan sonra uygulama internet bağlantısı olmadan çalışmalıdır.

```bash
# Kurulum: ek Python ya da apt paketi gerekmez (requirements.txt, apt.txt boş); model ve TIDL dosyaları repoda (model/).
# C kodlarını kartta derle: imu/imu-udp (kart IMU'su) ve A* çekirdeği
bash takimlar/wolves/araclar/c_derle.sh

# Uygulamayı çalıştırma (kartta, root + Edge AI ortamı; takım klasöründe)
sudo su
source /opt/t3-edgeai-env
cd takimlar/wolves
imu/imu-udp --udp 127.0.0.1 &        # kart IMU'su → 127.0.0.1:5005 (ilk çalıştırmada manyetometre kalibrasyonu)
PYTHONPATH=src python3 -m kroki.app --source v4l2:/dev/videoN --imu kart --h 0.50 --kayit pano.mp4
#   Kayıt:             --kayit pano.mp4          (ekran kartta VPU ile H.264'e kaydedilir)
#   İzleme (isteğe bağlı): --yayin 8080 → PC tarayıcısında http://192.168.7.2:8080/ (USB-C kablosu, internet gerekmez)
#   Kamera iç parametreleri: config/kroki.yaml → kamera

# Yalnızca geliştirme/ölçüm (kamera yokken, TUM kaydıyla; canlı sistemin parçası değil):
#   PYTHONPATH=src python3 araclar/app_tum.py --tum <TUM klasörü> --source file:<video> [kroki.app seçenekleri]
#   Seçenekler:        --akis dof|lk, --hedef baslangic|kesif, --pano-hz, --kroki-aralik, --poz-kayit

# test-seti/ ile değerlendirme (repo kök dizininden; degerlendir.sh'ı çalıştırır)
sudo python3 olcum/calistir.py --takim wolves
```

## Model

- **Mimari:** DeepLabV3+ (MobileNetV2 omurga), TI'nin hızlandırıcı dostu `deeplabv3plus_mobilenetv2_tv_edgeailite` tanımı; giriş 512×288 RGB, çıkış 2 sınıf (0 engel, 1 zemin).
- **Model biçimi:** ONNX (opset 11; normalizasyon modelin içine gömülü, uint8 girdi/çıktı) + TIDL derleme dosyaları.
- **Model dosyaları:** `model/kroki_seg.onnx` (9,6 MB) ve `model/artifacts/`.
- **Görev türü:** Anlamsal segmentasyon (yürünebilir zemin / engel).
- **Başarım metriği ve gerekçesi:** **mIoU** (zemin ve engel IoU'larının ortalaması; maskede 255 = yok sayılır). Kroki doğrudan bu iki sınıfın sınırından çıkar. Piksel doğruluğu, sahnenin çoğunu kaplayan sınıf yüzünden yanıltıcı derecede yüksek çıkar; IoU iki sınıftaki hatayı ayrı ayrı cezalandırır. Ek olarak sınıf başına IoU ve piksel doğruluğu raporlanır.
- **Eğitim verisi:**
  - *TUM RGB-D, Freiburg 2 Pioneer dizileri* (tek salon, robot üstünde ~0,6 m kamera; CC BY 4.0): maskeler derinlikten **otomatik** üretildi (`training/otomatik_etiket.py`: RANSAC zemin düzlemi → 1 zemin, 0 engel, 255 derinlik yok/uzak/kenar). Eğitimde slam/slam2/slam3'ten 2031 kare, doğrulamada pioneer_360'tan 277 kare.
  - *NYU Depth V2* (Silberman vd., ECCV 2012; 464 farklı iç mekân): resmi etiketlerden "floor" ve "floor mat" → zemin, etiketsiz → 255, diğerleri → engel (`training/nyu_hazirla.py`). Eğitim 1231 kare; NYU'nun kendi test bölümünden 136 kare doğrulama. İnsan içeren 82 kare atıldı.
  - *SUN RGB-D* (Song vd., CVPR 2015; NYU kısmı hariç, Kinect v2 / RealSense / Xtion ile çekilmiş binlerce farklı iç mekân): kare başına nesne adlarından floor, ground, halı/kilim/paspas → zemin, diğerleri → engel (`training/sunrgbd_hazirla.py`). Resmi bölme: eğitim 4306 kare, test bölümünden 587 kare doğrulama. İnsan içeren 197 kare atıldı.
  - *TUM RGB-D fr3* (CC BY 4.0; structure_texture_near, nostructure_texture_near_withloop, structure_notexture_near — eğitimdeki salondan farklı bir salon, kamera 0,76–1,02 m, yere yakından bakış; yerde posterler zemin, kumaş kaplı kutular engel): maskeler derinlikten otomatik (`training/otomatik_etiket.py`, `training/veri_hazirla.py --onek rgbd_dataset_freiburg3_`), 1183 kare. Kayıtlarda insan yok.
  - *3D simülasyon evi* (`araclar/sim/`, kendi yaptığımız three.js sahnesi): kusursuz etiket (zemin meshleri ayrı çizilir), rastgele görünüm (zemin dokusu ve tonu, duvar renkleri, ışık, fazladan kutular; eğim 0–35°, kamera 0,35–0,7 m), 1600 kare. Amaç: kamera duvara/zemine çok yakın bakınca zeminin kaçırılması. Aynı evin değiştirilmemiş görünümünden 400 karelik ayrı ölçüm seti (`sim_ev`) eğitime girmez; ama geometri aynı olduğundan bağımsız test sayılmaz.
  - *Bağımsız test (eğitime hiç girmedi):* TUM fr1_floor (başka bir ofis, kamera 0,61 m; insan görünen kareler çıkarıldı), derinlikten otomatik etiket, 683 kare. Açık not: hata analizinde ve karar eşiğinin (engel payı) seçiminde diğer setlerle birlikte bu sete de bakıldı; ağırlıklar bu kareleri hiç görmedi.
  - Tüm kareler 512×288'e **kırpmadan** ölçeklendi (kartta tiovxmultiscaler'ın yaptığıyla aynı geometri).
- **Test verisi:** `test-seti/` — yukarıdaki bağımsız TUM fr1_floor kaydından **304 kare** (iki karede bir; ayak/bacak görünen 455–530 arası kareler ve daha önce çıkarılan insanlı kareler yok). Ofis, eğitimdeki hiçbir mekânla aynı değil; ağırlıklar bu kareleri görmedi. Maskeler Kinect derinliğinden otomatik (RANSAC zemin düzlemi; 1 zemin, 0 engel, 255 derinlik yok/kenar). Kaynak zaman damgaları `test-seti/kaynak.csv`'de. Biçim: [Test Seti Biçimleri](https://docs.t3gemstone.org/tr/competitions/t3-gemstone-challenge/edge-ai/test-set-formats) → Segmentasyon (`siniflar.txt`, `goruntuler/`, `maskeler/`; 255 = yok sayılır). Lisans: TUM RGB-D, CC BY 4.0 (Sturm vd., IROS 2012).
- **Eğitim süreci:** PC'de, yalnız CPU (PyTorch 2.4.0, `~/Projects/egitim-venv`; betikler `training/`). TI model zoo'nun COCO üzerinde ön-eğitimli ağırlıklarından ince ayar: önce TUM salonu (12 tur × ~8,4 dk), sonra salon + NYU (6 tur × ~13,6 dk), sonra salon + NYU + SUN RGB-D (6 tur × ~31 dk), en son + TUM fr3 ve "yere yakın bakış" çoğaltmasıyla (3 tur × ~39 dk), son olarak + simülasyon verisi (3 tur × ~44 dk). AdamW, lr 2e-4 (OneCycle), çevirme + ölçekle-kırp + parlaklık + loş ortam (gama, kararma, gürültü) çoğaltması. En iyi model doğrulama mIoU ortalamasıyla seçildi.
- **Hızlandırıcıya derleme:** TI `edgeai-tidl-tools` **11_00_06_00** (AM67A, `training/tidl_derle.py`), INT8, 50 kalibrasyon karesi (salon + NYU + SUN + fr3 eşit, yalnız eğitim bölümlerinden) × 10 tekrar. (11_00_08_00 ile derlenen ağ, kartın C7x yazılımıyla açılmadı.)
- **Hızlandırıcıda / CPU'da çalışan kısım:** Modelin **124/124 düğümü C7x/MMA'da**, CPU'ya düşen katman yok. Segmentasyon dışında kartın diğer birimleri de kullanılıyor:

  | Birim | İş | Durum |
  |---|---|---|
  | C7x + MMA | Zemin segmentasyonu (TIDL) | 19,9 ms/kare |
  | VPU | H.264 çözme (video girişi) ve H.264 kodlama (kayıt) | ✅ |
  | VPAC-MSC | 512×288'e ölçekleme | ✅ |
  | DMPAC-DOF | Optik akış → zemin odometrisi | ✅ akış 1,4 ms/kare |
  | A53 (CPU) | IMU okuma + AHRS (C, 100 Hz), kuş bakışı dönüşüm, kroki, A* (C), arayüz | – |

- **Hazır model kullanıldıysa:** Ön-eğitimli ağırlık: TI edgeai-modelzoo `dlv3p_mnv2_cocoseg21` (BSD 3-Clause, Texas Instruments). Ağ tanımı: TI edgeai-tensorlab r11.0 (BSD 3-Clause).

## Sonuçlar

**`test-seti/` sonuçları** (304 kare, `degerlendir.sh`):

| | PC, CPU (ONNX, float) | Kart, TIDL (C7x/MMA, INT8) |
|---|---|---|
| mIoU | 0,835 (zemin IoU 0,947, engel IoU 0,724; piksel doğruluğu 0,954) | **0,8442** (zemin IoU 0,9515, engel IoU 0,7369; piksel doğruluğu 0,9573)¹ |
| FPS / gecikme ort. (ms) | 166,8 / 6,0 (PC işlemcisi, kartla karşılaştırılamaz) | **48,9 FPS** / 20,5 ms (p95 20,7 ms; model 19,9 ms) |

¹ Kartta `olcum/calistir.py --takim wolves` ile ölçüldü (19 Ara 2026, TIDL C7x/MMA, 304 kare). INT8 sonucunun float'tan biraz yüksek çıkması önceki PC öykünmesiyle tutarlı (fr1_floor 82,31 → 83,31).

Geliştirme sırasında kartta yapılan ölçümler (ayrıntı ve yöntem: [`docs/olcumler.md`](docs/olcumler.md)):

**Hızlandırıcı ve yalnız CPU.** Aynı ONNX modeli kartta C7x/MMA'da (TIDL) **19,9 ms/kare**, yalnız ARM çekirdeklerinde **750–820 ms/kare** (~38× hızlanma). INT8 nicemlemenin doğruluk maliyeti küçük (PC öykünmesi, 40'ar kare, float / TIDL mIoU): salon %99,63 / %99,61; NYU %89,63 / %89,57; SUN RGB-D %86,60 / %87,75; fr1_floor %82,31 / %83,31. (Süreler 7 Ara modeliyle ölçüldü; mimari aynı.)

**Genelleme (görülmemiş mekânlar).** Yalnız TUM salonuyla eğitilen model NYU test bölümünde %65,3 mIoU (zemin IoU %41,0) verdi; NYU eklenerek ince ayar yapılınca %88,9 (zemin IoU %80,5); SUN RGB-D de eklenince %90,9 (zemin IoU %84,0). SUN RGB-D doğrulamasında (587 kare) %85,4 → %89,6 (zemin IoU %77,2 → %83,7). Engelin zemin sanılması (robot için tehlikeli hata) NYU'da %29,5 azaldı. Kalan tipik hatalar: koyu halı engel, üstten görülen masa/tezgâh zemin sanılıyor. Modelin hiç görmediği, kameranın 0,61 m'de yere baktığı TUM fr1_floor kaydında (683 kare) TUM fr3'ün yere yakın kayıtları ve "yere yakın bakış" çoğaltmasıyla mIoU %74,4 → %82,4, simülasyon verisiyle %84,4; karar eşiği (engel payı 0,5, son evrişime gömülü) tehlikeli hatayı (engel → zemin) hiçbir sette artırmayacak şekilde seçildi (ayrıntı `docs/olcumler.md`).

**Uçtan uca hat** (kartta; kamera + segmentasyon + eğim + odometri + kroki + A* + MJPEG arayüzü açık):

| Sürüm | Video kaynağı | İşlenen FPS |
|---|---|---|
| İlk sıralı Python sürümü | 17 FPS | 0,3 |
| IMU ve RANSAC vektörel, A* C'de | 17 FPS | ~5,5 |
| Model ve arayüz ayrı iş parçacığında, kroki seyreltildi | 30 FPS | ~20 |
| **Odometri DMPAC-DOF'ta** | 30 FPS | **~30 (kaynak hızı)** |

**Odometri doğruluğu** (TUM pioneer_360, 16,3 m yol, hareket yakalama sistemine göre konum hatası RMSE):

| | Akış süresi | Konum hatası | Yolun %'si |
|---|---|---|---|
| OpenCV Lucas–Kanade (CPU) | 22 ms + köşe arama | 0,95 m | %5,8 |
| **DMPAC-DOF (donanım)** | **1,4 ms** | **0,50 m** | **%3,1** |

**Kuş bakışı mesafe doğruluğu** (TUM kayıtlarında, Kinect derinliğine göre, yalnız ivmeölçerden eğimle; kart IMU'sunda jiroskop da var): 1–2 m'de %2,5–3,2, 4–5 m'de %7,9–9,1 hata.

## Demo videosu

[YouTube bağlantısı (liste dışı ya da herkese açık); aynı bağlantı başvuru formunda da paylaşılır. 30–90 saniye uzunluğunda, kesintisiz ve kurgusuz canlı çalışma çekimi olmalıdır. Kart, düzenek ve modelin gerçek bir ortamda gerçek zamanlı çalışması anlaşılır biçimde gösterilmeli; test verisi olarak sunulan içeriğin modelin başarımında avantaj yaratmadığı gösterilmelidir. Anlatım ya da altyazı eklenebilir.]

Videodaki çalışma: kart üzerinde gerçek zamanlı, ekran kaydı kartın kendi VPU'suyla (H.264) alındı. Girdi, TUM RGB-D
`freiburg2_pioneer_360` kaydı (kamera düzeneği yokken kayıtlı veri; eğim TUM ivmeölçerinden). Bu kayıt test setinde
(fr1_floor) **değil**, başka bir mekân. Ekranda: sol üstte TIDL segmentasyonu (yeşil zemin, kırmızı engel), sol altta
kuş bakışı görünüm, sağda biriken kroki, A* yolu ve yön önerisi. Üst satırda MCU R5F'teki çalışırken öğrenen başlığın
güncelleme sayısı var. Model, DOF, kroki ve öğrenme aynı anda çalışırken 13–14 FPS.

## Bu yarışmadaki katkı

Proje bu yarışma için geliştirilmiştir. Öne çıkan kendi katkılarımız:

- **Çalışırken öğrenen model — üç çekirdek birlikte** ([`araclar/ogrenen/`](araclar/ogrenen/)). Eğitilmiş model donmuştur; yeni bir mekânda hep aynı hatayı yapar. Bizim sistemimizde model kartta, çalışırken ve etiketsiz olarak bulunduğu yere uyarlanır. Öğretmen geometridir: düz zemin optik akışta 8 parametreli düzlem akışı modeline uyar, engel uymaz. DMPAC-DOF akışından çıkan "kesin zemin / kesin engel" hücreleri, modelin son katmanını (304 ağırlık) küçük adımlarla düzeltir. Öğrenme **MCU R5F'teki kendi firmware'imizde** koşar (`mcu/r5f_imu/r5f_ogren.c`: SGD, ilk ağırlığa bağ, kayma freni, kendini denetleme; IMU görevinin altında öncelikte). Yeni ağırlıklar **C7x'te çalışma anında girdi** olarak kullanılır: başlık TIDL'in sabit Conv'u yerine `Conv_birler(F ⊙ w) + b` olarak yazıldı (127/127 düğüm C7x). Böylece C7x firmware'ine dokunmadan, model her karede R5F'in o ana kadar öğrendiği ağırlıkla koşar. Sonuçlar: hiperparametreler başka bir dizide (pioneer_360) seçildi, sınama fr1_floor'da yapıldı. **fr1_floor mIoU 0,8387 → 0,8433**, test-seti karelerinde 0,8354 → 0,8436. Kazanç küçük ve dürüstçe raporluyoruz: tehlikeli hata %3,1 → %3,5 artıyor; model zaten iyiyse (pioneer_360, 0,997) değişiklik yok. **Kartta uçtan uca ölçüldü** (C7x + R5F, test-seti 304 kare): öğrenme kapalıyken 0,8421, açıkken **0,8499** (+0,0078; PC'deki +0,0082 ile aynı). Tehlikeli hata kartta %3,7 → %5,2. Gerçek R5F'in öğrendiği ağırlıklar Python sürümüyle göreli 1,5·10⁻⁸ içinde aynı. SGD 2,2 ms; öğrenirken aynı firmware'deki 1 kHz IMU örneklemesinin en büyük sapması 6 µs. Uygulamada DOF ile 16 FPS (öğrenmesiz 27 FPS). Jüri değerlendirmesi bu sistemi kullanmaz (orijinal model değişmedi); uygulamada `--ogren r5f`.
- **Tüm hat kartın özel birimlerinde:** segmentasyon C7x/MMA'da (124/124 düğüm), ölçekleme VPAC-MSC'de, odometri için optik akış DMPAC-DOF'ta (22 ms → 1,4 ms, konum hatası 0,95 → 0,50 m), video çözme/kayıt VPU'da; kart IMU'su kendi C programımızla (100 Hz, Mahony AHRS) okunuyor, A* C'de.
- **MCU R5F'te kendi gerçek zamanlı firmware'imiz** ([`mcu/r5f_imu/`](mcu/r5f_imu/)). Edge AI kurulumunda C7x'ler ve main R5F TI vision_apps'e aittir; MCU R5F boş kalır ve kartın IMU'su tam bu çekirdeğin SPI hattına (MCU_MCSPI0) bağlıdır. IMU okuma ve AHRS'yi Linux'tan alıp bu çekirdekte çalışan FreeRTOS firmware'ine taşıdık: 1 kHz deterministik örnekleme (Linux'ta 100 Hz idi), her örnekte Mahony AHRS, firmware içinde zamanlama ölçümü, RPMsg ile Linux'a 100 Hz paket; Linux köprüsü (`imu/r5f_kopru`) aynı UDP biçimini verdiği için uygulama değişmeden çalışır. ICM-20948 sürücüsü ve AHRS Linux sürümüyle aynı kaynak dosyalardır. Firmware yalnızca Linux ile IPC kurar, vision_apps'in belleğine ve diğer çekirdeklere dokunmaz (linker haritasında doğrulandı); pinmux yazmaz, kalıcı değişiklik yapmaz (`r5f.sh geri`). T3'ün kendi NuttX çalışması main R5F'i kullandığından Edge AI ile birlikte çalışamaz; bu firmware ikisini aynı anda mümkün kılar. **Kartta çalışıyor (19 Ara 2026, ölçüldü):** 1000 Hz, örnek aralığı 999–1001 µs, en büyük sapma **1 µs**; 4 çekirdek + bellek + disk yükü altında da 1 µs (23 760 örnekte >50 µs sapma 0). Aynı işi Linux kullanıcı alanında yapınca (`imu/jitter_linux`) boşta en büyük sapma 2,2 ms, aynı yükte **8,2 ms** ve örneklerin %10,8'i 500 µs'den fazla gecikiyor; SCHED_FIFO ile bile 127 µs. Asıl yükte, yani tüm uygulama çalışırken (TIDL + DOF + kroki + A* + VPU kaydı + çalışırken öğrenme): R5F'te en büyük sapma 50 µs (64 840 örnekte >50 µs sapma 0, SPI hatası 0). Linux'ta aynı yükte 11,6 ms (örneklerin %19,9'u >500 µs), SCHED_FIFO ile 692 µs. Kartta bulduğumuz bir donanım ayrıntısı: MCSPI sürücüsü açılışta modülü sıfırlayınca aynı hattaki diğer aygıtların (CS0–CS2, basınç sensörü) seçme hatları etkin-yüksek kipe düşüp aygıtları IMU ile aynı anda seçiyor ve MISO'da çakışma veriyordu; firmware bu kanalları Linux gibi etkin-düşük kurar. Ayrıntı ve ölçümler: klasör README'si, `docs/olcumler.md`.
- **C7x'te modelden bağımsız geometri denetimi** ([`araclar/c7x_geometri/`](araclar/c7x_geometri/)): öğrenen modelin öğretmeni. Ölçülen akış ile beklenen zemin akışı arasındaki farkı (artık) hesaplayan işlemi **bir ONNX grafiği olarak yazıp TIDL ile C7x'e derledik** (yalnız Conv/Mul/Add/Abs; 7/7 düğüm C7x). Gerçek veride (fr1_floor, DOF yerine DIS) artık, modelin hatalı kararlarını doğrularından **AUC 0,68** (sahte zemin) ve **0,74** (sahte engel) ile ayırıyor. Tek karede pikselleri doğrudan çevirmek kazanç getirmedi (mIoU 0,8406 → 0,8410). Aynı sinyal, kareler boyunca birikerek modeli öğreten sahte etiket olarak kullanılınca kazanç verdi (yukarıda).

  ![Geometri denetimi örneği](docs/gorseller/geo_ornek.jpg)

  *Soldan sağa: model "zemin" dediği yer; C7x grafiğinin ürettiği artık; artığı yüksek olduğu için şüpheli bulunan "zemin" hücreleri; gerçekte engel olup zemin sanılan hücreler (duvar dibi).*

## Kullanılan yapay zekâ araçları

Proje fikri, kapsamı ve tasarım kararları takıma aittir. Geliştirmede Claude Code (Anthropic) kullanıldı: kod yazımı, seçenek ve alternatif önerme, kartta ölçüm ve hata ayıklama. Asistanın önerileri takım tarafından değerlendirildi; hangisinin uygulanacağına takım karar verdi. Tüm ölçümler kartta yeniden üretilebilir.

## Takım ve lisans

- **Takım:** wolves
- **Takım Kaptanı:** stkyzn
- **Üyeler:** stkyzn, coghill
- **Danışman:** yok
- **Lisans:** Bu repodaki çalışmalar referans repodaki lisans koşullarına tabidir; [LICENSE](LICENSE) dosyasına bakın.
- **Üçüncü taraf model, veri seti ve kütüphaneler:**
  - TI edgeai-tensorlab r11.0 ve edgeai-modelzoo (ağ tanımı, ön-eğitimli ağırlık `dlv3p_mnv2_cocoseg21`) — BSD 3-Clause, Texas Instruments.
  - TI MCU+ SDK 10.01 (FreeRTOS, MCSPI ve IPC sürücüleri, SysConfig; MCU R5F firmware'i) ve T3 Gemstone examples (`ipc_rpmsg_echo_linux` başlangıç projesi, ICM-20948 sürücüsü ve Mahony AHRS — Apache 2.0, T3 Vakfı) — BSD 3-Clause / Apache 2.0.
  - TI edgeai-tidl-tools 11_00_06_00 (derleme) ve kartın Edge AI SDK'sı (onnxruntime-tidl, TIOVX GStreamer eklentileri) — Texas Instruments lisansları.
  - TUM RGB-D veri seti (Sturm vd., IROS 2012) — CC BY 4.0.
  - NYU Depth Dataset V2 (Silberman, Hoiem, Kohli, Fergus, *Indoor Segmentation and Support Inference from RGBD Images*, ECCV 2012). Orijinal sayfada lisans belirtilmemiş, yalnızca bu makaleye atıf isteniyor. Kullanılan kopya: Hugging Face `jagennath-hari/nyuv2` (yükleyenin beyanı: MIT).
  - SUN RGB-D (Song, Lichtenberg, Xiao, *SUN RGB-D: A RGB-D Scene Understanding Benchmark Suite*, CVPR 2015; içerdiği B3DO — Janoch vd., ICCV-W 2011 — ve SUN3D — Xiao, Owens, Torralba, ICCV 2013 — kareleriyle). Sayfada lisans belirtilmemiş, bu makalelere atıf isteniyor. NYU kısmı kullanılmadı (yukarıdaki NYU kopyasıyla çakışmasın).
  - `imu/`: ICM-20948 sürücüsü ve AHRS, T3 Vakfı'nın `examples/imu` örneğinden (Apache 2.0) türetilip takımca UDP çıkışı eklendi; dosya başlıkları korunmuştur.
  - PyTorch, ONNX, ONNX Runtime, OpenCV, NumPy, GStreamer (eğitim ve çalışma ortamı).
