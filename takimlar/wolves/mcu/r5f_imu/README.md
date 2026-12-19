# MCU R5F'te gerçek zamanlı IMU firmware'i

**Durum (19 Ara 2026): kartta çalışıyor ve ölçüldü** (aşağıda "Kartta ölçüm").

## Neden

T3 Gemstone O1'de Edge AI kurulumu (t3-gem-o1-edgeai 11.0) kartın çekirdeklerini şöyle kullanır:

| Çekirdek | Çalışan | Bu proje için |
|---|---|---|
| C7x #1 | TI vision_apps (TIDL: segmentasyon modelimiz) | dokunulmaz |
| C7x #2 | TI vision_apps (TIOVX) | dokunulmaz |
| main R5F | TI vision_apps (VPAC/MSC, DMPAC/DOF sürücüleri) | dokunulmaz |
| **MCU R5F** (`79000000.r5f`) | **boş** (remoteproc `offline`) | **bu firmware** |

Kartın IMU'su (ICM-20948) tam MCU R5F'in alanındaki SPI denetleyicisine (MCU_MCSPI0, CS3) bağlıdır. Şimdiye kadar
IMU, Linux'ta kullanıcı alanında (`imu/imu-udp`, spidev, 100 Hz) okunuyordu. Bu süreç, TIDL, GStreamer/TIOVX ve
Python uygulamasıyla aynı A53 çekirdeklerini paylaşıyor; örnekleme aralığı Linux zamanlayıcısına bağlı.

T3'ün kendi gerçek zamanlı çalışması (NuttX, IMU + RPMsg) **main R5F**'i kullanır; o çekirdek Edge AI kurulumunda
vision_apps'e ait olduğu için ikisi birlikte çalışamaz. Bu firmware aynı işi **boştaki MCU R5F'te** yapar:
yapay zekâ, VPAC ve DOF çalışmaya devam ederken IMU deterministik olarak okunur.

## Ne yapar

- **1 kHz örnekleme** (en yüksek öncelikli FreeRTOS görevi): ICM-20948'den ivme + jiroskop + manyetometre tek SPI
  okumasıyla (4 MHz, yoklamalı), her örnekte Mahony AHRS (`imu/ahrs.c`, Linux sürümüyle aynı kod). ICM-20948 sürücüsü
  de Linux'takiyle aynı dosya (`imu/icm20948.c`, `-DICM20948_R5F` ile yalnızca SPI aktarımı ve günlük değişir).
- **Zamanlama ölçümü** firmware'in içinde: örnekleme aralığı min/max, 1000 µs'den en büyük sapma, 50 µs'yi aşan
  örnek sayısı, SPI ve AHRS süreleri. Her paketle Linux'a gelir.
- **100 Hz RPMsg paketi** (`r5f_imu_protokol.h`): dördey, jiroskop, ivme, R5F zaman damgası, istatistikler. Ayrı
  görevden ve beklemeden gönderilir; Linux geç okursa paket düşer ama örnekleme aksamaz.
- **Komutlar** (Linux → R5F): akışı başlat/durdur, manyetometre kalibrasyonunu (`imu_mag_cal.conf`) yükle.
- **Linux köprüsü** `imu/r5f_kopru`: paketleri `imu-udp` ile aynı biçimde `127.0.0.1:5005`'e verir →
  `kroki.app --imu kart` **değişmeden** çalışır. `--istat` her saniye zamanlama özetini basar, `--csv` kaydeder.
- **Çevrimiçi öğrenici** (`r5f_ogren.c`, RPMsg uç noktası 15, en düşük öncelik): segmentasyon modelinin son başlığını
  (304 ağırlık + sapma) Linux'un yolladığı sahte etiketli örneklerle SGD'den geçirir, yeni ağırlığı geri yollar; Linux
  bunu bir sonraki karede C7x'e girdi olarak verir. Ayrıntı ve ölçümler: [`araclar/ogrenen/`](../../araclar/ogrenen/).
  Not: R5F FreeRTOS'ta float kullanan her görev `portTASK_USES_FLOATING_POINT()` çağırmalı (çağrılmayınca IMU görevi
  araya girdiğinde öğrenicinin float yazmaçları bozuluyordu; kartta bulundu).

## Güvenlik (vision_apps'i bozmamak için)

- **Yalnızca Linux ile IPC** (`example.syscfg`: diğer dört çekirdeğe `NONE`). `IpcNotify_syncAll` yok. vision_apps'in
  RTOS IPC bölgesi 0xA5000000'a hiçbir şey yerleşmez (linker haritası: `DDR_IPC_VRING_RTOS used 0`).
- Bellek: yalnızca kartın açılışta MCU R5F'e ayırdığı 0xA1000000 (vring) ve 0xA1100000.. (kaynak tablosu, günlük,
  kod/veri ~200 KB). `r5f.sh yukle` bu bölgelerin aygıt ağacında olduğunu denetler; yoksa yüklemez.
- **Pinmux yazılmaz** (`pinmux_yok.c`): padleri Linux açılışta kurar. UART kullanılmaz; günlük Linux'tan
  `/sys/kernel/debug/remoteproc/remoteprocN/trace0` ile okunur.
- D0/D1 yönü kartın DT'sine göre değişebileceği için firmware açılışta iki yönü de dener (WHO_AM_I = 0xEA).
- Kalıcı değişiklik yok: `r5f.sh geri` ya da yeniden başlatma kartı özgün haline döndürür. `degerlendir.sh` bunu kullanmaz.

## Derleme (PC) ve çalıştırma (kart)

```bash
# PC: TI araçları T3 examples reposundaki `task fetch-ti` ile (MCU+ SDK 10.01, ti-arm-clang 3.2.2, SysConfig 1.20)
bash araclar/r5f_derle.sh                       # → mcu/r5f_imu/kroki_r5f_imu.mcu-r5f0_0.release.strip.out (repoda)

# Kart (root):
bash araclar/c_derle.sh                         # imu/r5f_kopru'yu da derler
sudo bash mcu/r5f_imu/r5f.sh yukle              # denetim → SPI'yi Linux'tan ayır → MCU R5F'te başlat → günlük
imu/r5f_kopru --istat                           # 100 Hz paket, zamanlama özeti; kroki.app --imu kart aynı UDP'yi dinler
sudo bash mcu/r5f_imu/r5f.sh geri               # her şeyi geri al
```

## Kartta ölçüm (19 Ara 2026)

Yük: 4 çekirdekte meşgul döngü + `dd` bellek kopyası + `dd conv=fsync` disk yazımı. Her satır 10 s.
Linux tarafı `imu/jitter_linux.c` ile ölçüldü: aynı sürücü, aynı `get_agmt`, 1 kHz, `clock_nanosleep(TIMER_ABSTIME)`.

| Nerede | Yük | En büyük sapma | >50 µs | >500 µs |
|---|---|---|---|---|
| **MCU R5F (bu firmware)** | boş | **1 µs** | 0 | 0 |
| **MCU R5F (bu firmware)** | yük | **1 µs** | 0 / 23 760 | 0 |
| Linux, normal öncelik | boş | 2159 µs | %0,18 | %0,04 |
| Linux, normal öncelik | yük | 8164 µs | %17,3 | %10,8 |
| Linux, SCHED_FIFO 80 | yük | 127 µs | %4,0 | 0 |

SPI okuması (23 bayt, 4 MHz) 97–107 µs, AHRS 1 µs. RPMsg'de düşen paket 0; Linux'un paketi alma aralığı
yükte 26 ms'ye çıkıyor ama veri R5F'te doğru zamanda örneklendiği için bu yalnız gecikmedir, kayıp değildir.
Durgun kartta R5F ve Linux aynı AHRS kodunu kullanır. Manyetometre kalibrasyonu yokken R5F mutlak yöne
oturur (IMU yongası kartın alt yüzünde olduğundan roll ≈ 180°; uygulama `KartImu.bekle()` bunu zaten bekler).

### Kartta bulunan sorun: aynı hattaki diğer seçme (CS) hatları
İlk denemede WHO_AM_I doğru (0xEA) okunuyor ama sonraki okumalar bozuluyordu (jiroskop 500 °/s, manyetometre
yok). Linux çalışırken MCSPI yazmaçları `/dev/mem` ile okundu: Linux dört kanalın hepsini `EPOL=1`
(etkin-düşük) kurar. MCU+ sürücüsü `MCSPI_open`'da modülü sıfırlıyor ve yalnız kullandığı CS3'ü kuruyor; CS0–CS2
sıfırlama değerinde (`EPOL=0`, etkin-yüksek) kalınca boştayken düşük oluyor, yani hattaki diğer aygıtlar (CS1'deki
basınç sensörü dahil) IMU ile aynı anda seçiliyor ve MISO'da çakışıyordu. Firmware açılışta CS0–CS2'ye `EPOL=1`
yazar; bundan sonra SPI hatası 0, manyetometre bulunuyor (durum 0xb).

Henüz ölçülmeyenler: TIDL + DOF + uygulama tam yükteyken (yukarıdaki yük yapay), A53 CPU yükü karşılaştırması,
60 sn yaw kayması.
