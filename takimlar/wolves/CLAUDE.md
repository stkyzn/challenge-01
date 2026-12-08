# wolves — KROKİ (T3 Gemstone Challenge · Edge AI)

Tek kameradan (+ kart IMU'su) zemin segmentasyonu (TIDL) → kuş bakışı occupancy grid → A* yol planı.
Mimari, formüller, takvim: `docs/KROKI_TALIMATLAR.md`. **Tamamını okuma; sadece ilgili bölümü aç.**

## Ortam
- PC Python: sanal ortam `~/Projects/kroki-venv`; komutlar `~/Projects/kroki-venv/bin/python` ile çalıştırılır.
- Geliştirme PC'si: Pardus 25 (Debian 13 tabanlı). Paket komutları Debian'a göre.
- Kart: T3-GEM-O1 (TI AM67A), Ubuntu 22.04, aarch64, Python 3.10. SSH: `gemstone@192.168.7.2` (USB-C, sabit IP).
- TIDL root ister: `sudo su` → `source /opt/t3-edgeai-env` (SDK 11_00_00).
- Kart ortamı (root + t3-edgeai-env, 8 Ara 2026'da ölçüldü): numpy 1.26.4, OpenCV 4.5.4 (sistem paketi; Python bağlaması piramit girdisi kabul etmez), onnxruntime-tidl 1.15, tflite_runtime 2.12. **Sistem Python'una pip ile paket kurma/değiştirme.** Bağımlılık gerekiyorsa sabit sürümle `requirements.txt`'ye yaz.
- Kartta gcc var: küçük C kodları kartta derlenebilir; büyük derlemeler PC'de çapraz derlenir.
- Kamera yok: video `VideoSource` ile `file:` / `v4l2:` / `url:` (telefon akışı) kaynaklarından gelir.

## Kesin kurallar (yarışma)
- Sadece `takimlar/wolves/` altında değişiklik yap. Repo kökündeki `olcum/`, `sablon/` vb. dosyalara dokunma.
- `degerlendir.sh` internetsiz ve süre sınırlı çalışır: sadece `test-seti/` dosyalarından okur; kamera, IMU, ağ kullanmaz. Çıktı: `$CIKTI_DIZINI/sonuc.json`.
- `sonuc.json` alan adlarını `olcum/README.md`'den al; uydurma.
- Test setindeki mekânlar eğitimde kullanılmaz.
- Görüntülerde insan olmaz (ya da anonimleştirilir). Repoya kişisel veri, şifre, token koyma.
- Model TIDL dostu olmalı; CPU'ya düşen katman varsa raporla.

## Çalışma biçimi
- Kartta çalıştırma: `/kart-calistir <komut>`. Yarışma denetimi: `/yarisma-kontrol`. Model derleme: `/tidl-derle`.
- Uzun çıktıları kısalt (`| tail -n 60`, `grep -E "HATA|Error|Traceback"`).
- Yanıtlar kısa olsun: neyi, hangi dosyada, neden değiştirdiğini söyle; dosyanın tamamını tekrar yazdırma.
- TI API'lerini (onnxruntime-tidl seçenekleri, edgeai-tidl-tools betikleri) **tahmin etme**; resmi örnek koda bak ya da sor.
- Büyük bir değişiklikten sonra `python3 olcum/kontrol.py --takim wolves` (repo kökünden) çalıştır.
- Donanım (GStreamer/TIOVX, TIDL, çekirdek sabitleme, DOF) ile ilgili işlerde önce `docs/DONANIM.md`'nin ilgili bölümünü oku; bir iş donanıma taşınınca oradaki Durum sütununu güncelle ve ölçümü `docs/olcumler.md`'ye yaz.
- Oturum başında `docs/ILERLEME.md`'nin son 20 satırını oku.
- Kartta aynı anda yalnızca bir GStreamer/VPU süreci çalıştır. Her `gst-launch`, `gst-discoverer` ve `v4l2-ctl` komutuna `timeout -s INT 30` koy. Arka planda kart komutu bırakma.
