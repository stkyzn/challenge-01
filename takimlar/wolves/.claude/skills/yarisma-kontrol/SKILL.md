---
name: yarisma-kontrol
description: Takım klasörünün yarışma kurallarına uygunluğunu denetler; kontrol.py'yi yerelde, calistir.py'yi kartta çalıştırıp durumu özetler. Commit/teslim öncesinde ya da "kontrol et", "basarili mi", "teslime hazır mı" denildiğinde kullan.
---

# Yarışma denetimi

## Şablon denetimi (yerel)
!`cd "$(git rev-parse --show-toplevel)" && python3 olcum/kontrol.py --takim wolves 2>&1 | grep -E "HATA|hata,|denetlendi" | head -n 30`

## Adımlar
1. Yukarıdaki çıktıda önce **HATA**'ları ele al; UYARI'ları sadece say.
2. Kartta değerlendirmeyi çalıştır (kart-calistir skill'indeki rsync + ssh kalıbıyla):
   `python3 olcum/calistir.py --takim wolves`
3. Kartta en son sonuç klasörünü oku, sadece gerekeni getir:
   ```bash
   ssh "$KART" 'd=$(ls -td /home/gemstone/challenge-01/sonuclar/*/ | head -1); cat "$d/ozet.csv"; tail -n 40 "$d/wolves/calistirma.log"'
   ```
4. Durum koduna göre yönlendir:
   | Durum | Bakılacak yer |
   |---|---|
   | `basarili` | Metrik, FPS ve gecikmeyi raporla |
   | `kurulum_hatasi` | `kurulum.log`, `requirements.txt`, `apt.txt`, `model/indir.txt` SHA256 |
   | `calistirma_hatasi` | `calistirma.log`'daki traceback |
   | `zaman_asimi` | Test seti boyutu, model hızı, gereksiz döngüler |
   | `sonuc_gecersiz` | `sonuc.json` alanlarını `olcum/README.md` ile karşılaştır |
5. Çıktı: kısa bir tablo (denetim, durum, metrik) ve en fazla 5 maddelik düzeltme listesi. Sadece `takimlar/wolves/` altını düzenle.
