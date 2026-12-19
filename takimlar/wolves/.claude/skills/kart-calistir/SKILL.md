---
name: kart-calistir
description: Takım klasörünü T3 Gemstone O1 kartına rsync ile gönderir ve verilen komutu kartta root + Edge AI ortamıyla çalıştırır. Kodun kartta denenmesi, benchmark, app.py, evaluate.py ya da calistir.py çalıştırılması gerektiğinde kullan.
---

# Kartta çalıştır

Sabitler (bir kez doldur):
- `KART=gemstone@192.168.7.2`
- `KART_REPO=/home/gemstone/challenge-01`

## Adımlar
1. Repo kökünü bul: `ROOT=$(git rev-parse --show-toplevel)`
2. Takım klasörünü gönder (eğitim verisi, .git ve derlenmiş `.so` hariç: kartta `araclar/c_derle.sh` ile üretilen aarch64 `.so` `--delete` ile silinmesin):
   ```bash
   rsync -az --delete --exclude '.git' --exclude 'training/data/' --exclude '__pycache__/' --exclude 'src/kroki/c/*.so' --exclude 'imu/imu-udp' --exclude 'imu/imu_mag_cal.conf' \
     --exclude 'imu/r5f_kopru' --exclude 'imu/jitter_linux' --exclude 'mcu/r5f_imu/ti-arm-clang/' --exclude 'tempDir/' \
     "$ROOT/takimlar/wolves/" "$KART:$KART_REPO/takimlar/wolves/"
   ```
3. Komutu çalıştır (çıktıyı kısalt):
   ```bash
   ssh "$KART" "sudo -n bash -s" <<'EOF' 2>&1 | tail -n 60
   source /opt/t3-edgeai-env >/dev/null 2>&1
   export PYTHONDONTWRITEBYTECODE=1
   cd /home/gemstone/challenge-01
   $ARGUMENTS
   EOF
   ```
   `$ARGUMENTS` boşsa kullanıcıya hangi komutu çalıştıracağını sor.
4. Sonucu özetle: başarılı mı, FPS/gecikme gibi sayılar, varsa hatanın ilk satırı ve muhtemel nedeni.

## Hata durumları
- `sudo: a password is required` → kartta bu kullanıcı için parolasız sudo kurulu değil. Kullanıcıya söyle; kendin çözmeye çalışma.
- `ImportError` / NumPy ABI hatası → sistem paketlerine dokunma; hatayı raporla, `requirements.txt` ile çözüm öner.
- SSH bağlantı hatası → kartın açık ve USB-C bağlantısının aktif olduğunu kullanıcıya sor.
