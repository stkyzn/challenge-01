#!/usr/bin/env bash
# KROKİ 3D simülasyonu + kart (PC'den çalıştırılır; yalnızca test aracı, canlı sistemin parçası değil):
#   araclar/sim_baslat.sh [ek app seçenekleri...]     ör. araclar/sim_baslat.sh --poz gercek
# 1) PC'de araclar/sim/sunucu.py (8090) açılır, 2) takım klasörü karta gönderilir, 3) kartta araclar/app_sim.py
#    çalışır (TIDL modeli → kuş bakışı → kroki → A*), sonuçlar http://192.168.7.2:8080 (pano + /durum JSON).
# Kart kareleri SSH ters tüneliyle çeker (kartta 127.0.0.1:8090 → PC'de localhost:8090): PC'nin güvenlik duvarı
# (nftables) karttan gelen bağlantıyı engelliyor, tünel için ayar değiştirmek gerekmiyor.
# Tarayıcı: http://localhost:8090/  (WASD + fare; sol tık hedef). Durdurmak: Ctrl+C (kart süreci SIGINT ile kapanır).
# Tam günlük kartta /tmp/kroki_sim.log.
set -euo pipefail
KART=gemstone@192.168.7.2
KOK=$(cd "$(dirname "$0")/.." && pwd)
EK="$*"

if ssh "$KART" 'pgrep -f "python3 (araclar/[a]pp_(sim|tum)\.py|-m [k]roki\.app)" >/dev/null'; then
  echo "HATA: kartta başka bir kroki süreci çalışıyor (önce onu durdurun)"; exit 1
fi
python3 "$KOK/araclar/sim/sunucu.py" --port 8090 --kart http://192.168.7.2:8080 &
SUNUCU=$!
trap 'kill $SUNUCU 2>/dev/null' EXIT
rsync -az --delete --exclude '.git' --exclude 'training/data/' --exclude '__pycache__/' --exclude 'src/kroki/c/*.so' \
  --exclude 'imu/imu-udp' --exclude 'imu/imu_mag_cal.conf' "$KOK/" "$KART:/home/gemstone/challenge-01/takimlar/wolves/"
echo "Tarayıcıda aç: http://localhost:8090/   (durdurmak: Ctrl+C)"
ssh -t -o ExitOnForwardFailure=yes -R 8090:localhost:8090 "$KART" "sudo -n bash -c 'source /opt/t3-edgeai-env >/dev/null 2>&1; cd /home/gemstone/challenge-01/takimlar/wolves; \
  PYTHONPATH=src:araclar PYTHONDONTWRITEBYTECODE=1 timeout -s INT 3600 python3 araclar/app_sim.py --sim http://127.0.0.1:8090 \
  --yayin 8080 --hedef nokta --h 0.5 --pano-hz 6 $EK 2>&1 | tee /tmp/kroki_sim.log | grep --line-buffered -E \"^t=|^bitti|^sim|HATA|UYARI|Traceback|Error\"'" || true
