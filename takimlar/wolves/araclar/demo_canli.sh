#!/usr/bin/env bash
# Canlı gösterim (PC'den çalıştırılır): kart kayıtlı videoyu işler, pano tarayıcıda izlenir.
#   araclar/demo_canli.sh [video_kart_yolu] [tum_dizini_kart_yolu] [ek app seçenekleri...]
#   ör. bilinmeyen oda (elde ~1,4 m): araclar/demo_canli.sh /home/gemstone/videolar/fr1_room.mp4 /home/gemstone/videolar/tum_fr1_room --h 1.4
# Tarayıcı (USB-C ile karta bağlı PC'de): http://192.168.7.2:8080/
# Tam günlük kartta /tmp/kroki_demo.log (hata izinin tamamı burada).
# Durdurmak: Ctrl+C (SIGINT; TIOVX süreci güvenli kapanır. Asla kill -9 kullanma, kart yeniden başlatmak gerekir).
# Video karta önceden kopyalanmış olmalı:  scp video.mp4 gemstone@192.168.7.2:/home/gemstone/videolar/
set -euo pipefail
KART=gemstone@192.168.7.2
VIDEO=${1:-/home/gemstone/videolar/pioneer_360.mp4}
TUM=${2:-/home/gemstone/videolar/tum_pioneer_360}
shift $(( $# < 2 ? $# : 2 ))
EK="$*"
KOK=$(cd "$(dirname "$0")/.." && pwd)

rsync -az --delete --exclude '.git' --exclude 'training/data/' --exclude '__pycache__/' --exclude 'src/kroki/c/*.so' \
  --exclude 'imu/imu-udp' --exclude 'imu/imu_mag_cal.conf' "$KOK/" "$KART:/home/gemstone/challenge-01/takimlar/wolves/"
echo "Tarayıcıda aç: http://192.168.7.2:8080/   (durdurmak: Ctrl+C)"
ssh -t "$KART" "sudo -n bash -c 'source /opt/t3-edgeai-env >/dev/null 2>&1; cd /home/gemstone/challenge-01/takimlar/wolves; \
  PYTHONPATH=src PYTHONDONTWRITEBYTECODE=1 timeout -s INT 900 python3 araclar/app_tum.py --tum $TUM \
  --source file:$VIDEO --hedef kesif --yayin 8080 $EK 2>&1 | tee /tmp/kroki_demo.log | grep --line-buffered -E \"^t=|^bitti|HATA|Traceback\"'"
