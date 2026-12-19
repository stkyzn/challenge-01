#!/usr/bin/env bash
# Canlı demo (yarışma videosu için): telefon kamerası → PC → (SSH ters tüneli) → kart.
# Kartta: MCU R5F firmware'i (1 kHz IMU + çalışırken öğrenen başlık), TIDL segmentasyon (C7x), kroki + A*,
# pano kaydı (VPU H.264). Pano PC tarayıcısında canlı izlenir: http://192.168.7.2:8090/
#
# Hazırlık:
#   1. Telefonda bir "IP Webcam" uygulaması açın (MJPEG akışı, ör. http://<telefon-ip>:8080/video).
#      Telefon ve PC aynı Wi-Fi'de olsun. PC'de tarayıcıda http://<telefon-ip>:8080/video açılıyorsa hazır.
#   2. Telefonu karta sabitleyin (kart IMU'su kameranın eğimini ölçer). Sabitlenemiyorsa: IMU=sabit:30,0
#
#   bash araclar/demo_telefon.sh <telefon-ip> [telefon-port=8080] [süre-sn=90]
#   IMU=sabit:30,0 bash araclar/demo_telefon.sh 192.168.1.23
# Kayıt kartta /home/gemstone/videolar/canli_demo.ts; PC'ye: scp gemstone@192.168.7.2:/home/gemstone/videolar/canli_demo.ts .
set -euo pipefail
TEL=${1:?telefon IP adresi gerekli}
PORT=${2:-8080}
SURE=${3:-90}
IMU=${IMU:-kart}
KART=gemstone@192.168.7.2
KOK=$(cd "$(dirname "$0")/.." && pwd)

curl -s -m 3 -o /dev/null "http://$TEL:$PORT/" || { echo "Telefona ulaşılamadı: http://$TEL:$PORT/ (aynı Wi-Fi? uygulama açık mı?)"; exit 1; }
rsync -az --exclude '.git' --exclude 'training/data/' --exclude '__pycache__/' --exclude 'tempDir/' \
  --exclude 'src/kroki/c/*.so' --exclude 'imu/imu-udp' --exclude 'imu/imu_mag_cal.conf' --exclude 'imu/r5f_kopru' \
  --exclude 'imu/jitter_linux' --exclude 'mcu/r5f_imu/ti-arm-clang/' "$KOK/" "$KART:/home/gemstone/challenge-01/takimlar/wolves/"
echo "Pano: http://192.168.7.2:8090/   (durdurmak: Ctrl+C)"
# -R: kartın 127.0.0.1:8081'i, PC üzerinden telefonun akışına gider (kartın Wi-Fi'ye çıkması gerekmez)
ssh -t -R 8081:"$TEL":"$PORT" "$KART" "sudo -n bash -c 'source /opt/t3-edgeai-env >/dev/null 2>&1; \
  cd /home/gemstone/challenge-01/takimlar/wolves; export PYTHONDONTWRITEBYTECODE=1; \
  bash mcu/r5f_imu/r5f.sh yukle | tail -3; \
  (timeout -s INT $((SURE + 30)) imu/r5f_kopru >/tmp/kopru_demo.txt 2>&1 &); sleep 1; \
  cd src; timeout -s INT $((SURE + 20)) python3 -m kroki.app --source url:http://127.0.0.1:8081/video \
    --imu $IMU --ogren r5f --hedef kesif --yayin 8090 --kayit /home/gemstone/videolar/canli_demo.ts --sure $SURE \
    2>&1 | grep --line-buffered -E \"^t=|^bitti|öğrenme|HATA|Traceback|Error\"; \
  cd ..; bash mcu/r5f_imu/r5f.sh geri | tail -1'"
