#!/usr/bin/env bash
# KROKİ C kodlarını derler (PC'de ve kartta aynı komut; kartta gcc var).
#   src/kroki/c/libkroki_astar_<mimari>.so  A* çekirdeği (git dışında; planner.py bulamazsa Python A*'a düşer)
#   imu/imu-udp                             kart IMU'su (ICM-20948, SPI) → AHRS → UDP; yalnızca kartta çalışır
set -euo pipefail
kok="$(cd "$(dirname "$0")/.." && pwd)"
cd "$kok/src/kroki/c"
gcc -O2 -shared -fPIC -o "libkroki_astar_$(uname -m).so" astar.c -lm
echo "derlendi: $(pwd)/libkroki_astar_$(uname -m).so"
cd "$kok/imu"
gcc -O2 -Wall -o imu-udp main.c icm20948.c ahrs.c mag_cal.c fft_client.c -lm
echo "derlendi: $(pwd)/imu-udp"
