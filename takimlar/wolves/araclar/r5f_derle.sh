#!/usr/bin/env bash
# KROKİ MCU R5F IMU firmware'ini PC'de derler (TI MCU+ SDK 10.01, ti-arm-clang 3.2.2, SysConfig 1.20).
# Araçlar T3 örnek reposunun `task fetch-ti` adımıyla kurulur; TI_ARACLAR o klasörü gösterir.
#   bash araclar/r5f_derle.sh            → mcu/r5f_imu/kroki_r5f_imu.mcu-r5f0_0.release.strip.out
set -euo pipefail
kok="$(cd "$(dirname "$0")/.." && pwd)"
export TOOLS_PATH="${TI_ARACLAR:-$HOME/Projects/examples/build/ti}"
[ -d "$TOOLS_PATH/ti-processor-sdk-rtos-j722s-evm-10_01_00_04/mcu_plus_sdk_j722s_10_01_00_22" ] || {
    echo "MCU+ SDK bulunamadı: $TOOLS_PATH (T3 examples: devbox shell → task fetch-ti)"; exit 1; }
cd "$kok/mcu/r5f_imu/ti-arm-clang"
rm -f kroki_r5f_imu.mcu-r5f0_0.release.strip.out
set +o pipefail
make -s -j"$(nproc)" "$@" 2>&1 | grep -v -E "^(Compiling|Writing|Unchanged|\.)"
set -o pipefail
[ -f kroki_r5f_imu.mcu-r5f0_0.release.strip.out ] || { echo "HATA: derleme başarısız (eski ikili kopyalanmadı)"; exit 1; }
cp -f kroki_r5f_imu.mcu-r5f0_0.release.strip.out ..
echo "derlendi: $kok/mcu/r5f_imu/kroki_r5f_imu.mcu-r5f0_0.release.strip.out ($(stat -c %s ../kroki_r5f_imu.mcu-r5f0_0.release.strip.out) bayt)"
