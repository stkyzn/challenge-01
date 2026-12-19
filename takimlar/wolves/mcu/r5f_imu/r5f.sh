#!/usr/bin/env bash
# KROKİ MCU R5F IMU firmware'ini kartta yükler / durumunu gösterir / geri alır (root ister).
#   sudo bash mcu/r5f_imu/r5f.sh yukle    # denetim → Linux SPI sürücüsünü MCU_MCSPI0'dan ayır → firmware'i MCU R5F'te başlat
#   sudo bash mcu/r5f_imu/r5f.sh durum    # remoteproc durumu + firmware günlüğü (trace0)
#   sudo bash mcu/r5f_imu/r5f.sh geri     # MCU R5F'i durdur, özgün firmware adını geri yaz, SPI sürücüsünü geri bağla
# Dokunulmayanlar: C7x'ler (TIDL/TIOVX), main R5F (VPAC/DMPAC), vision_apps firmware dosyaları. Kalıcı değişiklik yok:
# yeniden başlatınca kart özgün haline döner. degerlendir.sh bunu kullanmaz.
set -euo pipefail

DIZIN="$(cd "$(dirname "$0")" && pwd)"
FW_KAYNAK="$DIZIN/kroki_r5f_imu.mcu-r5f0_0.release.strip.out"     # araclar/r5f_derle.sh üretir
FW_AD="kroki-r5f-imu.out"
OZGUN_AD="j722s-mcu-r5f0_0-fw"
SPI_AYGIT="4b00000.spi"
SPI_SURUCU="/sys/bus/platform/drivers/omap2_mcspi"

[ "$(id -u)" = 0 ] || { echo "root gerekli: sudo bash $0 $*"; exit 1; }

rproc=""
for r in /sys/class/remoteproc/remoteproc*; do
    if readlink -f "$r/device" | grep -q "79000000.r5f"; then rproc="$r"; fi
done
[ -n "$rproc" ] || { echo "HATA: MCU R5F (79000000.r5f) remoteproc'u yok"; exit 1; }

iz() {
    local t
    t="/sys/kernel/debug/remoteproc/$(basename "$rproc")/trace0"
    [ -r "$t" ] && tail -n "${1:-20}" "$t" || echo "(trace0 okunamadı: debugfs bağlı mı?)"
}

bolge_var() {   # reserved-memory altında @adres ile biten düğüm var mı ve boyutu yeterli mi
    local adres=$1 en_az=$2 d boy
    for d in /proc/device-tree/reserved-memory/*@"$adres"; do
        [ -e "$d/reg" ] || continue
        boy=$(od -An -tx1 -v "$d/reg" | tr -d ' \n' | tail -c 8)
        if [ $((16#$boy)) -ge $((en_az)) ]; then echo "$d"; return 0; fi
    done
    return 1
}

case "${1:-}" in
yukle)
    [ -f "$FW_KAYNAK" ] || { echo "HATA: $FW_KAYNAK yok (PC'de araclar/r5f_derle.sh)"; exit 1; }
    # 1) Bellek denetimi: firmware 0xA1000000 (vring, 1 MB) ve 0xA1100000.. (kaynak tablosu + kod, ~3 MB) kullanır.
    v=$(bolge_var a1000000 0x100000) || { echo "HATA: 0xA1000000'da MCU R5F vring bölgesi yok; yükleme iptal"; exit 1; }
    m=$(bolge_var a1100000 0x300000) || { echo "HATA: 0xA1100000'da yeterli MCU R5F bölgesi yok; yükleme iptal"; exit 1; }
    echo "bellek tamam: $(basename "$v"), $(basename "$m")"
    # 2) Çakışma denetimi: IMU'yu Linux'tan okuyan süreç olmamalı
    if pgrep -x imu-udp >/dev/null; then echo "imu-udp durduruluyor"; pkill -INT -x imu-udp || true; sleep 1; fi
    # 3) MCU R5F çalışıyorsa durdur
    if [ "$(cat "$rproc/state")" = running ]; then echo stop > "$rproc/state"; sleep 1; fi
    # 4) Linux SPI sürücüsünü MCU_MCSPI0'dan ayır (spidev0.x ve basınç sensörü geçici olarak kaybolur)
    if [ -e "$SPI_SURUCU/$SPI_AYGIT" ]; then echo "$SPI_AYGIT" > "$SPI_SURUCU/unbind"; echo "Linux SPI sürücüsü ayrıldı"; fi
    # 5) Firmware'i başlat
    install -m 0644 "$FW_KAYNAK" "/lib/firmware/$FW_AD"
    echo "$FW_AD" > "$rproc/firmware"
    if ! echo start > "$rproc/state"; then
        echo "HATA: başlatılamadı; geri alınıyor"; dmesg | tail -n 8
        echo "$OZGUN_AD" > "$rproc/firmware"; echo "$SPI_AYGIT" > "$SPI_SURUCU/bind" || true; exit 1
    fi
    sleep 2
    echo "durum: $(cat "$rproc/state")"; iz 12
    ls /sys/class/rpmsg/ 2>/dev/null | tr '\n' ' '; echo
    echo "Sıradaki: imu/r5f_kopru --istat   (kroki.app --imu kart aynı UDP portunu dinler)"
    ;;
durum)
    echo "$(basename "$rproc"): $(cat "$rproc/state"), firmware $(cat "$rproc/firmware")"
    [ -e "$SPI_SURUCU/$SPI_AYGIT" ] && echo "MCU_MCSPI0: Linux'ta" || echo "MCU_MCSPI0: Linux'tan ayrılmış (R5F kullanıyor)"
    iz 30
    ;;
geri)
    if [ "$(cat "$rproc/state")" = running ]; then echo stop > "$rproc/state" || true; sleep 1; fi
    echo "$OZGUN_AD" > "$rproc/firmware"
    [ -e "$SPI_SURUCU/$SPI_AYGIT" ] || echo "$SPI_AYGIT" > "$SPI_SURUCU/bind"
    echo "geri alındı: MCU R5F $(cat "$rproc/state"), SPI Linux'ta ($(ls /dev/spidev* 2>/dev/null | tr '\n' ' '))"
    ;;
*)
    sed -n '2,7p' "$0"; exit 2 ;;
esac
