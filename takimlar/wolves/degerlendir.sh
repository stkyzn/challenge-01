#!/usr/bin/env bash
# KROKİ değerlendirmesi: test-seti/ üzerinde zemin segmentasyonu (TIDL, C7x/MMA) → $CIKTI_DIZINI/sonuc.json
# Metrik: mIoU (engel, zemin; maskede 255 = yok sayılır). Ayrıntı: src/kroki/degerlendir.py, olcum/README.md.
# Tanımlı ortam değişkenleri (olcum/calistir.py): TAKIM_DIZINI, TEST_SETI, CIKTI_DIZINI.
# İnternet, kamera ve IMU kullanmaz; yalnızca test-seti/ ve model/ okunur.
set -euo pipefail

cd "${TAKIM_DIZINI:-$(dirname "$0")}"
PYTHONPATH=src python3 -m kroki.degerlendir \
    --test-seti "${TEST_SETI:-test-seti}" \
    --cikti "${CIKTI_DIZINI:-cikti}" \
    --tahmin-yaz "$@"
