#!/usr/bin/env bash
# KROKİ C hızlandırmalarını derler (PC'de ve kartta aynı komut; kartta gcc var).
# Çıktı: src/kroki/c/libkroki_astar_<mimari>.so  (git dışında; planner.py bulamazsa Python A*'a düşer)
set -euo pipefail
cd "$(dirname "$0")/../src/kroki/c"
gcc -O2 -shared -fPIC -o "libkroki_astar_$(uname -m).so" astar.c -lm
echo "derlendi: $(pwd)/libkroki_astar_$(uname -m).so"
