#!/usr/bin/env bash
# Yeni bir Linux PC'de (Debian/Ubuntu/Pardus, x86_64) KROKİ geliştirme ortamını kurar. Ayrıntı: docs/EV_KURULUM.md
#   bash araclar/ev_kurulum.sh            # temel: uygulama + C + TIDL derleyicisi (~1 GB indirme)
#   bash araclar/ev_kurulum.sh --egitim   # + model eğitimi ortamı (PyTorch CPU, TI tensorlab; ~2 GB daha)
# Her şey ~/Projects altına kurulur; var olan klasörlere dokunmaz (tekrar çalıştırmak güvenli).
set -euo pipefail
P=~/Projects
REL=11_00_06_00   # kart C7x yazılımıyla uyumlu TIDL sürümü (11_00_08_00 ağları kartta açılmıyor)
TI=https://software-dl.ti.com/jacinto7/esd/tidl-tools/$REL
kok="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$P"

echo "== 1/5 sistem paketleri (sudo ister)"
sudo apt-get update -qq
sudo apt-get install -y -qq git gcc make curl wget python3 python3-venv ffmpeg

echo "== 2/5 uv (Python sürüm yöneticisi; Python 3.10 için)"
command -v uv >/dev/null || curl -LsSf https://astral.sh/uv/install.sh | sh
export PATH="$HOME/.local/bin:$PATH"

echo "== 3/5 uygulama ortamı: $P/kroki-venv"
[ -d "$P/kroki-venv" ] || uv venv -q --python 3.13 "$P/kroki-venv"
uv pip install -q --python "$P/kroki-venv/bin/python" numpy==2.5.5 opencv-python==5.1.0.95

echo "== 4/5 TIDL derleyicisi $REL: $P/tidl_tools_$REL + $P/tidl-venv"
if [ ! -d "$P/tidl_tools_$REL/tidl_tools" ]; then
    mkdir -p "$P/tidl_tools_$REL"
    wget -q --show-progress -O "$P/tidl_tools_$REL/tidl_tools.tar.gz" "$TI/TIDL_TOOLS/AM67A/tidl_tools.tar.gz"
    tar -xzf "$P/tidl_tools_$REL/tidl_tools.tar.gz" -C "$P/tidl_tools_$REL"
fi
[ -d "$P/tidl-venv" ] || uv venv -q --python 3.10 "$P/tidl-venv"
uv pip install -q --python "$P/tidl-venv/bin/python" numpy==1.23.0 onnx==1.14.0 protobuf==3.20.3 \
    opencv-python-headless==4.8.1.78 \
    "$TI/OSRT_TOOLS/X86_64_LINUX/UBUNTU_22_04/onnxruntime_tidl-1.15.0-cp310-cp310-linux_x86_64.whl"
# Yeni glibc (Debian 13 vb.) çalıştırılabilir yığın isteyen .so dosyalarını yüklemiyor → bayrağı temizle
"$P/tidl-venv/bin/python" "$kok/araclar/execstack_temizle.py" "$P/tidl-venv" "$P/tidl_tools_$REL/tidl_tools" || true

echo "== 5/5 C kodları (A*, imu-udp)"
bash "$kok/araclar/c_derle.sh"

if [ "${1:-}" = "--egitim" ]; then
    echo "== ek: eğitim ortamı $P/egitim-venv + TI edgeai-tensorlab (t3gemstone, 21ab9c1df9)"
    [ -d "$P/egitim-venv" ] || uv venv -q --python 3.10 "$P/egitim-venv"
    uv pip install -q --python "$P/egitim-venv/bin/python" --index-url https://download.pytorch.org/whl/cpu \
        torch==2.4.0+cpu torchvision==0.19.0+cpu
    uv pip install -q --python "$P/egitim-venv/bin/python" numpy==1.23.0 onnx==1.14.0 onnxruntime==1.19.2 \
        opencv-python-headless==4.8.1.78
    if [ ! -d "$P/edgeai-tensorlab-r11.0" ]; then
        git clone -q https://github.com/t3gemstone/edgeai-tensorlab.git "$P/edgeai-tensorlab-r11.0"
        git -C "$P/edgeai-tensorlab-r11.0" checkout -q 21ab9c1df9
    fi
fi

echo
echo "Kuruldu. Deneme:"
echo "  $P/tidl-venv/bin/python $kok/araclar/c7x_geometri/grafik_yap.py"
echo "  export TIDL_TOOLS_PATH=$P/tidl_tools_$REL/tidl_tools LD_LIBRARY_PATH=$P/tidl_tools_$REL/tidl_tools"
echo "  $P/tidl-venv/bin/python $kok/araclar/c7x_geometri/derle.py /tmp/art16 16 && $P/tidl-venv/bin/python $kok/araclar/c7x_geometri/dogrula.py /tmp/art16"
