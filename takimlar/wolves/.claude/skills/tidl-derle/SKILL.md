---
name: tidl-derle
description: Segmentasyon modelini (ONNX) PC'de edgeai-tidl-tools ile SDK 11_00_00 için TIDL'e derler ve kartta hızlandırıcıda çalıştığını doğrular. ONNX dışa aktarma, kuantizasyon/kalibrasyon, artifacts klasörü ya da "TIDL'e derle" söz konusu olduğunda kullan.
---

# TIDL derleme

## Sabit kurallar
- Derleme **PC'de (x86)** yapılır; kartta değil.
- `edgeai-tidl-tools` sürümü kartın SDK'sı **11_00_00** ile eşleşmeli. Derlenmiş dosyalar sürüme bağlı.
- Kalibrasyon (INT8) için `training/` altındaki **eğitim** karelerinden 50–100 temsilî kare kullan; asla test setinden alma.
- Çıktılar: `model/kroki_seg.onnx` + `model/artifacts/`. Büyükse HuggingFace'e yükle, `model/indir.txt`'ye SHA256 ile yaz.

## Adımlar
1. ONNX'i dışa aktar (`training/export_onnx.py`); giriş boyutu 288×512.
2. `edgeai-tidl-tools` deposundaki ONNX derleme örneğini bu modele uyarla: model yolu, giriş boyutu, ortalama/ölçek, kalibrasyon kareleri, `artifacts_folder`. Seçenek adlarını tahmin etme; depodaki örneğe ve README'ye bak.
3. Derleme logunda TIDL'e alınmayan (CPU'ya düşen) katmanları bul ve listele.
4. Kartta doğrula (`/kart-calistir python3 src/tools/benchmark.py`): TIDL ve sadece CPU ile gecikmeyi, mIoU farkını raporla.

## Notlar (ilk başarılı derlemeden sonra kesin komutları buraya ekle)
- **KULLAN: `11_00_06_00`** (`~/Projects/tidl_tools_11_00_06_00/tidl_tools`; kart C7x yazılımı RTOS 11_00_00_06, 11_00_08_00 ağı kartta TIVX_CMD_NODE_CREATE ile düşüyor). Eski not — edgeai-tidl-tools sürümü/etiketi: `11_00_08_00` (`~/Projects/edgeai-tidl-tools`, sığ klon). Araçlar: `~/Projects/tidl_tools_11_00_08_00/tidl_tools` (TIDL_TOOLS/AM67A/tidl_tools.tar.gz, sha256 8d07b623…). Ortam: `~/Projects/tidl-venv` (uv, Python 3.10; onnxruntime_tidl-1.15.0 x86 tekerleği sha256 d96e1f88…, numpy 1.23.0, onnx 1.14.0, protobuf 3.20.3). Debian 13'te tekerleğin .so'su `araclar/execstack_temizle.py` ile düzeltilmeli.
- ONNX: `~/Projects/egitim-venv/bin/python training/export_onnx.py <en_iyi.pth>` → `model/kroki_seg.onnx` (girdi uint8 1x3x288x512 RGB, normalizasyon gömülü; çıktı uint8 1x1x288x512, 0 engel / 1 zemin).
- Derleme komutu: `TIDL_TOOLS_PATH=~/Projects/tidl_tools_11_00_08_00/tidl_tools ~/Projects/tidl-venv/bin/python training/tidl_derle.py` → `model/artifacts/`, günlük `model/derleme_gunlugu.txt`; ardından ayrı süreçte PC öykünmesiyle float/TIDL mIoU.
- Önemli seçenekler: tensor_bits 8, accuracy_level 1, quantization_scale_type 4, add_data_convert_ops 3, **c7x_firmware_version "11_00_00_00"** (kart yamasız SDK 11.00 C7x yazılımı). Derleme ve TIDLExecutionProvider aynı süreçte açılırsa süreç sessizce ölüyor → ayrı süreç.
- 5 Ara deneme (15 adımlık model, 2 kalibrasyon karesi): 124/124 düğüm C7x, CPU 0.
