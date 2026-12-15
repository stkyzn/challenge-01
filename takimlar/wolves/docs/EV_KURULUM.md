# Başka bir PC'de geliştirme ortamı

Kod ve derlenmiş model GitHub'da. Python ortamları, TI derleyicisi ve eğitim verileri git'te değil; yeni PC'de kurulur.

## 1. Kodu al
    mkdir -p ~/Projects && cd ~/Projects
    git clone <takım reposu> challenge-01 && cd challenge-01 && git checkout kroki

## 2. Ortamı kur (Linux x86_64: Debian / Ubuntu / Pardus)
    bash takimlar/wolves/araclar/ev_kurulum.sh            # uygulama + C + TIDL derleyicisi
    bash takimlar/wolves/araclar/ev_kurulum.sh --egitim   # gerekirse model eğitimi de

Windows ise önce WSL2 + Ubuntu 22.04 kurulur, sonra aynı komutlar WSL içinde çalıştırılır.

| Kurulan | Yer | Ne için |
|---|---|---|
| kroki-venv (Python 3.13, numpy, OpenCV) | ~/Projects/kroki-venv | uygulama, simülasyon, araçlar |
| tidl-venv (Python 3.10, onnxruntime-tidl 1.15) + tidl_tools 11_00_06_00 | ~/Projects/tidl-venv, ~/Projects/tidl_tools_11_00_06_00 | TIDL derleme ve PC'de C7x öykünmesi |
| egitim-venv (PyTorch 2.4 CPU) + edgeai-tensorlab | ~/Projects/egitim-venv, ~/Projects/edgeai-tensorlab-r11.0 | model eğitimi (isteğe bağlı) |

## 3. Kartsız yapılabilenler
- C kodları: `bash araclar/c_derle.sh`
- C7x geometri deneyi: `araclar/c7x_geometri/README.md` (PC öykünmesi kartla bit-uyumlu)
- Simülasyon: `araclar/sim_baslat.sh` (`--cpu` ile kartsız)
- Test seti etiketleme: `training/video_etiketle.py`

## 4. Veriler (14 GB, git'te değil)
`~/Projects/veri/` yalnız eğitim ve ölçüm için gerekir. Gerekirse USB diskle taşınır (en azından `veri/test_tum/fr1_floor`,
`veri/sim_ev` ölçüm setleri). Uygulama, derleme ve C işleri için gerekmez.
