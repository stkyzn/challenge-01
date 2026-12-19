# C7x geometri denetimi (deney)

Fikir: segmentasyon modeli "burası zemin" der; DMPAC-DOF donanımı her pikselin hareketini (optik akış) ölçer.
Düz bir zeminin görüntüdeki anlık hareketi 8 parametreli **düzlem akışı modeline** uyar:

    u = a0 + a1·x + a2·y + a6·x² + a7·x·y
    v = a3 + a4·x + a5·y + a6·x·y + a7·y²        (x, y normalize piksel konumu)

Zemin olan pikseller bu modele uyar, zeminden yükselen engeller uymaz. Ölçülen akış ile beklenen zemin akışı
arasındaki fark (artık), modelin kararını geometriyle denetler: "zemin" denen ama zemin gibi hareket etmeyen ya da
"engel" denen ama tam zemin gibi hareket eden pikseller çelişkidir.

Bu klasör, artık hesabını bir ONNX grafiği olarak yazıp **TIDL ile C7x'e derler** (firmware değişmeden; TIDL'in
desteklediği Conv/Mul/Add/Abs işlemleri). Bölme yok, değerler [-1, 1] civarında → nicemlemeye uygun.

    ~/Projects/tidl-venv/bin/python grafik_yap.py
    export TIDL_TOOLS_PATH=~/Projects/tidl_tools_11_00_06_00/tidl_tools LD_LIBRARY_PATH=$TIDL_TOOLS_PATH
    ~/Projects/tidl-venv/bin/python derle.py art16 16     # derleme ve doğrulama ayrı süreçte
    ~/Projects/tidl-venv/bin/python dogrula.py art16

İlk sonuç (15 Ara 2026, PC öykünmesi, sentetik akış): 7/7 düğüm C7x, CPU 0. 16 bit: 3 örneğin 2'sinde float ile
fark ≤ 0,002 px, birinde p95 1,7 px (kalibrasyon aralığı dışı parametre). 8 bit: medyan fark 0,1–2 px → 16 bit kullanılacak.

Gerçek veri (19 Ara 2026, `gercek_dogrula.py`): fr1_floor (eğitimde yok, etiketli), ardışık kare çiftleri (~15 Hz), kart bağlı
olmadığı için DMPAC-DOF yerine OpenCV DIS akışı; 8 parametre model "zemin" dediği hücrelerde sağlam en küçük karelerle kestirilir,
artık `geo.onnx` ile (CPU'da; aynı grafik C7x'e derleniyor) hesaplanır. 128×72 hücre:

| | Sonuç |
|---|---|
| Artık, gerçek zemin ve gerçek engel hücrelerini ayırma (tüm hücreler) | AUC 0,82 |
| Model "zemin" dediği hücrelerde hatalıyı (gerçek engel) ayırma | AUC 0,68 |
| Model "engel" dediği hücrelerde hatalıyı (gerçek zemin) ayırma | AUC 0,74 |
| Yalnız model (297 kare) | mIoU 0,8406, tehlikeli %2,89, kaçan %4,75 |
| + sahte zemin düzeltmesi (en iyi eşik) | mIoU 0,8402 (tehlikeli %2,85) |
| + sahte engel düzeltmesi (en iyi eşik) | mIoU 0,8410 |

Sonuç: sinyal var ama tek karede piksel çevirmeye yetmiyor; denetim değerlendirmeye ve uygulamaya **katılmadı**. Sıradaki:
kanıtı krokinin log-odds birikimine yumuşak olarak katmak (çok karelik birikim gürültüyü azaltır) ve kartta gerçek DOF ile ölçmek.

    ~/Projects/egitim-venv/bin/python gercek_dogrula.py ~/Projects/veri/test_tum/fr1_floor --atla 455:530 [--ornek-yaz DIZIN]
