# test-seti/

Jüri Heyeti'nin modeli test etmesi için test verisi (şartname md. 5). Biçim: [Test Seti Biçimleri](https://docs.t3gemstone.org/tr/competitions/t3-gemstone-challenge/edge-ai/test-set-formats) → Segmentasyon.

- `siniflar.txt`: satır sırası = sınıf numarası (0 engel, 1 zemin).
- `goruntuler/<ad>.jpg`: 512×288 RGB kare (304 adet).
- `maskeler/<ad>.png`: tek kanallı 8 bit, görüntüyle aynı boyut; 0 engel, 1 zemin, 255 yok sayılır (derinlik yok/kenar).
- `kaynak.csv`: her karenin TUM kaydındaki zaman damgası.

**Kaynak:** TUM RGB-D `rgbd_dataset_freiburg1_floor` (Sturm vd., IROS 2012; CC BY 4.0). Elde tutulan Kinect, yerden ~0,61 m, ahşap zeminli bir ofis.
Kareler 512×288'e kırpmadan ölçeklendi; iki karede bir alındı. Maskeler Kinect derinliğinden otomatik üretildi (RANSAC zemin düzlemi).

**Eğitimde kullanılmadı:** Bu ofis ve bu kayıt eğitim, doğrulama ve TIDL kalibrasyonu verilerinde yok (eğitimde TUM fr2 salonu, TUM fr3, NYU, SUN RGB-D ve kendi simülasyonumuz var). Hata analizinde ve karar eşiğinin seçiminde bu kayda da bakıldığını açıkça belirtiyoruz.

**Kişisel veri yok:** İnsan görünen kareler (bir kişinin ayakları/bacağı görünen 455–530 arası ve önceden çıkarılan kareler) atıldı; kalan kareler tek tek gözle denetlendi.

**Lisans:** Bu veri depo lisansı (MIT) kapsamındadır; bizim ürettiğimiz kısımlar için geçerlidir: `maskeler/` (Kinect
derinliğinden ürettiğimiz etiketler), `siniflar.txt`, `kaynak.csv`. `goruntuler/` altındaki kareler TUM RGB-D veri
setinden türetilmiştir (ölçeklendi). Bunların sahibi biz değiliz; özgün lisansları olan **CC BY 4.0** ile, atıfla
paylaşılır: J. Sturm, N. Engelhard, F. Endres, W. Burgard, D. Cremers, *A Benchmark for the Evaluation of RGB-D SLAM
Systems*, IROS 2012 (https://cvg.cit.tum.de/data/datasets/rgbd-dataset).
