# Kaynak hücresi: parça yerleştirme verisi

Bu klasör, robot bileğindeki derinlik kamerasıyla (Intel RealSense D435) alınmış çok görüşlü
(multi-view) ölçümleri, parçaların CAD modellerini ve sistemin kamera ayarlarını içerir.
Dosyalar bu depo olmadan okunabilir: PNG, PLY, JSON.

| Klasör | İçinde ne var |
|---|---|
| `config/camera/` | Kameranın robot flanşına göre konumu (`T_tcp_to_cam.npy`, düz metin hali `T_tcp_to_cam.txt`), bu matrisin nasıl elde edildiği, kameranın fabrika değerleri (`factory_calibration.json`), akış ayarları |
| `config/robot/` | Robotun kalibre edilmiş kinematiği, kalem ucu (TCP) |
| `config/scene/` | Masa düzlemi |
| `config/SOURCES.json` | Her kopyanın kaynağı, tarihi ve sha1 özeti |
| `cad/` | Parçaların modelleri (PLY, **milimetre**, parçanın kendi ekseninde) |
| `runs/<NN>_<parça>/` | Her çok görüşlü iyileştirme koşusu için bir klasör |
| `runs/index.csv` | Koşuların listesi |

## Bir koşu klasörü

| Dosya | Açıklama |
|---|---|
| `run.json` | Bütün pozlar, her görüşün kamera pozu, kamera iç parametreleri, iyileştirmenin sonucu |
| `home_rgb.png` | Robot başlangıç (home) konumundayken çalışma alanının renkli görüntüsü |
| `views/view_<k>_rgb.png` | k. görüşün renkli görüntüsü (1280 x 720) |
| `views/view_<k>_depth.png` | Aynı piksellerde derinlik: 16 bit, 1 birim = 0,1 mm, 0 = ölçüm yok (16 karenin medyanı) |
| `views/view_<k>_cloud.ply` | Görüşün parçalar çevresindeki noktaları, robot taban ekseninde, renkli |
| `fused_cloud.ply` | Bütün görüşler birlikte (her ikinci piksel) |
| `overlay/<parça>_first.ply` | CAD yüzeyi, **ilk** (tek görüşlü) pozda, kırmızı noktalar |
| `overlay/<parça>_refined.ply` | CAD yüzeyi, **iyileştirilmiş** pozda, yeşil noktalar |
| `source/` | Koşunun ham kayıtları ve düğüm parametreleri |

Sonucu görmek için `fused_cloud.ply` ile `overlay/` içindeki dosyaları aynı anda açmak
yeterlidir (CloudCompare, MeshLab): hepsi aynı eksendedir.

## Eksenler ve birimler

- Bütün pozlar 4 x 4 homojen matristir, **metre**, robotun taban ekseninde (`base_link`).
- Parça pozu `T`: CAD noktası `p` (mm) için `p_taban = R * (p / 1000) + t`.
- Kamera pozu `T_base_cam`: kameranın renkli optik ekseni (x sağa, y aşağı, z ileri) taban
  ekseninde. Kalibre kinematik x `T_tcp_to_cam` ile hesaplanır.
- `T_base_cam_used`: iyileştirmenin kullandığı kamera pozu. Koşu, görüşlerin ortak bir kamera
  kayması gösterdiğini bulursa (0,5 mm'den büyükse) bunu çıkarır; PLY nokta bulutları bu pozla
  taban eksenine taşınmıştır, bu yüzden `overlay/` dosyalarıyla doğrudan üst üste gelir.
- Derinlikten nokta: `z = derinlik * 0.0001`, `x = (u - cx) * z / fx`, `y = (v - cy) * z / fy`
  (`fx, fy, cx, cy` `run.json` içinde), sonra `p_taban = T_base_cam_used * [x y z 1]`.

## `run.json` içindeki pozlar (her parça için)

| Alan | Anlamı |
|---|---|
| `pose_foundationpose` | FoundationPose'un tek görüşten verdiği poz |
| `pose_first_registration` | Tek görüşlü kayıt: FoundationPose + ICP (iyileştirmeden önceki poz) |
| `pose_start_of_this_run` | Bu koşunun başladığı poz (parça daha önce iyileştirildiyse o sonuç) |
| `pose_refined` | Çok görüşlü iyileştirmenin sonucu (`accepted` false ise yok) |
| `correction_mm`, `correction_deg` | İyileştirmenin pozu ne kadar değiştirdiği |

## Bilinmesi gerekenler

- Kamera konumuna 2026-12-07'de sabit bir düzeltme eklendi: kamera ekseninde
  (0.28, 1.46, -2.66) mm. Öncesi `config/camera/T_tcp_to_cam_before_selfcal_2026-12-07.npy`.
- Her koşu ayrıca küçük bir kamera kayması kestirir (`camera_offset_estimated_in_this_run_mm`,
  kamera ekseninde); görüşlerden çıkarılan değer `camera_offset_taken_out_of_the_views_mm`
  alanındadır (yoksa hiçbir şey çıkarılmamıştır ve iki kamera pozu aynıdır).
- Derinlik görüntüsü renkli görüntüye hizalanmıştır (kameranın fabrika dönüşümüyle).
- Bu ölçümlerde dokunma ile doğrulama yoktur; pozların doğruluğu ayrı deneylerde ölçüldü
  (dikişe dik yönde 0,2-0,6 mm, 3B baskı parçalarda).
