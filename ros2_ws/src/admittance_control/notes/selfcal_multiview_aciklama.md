# Çok görüşlü iyileştirme ve kameranın öz-kalibrasyonu

Parçalar önce uzaktan, tek bakışla kaydedilir. Sonra kamera dikiş bölgesine yakından,
birkaç yönden tekrar bakar; parçaların pozu bu görüşlerin hepsine birden oturtulur.
Aynı hesap, kameranın bilekteki yerinin ne kadar yanlış bilindiğini de bulur ve çıkarır.

Her balon bir işlem, her ok o işlemin bir sonrakine taşıdığı veri.

![Çok görüş ve öz-kalibrasyon haritası](selfcal_multiview_map.png)

*(Görüntünün kaynağı `selfcal_multiview_map.dot`. Değiştirince
`dot -Tpng -Gdpi=110 selfcal_multiview_map.dot -o selfcal_multiview_map.png` ile yeniden üretilir.)*

| balon | ne yapıyor | aldığı | verdiği |
|---|---|---|---|
| Tek bakışla kayıt | Her parçanın pozunu uzaktan, tek kamera pozundan bulur | RGB + derinlik, CAD | Parça başına poz 4×4, robot tabanında |
| El-göz kalibrasyonu | Kameranın bileğe göre yerini verir | Kalibrasyon tahtasının 54 görüntüsü | T_bilek←kamera 4×4 (1.4 px) |
| Görüş planı | Dikiş bölgesini en iyi gören K kamera pozunu seçer | Kayıt pozları, CAD | K kamera pozu (0.40 m, 45° / 60°) |
| Her görüşte çekim | Robot durur, 16 derinlik karesinin medyanını alır | Derinlik kareleri | Görüş başına bir nokta bulutu, kamera çerçevesinde |
| Robot tabanına çevir | Her bulutu çekim anındaki eklem açılarıyla tabana taşır | Bulut, q_v, T_bilek←kamera | K bulut, aynı çerçevede |
| Parçaları birlikte oturt | Dokunan parçaların pozunu bütün görüşlere birden oturtur; iç içe geçmeye izin vermez | K bulut, kayıt pozları, CAD | Parça başına poz düzeltmesi |
| Kamera kayması d | Bütün görüşlerin ortak istediği kamera konum hatasını bulur | Sahiplenilmiş noktalar, her görüşün kamera yönelimi | d (3 sayı, mm) ve belirsizliği |
| d'yi çıkar, yeniden oturt | d 0.5 mm'den büyükse onu bulutlardan ve kayıt pozundan çıkarıp oturtmayı tekrarlar | d, bulutlar, kayıt pozları | Düzeltilmiş bulutlarla yeni pozlar |
| Kabul ya da ret | Düzeltme 10 mm ve 10° içindeyse kabul eder, değilse kayıt pozunu bırakır | Poz düzeltmesi | İyileştirilmiş pozlar |
| Kayma günlüğü | Her çekimin d'sini saklar | d, görüş sayısı | Çekimler arası karşılaştırma |
| Doğrulama | Kalemle parçanın karşılıklı iki yanına dokunur; kameradan bağımsızdır | Punta noktaları, 1.5 N temas | Dikişe dik hata (mm) |

## Öz-kalibrasyon nasıl çalışıyor

Kameranın bilekteki yeri d kadar yanlış biliniyorsa her görüşün bulutu, kendi kamerasına
göre aynı yönde ve aynı miktarda kayar. Kamera her görüşte başka yöne baktığı için bu
kaymalar robot tabanında farklı yönlere düşer. Parça rijittir; bütün bulutlara aynı anda
oturamaz. Görüşler arasındaki bu anlaşmazlık d'nin kendisini verir.

![Öz-kalibrasyonun fikri](selfcal_multiview_fig1_fikir.png)

Hesapta d, parça pozlarıyla aynı en küçük kareler probleminde üç ek bilinmeyendir.
Görüş v'deki bir noktanın kalıntısı `n · (T_i p − q + R_kamera,v d)` olur: `T_i` parçanın
poz düzeltmesi, `R_kamera,v` kameranın o görüşteki yönelimi. Tek görüşle d bulunamaz, çünkü
parçanın kayması ile kameranın kayması ayırt edilemez; ayıran şey görüşlerin farklı
yönlerden bakmasıdır. Belirsizliği 0.5 mm'yi aşan yönde d sıfır bırakılır.

Aynı d dokuz çekimde, üç farklı montajda ve iki ayrı günde bulundu: kamera çerçevesinde
(0.3, 1.7, −2.6) mm, toplam 3.1 mm. Çekimler arası dağılım 0.6 mm; bir çekim çıkarılınca
birleşik değer 0.13 mm oynuyor. Parçaya ve güne bağlı olmayan bir değer, hatanın parçalarda
değil kamerada olduğunu gösterir.

![Dokuz çekimde kamera kayması](selfcal_multiview_fig2_kayma.png)

Tahta kalibrasyonu sol kızılötesi görüntüdeki köşeleri kullanır, derinlik değerlerini
kullanmaz. Öz-kalibrasyon ise doğrudan derinlik bulutlarıyla çalışır. Bu fark robotsuz,
yalnızca kamerayla sınandı: eldeki 90 tahta görüntüsünde derinlik noktalarının, köşelerden
bulunan tahta düzlemine uzaklığına bakıldı.

| | kamera çerçevesinde d (mm) |
|---|---|
| parçalarda, çok görüşle (dokuz çekim) | (+0.3, +1.7, −2.6) |
| tahtada, yalnızca kamera (90 görüntü) | (+1.0, +1.7, +0.1) ± (0.3, 0.1, 0.1) |

Görüntüde düşey yöndeki 1.7 mm tahtada da aynı çıkıyor: bu kısım kameranın içinde, derinlik
bulutu ile kendi kızılötesi görüntüsü arasında. Bakış ekseni boyunca 2.6 mm ise tahtada
görülmüyor; kaynağı henüz ayrılmadı (robot tarafı ya da çelik parçaların yüzeyi). Yatay
yönde iki ölçü uyuşmuyor. d, kalibrasyon dosyasına yazılmadı: her çekimde kodda yeniden
bulunup çıkarılıyor.

## Çok görüş sonucu nasıl iyileştiriyor

Tek bakışta kamera parçanın yalnızca kendine dönük yüzlerini görür; bakış ekseni boyunca
kayma zayıf kısıtlıdır ve derinlik gürültüsü tek karede kalır. Yakından ve farklı yönlerden
bakınca parçanın karşılıklı yüzleri görülür, her yön en az bir görüşle kısıtlanır ve
görüşlerin hataları birbirini götürür.

Hata, kalemin parçanın karşılıklı iki yanına dokunmasıyla ölçüldü: iki dokunuşun parçaya
uzaklıklarının yarı farkı parçanın dikişe dik kaymasıdır. Kalem boyu ve uç kalınlığı bu
farkta düşer. Üç montajın her birinde tek çekim yapıldı (20–22 görüş); görüşlerin alt
kümeleri aynı veriden çevrim dışı yeniden oturtuldu.

![Görüş sayısına göre dikişe dik hata](selfcal_multiview_fig3_gorus_sayisi.png)

Dikişe dik hata, mm (iki karşılıklı dokunuş çiftinin ortalaması):

| montaj | tek bakışla kayıt | planlanan görüşler | planlanan görüşler, kamera düzeltmesi kapalı | bütün görüşler | bütün görüşler, kamera düzeltmesi kapalı | ölçünün sınırı |
|---|---|---|---|---|---|---|
| taban plakası + SP3 | 5.37 | 0.53 (4 görüş) | 1.84 | 0.13 (20 görüş) | 0.68 | 0.23 |
| taban plakası + E2 | 2.07 | 0.26 (5 görüş) | 0.93 | 0.11 (21 görüş) | 0.37 | 0.12 |
| R2 + S3 | 1.02 | 0.84 (6 görüş) | 1.36 | 1.04 (22 görüş) | 0.98 | 1.06 |

"Ölçünün sınırı", kalemin hedeflendiği pozda ölçünün kendi değeridir; bundan küçük farklar
gösterilemez.

Taban plakalı iki montajda kazanç iki adımda geliyor. Çok görüş tek başına (kamera düzeltmesi
kapalı) hatayı 5.4 mm'den 1.8 mm'ye ve 2.1 mm'den 0.9 mm'ye indiriyor. Kamera düzeltmesi
açılınca aynı görüşler 0.5 ve 0.3 mm veriyor; bütün görüşlerle 0.1 mm. Düzeltme kapalıyken
hata her görüş sayısında 3–5 kat daha büyük kalıyor.

Sınırlar:

- Üç montaj, her birinde iki dokunuş çifti var; son iki montaj henüz çekilmedi.
- R2 + S3'te ölçünün kendi sınırı yaklaşık 1 mm; bu montajda tek bakış ile çok görüş arasında
  fark gösterilemiyor. Bütün görüşlerin neden 1 mm bıraktığı açık bir soru.
- Az görüşle (2–3) d'nin kendisi 0.7–2.4 mm oynuyor; 5 görüşte 0.3–0.5 mm, 7 görüşte
  0.1–0.25 mm. İyi bir d için en az beş görüş gerekiyor.
- SP3'te 5–8 görüşteki sıçramalar, rastgele eklenen görüşlerin bazı kümelerinde iyileştirmenin
  reddedilmesinden geliyor (reddedilen küme kayıt pozunda, 5.37 mm ile sayılır).
- Kalem boyu ±0.5 mm belirsiz; bu yalnızca yükseklik ölçüsünü etkiler, dikişe dik ölçüyü etkilemez.
