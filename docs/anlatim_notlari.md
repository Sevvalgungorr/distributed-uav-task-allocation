# Anlatım Notları

Her özellik için dört madde: **ne yapıyor**, **neden**, **veri nereden**, **hocaya nasıl anlatırım**.
Yeni özellikler eklendikçe bu dosyanın sonuna yazılır.

---

## Adım 1 — AC10_0000 Gazebo sahnesi (25 Kasım 2026)

### 1.1 Senaryodan otomatik Gazebo dünyası (`swarm_viz/make_world.py`)
- **Ne yapıyor:** `scenarios/AC10_0000.json` dosyasını okuyup Gazebo dünyası üretiyor: koyu zemin, beyaz alan sınırı ve her görev için zeminde ince gri bir tarama şeridi (107 şerit).
- **Neden:** Hoca İHA'nın 3D görüntüde nereye gittiğini görmek istiyor. Bunun için önce görevlerin sahnede görünmesi gerekiyor. Elle çizilmiş bir sahne yerine veri setinden üretildiği için her senaryo aynı komutla yeniden üretilebilir.
- **Veri nereden:** Şeritler ve sınır CoverageTasks veri setinden (Grøntved vd., ICAR 2023), `swarm_core/dataset.py` ile okunuyor. Fizik, GPS başlangıç noktası, manyetik alan ve ışık PX4'ün kendi `default.sdf` dosyasından okunarak kopyalanıyor; PX4 dosyasına yazılmıyor.
- **Hocaya nasıl anlatırım:** "Gazebo'daki gri çizgiler, makalede kullanılan veri setindeki görevlerin kendisi. Program veri setini okuyup sahneyi otomatik kuruyor; ben elle bir şey çizmedim. Veri setinin (0,0) noktası Gazebo'nun (0,0) noktasıyla aynı, bu yüzden İHA bir şeridi uçtuğunda tam o gri çizginin üzerinden geçiyor."

### 1.2 Engeller: 1 m beton bloklar, 0,5 m içeriden, çarpışmasız
- **Ne yapıyor:** Veri setindeki 10 engeli 1 m yüksekliğinde beton blok olarak çiziyor. Bloklar 0,5 m içeriden çiziliyor ve çarpışma (collision) tanımları yok.
- **Neden:** Şeritlerin bir kısmı engel kenarlarının tam üzerinden geçiyor; blok tam boyutta çizilseydi o şeritler bloğun altında kalırdı. 1 m, uçuş irtifasının (2,5 m) altında. Çarpışma olmadığı için bloklar uçuşu etkilemiyor, yalnızca görsel. Bu üç değer "görselleştirme ayarı" olarak işaretli (`swarm_viz/viz_config.py`), deney parametresi değil.
- **Veri nereden:** Engel poligonları veri setinden. Küçültme `shapely` ile yapılıyor (`buffer(-0,5)`). Veri setinin geometrisi değişmiyor, yalnızca çizim küçük.
- **Hocaya nasıl anlatırım:** "Bloklar veri setindeki engellerin yeri ve şekli. Biraz küçük çizdim ki kenarlarındaki görev şeritleri görünsün. Fiziksel engel değiller; engelden kaçınma bir sonraki adımda yol planlamasıyla yapılıyor, Gazebo'daki çarpışmayla değil."

### 1.3 Sabit çapraz-üst kamera (`worlds/ac10_0000.gui.config`)
- **Ne yapıyor:** Gazebo açıldığında kamera alanın güneybatısında, 80 m yükseklikte durup alanın merkezine bakıyor; 100 × 100 m alanın tamamı görünüyor. PX4'ün kamerayı İHA'ya kilitlemesi `PX4_GZ_NO_FOLLOW=1` ile kapatılıyor.
- **Neden:** PX4 varsayılan olarak kamerayı İHA'nın arkasına kilitliyor; o zaman tarama düzeni ve İHA'ların alandaki yeri görünmüyor. Sunumda bütün alanın aynı anda görünmesi gerekiyor.
- **Veri nereden:** Kamera konumu alan sınırından hesaplanıyor (merkez + `CAMERA_OFFSET_M`, görselleştirme ayarı). GUI'nin geri kalanı Gazebo'nun kendi varsayılan ayar dosyasından aynen alınıyor.
- **Hocaya nasıl anlatırım:** "Kamera sabit ve bütün alanı gösteriyor. İHA'yı takip etmediği için hangi İHA'nın alanın neresinde olduğu tek bakışta görünüyor."

### 1.4 PX4'ü bozmadan kendi dünyamızı yükleme
- **Ne yapıyor:** Önce Gazebo bizim dünyamızla başlatılıyor, sonra PX4 her zamanki komutla çalıştırılıyor. PX4 çalışan dünyayı bulup İHA'yı o dünyanın (0,0) noktasına yerleştiriyor.
- **Neden:** PX4'ün başlatma betiği dünya klasörünü kendi klasörüne sabitliyor. PX4 dosyalarını değiştirmek yerine betiğin "Gazebo zaten çalışıyorsa ona bağlan" davranışını kullanıyoruz. Eski yöntem (`make px4_sitl gz_x500`, varsayılan dünya) hiç değişmeden çalışmaya devam ediyor.
- **Veri nereden:** PX4'ün `px4-rc.gzsim` betiği ("gazebo already running world" dalı) ve `gz_env.sh` dosyası (PX4 eklentilerinin yolu). İkisi de yalnızca okunuyor.
- **Hocaya nasıl anlatırım:** "PX4'ün kaynak koduna dokunmadım. Gazebo'yu kendi sahnemle başlatıyorum, PX4 de çalışan sahneye bağlanıyor. Bu, PX4'ün desteklediği bir yöntem."

### 1.5 Hizalama doğrulaması (26 Kasım 2026)
- **Ne yapıyor:** AC10_0000 görev 1–4 uçuşunun PX4 logundan (`rootfs/fs/log/2026-11-26/10_00_36.ulg`), İHA'nın her şeritten yanal sapmasını (çizgiye dik uzaklık) ölçüyor. İki konum karşılaştırıldı: Gazebo'nun gerçek konumu (groundtruth) ve PX4'ün kendi tahmini (EKF).
- **Neden:** Kameradan İHA birkaç piksel göründüğü için "şeridin üstünde mi?" sorusu gözle cevaplanamıyordu. Sayıyla gösterince sahnedeki çizgilerin İHA'nın uçtuğu yerle aynı koordinatta olduğu kanıtlanmış oluyor.
- **Veri nereden:** PX4 uçuş logu (`vehicle_global_position_groundtruth`, `vehicle_local_position`); şerit çizgileri veri setinden. Kalkıştan önce gerçek konum (0,000, 0,000) m, yani İHA tam veri setinin (0,0) noktasında başlıyor.

  | Görev | Uzunluk | Ort. yanal sapma (gerçek) | En büyük (gerçek) | İlk 1 m sonrası en büyük |
  |---|---|---|---|---|
  | 1 | 10,72 m | 0,092 m | 0,174 m | 0,096 m |
  | 2 | 28,70 m | 0,047 m | 0,093 m | 0,079 m |
  | 3 | 26,06 m | 0,074 m | 0,424 m | 0,092 m |
  | 4 | 23,42 m | 0,033 m | 0,061 m | 0,061 m |

  En büyük değerler şeridin ilk 0,5 m'sinde: İHA şerit başına 0,3 m varış toleransıyla (`fly_task.py`, test ayarı) varıyor, sonra çizgiye oturuyor.
- **Hocaya nasıl anlatırım:** "Uçuş kaydından ölçtüm: İHA şerit çizgisinden ortalama 3–9 cm, en fazla 42 cm sapıyor; en büyük sapma da yalnızca şeridin başında. Tarama genişliği 3 m olduğu için bu sapma kapsamayı etkilemiyor. Sahnedeki çizgiler ile İHA'nın gerçek yolu aynı koordinat sisteminde."

### 1.6 Yakınlaştırılmış sabit kamera (26 Kasım 2026)
- **Ne yapıyor:** Kamerayı alanın güneyine, 45° eğimle koyuyor ve görüş açısını 60°'ye sabitliyor. Konumu elle değil hesapla seçiyor: alanın dört köşesi hem geniş ekranda (16:9) hem Gazebo'nun varsayılan pencere oranında ekrana sığacak en yakın nokta.
- **Neden:** Eski kamerada İHA birkaç piksel görünüyordu. Gazebo'nun varsayılan görüş açısı geniş (hesapla en az ~78°) ve her şeyi uzaktaymış gibi küçültüyor. Güneyden bakış kare alanı geniş ekrana daha iyi yerleştiriyor; aynı açıda çapraz bakıştan ~%30 daha yakın. Tahmini kazanç: İHA ~1,4 kat büyük. Alanın tamamı ekranda kaldıkça İHA yine küçük kalacak; asıl çözüm 3. adımdaki büyük renkli işaret.
- **Veri nereden:** Alan sınırı veri setinden; açı, eğim ve kenar payı `swarm_viz/viz_config.py`'de (görselleştirme ayarı). Basit iğne deliği kamera hesabı, testli (`test_camera_is_closest_pose_that_fits_whole_area`).
- **Hocaya nasıl anlatırım:** "Kamerayı göz kararı değil hesapla yerleştirdim: alanın tamamını gösteren en yakın nokta. Alan 100 m, İHA yarım metre; bu yüzden İHA'nın üstüne ayrıca büyük renkli bir işaret koyacağım."

### 1.7 Kamerayı sıfırlama betiği (`swarm_viz/reset_camera.py`)
- **Ne yapıyor:** Gazebo açıkken kamerayı, GUI ayar dosyasındaki sabit konuma geri götürüyor. Önce kamera takibini bırakıyor, sonra kamerayı o konuma taşıyor. Gazebo'yu yeniden başlatmak gerekmiyor.
- **Neden:** Gazebo'da bir İHA'ya yanlışlıkla "Move to" ya da "Follow" yapınca kamera İHA'ya yaklaşıyor ve sunumdaki bütün alan görünümü kayboluyor.
- **Veri nereden:** Konum, `make_world.py`'nin yazdığı `worlds/ac10_0000.gui.config` dosyasındaki `<camera_pose>`. İstek Gazebo'nun kendi servislerine (`/gui/follow`, `/gui/move_to/pose`) `gz service` aracıyla gönderiliyor. Betik İHA'ya ya da simülasyona hiçbir şey göndermiyor.
- **Hocaya nasıl anlatırım:** "Kamera bozulursa tek komutla sunum görünümüne dönüyorum; konum, dünyayı üreten programın hesapladığı değerle aynı."

---

## Adım 2 — Engellerden kaçınan geçiş yolları (K13) (26 Kasım 2026)

### 2.1 En kısa yol modülü (`swarm_core/environment.py`)
- **Ne yapıyor:** İki nokta arasında engellerin içinden geçmeyen en kısa yolu buluyor. Yol, engel köşelerinden geçen düz parçalardan oluşuyor; tıpkı bir odada masanın etrafından dolaşırken köşesine teğet geçmek gibi.
- **Neden:** CBBA'nın görev maliyetleri bu mesafeyle hesaplanacak. Makaledeki sonuçlarla karşılaştırma yapabilmek için yazarlarla aynı mesafe modelini kullanmamız gerekiyor. Uçuşta da İHA'nın engelin içinden geçmesi gerçekçi değil.
- **Veri nereden:** Yöntem yazarların kodundan [T23 main.py:71-77, CoverageProblem.py, CBBA.py:141]: alan sınırı %101 büyütülüyor, engeller %95 küçültülüyor, yol `extremitypathfinder` kütüphanesiyle (görünürlük grafiği) bulunuyor. Görünürlük grafiği, birbirini engelsiz gören köşelerin birbirine bağlandığı bir ağ; en kısa yol bu ağ üzerinde aranıyor.
- **Hocaya nasıl anlatırım:** "Mesafeyi düz çizgiyle değil, engellerden kaçınan en kısa yolla ölçüyorum; yazarlar da böyle yapmış, aynı kütüphane ve aynı ölçeklerle. Kontrol ederken yazarların yönteminde bir kusur buldum: girintili bir engelde iki görevin başlangıcı engelin birkaç cm içinde kalıyor ve kütüphane oradan engelin içinden geçen yol veriyor. Bunu düzelttim ve raporda bir bulgu olarak yazacağım."

### 2.2 Uçuşta engelden kaçınan geçişler (`swarm_sim/fly_task.py`)
- **Ne yapıyor:** İHA bir şeridi bitirip sıradakine giderken artık düz çizgi değil, engelden kaçınan yolu izliyor. Yolun her köşesinde duruyor, sonra sonraki köşeye devam ediyor. Şerit uçuşu değişmedi.
- **Neden:** Hocanın Gazebo'da görmek istediği "İHA nereye gidiyor" sorusunun cevabı bu yol. 3. adımda bu yol sahneye kesik çizgiyle çizilecek. Önceki uçuşta görev 1'den 2'ye geçerken İHA bir engelin köşesini kesiyordu (düz çizgi 38,36 m; yeni yol 39,23 m).
- **Veri nereden:** Geçişin başı bir önceki şeridin bitiş noktası (ilk geçişte kalkış noktası), sonu sıradaki şeridin başı; yol 2.1'deki modülden.
- **Hocaya nasıl anlatırım:** "Algoritmanın maliyet hesabında kullandığı yol ile İHA'nın Gazebo'da uçtuğu yol aynı fonksiyondan geliyor. Tek fark şu: gösterim uçuşunda İHA köşelerde duruyor; maliyet modelinde durmuyor. Bu yalnızca gösterimi yavaşlatıyor."

### 2.4 Engel çizimi = iki şeklin kesişimi (26 Kasım 2026)
- **Ne yapıyor:** Gazebo'daki beton blok artık iki şeklin ortak kısmı: her kenarı 0,5 m içeri çekilmiş engel ve yol planlayıcının %95 küçültülmüş engeli. Değişiklik yalnızca sivri köşelerde görülüyor (örneğin engel 5: 280,6 → 275,5 m²).
- **Neden:** 2.3'teki ölçümde planlanan geçiş, engel 5'in sivri köşesinde çizilen bloğun 3,38 m üstünden geçiyordu. Plan doğruydu ama çizim başka bir yöntemle küçültülmüştü; bu yüzden ekranda İHA bloğun içinden geçiyormuş gibi görünüyordu. Kesişim iki koşulu birden sağlıyor: şeritler bloğun altında kalmıyor ve planlanan yol bloğun üstünden geçmiyor.
- **Veri nereden:** Engel poligonları veri setinden; %95 ölçeği planlayıcıyla aynı sabit (`swarm_core/environment.py`, `OBSTACLE_SCALE`), 0,5 m görselleştirme ayarı. Testler iki koşulu da kontrol ediyor; görev 1→2 geçişi dahil 301 planlanan yol hiçbir bloğa girmiyor.
- **Hocaya nasıl anlatırım:** "Sahnedeki blokları algoritmanın kullandığı engel şekliyle uyumlu çizdim. Ekranda gördüğünüz, algoritmanın gerçekten kaçındığı şey."

### 2.3 Geçişin uçuş logundan ölçümü (26 Kasım 2026)
- **Ne yapıyor:** Görev 1 bitişinden görev 2 başlangıcına geçişi iki uçuşta karşılaştırıyor: önceki düz çizgi (`10_00_36.ulg`) ve yeni engelden kaçınan yol (`10_36_00.ulg`). Konum Gazebo'nun gerçek konumu (groundtruth).
- **Sonuç:**

  | | Önceki (düz çizgi) | Yeni (K13) |
  |---|---|---|
  | Uçulan yol | 39,18 m, 16,7 s | 41,05 m, 21,6 s |
  | %95 küçültülmüş engelin (planlayıcının engeli) içinde kalan yol | **9,95 m** | **0,74 m** (köşede duruşta ~0,4 m yanal sapma) |
  | Planlanan köşeye en yakın geçiş | — | **0,055 m** |
  | Orijinal (veri seti) engelin içinde kalan yol | 12,49 m | 11,46 m |
  | Gazebo'da çizilen bloğun (0,5 m içeriden) içinde | 10,32 m | 4,00 m (planda 3,38 m) |

  Uçuş hatasız: arm → kalkış → offboard → iniş → "Disarmed by landing"; failsafe yok; uyarılar yalnızca arm öncesindeki bilinen açılış uyarıları.
- **Neden orijinal engelin içinde:** Görev 1 şeridi engel 5'in kenarının tam üzerinde (iki ucu engelin iki köşesi). Yazarların modelinde engel %95 küçültüldüğü için kenar boyunca ince bir izinli bant var; geçiş bu bantta, kenara paralel gidiyor. Bu, makaledeki mesafe modelinin kendisi.
- **Hocaya nasıl anlatırım:** "Yeni yolda İHA, algoritmanın kullandığı engelin içine neredeyse hiç girmiyor ve planlanan köşeden 5 cm geçiyor. Gazebo'daki blok farklı bir yöntemle küçültüldüğü için sivri köşede görüntüyle plan uyuşmuyordu; bunu çizimi planlayıcıyla aynı şekle getirerek düzelteceğim."

---

## Adım 3 — Gazebo'da canlı çizim (26 Kasım 2026)

### 3.1 İHA üstünde büyük renkli işaret (`swarm_viz/live_markers.py`)
- **Ne yapıyor:** Her İHA'nın 1,5 m üstüne İHA renginde 1,8 m çaplı bir küre ve küreden yere inen ince bir çubuk çiziyor (İHA-1 mavi, İHA-2 turuncu). İşaret İHA ile birlikte saniyede 5 kez güncelleniyor. Program kapanınca çizdiklerini siliyor.
- **Neden:** Sabit kamera bütün alanı gösterdiği için 0,5 m'lik İHA birkaç piksel kalıyordu. Küre bir harita iğnesi gibi İHA'nın yerini uzaktan gösteriyor; çubuk ise İHA'nın yerden yüksekte olduğunu ve tam olarak hangi noktanın üstünde durduğunu belli ediyor.
- **Veri nereden:** Konum, PX4'ün yer istasyonuna yolladığı telemetriden (UDP 14550; her İHA kendi Sistem ID'siyle). Enlem/boylam, dünya dosyasındaki başlangıç noktasına göre metreye çevriliyor (`swarm_viz/geo.py`). Çizim Gazebo'nun işaretçi (marker) servisiyle yapılıyor; işaretçi, sahneye çalışırken eklenen ve fiziği etkilemeyen geçici şekil. Boyutlar görselleştirme ayarı (`viz_config.py`).
- **Hocaya nasıl anlatırım:** "Uçuş programına dokunmadan, ayrı bir izleme programı İHA'ların telemetrisini dinleyip Gazebo'ya işaret çiziyor. Kaç İHA varsa kendiliğinden buluyor ve her birine kendi rengini veriyor."

### 3.2 Geçilen iz
- **Ne yapıyor:** İHA'nın uçtuğu yolu, İHA renginde, uçuş yüksekliğinde zemine paralel 0,4 m genişliğinde bir şerit olarak bırakıyor. İHA her 0,5 m ilerlediğinde ize bir nokta ekleniyor; yerdeyken iz kaydedilmiyor.
- **Neden:** Hoca İHA'nın nereye gittiğini görmek istiyor; iz, nereden geçtiğini kalıcı olarak gösteriyor. Gazebo çizgileri 1 piksel çizdiği için ince çizgi yerine şerit kullanıldı. Seyrek nokta (0,5 m) ve 200 noktalık parçalar, her güncellemede yalnızca son parçanın yeniden gönderilmesini sağlıyor; böylece simülasyon yavaşlamıyor.
- **Veri nereden:** 3.1'deki telemetri konumu. Şerit geometrisi saf Python'la hesaplanıyor (`swarm_viz/trail.py`, birim testli).
- **Hocaya nasıl anlatırım:** "İz, PX4'ün gerçekten bildirdiği konumdan çiziliyor, planlanan yoldan değil. Bir sonraki adımda planlanan yolu kesik çizgiyle ekleyince plan ile gerçekleşen yol yan yana görünecek."

### 3.3 Teknik not: Gazebo'nun işaretçi servisi tek yönlü
- **Ne buldum:** `/marker` servisi istek alıyor ama hiç yanıt göndermiyor (yanıt türü `gz.msgs.Empty`). Python modülü yanıt beklediği için ilk denemede her istek zaman aşımına düşüyor ve programı tıkıyordu.
- **Çözüm:** İstekler 5 ms zaman aşımıyla "gönder ve bekleme" biçiminde gönderiliyor. Denemede 50 isteğin 50'si çizildi. Bağlantı, yanıt veren `/marker/list` servisiyle sahnedeki işaretçiler sayılarak kontrol ediliyor.
- **Hocaya nasıl anlatırım:** "Gazebo'nun çizim servisinin yanıt vermediğini fark ettim; programı buna göre yazdım ve çizimin gerçekten yapıldığını sahnedeki işaretçileri sayarak doğruladım."

### 3.4 Büyütülmüş İHA görüntüsü (`swarm_viz/uav_model.py`) (30 Kasım – 2 Aralık 2026)
- **Ne yapıyor:** PX4'ün x500 modelinin bir kopyasını üretiyor ve bu kopyada yalnızca İHA'nın görüntüsünü 4 kat büyütüyor. Kopyayı Gazebo'ya `x500_vis_0` adıyla koyuyor; PX4 de yeni bir İHA yaratmak yerine bu hazır modele bağlanıyor. 3.1'deki küre ve çubuk artık çizilmiyor; kodları silinmedi, LEGACY olarak işaretlendi.
- **Neden:** Küre İHA'nın yerini gösteriyordu ama İHA'nın kendisi yine görünmüyordu. Gazebo'nun işaretçilerinde hazır 3B model türü olmadığı için İHA'nın kendisini büyük göstermek tek yoldu.
- **Fizik değişmedi mi?** Değişmedi. Kütle, eylemsizlik, çarpışma kutuları, motorlar ve sensörler PX4'ün dosyalarından okunup aynen kopyalanıyor. Bunu bir test, orijinal dosyayla karşılaştırarak kontrol ediyor (`tests/test_uav_model_footprint.py`). PX4 klasörüne hiçbir şey yazılmıyor. Pervaneler büyük görüntüde dönmüyor, çünkü büyütülmüş pervane gerçek pervanenin dönme noktasına sığmıyor. Bu durum yalnızca görüntüyü etkiliyor.
- **Veri nereden:** 4 kat büyütme bir görselleştirme ayarı (`viz_config.UAV_VISUAL_SCALE`). PX4'ün hazır modele bağlanması, `px4-rc.gzsim` betiğinin `PX4_GZ_MODEL_NAME` dalıyla yapılıyor; PX4 kodu değişmedi.
- **Deneme A (2 Aralık 2026):** Büyük İHA ve iz açıktı, daire kapalıydı. PX4 `x500_vis_0`'a bağlandı, AC10_0000 görev 1–4 sorunsuz uçuldu ve video kaydı alındı. Seçilen görünüm bu.
- **Hocaya nasıl anlatırım:** "İHA'nın yalnızca görüntüsünü büyüttüm, uçuşu etkileyen hiçbir değeri değiştirmedim. Bunu otomatik testle kontrol ediyorum. Böylece sabit kamerada İHA'nın kendisi ve bıraktığı iz görünüyor."

### 3.5 Zemindeki 3 m tarama dairesi ve yön oku (`swarm_viz/footprint.py`), varsayılan kapalı
- **Ne yapıyor:** İHA'nın altında, zeminde 3 m çaplı ince kenarlı, çok saydam bir daire ve dairenin dışında İHA'nın gittiği yönü gösteren küçük bir ok çiziyor. İHA yavaşken ok gizleniyor.
- **Neden kapalı:** Deneme A'da büyük İHA ve iz yeterince anlaşılır bulundu. Kod duruyor; `python -m swarm_viz.live_markers --footprint` ile açılıyor.
- **Veri nereden:** 3 m çap veri setinden geliyor (CoverageTasks README: "sweep-width of 3 meters") ve görselleştirme ayarı değil. Kalınlık, saydamlık ve ok boyu görselleştirme ayarı. Yön, PX4'ün hız telemetrisinden alınıyor.
- **Hocaya nasıl anlatırım:** "Daire, İHA'nın bir geçişte taradığı genişliği veri setindeki değerle gösteriyor. Gerektiğinde tek bir seçenekle açılabiliyor."

### 3.6 Teknik not: Gazebo penceresinin donması (30 Kasım 2026)
- **Belirti:** Gazebo penceresi açılıyor ama tıklanmıyordu; başlıkta "copy mode" yazıyordu. Büyük model ve PX4 olmadan da aynı şey oluyordu.
- **Neden:** Sorun Gazebo'da değil, Linux pencerelerini Windows'ta gösteren WSLg'deydi. Linux ile Windows'un görüntüyü paylaştığı ortak bellek alanı açılamamıştı (`/mnt/wslg/weston.log`: `rdp_allocate_shared_memory ... Input/output error`, `/mnt/shared_memory` yok). WSLg bu durumda her kareyi tek tek kopyalayan yavaş yönteme geçiyor. Gazebo'nun render motoru bu sırada hatasız çalışıyordu.
- **Çözüm:** `wsl --shutdown` yetmedi; bilgisayarı yeniden başlatmak çözdü.
- **Ayrıca:** Aynı anda iki Gazebo açık kalırsa (kayıtta `Found additional publishers on /stats, /clock`), yeni pencere eski Gazebo'daki modelleri de gösterir. Başlatmadan önce `pgrep -af "gz sim"` ile kontrol edilmeli.
- **Hocaya nasıl anlatırım:** "Pencere donmasının kodumuzla ilgisi olmadığını Gazebo ve WSLg kayıtlarından ayırt ettim; sorun Windows'un görüntü aktarımındaydı."

### 3.7 Planlanan rota, aktif şerit, biten şerit (`swarm_viz/route.py`) (2 Aralık 2026)
- **Ne yapıyor:** Uçuş başlarken İHA'nın uçacağı bütün rotayı kesik çizgiyle çiziyor: kalkış köşesinden başlıyor, engellerin köşelerinden dönüyor ve görev şeritlerinden geçiyor. İHA bir şeride başlayınca o şerit İHA'nın renginde vurgulanıyor, şerit bitince yeşile dönüyor.
- **Neden:** Hoca İHA'nın nereye gideceğini ve hangi görevi bitirdiğini görmek istiyor. Kesik rota "plan", iz ise "gerçekleşen" uçuş. İkisi üst üste göründüğü için İHA'nın plana uyduğu ekranda görülüyor.
- **Neden iz yüksekliğinde:** Kamera eğik baktığı için zemindeki bir çizgi ile 2,5 m'deki iz ekranda kaymış görünürdü ve "İHA rotadan sapıyor" sanılırdı. Rota bu yüzden uçuş irtifasında (2,5 m, PX4'ün varsayılan kalkış irtifası) çiziliyor. İzin 0,1 m üstünde ve İHA'nın kendi renginde; izden kesik deseniyle ayrılıyor. (İlk sürümde rota açık tondaydı; iki İHA'lı denemede ikisi de beyaz göründüğü için 3 Aralık 2026'da kendi rengine alındı.)
- **Veri nereden:** Hiçbir şey uydurulmuyor. Görev sırası, uçuş programının gönderdiği atama mesajından geliyor (A0.0.5 arayüzü, `source: "manual"`). Şerit uçları ve engeller senaryo dosyasından okunuyor. Geçiş yolu, uçuş programının kullandığı fonksiyonla (`fly_task.transit_waypoints`) aynen hesaplanıyor; bunu bir test kontrol ediyor. CBBA geldiğinde aynı mesaj `source: "cbba"` ile gelecek ve çizim kodu değişmeyecek.
- **Deneme (2 Aralık 2026):** Önce uçuşsuz denendi: `swarm_viz/fake_mission.py` test aracı sahte atama ve olay gönderdi. Sonra AC10_0000, görev 1–4 ile gerçek uçuş yapıldı ve video kaydı alındı. Rota uçuş başında çizildi, iz rotanın üstünden geçti, şeritler sırayla aktif olup yeşile döndü. Engelin içinden geçen çizgi yok.
- **Hocaya nasıl anlatırım:** "Kesik çizgi algoritmanın verdiği planı, renkli iz İHA'nın gerçekten uçtuğu yolu gösteriyor. İkisi üst üste. Şu an atamayı elle veriyorum; CBBA eklendiğinde aynı ekran CBBA'nın kararını gösterecek."

---

## Adım 4 — İki İHA, elle atama (A0.4.2) (3 Aralık 2026)

### 4.1 İki İHA'lı görev uçuşu (`swarm_sim/fly_multi.py`)
- **Ne yapıyor:** İki İHA'yı birlikte kaldırıyor. Sonra her biri kendi görevlerini aynı anda, birbirini beklemeden uçuyor. İşi biten İHA havada bekliyor, en sonda ikisi birlikte iniyor. İHA-1 görev 1, 2, 3, 4'ü; İHA-2 görev 25, 44, 43, 41'i uçuyor. Bir İHA'da hata olursa ikisi de güvenli şekilde durduruluyor.
- **Neden:** Bu, CBBA'dan önceki son altyapı adımı. Atamayı şimdilik biz veriyoruz (`source: "manual"`). CBBA geldiğinde aynı mesaj `"cbba"` ile gelecek ve uçuş ile çizim kodu değişmeyecek.
- **Aynı uçuş kodu:** Görevleri uçan döngü `fly_task.py`'den ortak bir fonksiyona (`fly_mission`) taşındı. Tek İHA ve iki İHA aynı kodu kullanıyor. Tek İHA'nın davranışı değişmedi; bunu bir test kontrol ediyor, ayrıca tek İHA uçuşu bir kez yeniden denenecek.
- **Başlangıç noktası mesajda:** Atama mesajına her İHA'nın kalkış noktası eklendi (`start`). İHA-2 (0, 3)'ten kalktığı için rotası da oradan çiziliyor. Uçuş programı kalkıştan önce GPS konumunu bu noktayla karşılaştırıyor.

### 4.2 İHA-2'nin görevleri neden kuzeybatıdan seçildi
- **Sorun:** Kodda İHA'lar arası çarpışmadan kaçınma yok ve iki İHA aynı irtifada uçuyor. Bu yüzden görevleri, rotalar birbirine yaklaşmayacak şekilde seçmek gerekiyordu.
- **Güney reddedildi:** Görev 83, 82, 81, 80 İHA-1'in kalkış köşesinden görev 1'e giden çaprazını kesiyor. Makaledeki hız modeliyle (3 m/s, 1 m/s², köşelerde duruş) iki İHA aynı anda yola çıkınca 2,8. saniyede aralarındaki mesafe **1,04 m**'ye iniyor.
- **Kuzeybatı seçildi:** Görev 25, 44, 43, 41. İHA-2 dümdüz kuzeye, İHA-1 kuzeydoğuya gidiyor ve rotalar birbirinden uzaklaşıyor.
  - Rotalar hiç kesişmiyor.
  - Başlangıç noktaları dışında aralarındaki en kısa mesafe **29,7 m**.
  - Kalkıştan 5 saniye sonra İHA'lar arası mesafe hiç **10,3 m**'nin altına düşmüyor.
  - Şeritler yan yana ve zikzak sırada uçuluyor. Görev 25'ten 44'e geçerken İHA-2 engel 4'ün köşesinden dolaşıyor.
- **Veri nereden:** Şeritler ve engeller veri setinden, hız modeli Grøntved vd. (2023)'ten. Hesap `tests/test_fly_multi.py` içinde; güney seçeneğinin neden reddedildiği de orada test ediliyor. Eşikler (10 m, 25 m) test ayarı.
- **Sınırlılık:** Güvenlik yalnızca görev seçimine dayanıyor. CBBA ya da başka bir elle atama bu koşulu kendiliğinden sağlamaz. Bu, tezde sınırlılık olarak yazılacak.
- **Hocaya nasıl anlatırım:** "İHA'larda çarpışmadan kaçınma yok, bu yüzden görevleri rastgele seçmedim. Önce güneyi düşündüm, ama hesap iki İHA'nın 1 metreye kadar yaklaştığını gösterdi. Kuzeybatıdaki görevlerde rotalar kesişmiyor ve en az 10 metre aralık kalıyor. Bu hesap otomatik bir testte duruyor."

### 4.3 Uçuşsuz deneme aracı: `fake_mission --two`
- **Ne yapıyor:** İki İHA'nın atamasını tek mesajda (başlangıç noktalarıyla) gönderiyor, sonra iki İHA'nın görev olaylarını iç içe gönderiyor. Şerit süreleri, şerit uzunluğuna göre hızlandırılmış olarak hesaplanıyor (test ayarı).
- **Durum:** Gazebo'da denendi. İki rota doğru çizildi, kesişmedi ve 8 şeridin hepsi yeşile döndü.
- **Renk düzeltmesi:** İlk denemede iki kesik rota da beyaz görünüyordu, çünkü rota rengi beyaza doğru açılıyordu (`ROUTE_LIGHTEN = 0,5`). Bu ayar 0 yapıldı; rotalar artık İHA'nın kendi renginde (İHA-1 mavi, İHA-2 turuncu). İzden ayrımı kesik desen sağlıyor.

### 4.4 Gerçek uçuş denemeleri (3 Aralık 2026)
- **Tek İHA kontrol uçuşu:** Görev döngüsü ortak fonksiyona taşındıktan sonra Deneme A (görev 1–4) tekrarlandı ve sorunsuz geçti. Tek İHA'nın davranışı değişmedi.
- **İki İHA uçuşu:** CLAUDE.md §15'teki sırayla yapıldı ve video kaydı alındı. İki İHA birlikte kalktı. İHA-1 mavi rotayla görev 1–4'ü, İHA-2 turuncu rotayla görev 25, 44, 43, 41'i aynı anda uçtu. Rotalar ve izler kesişmedi, bütün şeritler yeşile döndü ve iki İHA birlikte indi.
- **Hocaya nasıl anlatırım:** "Atamayı şimdilik ben veriyorum, ama sistem iki İHA'yı merkezi bir uçuş planı olmadan, her biri kendi görev listesiyle aynı anda uçuruyor. Bir sonraki adımda bu listeleri CBBA üretecek; ekrandaki her şey aynı kalacak."


---

## Adım 5 — CBBA çekirdeği (A1) (3 Aralık 2026)

### 5.0 Choi 2009 makalesi ve Tablo I
- **Ne oldu:** CBBA'nın orijinal makalesi (Choi, Brunet, How, IEEE T-RO 2009) indirildi ve `~/makaleler/Choi2009.pdf` olarak kopyalandı; repoya eklenmedi. İHA'ların anlaşma kurallarını veren Tablo I, PDF'in 7. sayfasında (dergi s. 917). Tablo metin olarak değil, resim olarak gömülü; sayfa resme çevrilerek okundu.
- **Ne bulundu:** Tabloda 17 satır var. Gönderen İHA'nın "kazanan kim" bilgisi için 4 durum (k, i, başka biri, kimse), her birinde alıcı için 4–5 durum. Bu sayı yazarların kodundaki 17 kuralla uyuşuyor. İçerik karşılaştırması A1.4'te yapılacak.
- **Dikkat:** Tablo I eşit teklif durumunu tanımlamıyor (yalnızca "büyükse"). "Eşitlikte küçük kimlikli İHA kazanır" kuralı yazarların kodundan geliyor.
- **Hocaya nasıl anlatırım:** "Uzlaşma kurallarını yazarların kodundan değil, CBBA'nın orijinal makalesindeki tablodan doğrulayacağım. Her kural için ayrı bir test olacak."

### 5.1 Parametreler ve hız rampası (`swarm_core/params.py`, `swarm_core/motion.py`)
- **Ne yapıyor:** `params.py` bütün deney parametrelerini kaynaklarıyla tek bir yerde tutuyor: λ = 0,95, v_max = 3 m/s, a_max = 1 m/s², ω = 15 ve kapasiteler. `motion.py`, bir mesafeyi duruştan duruşa uçmanın kaç saniye sürdüğünü hesaplıyor (Grøntved Eq. 7).
- **Neden:** CBBA'nın puanı, İHA'nın göreve ne zaman varacağına bağlı. Bu süre de hız rampasıyla hesaplanıyor. Uçuş programı (`fly_task.py`) da hız sınırlarını artık aynı dosyadan okuyor, böylece algoritmanın varsaydığı hız ile Gazebo'da uçulan hız aynı yerden geliyor.
- **Formül:** Kısa mesafede (9 m'den az) İHA azami hıza çıkamadan yavaşlamaya başlıyor: `τ = √(4d / a)`. Uzun mesafede hızlanıyor, 3 m/s'de gidiyor ve yavaşlıyor: `τ = d / v + v / a`. 9 m'de iki formül de 6 s veriyor.
- **Test:** Değerler formülden elle hesaplandı: 4,5 m → 4,243 s, 20 m → 9,667 s, 9 m'de iki formül de 6 s. Hesap testin içinde yorum olarak yazılı.
- **Hocaya nasıl anlatırım:** "Algoritmanın kullandığı her sayının yanında hangi makalenin hangi bölümünden geldiği yazıyor. Kaynağı olmayan değer deney parametresi olamıyor."

### 5.2 Puanlama (`swarm_core/scoring.py`)
- **Ne yapıyor:** CBBA'da bir İHA'nın bir göreve vereceği teklifin hesabı. Dört parça var:
  - **Yol süresi:** iki nokta arası, engellerden kaçınan yolun uzunluğu ve hız rampasıyla hesaplanıyor.
  - **Rota maliyeti:** depodan çıkıp bütün görevleri uçup depoya dönmenin toplam süresi. Kapasite (azami uçuş süresi) bununla karşılaştırılıyor.
  - **Puan:** her görev için `0,95^(varış süresi)`. Göreve ne kadar geç varılırsa puan o kadar azalıyor (Grøntved Eq. 6).
  - **Şerit yönü:** bir şerit rotaya eklenirken iki ucundan hangisine girileceği seçiliyor (Grøntved Eq. 8).
- **Neden:** CBBA'da her İHA, bir görevi rotasına ekleyince puanının ne kadar arttığına bakarak teklif veriyor. Görevi erken bitirebilecek İHA daha yüksek teklif veriyor. Bu dosya o artışı hesaplıyor.
- **Yazarların kodundaki ayrıntılar (aynen uygulandı, `paper_compat`):**
  - Varış süresine yalnızca görevler arası geçişler giriyor, şeritlerin kendi uçuş süresi girmiyor.
  - Yön yalnızca bir önceki göreve göre seçiliyor; rotanın başına eklenen görevde yön seçilmiyor.
  - Yön seçilse bile sonraki ayak ve depoya dönüş, şeridin çevrilmemiş ucundan hesaplanıyor.
  - Depoya dönüş terimi puanın yalnızca bir tarafında var.
- **Yeni bulgu (K18):** Yazarların şerit ters çevirme fonksiyonu ilk çağrıda giriş ve çıkış uçlarını değiştirmiyor, yalnızca ikinci çağrıda değiştiriyor. Bu yüzden ilk "ters" kararı hesaplara yansımıyor. `scoring.py` bundan etkilenmiyor; bir sonraki adımdan (A1.3) önce bunun nasıl ele alınacağına karar verilecek.
- **Test:** 13 test. Değerler formülden elle hesaplandı ve hesapların tamamı testte yorum olarak yazılı. Örnek: iki görevli rotanın puanı `0,95^9,6667 + 0,95^13,9093 = 1,09901`.
- **Hocaya nasıl anlatırım:** "Yazarların kodunu satır satır okuyup aynı hesabı yaptım. Makale metninden ayrıldığı yerleri ve kodda bulduğum bir tutarsızlığı not ettim. Makaleyle karşılaştırmayı yazarların koduyla aynı davranışla, kendi deneylerimi ise düzeltilmiş sürümle yapacağım."

### 5.3 Yazarların kodunda şerit ters çevirmenin gözlemlenen davranışı (K18) (8 Aralık 2026)
- **Ne gözlemlendi:** Yazarların kodunda (trajallocpy, makale dönemi, commit `13b7bb3`) bir şeridi ters çeviren `Task.reverse()` fonksiyonu:
  - **1. çağrıda** şeridin çizgisini ters çeviriyor, ama hesaplarda kullanılan giriş (`start`) ve çıkış (`end`) noktaları değişmiyor;
  - **2. çağrıda** giriş ve çıkış yer değiştiriyor.
- **Kanıt:** `tools/evidence_t23_reverse.py`, yazarların `Task.py` dosyasını yerel klondan yükleyip olduğu gibi çalıştırıyor; kod repoya kopyalanmadı. Çıktısı `docs/evidence/t23_task_reverse.txt` dosyasında:

  | durum | start | end | çizgi |
  |---|---|---|---|
  | başlangıç | (0, 0) | (10, 0) | (0,0) → (10,0) |
  | reverse #1 | (0, 0) | (10, 0) | (10,0) → (0,0) |
  | reverse #2 | (10, 0) | (0, 0) | (0,0) → (10,0) |

- **Neden önemli:** Puan ve kapasite hesapları çizgiyi değil giriş ve çıkış noktalarını kullanıyor. Bu yüzden bir İHA bir şeridi ilk kez ters seçtiğinde, sonraki hesaplar şeridi eski yönde sayıyor.
- **Karar:**
  - Makaleyle karşılaştırma modu (`paper_compat`) bu davranışı aynen taklit ediyor.
  - Düzeltilmiş mod (`corrected`) yönü doğru uygulayacak.
  - İki mod arasındaki fark D1'de raporlanacak.
- **Hocaya nasıl anlatırım:** "Yazarların kodunda, makaledeki yön seçiminin ilk denemede hesaplara yansımadığını gözlemledim. Bunu herkesin çalıştırabileceği küçük bir betikle belgeledim. Makaleyle karşılaştırmayı bu davranışla, kendi deneylerimi ise düzeltilmiş sürümle yapacağım ve farkı raporlayacağım."

### 5.4 Teklif verme ve demet oluşturma (`swarm_core/cbba.py`, birinci bölüm)
- **Ne yapıyor:** Her İHA, henüz almadığı her görev için "bu görevi rotama eklersem puanım ne kadar artar" diye bakıyor. Görevi rotanın her olası yerine (ve şeridin iki yönüne) deneyip en iyisini seçiyor. Sonra artışı en büyük olan görevi kendi listesine (demet) ekliyor. Rota kapasiteyi aşana ya da eklenecek görev kalmayana kadar bunu tekrarlıyor.
- **Neden:** CBBA'nın birinci aşaması bu. İkinci aşamada (A1.4) İHA'lar bu teklifleri birbirine gönderip çakışmaları çözecek.
- **İki liste:** *Demet*, görevleri eklenme sırasıyla tutuyor. *Yol*, aynı görevleri uçuş sırasıyla tutuyor.
- **Bir görev ne zaman eklenmez:**
  - Başka bir İHA'nın o görev için bilinen teklifi daha yüksekse,
  - ya da görev daha önce çok kez (ω = 15'ten fazla) kaybedildiyse.
- **Yazarların kodundaki ayrıntılar (aynen uygulandı):**
  - Kapasite görev eklenmeden önce kontrol ediliyor, bu yüzden son eklenen görevle rota kapasiteyi aşabiliyor.
  - Eşit tekliflerde küçük numaralı görev seçiliyor.
  - Kazanan İHA listesi başlangıçta İHA'nın kendi numarasıyla dolduruluyor.
  - Şerit ters çevirme 5.3'teki gözlemlenen davranışla yapılıyor: ilk "ters" kararı uçları değiştirmiyor.
- **Test:** 10 test. İki görevli örnek elle hesaplandı ve hesap testte yorum olarak yazılı:
  - İlk turda görev C, A'dan biraz daha yüksek puan alıyor (0,94786 > 0,93103) ve önce o ekleniyor.
  - İkinci turda A, C'nin arkasına ters yönde ekleniyor.
  - A'nın ilk "ters" kararı uçlarını değiştirmiyor; bu, K18'deki gözlemle aynı.
  - Kapasite 29 s iken yalnızca C ekleniyor. Kapasite 30 s iken A da ekleniyor ve rota 49,76 s'ye çıkıyor, yani kapasite aşılıyor; bu yazarların davranışı.
- **Hocaya nasıl anlatırım:** "Her İHA kendi başına teklif veriyor; merkezde karar veren kimse yok. Bir sonraki adımda İHA'lar teklifleri birbirine gönderip Choi'nin tablosundaki kurallarla anlaşacak."

### 5.5 Düzeltilmiş mod (`corrected`) demet oluşturmada ne yapıyor (8 Aralık 2026)
- **Neden:** Makaleyle karşılaştırma modu (`paper_compat`), yazarların kodundaki davranışları aynen taklit ediyor. Bunların bazıları gerçek bir İHA'da kabul edilemez. En önemlisi: yazarların kodunda kapasite görev eklenmeden önce kontrol ediliyor, bu yüzden son eklenen görevle rota kapasiteyi aşabiliyor. Gerçek bir İHA'da batarya sınırı aşılamaz.
- **Ne değişti:**

  | | Makaleyle karşılaştırma modu | Düzeltilmiş mod |
  |---|---|---|
  | Kapasite | Eklemeden önce bakılır, aşılabilir | Görev eklendikten sonraki rota süresi kapasiteyi aşıyorsa görev eklenmez |
  | Şerit ters çevirme | İlk "ters" kararı uçları değiştirmez (5.3) | Her karar gerçekten çevirir |
  | Başlangıçta "kazanan" | İHA'nın kendisi | Kimse (Choi'deki gibi) |
  | Eşit teklifte görev seçimi, ω | Aynı | Aynı |

- **Test:** Kapasite 30 s olan örnekte makaleyle karşılaştırma modu C'den sonra A'yı da ekliyor ve rota 49,76 s'ye çıkıyor. Düzeltilmiş mod A'yı eklemiyor, çünkü A'nın eklenebileceği her yerde rota süresi kapasiteyi aşıyor (41,41 s ve 48,60 s). Rota 29,27 s'de kalıyor.
- **Henüz yapılmayan:** Puan formüllerinin düzeltilmiş hali (ör. rotanın başına eklenen görevde de yön seçimi) daha sonra yazılacak.

### 5.6 Uzlaşma kuralları (`swarm_core/cbba.py`, ikinci bölüm) (8 Aralık 2026)
- **Ne yapıyor:** Her turda İHA'lar üç liste gönderiyor:
  - her görev için bildikleri en yüksek teklif,
  - o teklifi kimin verdiği,
  - her İHA'dan en son ne zaman haber aldıkları (zaman damgası).

  Alıcı, her görev için Choi 2009'daki Tablo I'in 17 satırından birine bakıp üç işten birini yapıyor:
  - **güncelle:** gönderenin bilgisini al,
  - **sıfırla:** görevi "kimsenin değil" yap,
  - **bırak:** kendi bilgisini koru.
- **Görev kaybedilince:** İHA bir görevi kaybederse, o görevden sonra demetine eklediği görevleri de bırakıyor. Çünkü onların puanı kaybedilen göreve göre hesaplanmıştı (Choi Eq. 6).
- **Tablo nasıl doğrulandı:** Tablo PDF'te resim olduğu için sayfadan doğrudan okundu. Her satır kodda numarasıyla yazılı ve her satır için en az bir test var.
- **Yazarların kodu tablodan dört yerde ayrılıyor (gözlemlenen):**
  - **E1:** Eşit tekliflerde küçük numaralı İHA kazanıyor; tabloda böyle bir kural yok.
  - **E2:** 3. satırdaki eşitlikte yanlış İHA ile karşılaştırma yapılıyor.
  - **E3:** 9. satırda zaman damgası için "büyük" yerine "büyük veya eşit" kullanılıyor.
  - **E4:** 12. satırın son koşulunda tablo "sıfırla" diyor, kod "güncelle" yapıyor.

  Makaleyle karşılaştırma modu yazarların kodunu, düzeltilmiş mod tabloyu izliyor.
- **Eşit teklif:** Choi'nin metninde (s. 915) eşitliklerin "sistematik bir yolla, örneğin İHA ve görev numaralarına göre" çözülmesi gerektiği yazıyor, ama kesin bir kural verilmiyor. Bu yüzden "eşitlikte küçük numaralı İHA kazanır" kuralı **kaynakta yok, uygulamadan alındı** (yazarların kodu).
- **Örnek test (elle izlendi):** İki İHA aynı yerden başlıyor ve iki görev var.
  - **1. tur:** İkisi de iki görevi birden istiyor. Teklifler eşit olduğu için İHA-0 kazanıyor, İHA-1 iki görevi de bırakıyor.
  - **2. tur:** İHA-1, A görevine İHA-0'dan yüksek teklif veriyor (0,931 > 0,749) ve A'yı alıyor.
  - **3. tur:** Kimse görev değiştirmiyor. Sonuçta İHA-0 C'yi, İHA-1 A'yı alıyor ve iki İHA'nın listeleri aynı.
- **Hocaya nasıl anlatırım:** "Merkezde karar veren biri yok. Her İHA yalnızca komşularından gelen bilgiyle Choi'nin tablosundaki kuralları uyguluyor ve birkaç turda herkes aynı atamada buluşuyor. Yazarların kodunun tablodan ayrıldığı dört yeri tek tek belgeledim."

### 5.7 Düzeltilmiş modun puan hesabı (8 Aralık 2026)
- **Ne değişti:** Düzeltilmiş modda İHA, bir şeridi rotasına eklerken şeridin iki yönünü de deniyor ve puanı yüksek olanı seçiyor. Bu, rotanın başına ekleme için de geçerli. Sonraki ayak, seçilen yönün çıkış ucundan hesaplanıyor. Depoya dönüş terimi artık puanın iki tarafında da yok; makaledeki puan tanımında (Eq. 6) böyle bir terim yok.
- **0,851 teklifi:** A1.4'te düzeltilmiş modda İHA-1, A şeridini önceki turda ters çevirmişti. Rotanın başına eklerken yön seçilmediği için şeride uzak uçtan giriyordu. Teklif, uzak uçtan girişin puanı ile depo teriminin toplamıydı: 0,52863 + 0,32196 = 0,85059. Şimdi iki yön de deneniyor:
  - kayıtlı (ters) yön: 0,95^12,4281 = 0,52863
  - diğer yön: 0,95^9,6667 = 0,60906 → seçiliyor
  - Teklif 0,60906 oluyor; depo terimi yok.

  Bu hesap testte yorum olarak yazılı.
- **İki İHA örneği yeniden:** Makaleyle karşılaştırma modunda İHA-0 C'yi, İHA-1 A'yı alıyor. Düzeltilmiş modda tersi oluyor (İHA-0 A'yı, İHA-1 C'yi alıyor), çünkü depo terimi olmadan iki görevin ilk teklifi eşit çıkıyor ve eşitlikte küçük numaralı görev önce seçiliyor.
- **K19-1:** Yazarların kodunda İHA'lar zaman damgası listesini kopyalamadan gönderiyor. Makaleyle karşılaştırma modu bunu aynen yapıyor; düzeltilmiş mod kopya gönderiyor.

### 5.8 Ağ turları ve atama (`network.py`, `allocation.py`) (8 Aralık 2026)
- **Ne yapıyor:** Bütün İHA'lar aynı anda tur atıyor. Her turda:
  1. herkes kendi demetini kuruyor,
  2. mesajlarını bırakıyor,
  3. komşularınınkini okuyup uzlaşıyor.

  Bir turda hiçbir İHA görev kaybetmezse duruluyor. `run_cbba`, sonucu uçuş arayüzünün anladığı biçimde veriyor: hangi İHA hangi görevleri hangi sırayla ve hangi yönde uçacak. Kaynak alanı "cbba" oluyor.
- **K19-2 (gözlemlenen davranış):** Yazarların kodunda "uzlaşma yapılsın mı" sorusu her İHA için ayrı sorulmuyor; yalnızca son İHA'nın komşusu olup olmadığına bakılıyor. Tam bağlı ağda bunun etkisi yok, ama bağlantısı kopan bir İHA olursa yanlış davranıyor. Makaleyle karşılaştırma modu bunu aynen yapıyor; düzeltilmiş mod her İHA'ya ayrı bakıyor.
- **Sonuç (AC10_0000, 2 İHA, 1200 s kapasite):**
  - 107 görevin hepsi atandı ve hiçbir görev iki İHA'ya birden verilmedi.
  - Makaleyle karşılaştırma modu: 46 tur, yaklaşık 3 dakika.
  - Düzeltilmiş mod: 44 tur, yaklaşık 8 dakika. Her iki rota da 1200 s'nin altında.
- **1200 s nereden geliyor:** Grøntved vd. 2023, s. 6, bölüm V-A ("two agents with 1200 s capacity each"). Yazarların kodunda da varsayılan değer bu (`main.py:148`). Veri setinde kapasite bilgisi yok.
- **Hocaya nasıl anlatırım:** "Algoritma artık uçtan uca çalışıyor: veri setinden görevleri alıyor, İHA'lar merkez olmadan anlaşıyor ve sonuç doğrudan simülasyondaki uçuş arayüzüne verilebiliyor."

### 5.9 CBBA sonucunu Gazebo uçuşuna bağlama (8 Aralık 2026)
- **Ne yapıldı:** İki İHA'lı uçuş artık görevleri elle almak yerine CBBA ile paylaştırabiliyor: `fly_multi --cbba corrected --tasks ...`. Atama, görselleştirmeye kaynak alanı "cbba" olarak ve şerit yönleriyle birlikte gönderiliyor.
- **Güvenlik kontrolü:** Çarpışmadan kaçınma olmadığı için uçuştan önce iki rotanın kesişip kesişmediği ve İHA'lar arası mesafe hesaplanıyor. Bu, elle atamada yaptığımız hesabın aynısı. Rotalar güvensizse uçuş başlamıyor.
- **Çıkan sonuç:** 8 görevde CBBA, elle yaptığımız atamanın tersini seçti. (0,0)'daki İHA kuzeye giderken diğer İHA'nın kalkış noktasının üstünden geçiyor; en kısa mesafe 2,7 m.
- **Nedeni:** Makalede iki İHA aynı noktadan kalkıyor ve algoritma İHA'ların birbirine çarpıp çarpmayacağını hiç hesaba katmıyor. Görevleri çakışmasız paylaştırmak, rotaların güvenli olması anlamına gelmiyor.
- **Hocaya nasıl anlatırım:** "CBBA bir görevin iki İHA'ya birden verilmesini önlüyor, ama iki İHA'nın havada yaklaşmasını önlemiyor. Bunu uçuştan önce otomatik kontrol ediyoruz ve tezde sınırlılık olarak yazıyoruz."

### 5.10 İki İHA'yı farklı irtifada uçurmak (8 Aralık 2026)
- **Ne değişti:** İHA-2 artık İHA-1'den 5 m yukarıda uçuyor. Kalkıştan sonra önce bulunduğu yerde yükseliyor; iki İHA da kendi irtifasına ulaşınca görevler başlıyor. Güvenlik kontrolü artık 3 boyutlu mesafeye bakıyor, eşik yine 10 m. 5 m ve 10 m bizim seçtiğimiz simülasyon güvenlik ayarları; makaleden gelmiyor.
- **Sonuç:** CBBA'nın 8 görevlik atamasında İHA'lar 5. saniyeden sonra yatayda 8,11 m'ye kadar yaklaşıyor. 5 m yükseklik farkıyla 3 boyutlu mesafe √(8,11² + 5²) = 9,53 m oluyor ve eşiğin altında kalıyor. 6 m farkla 10,09 m oluyor ve eşiği geçiyor.
- **Sınırlılık:** Görselde tarama genişliği veri setindeki gibi 3 m kalıyor. Gerçek bir kamera daha yüksekten daha geniş bir alan görür; yani farklı irtifada uçan iki İHA'nın gerçek tarama genişliği aynı olmaz.
- **Hocaya nasıl anlatırım:** "Algoritma çarpışmayı hesaba katmadığı için simülasyonda İHA'ları farklı irtifalara ayırdım ve uçuştan önce 3 boyutlu mesafeyi otomatik kontrol ediyorum. Bu bir güvenlik ayarı, deneyin parçası değil."

### 5.11 Gerçek zamanlı çarpışma önleme: ORCA (8 Aralık 2026)
- **Neden:** Proje tanımında İHA'lar arası çarpışma önlemenin gerçek zamanlı hesaplanması isteniyor. Şimdiye kadar yalnızca uçuştan önce kontrol yapıyorduk.
- **Yöntem:** ORCA (van den Berg, J., Guy, S. J., Lin, M., Manocha, D. (2011). Reciprocal n-body collision avoidance. Robotics Research: The 14th International Symposium ISRR, Springer Tracts in Advanced Robotics, vol. 70, pp. 3–19. DOI: 10.1007/978-3-642-19457-3_1). Her İHA, komşusunun konumuna ve hızına bakarak "önümüzdeki 10 saniyede çarpışmaya yol açacak hızları" hesaplıyor. Gitmek istediği hıza en yakın güvenli hızı seçiyor. İki İHA da aynı kuralı uyguladığı için kaçınmayı yarı yarıya paylaşıyorlar. Tehlike yokken hız değişmiyor, tehlike geçince İHA rotasına dönüyor.
- **Nasıl eklendi:** Uçuş kodu yeniden yazılmadı. Hız komutları PX4'e gitmeden önce yeni bir katmandan geçiyor. İHA'ların konumları MAVLink telemetrisinden 10 kez/saniye okunuyor. İrtifa farkı ek güvenlik katmanı olarak kaldı. Uçuş öncesi kontrol artık uçuşu engellemiyor, yalnızca uyarıyor.
- **Ayarlar (bizim seçimimiz):** güvenlik yarıçapı İHA başına 5,5 m; iki İHA birlikte 11 m, yani 10 m'lik eşiğe 1 m pay. Kaçınmaya başlama ufku 10 s.
- **Test:** Aynı irtifada kafa kafaya gelen iki İHA, kaçınma olmadan birbirinin içinden geçiyor (en kısa mesafe 1 m'nin altında). ORCA ile en kısa mesafe 11 m ve ikisi de hedefine ulaşıyor. Telemetri 0,5 s geç gelse de eşik korunuyor.
- **Hocaya nasıl anlatırım:** "Görev paylaşımı ve çarpışma önleme ayrı katmanlar. CBBA hangi İHA'nın hangi görevi alacağına karar veriyor, ORCA ise uçuş sırasında İHA'ların birbirine çarpmamasını sağlıyor. İkisi de merkezi bir birim olmadan, her İHA'da ayrı hesaplanıyor."

### 5.12 Proje tanımıyla karşılaştırma (8 Aralık 2026)
- Proje tanımının tam metni `docs/proje_tanimi.md` dosyasında. `cbba_plan.md`'deki tablo bu metni cümle cümle izliyor.
- **Tamam olanlar:** merkezi olmayan görev paylaşımı (CBBA), Gazebo, Python betikleri, gerçek zamanlı çarpışma önleme (ORCA; Gazebo uçuşu henüz yapılmadı).
- **Eksikler, sırasıyla:**
  1. lider seçimi ve formasyon koruma,
  2. enerji durumuna göre uçuş sırasında dinamik yeniden atama,
  3. İHA'lar arası MAVLink veri takası (şu an her şey tek betikten paylaştırılıyor),
  4. ROS 2.
- **Dikkat:** Projenin ana konusu dağıtık görev paylaşımı olarak kalıyor; formasyon ve ROS bunun önüne geçmeyecek.

### 5.13 A8 planı: lider seçimi ve formasyon (8 Aralık 2026, kod yok)
- **Senaryo:** İHA'lar kalkar, formasyonla tarama alanına gider, orada dağılıp CBBA'nın verdiği şeritleri tarar, bitince toplanıp formasyonla geri döner.
- **Formasyon iki katmanlı:**
  - *Lider–takipçi* (Desai vd. 2001): takipçi, liderin konumuna göre sabit bir noktayı (ofset) hedefler.
  - *Reynolds kuralları* (Reynolds 1987): ayrılma (çok yaklaşma), hizalanma (komşularla aynı yöne git), bir arada kalma (gruptan kopma). Formasyon bozulunca grubu yumuşakça toparlar.
  - İkisinin toplamı ORCA'ya gider; çarpışmayı önleme garantisi yine ORCA'da.
- **Lider seçimi:** Bully algoritması (Garcia-Molina 1982): en yüksek öncelikli canlı İHA lider olur. Lider sinyal göndermeyi keserse yeniden seçim yapılır.
- **Sürü zekası bağlantısı:** hareket katmanında Reynolds + ORCA, görev katmanında CBBA, karşılaştırma için böceklerden gelen eşik modeli (Bonabeau vd. 1996).
- Künyeler DOI kayıtlarından doğrulandı; makale içi ayrıntılar (denklem, sayfa) PDF okunarak teyit edilecek. Ofset, kazançlar gibi sayılar "bizim seçimimiz".

### 5.14 A8 kararları onaylandı; eşik modeli planı (8 Aralık 2026, kod yok)
- A8'deki sayılar onaylandı ve hepsi "bizim seçimimiz" olarak, kısa gerekçeleriyle yazıldı. Tek değişiklik: liderden 3 s sinyal gelmezse yeniden seçim (MAVLink heartbeat genelde saniyede 1; art arda 3 kayıp). MAVLink belgesi tipik örnek olarak 4–5 kayıp diyor; bu fark not edildi.
- **Eşik tabanlı model** (Bonabeau vd. 1996; robotlarda Krieger vd. 2000): Boşta kalan İHA her açık şerit için "bu şerit ne kadar bekledi" (uyarı) ile "bu şerit bana ne kadar uzak" (eşik) değerlerini karşılaştırır; uyarı eşiğe göre büyükse şeridi alma olasılığı yükselir. Açık artırma, plan ve uzlaşma yok; alan İHA "şerit alındı" diye duyurur.
- **D1-E deneyi:** CBBA ile bu model, D1 koşullarında beş ölçütle karşılaştırılacak: tamamlanan görev, toplam süre, çakışma, mesaj sayısı, tarama oranı.
- Kaynaktan gelenler (fonksiyon biçimi, ortamlar, hız, kapasite) ile bizim seçtiklerimiz (uyarı artış hızı, eşik katsayısı, karar adımı, tohum sayısı) planda ayrı tabloda.

### 5.15 Lider zaman aşımı 5 s; A5'e İHA'lar arası mesafe (8 Aralık 2026, kod yok)
- **Lider zaman aşımı 5 s, artık kaynaklı:** MAVLink belgesine göre radyo bağlantılarında heartbeat genelde saniyede 1 kez gönderilir ve 4–5 mesaj gelmezse bağlantı kopmuş sayılır. 5 kayıp = 5 s. Belge bu sayının bağlantı türüne göre değiştiğini de söylüyor; simülasyonda bağlantı UDP. 3 s ile karşılaştırma isteğe bağlı.
- **İHA'lar arası mesafe atamaya nasıl girecek (A5, öneri):** Ponda vd. 2012'nin CBBA tabanlı yöntemi. Atanan rotalar boyunca İHA'ların birbirine uzaklığı tahmin edilir; haberleşme menzilinin dışına çıkacaklarsa plan düzeltilir (ör. bir İHA aradaki bağlantıyı taşıyan "röle" olur).
- **ORCA ile farkı:** ORCA anlık çarpışmayı önler (önümüzdeki 10 saniye). Atamadaki mesafe ise bütün rotaya bakar: İHA'lar haberleşme menzilinde kalsın ve gereksiz yakınlaşmasın diye. İkisi birlikte çalışır; ORCA her zaman son güvenlik katmanı.

### 5.16 Uçuş sonrası analiz, engel güvenlik payı, yeni kalkış noktaları (9 Aralık 2026)
- **Videodaki "engel üstünden geçen iz":** Çoğu bakış açısı yanılsamasıydı. 45° eğik kamerada yüksekte çizilen iz (İHA-2, 7,5 m) ekranda ~6 m kaymış görünüyordu. Artık iz ve rota ikisi de zeminde çiziliyor, bu kayma yok.
- **Gerçek, küçük bir taşma vardı (~0,5 m):** Yol planlayıcı engelleri yazarlar gibi %95 küçültüyordu. Rota da engel köşelerine yapışıp gerçek engelin yarım metre içinden geçiyordu.
- **Çözüm (konfigürasyon uzayı, Lozano-Pérez 1983):** İHA'yı bir nokta gibi düşünebilmek için engeller İHA'nın boyutu kadar büyütülür. Bizde büyütme = İHA yarıçapı (0,39 m, PX4 model dosyası) + ölçülen takip hatası (0,53 m) = 0,92 m. Bu yalnızca corrected modda ve yalnızca uçuştaki geçiş yollarında yapılıyor; CBBA'nın puanı ve makaleyle karşılaştırma modu (paper_compat) değişmedi. Rotalar %2–4 uzadı.
- **Kalkış noktaları artık 11 m aralıklı** (önce 3 m). 10 m güvenlik eşiğinin üstünde ve ORCA'nın güvenlik çapına eşit. CBBA yeniden çalıştırılınca corrected atama değişti: iki İHA'nın görevleri yer değiştirdi, rotalar artık kesişmiyor (en kısa mesafe 12,1 m).
- **Uçuş kaydı:** fly_multi her ORCA başlangıcını ve bitişini PX4'ün saatiyle bir CSV dosyasına yazıyor. `tools/flight_report.py` bu dosyayı PX4 kayıtlarıyla birleştirip rapor ve iki şekil üretiyor: yukarıdan bakış, zaman–mesafe.
- **ORCA ve engeller:** ORCA şu an engelleri bilmiyor. Makalenin 5.4 bölümü engellerin nasıl ekleneceğini anlatıyor (engel kısıtı hiç gevşetilmez, kaçınmanın tamamı İHA'da). Bu, ayrı bir adım (A6.4) olarak planlandı.

### 5.17 Kalkış noktaları yine (0,0) ve (0,3); mesafe kontrolü aşamalara ayrıldı (9 Aralık 2026)
- **11 m aralık kararı geri alındı.** Kalkışta İHA'lar birbirine doğru gitmiyor, 3 m arayla dümdüz yukarı çıkıyor (İHA'nın çapı ~0,77 m). Makalede de herkes aynı noktadan kalkıyor. 10 m güvenlik eşiği, görev sırasında birbirine yaklaşmayı ölçmek için.
- **Kontrol artık iki aşamalı:**
  - *Kalkış:* yalnızca bilgi verilir ("yatay aralık 3 m").
  - *Görev:* İHA'lar 10 m'yi aşana kadar başlangıçtakinden daha fazla yaklaşmamalı, aştıktan sonra da 10 m'nin altına inmemeli. Görev başındaki 5,8 m kalkıştan kaldığı için tek başına hata sayılmıyor.
- **CBBA yine aynı atamayı veriyor** (İHA-1: 25, 44, 43, 41; İHA-2: 1, 2, 4, 3). Rotalar tek bir noktada kesişiyor: İHA-2'nin kalkış noktası (0, 3). İHA-2 oradan ayrıldıktan 2,4 s sonra İHA-1 aynı noktanın 5 m altından geçiyor; mesafe 5,83 m'den 5,68 m'ye iniyor. Kontrol bunu uyarı olarak gösteriyor, uçuşta ORCA açık.

### 5.18 Engeller yasak bölge olarak çiziliyor; irtifa çizgisi (9 Aralık 2026)
- **Sorun:** Gazebo'da engeller 1 m yüksekliğindeydi, İHA'lar 2,5 m ve 7,5 m'de uçuyor. Bu yüzden İHA'lar engelin üstünden geçiyor gibi görünüyordu.
- **Çözüm:** Engeller artık 12 m yüksekliğinde, yarı saydam ve gölgesiz "yasak bölge" olarak çiziliyor. 12 m bizim seçimimiz (görselleştirme): iki İHA'nın irtifasından da yüksek. Saydam olduğu için arkadaki İHA ve iz görünmeye devam ediyor.
- **Fizik değişmedi:** Engellerde çarpışma geometrisi (`<collision>`) yok; yalnızca görüntü.
- **İrtifa çizgisi:** Her İHA'dan zemindeki izine ince dikey bir çizgi iniyor. İz zeminde çizildiği için hangi izin hangi yükseklikteki İHA'ya ait olduğunu bu çizgi gösteriyor.
- **Eski görünüm:** `make_world --low-obstacles` (1 m, opak) ve `live_markers --no-alt-line`.

### 5.19 ORCA artık engelleri biliyor; 9 Aralık uçuşu (9 Aralık 2026)
- **Görev başında İHA-1 geri gidiyor:** İki İHA kalkışta 3 m aralıklı. ORCA'ya göre bu çok yakın (yatayda 9,8 m'lik güvenlik dairesi), bu yüzden ikisini birbirinden uzaklaştırıyor. İHA-2 kuzeye, İHA-1 güneye (geriye) itiliyor; İHA-1 alanın 4,5 m dışına çıkıyor, 3,5 s sonra dönüyor. Bu bir arıza değil; tezde ORCA'nın görünür örneği olarak anlatılacak.
- **ORCA'ya engel kısıtı (A6.4):** Kaçınma sırasında İHA artık engele itilmiyor. Makaledeki kural (van den Berg vd. 2011 §5.4): engel kısıtı hiç gevşetilmez, kaçınmanın tamamı İHA'da. Kısıt yalnızca ORCA devredeyken ekleniyor; normal uçuşta engelden kaçınmayı rota planlayıcısı yapıyor.
- **3 s nereden geliyor:** İHA engele yaklaştıkça izin verilen hız azalıyor. Bu yavaşlama, makaledeki azami ivmeyi (1 m/s²) aşmasın diye en az 3 m/s ÷ 1 m/s² = 3 s gerekiyor.
- **Şerit ucundaki taşma (0,4–0,5 m):** Tamamı takip hatası. İHA şeridin ucunda dururken hedef noktayı biraz geçiyor. Şerit uçları veri setinde tam engel kenarında olduğu için İHA'nın gövdesi (yarıçap 0,39 m) zaten kenardan taşıyor. Bu veri setinin bir özelliği; şimdilik düzeltilmiyor.
- **Takip hatası iki türlü yazılıyor:** ORCA hariç en çok 0,52 m; ORCA dahil İHA-1'de 5,2 m (geri gitme), İHA-2'de 4,0 m (ORCA'dan sonra sıradaki noktaya düz gidiş, çapraz bacakta).

