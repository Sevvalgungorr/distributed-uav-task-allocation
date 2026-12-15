# CBBA Uygulama Planı

> Durum: **A0 kararları alındı (24 Kasım 2026). A0.8 madde 1 (olay arayüzü) tamamlandı (`bf47850`, 25 Kasım 2026).**
> **25 Kasım 2026 güncellemesi:** A0.1 panel tasarımı ve teknolojisi yeniden ele alındı (A0.1, A0.9 #1 ve #7 **onay bekliyor**, maket: `docs/design/panel_maket.html`). A7 (kişi tespiti) eklendi (**onay bekliyor**).
> CLAUDE.md bölüm 14, kural 1: plan onaylanmadan kod yazılmaz.

---

## A0 — Görselleştirme

### A0.0 Amaç, kısıtlar ve kapsam

**Amaç:** Danışmanın "İHA'ların gerçekten hareket ettiği görülebilmeli" beklentisini karşılamak ve CBBA sonuçlarını ileride izlenebilir hale getirmek.

**Temel kısıtlar:**
- Görselleştirme CBBA geliştirmesini geciktirmemeli. CBBA öncesine yalnızca dar bir çekirdek alınır; geri kalanı CBBA sonrasına ertelenir (A0.7).
- Mevcut PX4 + Gazebo Harmonic + MAVSDK altyapısı korunur. PX4 dosyaları değiştirilmez.
- Görselleştirme kapatıldığında `connect_uav.py`, `takeoff_land.py`, `fly_task.py` ve `multi_takeoff_land.py` aynen çalışmaya devam eder.
- `swarm_core/` hiçbir Gazebo, MAVSDK veya arayüz kütüphanesi import etmez.
- **Görev ataması ve görev olayları genel bir arayüzdür** (A0.0.5). Bugün elle verilen atama, yarın CBBA çıktısı aynı biçimde verilir; CBBA eklendiğinde görselleştirme kodu değişmez.

**Uygulama sırası:** Önce A0.1 (2D canlı harita + panel), sonra A0.2–A0.3 (temel Gazebo sahnesi), sonra A0.5 (performans ölçümü). A0.4 ve iki İHA'lı görev uçuşu CBBA sonrasına bırakılır.

### A0.0.1 Tasarım referansı ve kullanılmayacak öğeler

**Referans:** `Downloads/Gazebo’da Sürü İHA Alan Taraması.png` **[R-G]**, `Downloads/Neon İHA Sürü Tarama Simülasyonu.png` **[R-N]** ve `Downloads/Gazebo + panel (temsili).pdf` **[R-P]**. İlk ikisi yapay zekâ ile üretilmiş tasarım fikirleri (aynı fikrin sahne ve panel ağırlıklı versiyonları); R-P, AC10_0000 geometrisiyle çizilmiş temsili bir görsel. Üçündeki sayılar örnektir, kullanılmaz. Panelin hangi özelliği hangi referanstan aldığı A0.1.1'deki tabloda.

**Görsellerden alınacaklar:**
- Koyu zemin üzerinde açık renkli sınır
- Şeritlerde gri/yeşil renk ayrımı
- İHA başına renk (mavi/turuncu)
- Sağda bilgi paneli ve kuş bakışı harita
- Gösterge (renk açıklamaları), metre ölçeği, kuzey oku

**Görsellerden alınmayacaklar** (gerçek değil ya da projeye uymuyor):

| Görseldeki öğe | Neden kullanılmayacak |
|---|---|
| 161 görev, 103/161, 79/161 | AC10_0000'da **107** görev var. Bütün sayılar veri setinden ve görev durumundan gelecek. |
| Pil %76/%82, Enerji %80 | Enerji modeli yok (A4'ten sonra). Gösterilmeyecek. |
| Alan kapsama %49, 4.900 m² | Kapsama oranının tanımı henüz belirlenmedi (A0.6). Görev tamamlama oranıyla karıştırılmayacak. |
| "Algoritma: CBBA" seçimi | CBBA henüz yok. Panelde atamanın kaynağı yazılacak: elle verilen atama "Manuel atama", CBBA sonucu "CBBA" (A0.0.5). |
| Çok katlı binalar | Engeller 1,0 m yüksekliğinde beton bloklar olacak (A0.2). |
| Ağaçlar, koniler, helipad, neon ışık | "Daha sonra" listesinde; A0 kapsamında değil. |
| Durdur / Sıfırla / Ayarlar düğmeleri | Kontrol paneli değil, izleme paneli yapıyoruz. |

### A0.0.2 Doğrulanan Gazebo Harmonic altyapısı

Kurulu sürümler: gz-sim **8.15.0** (Harmonic), gz-msgs 10, gz-transport 13, gz-gui 8, gz-rendering 8.

| Mekanizma | Durum | Kaynak |
|---|---|---|
| Marker servisleri `/marker`, `/marker_array`, `/marker/list` | ✅ Var | gz-gui8 `src/plugins/marker_manager/MarkerManager.cc`; gz-sim8 `examples/standalone/marker/marker.cc` |
| `MarkerManager` GUI eklentisi | ✅ Kurulu ve kullanıcı GUI yapılandırmasında açık (`~/.gz/sim/8/gui.config`) | Yerel dosya kontrolü |
| Marker türleri: LINE_STRIP, LINE_LIST, ARROW, BOX, TRIANGLE_LIST, TEXT... | ✅ Mesajda tanımlı | `/usr/share/gz/gz-msgs10/protos/gz/msgs/marker.proto` |
| Marker `parent` alanı | ✅ Var (`parent->AddChild(visual)`). ⚠️ Görselin sahnedeki adı bilinmeli. | MarkerManager.cc |
| TEXT marker (İHA etiketi) | ❌ Büyük olasılıkla çizilmiyor: MarkerManager metin alanını okumuyor, ogre2'de `Ogre2Text` sınıfı yok. | MarkerManager.cc; `libgz-rendering-ogre2.so` sembol kontrolü |
| SDF `<polyline>` (yüksekliği verilen çokgen) | ✅ SDF 1.9; gz-sim8 görsellerde çiziyor (`CreateExtrudedPolyline`) | sdformat `sdf/1.9/polyline_shape.sdf`; gz-sim8 `src/rendering/SceneManager.cc` |
| Dünya SDF'inde `<gui>`, `--gui-config` | ✅ `--gui-config` > SDF `<gui>` > `~/.gz/sim/8/gui.config` | https://gazebosim.org/api/sim/8/gui_config.html |
| Başlangıç kamera konumu (`MinimalScene` → `<camera_pose>`) | ✅ | Aynı sayfa |
| `/gui/move_to/pose`, `/gui/follow` | ✅ Bu oturumda canlı olarak denendi ve çalıştı | — |
| SDF `<scene><grid>` | ⚠️ gz-sim8'de işlendiği bulunamadı. Yerine `GridConfig` GUI eklentisi var (kurulu). | gz-gui8 `src/plugins/grid_config/` |
| Gerçek zaman oranı (RTF) | ✅ `/world/<dünya_adı>/stats` → `gz.msgs.WorldStatistics.real_time_factor` | gz-sim8 `SimulationRunner.cc`; https://gazebosim.org/api/sim/8/pause_run_simulation.html |
| Python `gz.transport13`, `gz.msgs10` | ✅ Sistem Python'unda var; ⚠️ `.venv` içinde yok | Yerel kontrol |
| PX4 yer istasyonu telemetrisi | ✅ Her PX4 örneği `18570+i` portundan **14550**'ye gönderiyor | PX4 `px4-rc.mavlink`; `mavlink_main.h` (`DEFAULT_REMOTE_PORT_UDP 14550`) |
| PX4 dünya eklentileri | ℹ️ Dünya dosyasında değil, `server.config` içinde (`GZ_SIM_SERVER_CONFIG_PATH`, `gz_env.sh`) | `PX4-Autopilot/src/modules/simulation/gz_bridge/server.config` |
| PX4'ün çalışan dünyaya bağlanması | ✅ "gazebo already running world" dalı | `px4-rc.gzsim` |

### A0.0.3 Mimari (CBBA öncesi)

```text
 PX4 -i 0 ──┐  (yer istasyonu telemetrisi, 18570+i → 14550)
 PX4 -i 1 ──┴──► swarm_viz/live_map.py (venv)
                  │   MAVSDK ile pasif yer istasyonu; iki İHA'yı 14550'den dinler
                  │   2D harita + bilgi paneli (matplotlib + Tk)
                  ▲
                  │   görev ataması + görev olayları (UDP, 127.0.0.1)
 swarm_sim/fly_task.py ──► PX4 14540   (uçuş kontrolü değişmez)
```

- **Telemetri uçuş betiklerinden bağımsız.** Harita 14550'den PX4'ün kendi akışını dinler. Harita kapalıyken uçuş kodu etkilenmez.
- **Görev durumu telemetride yok.** Uçuş betiği atamayı ve görev olaylarını A0.0.5'teki arayüzle yerel UDP'ye "gönder ve unut" biçiminde yollar. Dinleyen yoksa hiçbir şey olmaz, betik beklemez.
- **Katman ayrımı:** `swarm_core/` (saf algoritma) ← `swarm_sim/` (PX4/MAVSDK uçuş) ← `swarm_viz/` (görselleştirme). `swarm_viz` diğerlerini okuyabilir; tersi olmaz.
- CBBA sonrası (A0.4) Gazebo işaretçileri için ayrı bir süreç eklenecek (`gz.transport13` yalnızca sistem Python'unda olduğu için). CBBA öncesi buna gerek yok.

### A0.0.4 Parametre ayrımı

- **Görselleştirme ayarları** tek dosyada, her biri "görselleştirme ayarı" olarak işaretli: `swarm_viz/viz_config.py`. Bunlar renkler, çizgi kalınlıkları, ızgara aralığı, kamera konumları, UDP portu, güncelleme sıklığı ve:
  - `OBSTACLE_HEIGHT_M = 1.0` (görselleştirme ayarı; 2,5 m uçuş irtifasından düşük)
  - `OBSTACLE_INSET_M = 0.5` (görselleştirme ayarı; A0.2'ye bakın)

  Bunlar deney sonuçlarını etkilemez.
- **Deney parametreleri** (v_max, a_max, λ, L_t, ω...) CLAUDE.md bölüm 13'te kalır. Görselleştirme bunları değiştirmez.
- **Test ayarları** (kaynaksız uçuş ayarları) CLAUDE.md bölüm 14, kural 2'deki gibi işaretli kalır.
- **3 m tarama genişliği** veri setinden gelir (CoverageTasks README: "sweep-width of 3 meters"). A0.4'teki efekt bunu gösterir; görselleştirme ayarı değildir.

### A0.0.5 Görselleştirme arayüzü: görev ataması + görev olayları

**İlke:** Görselleştirme (2D harita ve ileride Gazebo işaretçileri) yalnızca bu arayüzü okur. Atamanın kim tarafından üretildiğini bilmez. Bugün atama elle verilen görev listesinden, ileride CBBA çıktısından gelir. **CBBA eklendiğinde görselleştirme kodu değişmez**; yalnızca atamayı üreten taraf değişir.

Arayüz iki mesaj türünden oluşur. Her ikisi de JSON'dur ve yerel UDP ile (`127.0.0.1`, port `viz_config.py`'de) "gönder ve unut" biçiminde gönderilir. Dinleyen yoksa gönderen beklemez, hata vermez.

**1) Görev ataması** (`type: "assignment"`): uçuş başlamadan bir kez, atama değişirse yeniden gönderilir.

```json
{
  "type": "assignment",
  "time": 1795515220.12,
  "scenario": "scenarios/AC10_0000.json",
  "source": "manual",
  "assignment": { "1": [1, 2, 3, 4], "2": [] }
}
```

- `assignment`: İHA kimliği (= PX4 Sistem ID) → görev kimliklerinin **uçuş sırasıyla** listesi (`{iha_id: [görev_id sırası]}`). Görev kimlikleri `swarm_core/dataset.py`'deki numaralardır (veri setindeki sıra, 1'den başlar).
- `reversed` (**isteğe bağlı**, K9 kararı): İHA kimliği → `assignment` ile aynı uzunlukta bool listesi. `true` olan görev veri setindeki yönün **tersine** uçulur (`u1 → u0`). Alan yoksa bütün görevler veri setindeki yönde uçulur (`false`). Manuel atamada (`fly_task.py`) şimdilik hep `false`; CBBA her görevin yönünü seçtiği için doldurur (CBBA bölümü, C1). Harita planlanan rotayı ve şeridin giriş ucunu bu alana göre çizer.

  ```json
  "reversed": { "1": [false, true, false, false], "2": [] }
  ```
- `source`: atamanın kaynağı. Yalnızca iki değer alır:
  - `"manual"` → ekranda **"Manuel atama"**
  - `"cbba"` → ekranda **"CBBA"**
- Elle verilen atama hiçbir zaman CBBA sonucu gibi gösterilmez. Etiket panelin üstünde ve gösterge kutusunda sürekli görünür.
- Yeni bir `assignment` mesajı öncekinin yerine geçer. Ekran yeni atamaya göre yeniden çizilir; o ana kadar tamamlanan görevler tamamlanmış olarak kalır. Bu, ileride İHA kaybı sonrası yeniden atama için gerekli.

**2) Görev olayları** (`type: "event"`):

```json
{ "type": "event", "time": 1795515230.48, "uav": 1, "event": "task_started",  "task": 3 }
{ "type": "event", "time": 1795515241.90, "uav": 1, "event": "task_finished", "task": 3 }
```

| `event` | Anlamı | Zorunlu mu |
|---|---|---|
| `task_started` | İHA görevin tarama çizgisine başladı (başlangıç noktasında durdu, çizgi boyunca uçmaya başladı) | Evet |
| `task_finished` | İHA çizginin bitiş noktasına vardı ve durdu | Evet |
| `takeoff`, `landed` | Kalkış ve iniş (panelde durum bilgisi; `task` alanı yok) | Hayır |

- Ekranda: `task_started` → şerit "aktif" (İHA renginde, kalın); `task_finished` → şerit yeşil, tamamlanan görev sayısı +1.
- Atamada olmayan bir görev için olay gelirse uyarı yazılır, ama ekranda yine gösterilir (gerçekte ne olduysa o görünür).
- Konum, hız ve irtifa bu arayüzden **gelmez**; doğrudan PX4 telemetrisinden okunur (A0.0.3). Arayüz yalnızca telemetride olmayan bilgiyi taşır: atama ve görev durumu.

**3) A7 için planlanan olaylar** (⏳ **henüz kodda yok**; `mission_events.py` A7 entegrasyonuna kadar değişmez, A7 bölümü):

```json
{ "type": "event", "time": 1795515301.20, "uav": 2, "event": "person_detected",
  "x": 41.5, "y": 63.0, "confidence": 0.91, "model": "resnet50_heridal_v1",
  "image": "heridal/patches/test/pos_000123.png" }
{ "type": "event", "time": 1795515301.25, "uav": 2, "event": "confirm_task_created",
  "task": 1001, "x": 41.5, "y": 63.0, "source_event_uav": 2 }
```

| `event` | Anlamı | Alanlar |
|---|---|---|
| `person_detected` | İHA'nın taradığı hücrede sensör modeli (A7) pozitif karar verdi | `x`, `y` (veri seti metre, hücre merkezi), `confidence` (0–1), `model` (model adı/sürümü), `image` (**isteğe bağlı**, modele verilen parçanın yolu). `task` alanı yok. |
| `confirm_task_created` | Tespit noktası için bir **doğrulama görevi** (nokta görev) oluşturuldu; CBBA'ya dinamik görev olarak eklenecek (A5 mekanizması) | `task` (yeni görev kimliği; veri seti görevleriyle çakışmasın diye 1000'den başlar — **arayüz ayarı**), `x`, `y`, `source_event_uav` |

- Doğrulama görevinin atanması ayrı bir olay değildir: yeni bir `assignment` mesajıyla gelir (yeni atama öncekinin yerine geçer, kural yukarıda). Doğrulama görevinin uçuşu da aynı `task_started`/`task_finished` olaylarını kullanır.
- Panelde: `person_detected` → haritada işaret + "Tespitler" kartında satır; `confirm_task_created` → haritada nokta görev simgesi.

**Kim gönderir:**

| Dönem | `assignment` | Olaylar |
|---|---|---|
| Şimdi (CBBA öncesi) | Uçuş betiği, komut satırındaki görev listesinden: `fly_task.py --tasks 1 2 3 4` → `{"1": [1,2,3,4]}`, `source: "manual"`. Ya da harita bir JSON dosyasından okur: `live_map.py --assignment dosya.json`. | Uçuş betiği (`swarm_sim/mission_events.py` üzerinden) |
| CBBA sonrası | CBBA'yı çalıştıran kod, aynı biçimde, `source: "cbba"` | Aynı uçuş kodu, aynı olaylar |

**Kod tarafı:**
- `swarm_sim/mission_events.py`: gönderen taraf (`send_assignment(...)`, `send_event(...)`). Yalnızca standart kütüphane.
- `swarm_viz/assignment.py`: mesajları ayrıştırır ve doğrular. Bilinmeyen görev kimliği, aynı görevin iki İHA'ya verilmesi ve `manual`/`cbba` dışında bir kaynak hata olur.
- `swarm_viz/mission_state.py`: atama + olaylar → ekrandaki durum (aktif/tamamlanan görevler, ilerleme). Saf Python.
- Atama ve olay biçimi bilinçli olarak `swarm_core` dışında tutuldu. CBBA (`swarm_core`) yalnızca `{iha_id: [görev_id]}` sözlüğünü üretir; onu bu mesaja saran ve gönderen kod `swarm_sim` tarafında olur. Böylece `swarm_core` ağ ve arayüzden bağımsız kalır.
- **Testler:** `tests/test_assignment.py` (geçerli/geçersiz mesajlar, `manual`/`cbba` etiketleri), `tests/test_mission_state.py` (olay sırası → beklenen durum; yeniden atamada tamamlanan görevlerin korunması).

---

### A0.1 — Canlı 2D harita ve bilgi paneli · **CBBA öncesi**

> **25 Kasım 2026: yeniden tasarlandı, onay bekliyor.** Önceki karar (matplotlib + Tk penceresi, A0.9 #1) bu bölümün sonundaki teknoloji değerlendirmesi nedeniyle **değişiklik önerisi** durumunda. Uçuş kodu ve `mission_events.py` arayüzü bu değişiklikten etkilenmez.

**Amaç:** Basit bir test arayüzü değil, mühendislik izleme paneli: tek bakışta senaryo, atama kaynağı, İHA durumları, görev ilerlemesi ve fiziksel kapsama. Panel **yalnızca izler**, İHA'ya komut göndermez.

**Tasarım maketi:** `docs/design/panel_maket.html`
- Gerçek AC10_0000 geometrisi (sınır, 10 engel, 107 şerit; `swarm_core.dataset` ile okunup sayfaya gömüldü).
- Atama, ilerleme, hız/irtifa, süre, zaman çizelgesi ve olay günlüğü **örnek** değerler, sayfada "ÖRNEK" etiketli. Örnek atama: şerit orta noktası y ≥ 50 → İHA-1 (58 görev), değilse İHA-2 (49 görev), şeritler y'ye göre sıralı, veri setindeki yönde; **yalnızca maket için**.
- **Örnek animasyon** ("ÖRNEK ANİMASYON" etiketli): İHA'lar ortak kalkış noktasından (0,0) şeritleri sırayla tarar. Hareket hız rampası modeliyle (v_max 3 m/s, a_max 1 m/s², her ayakta tam duruş; CLAUDE.md §13) hesaplanır; engellerden kaçınma yok (`fly_task.py` gibi). Oynat/duraklat, başa sar, ×5–×40 hız ve zaman çubuğu yalnızca maketi etkiler. Adres sonuna `?t=640` eklenirse animasyon o saniyede durmuş açılır.
- **Hareketin anlaşılırlığı (öncelikli hedef):** İHA simgesi + yön oku (hareket yönü), İHA renginde son 60 s'lik iz (eskiden yeniye solar), aktif şerit İHA renginde kalın ve parlak, sıradaki şerit İHA renginde kesik, biten şerit yeşile döner ve 3 m tarama izi belirir; sayaçlar, oranlar, grafik ve olay günlüğü aynı anda ilerler.
- Dış kütüphane ve ağ bağlantısı yok; dosyayı tarayıcıda açmak yeterli. Windows'ta: `\\wsl$\Ubuntu-24.04\home\sevval\suruiha\docs\design\panel_maket.html` (ya da WSL'de `explorer.exe docs/design/panel_maket.html`).

#### A0.1.1 Özellik tablosu

Referanslar: **R-G** = Gazebo'da Sürü İHA Alan Taraması.png, **R-N** = Neon İHA Sürü Tarama Simülasyonu.png, **R-P** = Gazebo + panel (temsili).pdf (A0.0.1).
Veri kaynağı: **telemetri** = PX4 (UDP 14550), **olay** = A0.0.5 arayüzü (UDP 15600), **veri seti** = `scenarios/*.json`, **henüz yok** = kaynağı olan bir modül henüz yazılmadı.

| # | Özellik | Referans | Veri kaynağı | Karar | Neden / not |
|---|---|---|---|---|---|
| 1 | Başlık + bağlantı rozetleri (telemetri, olay akışı) | R-N ("Simülasyon Çalışıyor"), R-G | telemetri, olay (son mesajın yaşı) | **Şimdi** | R-N'deki tek "çalışıyor" rozeti yerine iki kaynak ayrı gösterilir: hangisinin koptuğu görünür. |
| 2 | Üst sekmeler | R-N | — | **Şimdi** (yalnız "Canlı izleme" etkin) | Görevler, İHA'lar: sonra; Atama/CBBA: A1 sonrası; Tespitler: A7; Deneyler: A3 sonrası. Etkin olmayan sekmeler "sonra" etiketiyle görünür. |
| 3 | Senaryo bilgi kartı (ortam, alan, engel, görev, toplam şerit uzunluğu, 3 m, v_max/a_max) | R-N ("Senaryo") | veri seti; v/a CLAUDE.md §13 | **Şimdi** | Bütün sayılar dosyadan hesaplanır; her değerin kaynağı kartın altında yazar. |
| 4 | Senaryo ve algoritma seçme listeleri | R-N | — | **Çıkarıldı** | İzleme paneli; senaryo uçuş betiğinden gelir. Algoritma seçilmez, kaynağı etiketlenir (#5). |
| 5 | Atama kaynağı etiketi (Manuel atama / CBBA) | R-P ("Atama: Manuel atama") | olay (`assignment.source`) | **Şimdi** | A0.0.5 kuralı: elle atama hiçbir zaman CBBA gibi gösterilmez. |
| 6 | İHA kartı: renk, ad, Sistem ID | R-G, R-N, R-P | telemetri | **Şimdi** | — |
| 7 | İHA durum rozeti (Bağlantı yok / Yerde / Havada / Görevde) | R-N ("Görevde") | telemetri (`armed`, `in_air`, son mesaj yaşı) + olay (`task_started`) | **Şimdi** | Kurallar `mission_state.py`'de, birim testli. |
| 8 | Hız, irtifa | R-G, R-N, R-P | telemetri | **Şimdi** | — |
| 9 | Uçuş modu | — (A0.1 ilk planı) | telemetri | **Şimdi** | OFFBOARD/HOLD/LAND ayrımı hata ayıklamada gerekli. |
| 10 | Aktif görev | R-G, R-N, R-P | olay | **Şimdi** | Biçim `#görev_no`. R-G/R-N'deki "27 / 161" biçimi anlamsız (görev no / toplam). |
| 11 | Tamamlanan / atanan (İHA başına) + çubuk | R-N, R-P | olay + atama | **Şimdi** | — |
| 12 | Pil / enerji | R-G, R-N | **henüz yok** | **Sonra (A4)** | Enerji modeli yok; kartta "— A4" yazar, uydurma yüzde gösterilmez. |
| 13 | İHA fotoğrafı | R-N | — | **Çıkarıldı** | Bilgi taşımıyor, yer kaplıyor. |
| 14 | **Görev tamamlama oranı** | R-G, R-N, R-P | olay | **Şimdi** | tamamlanan görev ÷ toplam görev. |
| 15 | **Fiziksel kapsama oranı** (ayrı kart) | R-N ("Alan Kapsama"); formül bizim | olay + veri seti (şerit uzunlukları) | **Şimdi** | Tanım ve sınırları A0.6'da. Formül kartta açıkça yazılı, iki oran yan yana ama ayrı kartlarda; karıştırılmaz. |
| 16 | Kapsama zaman çizelgesi | R-N | olay zaman damgaları | **Şimdi** | İki seri (görev tamamlama, fiziksel kapsama) + senaryonun kapsama üst sınırı çizgisi (AC10_0000: %96,2). |
| 17 | Anlık metrik kutuları (ort. hız, toplam süre, kapsama, enerji) | R-N | telemetri, olay; enerji henüz yok | **Kısmen** | Geçen süre üst çubukta. Ortalama hız gibi metrikler A5 metrik tanımlarından sonra (C7, Aşama 5); enerji A4. |
| 18 | Ana 2D harita: sınır, engeller, şeritler, durum renkleri | R-G, R-N, R-P (3D sahne) | veri seti + olay | **Şimdi** | Panel 2D üstten görünüm; 3D sahne Gazebo'nun işi (A0.2–A0.4). |
| 19 | 3 m tarama izi (tamamlanan şeridin genişliği) | R-G ("Tarama alanı 3 m"), R-P ("Taranan şerit 3 m") | veri seti (3 m) + olay | **Şimdi** (katman) | Fiziksel kapsamanın haritadaki karşılığı. |
| 20 | Uçulan iz | R-G, R-N, R-P | telemetri | **Şimdi** (katman) | İHA renginde, son N saniye (maket: 60 s), eskiden yeniye solar; N görselleştirme ayarı. Uzun iz biten şeritlerin yeşilini örttüğü için kısa tutulur. |
| 21 | Planlanan rota (kesik çizgi) | R-N, R-P | atama (+ `reversed`) | **Şimdi** (katman) | — |
| 22 | Yön oku | R-G | telemetri (hız vektörü) | **Şimdi** | İHA simgesine bağlı; dururken son hareket yönünü gösterir. |
| 22b | Aktif şerit vurgusu / sıradaki şerit / biten şeridin renk değiştirmesi | R-G, R-N, R-P | olay | **Şimdi** | Aktif: İHA renginde kalın + parlama; sıradaki (şerit başına giderken): İHA renginde kesik; biten: yeşil + 3 m izi. |
| 23 | Ölçek çubuğu, kuzey oku, metre eksenleri, kalkış noktası | R-G, R-N, R-P | veri seti | **Şimdi** | — |
| 24 | Katman aç/kapa düğmeleri | — (bizim) | — | **Şimdi** | Yalnızca görünümü değiştirir; İHA'ya hiçbir şey gönderilmez. |
| 25 | Mini harita | R-G, R-N, R-P | atama | **Şimdi**, **atama görünümü** olarak | Ana harita zaten bütün alanı gösterdiği için mini harita aynısını tekrar etmez: şeritleri **atandığı İHA'nın rengiyle** (sahiplik) gösterir. CBBA/yeniden atama sonrası dağılım tek bakışta görülür. |
| 26 | Lejant | R-G, R-N, R-P | — | **Şimdi** | — |
| 27 | Olay günlüğü | — (bizim) | olay | **Şimdi** | Son olaylar zaman damgasıyla; deney sırasında neyin ne zaman olduğu görülür. |
| 28 | Tespitler kartı | — (A7) | **henüz yok** (`person_detected`) | **Boş kart, A7'de dolar** | — |
| 29 | Kaynak notu | R-P | — | **Şimdi** | Geometri ve parametrelerin kaynağı panelde yazar. |
| 30 | "Temsili / örnek" uyarısı | R-P | — | **Yalnızca makette** | Canlı panelde yerine bağlantı rozetleri (#1) var. |
| 31 | Durdur / Sıfırla / Ayarlar düğmeleri | R-N | — | **Çıkarıldı** | **Güvenlik:** panel İHA'ya komut göndermez; uçuşu yalnızca uçuş betiği yönetir. |
| 32 | Simülasyon hızı seçici (x1.0) | R-G | — | **Çıkarıldı** | Gazebo'nun işi. Ölçülen RTF A0.5'ten sonra salt okunur rozet olarak eklenebilir. |
| 33 | 3D perspektif sahne, binalar, ağaçlar, helipad, neon ışık | R-G, R-N | — | **Panelde yok** | 3D görünüm Gazebo'da (A0.2–A0.4); dekor "Daha sonra" listesinde. |

#### A0.1.2 Teknoloji değerlendirmesi

**Tk + matplotlib bu görünümü verebilir mi?** Haritayı (çizgiler, çokgenler, iz) verebilir. Paneli **maketteki kalitede vermesi zor**:
- Kartlar, yuvarlatılmış köşeler, durum rozetleri, sekmeler, tipografi ve esnek yerleşim Tk'de elle çizim ya da ek kütüphane (ör. CustomTkinter) gerektirir; sonuç yine "masaüstü test aracı" gibi görünür.
- matplotlib'in WSLg'de canlı güncellemesi A0.1'in ilk planında zaten risk olarak yazılmıştı (hedef 5 Hz).
- Qt (PySide6) görünümü verebilir ama ağır bir bağımlılık ve yeni bir çerçeve öğrenmek demek.

**Öneri: tarayıcıda açılan yerel web paneli.**

```text
PX4 -i 0..n ── MAVLink UDP 14550 ──┐
fly_task.py ── mission_events UDP 15600 ──┤
                                          ▼
              swarm_viz/server.py  (Python, asyncio + aiohttp)
              - 14550: MAVSDK pasif bağlantı (konum, hız, irtifa, mod, armed/in_air)
              - 15600: olay alıcısı → assignment.py + mission_state.py (saf Python, test edilir)
              - Birleşik durumu 5 Hz'de WebSocket ile yayınlar
              - Statik dosyaları sunar: http://localhost:8765
                                          ▼
              Tarayıcı (Windows'ta Chrome/Edge): swarm_viz/web/ (HTML + CSS + JS, SVG harita)
```

| | Tk + matplotlib | **Yerel web paneli (öneri)** |
|---|---|---|
| Görünüm | Harita iyi, panel sınırlı | Maketteki görünüm doğrudan (maket zaten HTML) |
| Ek kütüphane | `python3-tk` (apt) | `aiohttp` (pip, tek paket; HTTP + WebSocket). Ön yüzde kütüphane yok: düz JS + SVG, CDN yok, çevrimdışı çalışır. |
| Canlı güncelleme | WSLg + matplotlib yeniden çizimi (risk) | Tarayıcı SVG'yi kendisi çizer; 5 Hz rahat |
| Test | `Agg` ile çizim testi | Sunucu ve durum mantığı `pytest`; sayfa için başsız Chrome ekran görüntüsü (bu maket de böyle kontrol edildi) |
| Yeni öğrenilecek | Az | WebSocket ve biraz JS (bilgisayar mühendisliği müfredatında tanıdık) |
| Sunum / rapor | Pencere ekran görüntüsü | Aynı sayfa sunumda açılabilir; ekran görüntüsü kolay |
| Risk | WSLg hızı | WSL2 → Windows `localhost` yönlendirmesi (WSL2'de varsayılan açık; çalışmazsa WSL IP'si kullanılır). 14550 tek süreç kuralı aynı. |

- **Uçuş kodu ve `mission_events.py` değişmez:** sunucu, A0.0.5 arayüzünün dinleyen tarafıdır.
- **Katman ayrımı korunur:** `swarm_viz/` `swarm_core` ve `swarm_sim`'i okuyabilir; tersi olmaz. `aiohttp` yalnızca `swarm_viz`'de.
- "Daha sonra" listesindeki React + FastAPI önerisinin hafif hâli: derleme adımı ve Node.js yok.

**Dosyalar (öneri onaylanırsa):**
- **Yeni:** `swarm_viz/__init__.py`, `viz_config.py`, `geo.py`, `assignment.py`, `mission_state.py` (yukarıdaki planla aynı), `swarm_viz/server.py` (UDP + MAVSDK + WebSocket + statik dosya), `swarm_viz/web/index.html`, `panel.css`, `panel.js` (maketten türetilir).
- **Değişmeyecek:** `swarm_sim/fly_task.py`, `swarm_sim/mission_events.py`.
- **Testler:** `tests/test_geo.py`, `test_assignment.py`, `test_mission_state.py` (durum rozeti kuralları ve iki oran dahil), `tests/test_viz_server.py` (sahte UDP olayı → WebSocket'ten beklenen durum; `aiohttp` test istemcisi).

**CBBA öncesi demo** (değişmedi): `fly_task.py` AC10_0000 görev 1–4 (`manual`); iki İHA'nın aynı anda görünmesi için `multi_takeoff_land.py`.

**Ortak koordinat sistemi** (değişmedi): Harita konumları GPS'ten (enlem/boylam) dünya başlangıcına göre metreye çevirir; dünya başlangıcı PX4 dünyasındaki `spherical_coordinates` (47.397971057728974, 8.546163739800146). Veri seti (0,0) = dünya (0,0); x doğu, y kuzey.

**Zorluk / süre:** Orta. **≈ 4 iş günü** (önceki Tk planı ≈ 3 gündü; fark ≈ +1 gün).
- Olay modülü + `fly_task` değişikliği: 0,5 — ✅ tamamlandı (`bf47850`)
- Atama + görev durumu + coğrafi yardımcılar ve testleri: 1
- Sunucu (UDP + MAVSDK + WebSocket) ve testi: 1
- Sayfa (maketten canlı veriye): 1,5

**Riskler:**
- 14550'yi aynı anda tek süreç dinleyebilir; QGroundControl açıksa çakışır.
- MAVSDK'nin tek bağlantıda iki sistemi ayırması bu projede henüz denenmedi. İlk iş kısa bir deneme.
- GPS tabanlı konum gürültülü olabilir. Görünür bir sapma olursa yerel konum + bilinen kalkış noktası kullanılır.
- WSL2 → Windows tarayıcı erişimi (`localhost:8765`) bu makinede henüz denenmedi.

---

### A0.2 — Temel Gazebo dünyası · **CBBA öncesi**

> ✅ **Uygulandı ve denendi (26 Kasım 2026):** PX4 çalışan dünyaya bağlandı, x500_0 (0,0)'da doğdu, `PX4_GZ_NO_FOLLOW=1` kamerayı serbest bıraktı, içbükey engeller düzgün, RTF ≈ %93–100. Hizalama logdan ölçüldü (`docs/anlatim_notlari.md` 1.5). Plandan farklar: `GZ_IP` ön eki gereksiz (PX4 de ayarlamıyor); GUI ayarı da üretiliyor (`worlds/<ad>.gui.config`, commit edilmiyor); ızgara (`GridConfig`) eklenmedi.

**Mekanizma:** GeoJSON → SDF 1.9 dünya üreticisi. Fizik, `spherical_coordinates`, `magnetic_field` ve `atmosphere` değerleri PX4'ün `default.sdf` dosyasından **okunarak** kopyalanır (PX4 dosyasına yazılmaz).

**Sahne içeriği:**
- **Zemin:** koyu gri düzlem. Zemin çarpışması PX4 dünyasındaki gibi kalır.
- **Izgara:** `GridConfig` GUI eklentisi (fiziği etkilemez). Hücre 10 m, görselleştirme ayarı. Yedek plan: SDF'te ince kutularla ızgara çizgileri.
- **Alan sınırı:** açık renkli ince kutular (yükseklik ~2 cm), collision yok.
- **Tarama şeritleri:** her görev için ince gri kutu (107 adet), collision yok.
- **Engeller:** `<polyline>` görseli, yükseklik `OBSTACLE_HEIGHT_M = 1.0`, beton grisi, **`<collision>` yok**.
  - **0,5 m içeri küçültülmüş** çizilir (`shapely` ile `polygon.buffer(-OBSTACLE_INSET_M)`). Böylece engel kenarları boyunca uzanan şeritler blokların altında kalmaz.
  - **Neden:** Şeritlerin bir kısmı engel kenarlarının tam üzerinden geçiyor. Engel içine düşer gibi görünen bütün şerit noktalarının kenara uzaklığı 0,000 m (kendi kontrolüm: 20.779 örnek nokta). Engeller 0,5 m içeri küçültülünce hiçbir şerit engel içine girmez (kullanıcının shapely kontrolü). Bu bir veri seti hatası değil; geometri değiştirilmez, yalnızca çizim 0,5 m içeriden yapılır.
  - **Yeni bağımlılık:** `shapely` (venv'e `pip install shapely`; A5'teki kapsama hesabında da kullanılacak).

**Dünyanın yüklenmesi** (PX4 dosyaları değişmeden): `px4-rc.gzsim`, `PX4_GZ_WORLDS` değişkenini her seferinde PX4 klasörüne sabitliyor. Bu yüzden Gazebo önce bizim dünyamızla başlatılır, PX4 de çalışan dünyayı bulup İHA'yı içine yerleştirir.

```bash
# Terminal 0: Gazebo, PX4 eklenti ayarlarıyla
source ~/PX4-Autopilot/build/px4_sitl_default/gz_env.sh   # yalnızca okunur
gz sim -r ~/suruiha/worlds/ac10_0000.sdf --gui-config ~/suruiha/worlds/ac10_0000.gui.config
# Terminal 1 ve 2: mevcut PX4 komutları + PX4_GZ_NO_FOLLOW=1
```

Mevcut yöntem (`make px4_sitl gz_x500` ve `default` dünya) hiç değişmeden çalışmaya devam eder.

**Dosyalar:**
- **Yeni (commit edilecek):** `swarm_viz/make_world.py` (üretici), `worlds/gui_ac10.config` (varsayılan GUI eklentileri + `GridConfig` + sabit kamera).
- **Üretilen (commit edilmeyecek):** `worlds/*.sdf` → `.gitignore`'a `worlds/*.sdf` eklenecek.
- **Test:** `tests/test_make_world.py`. Geçici klasöre dünya üretir, XML'i ayrıştırır ve kontrol eder:
  - 10 engel ve 107 şerit
  - Engel yüksekliği 1,0 m (< 2,5 m)
  - Engellerde `<collision>` yok
  - Engel köşeleri, veri setindeki poligonun 0,5 m içeri küçültülmüş hali
  - Hiçbir şerit küçültülmüş engel içine girmiyor

**Zorluk / süre:** Orta. **≈ 2–2,5 gün.**

**Riskler:**
- `<polyline>` içbükey engellerde düzgün çizilmeyebilir. Prototipte 8 köşeli engellerle (1 ve 4) denenecek. Yedek plan: üçgenlere bölme.
- `buffer(-0.5)` çok ince bir engeli yok edebilir ya da ikiye bölebilir (sonuç `MultiPolygon`). Bu durumda bütün parçalar çizilir; boş kalan engel uyarıyla atlanır.
- PX4 ilk örneğinin bu yöntemle dünyayı bulması bu projede henüz denenmedi.

---

### A0.3 — Sabit kamera · **CBBA öncesi**

- **Mekanizma:** `worlds/gui_ac10.config` → `MinimalScene` → `<camera_pose>`: alanın tamamını gösteren sabit çapraz-üst görünüm. PX4 komutlarına `PX4_GZ_NO_FOLLOW=1` eklenir.
- Kuş bakışı kamera ve ışık/gölge ayarları CBBA sonrasına ertelendi. Dünya PX4'teki ışığı aynen kullanır.
- **Zorluk / süre:** Kolay. **≈ 0,5 gün.**
- **Risk:** `PX4_GZ_NO_FOLLOW` henüz denenmedi (CLAUDE.md, Aşama 2 notu).

---

### A0.4 — Dinamik uçuş görselleştirmesi · **CBBA sonrası**

**Mekanizma:** `swarm_viz/gz_markers.py` (sistem `python3`, `gz.transport13`) → `/marker_array`. Konumu `live_map.py`'nin yerel UDP durum yayınından, atamayı ve görev olaylarını A0.0.5 arayüzünden alır. 2D harita ile aynı arayüz kullanıldığı için CBBA eklendiğinde bu kod da değişmez.

| Özellik | İşaretçi | Not / risk |
|---|---|---|
| Gerçek uçuş izi (İHA-1 mavi, İHA-2 turuncu) | `LINE_STRIP` | İz parçalara bölünür (ör. 200 noktada bir yeni kimlik). |
| Planlanan rota | `LINE_LIST` (kesik çizgi taklidi) | Kesik çizgi türü yok. |
| Yön okları | `ARROW` | ogre2'de çizildiği doğrulanacak. |
| Tamamlanan şerit → yeşil | `LINE_LIST`, gri SDF çizginin biraz üstünde | SDF görselinin rengi çalışırken değiştirilemiyor. |
| 3 m tarama efekti (yarı saydam) | `BOX`/`TRIANGLE_LIST`, `parent` = İHA görseli | Saydamlık ve görsel adı doğrulanmadı; yedek planlar hazır. |
| İHA etiketi | `TEXT` | ❌ Büyük olasılıkla çizilmez. Yedek plan: renkli küre, isimler 2D panelde. |
| **İHA işareti (görünürlük, 26 Kasım 2026 kararı)** | `SPHERE` (Ø 1,8 m, İHA renginde, yarı saydam değil) İHA'nın 1,5 m üstünde + yere düşen dikey ince çizgi (`LINE_LIST`) | Sabit kamerada 0,5 m'lik İHA birkaç piksel kalıyor (kullanıcı denemesi). Boyutlar görselleştirme ayarı. Konum telemetriden; `parent` ile İHA görseline bağlanabiliyorsa onu kullan (çizim hızında hareket eder), bağlanamıyorsa konumu her telemetri güncellemesinde yenile. |
| Işık/gölge ayarları, kuş bakışı kamera | SDF `<scene>`, `/gui/move_to/pose` | Görsel iyileştirme. |

**Zorluk / süre:** Zor. **≈ 3–5 gün** (+ ışık/kamera 0,5).

**Durum (2 Aralık 2026):** Geçilen iz ✅. Küre + çubuk LEGACY; yerine görseli 4 kat büyütülmüş İHA (`uav_model.py`, Deneme A) ✅. 3 m daire + yön oku yazıldı, varsayılan kapalı ✅. Sıradaki parça A0.4.1.

#### A0.4.1 — Planlanan rota, aktif şerit, biten şerit · **Plan onaylandı (2 Aralık 2026), tek düzeltmeyle: rota iz yüksekliğinde**

**Amaç:** Atamanın sonucunu sahnede görünür yapmak: İHA'nın hangi görevleri hangi sırayla uçacağını, şu anda hangi şeridi taradığını ve hangilerini bitirdiğini göstermek. Görselleştirme bu bilgiyi yalnızca A0.0.5 arayüzünden okur. Bu yüzden CBBA eklendiğinde de aynı kod çalışır (atamanın kaynağı `"cbba"` olur).

**Veri (hiçbiri uydurulmaz):**
- Görev sırası ve yön: `assignment` mesajı (`swarm_sim/mission_events.py`). Mesajda `scenario`, `assignment` ve isteğe bağlı `reversed` alanları var.
- Şerit uçları ve engeller: mesajdaki senaryo dosyası (`swarm_core/dataset.py`).
- Geçiş yolu: `fly_task.transit_waypoints` fonksiyonu **aynen çağrılır**. Böylece çizilen rota, İHA'nın gerçekten uçtuğu köşelerle aynı olur (K13, `swarm_core/environment.py`).
- Başlangıç noktası: veri setinin sol alt köşesi. `fly_task.py` ile aynı (`here = (min_x, min_y)`).
- Aktif ve biten şerit: `task_started` ve `task_finished` olayları.
- Dünya koordinatı = veri seti koordinatı (`make_world.py` şeritleri veri seti x, y ile çiziyor), yani dönüşüm gerekmez.

**Çizim (hepsi `swarm_viz/live_markers.py`, İHA renginde):**

| Öğe | Biçim | Yükseklik | Ne zaman |
|---|---|---|---|
| Planlanan rota | Kesik şerit: kısa dikdörtgenler, tek `TRIANGLE_LIST` (her İHA için bir işaretçi) | İz yüksekliği: z = 2,5 m + 0,1 m | `assignment` gelince bir kez çizilir |
| Aktif şerit | Şeridin üstünde geniş, İHA renginde dolu şerit | z = 0,03 m | `task_started` → çizilir |
| Biten şerit | Aynı yerde yeşil şerit (aktif şeridin yerine geçer) | z = 0,03 m | `task_finished` → yeşile döner |

- **Kesik çizgi neden dikdörtgenlerle:** Gazebo'da kesik çizgi türü yok ve çizgiler 1 piksel çiziliyor (3.2). İz ile aynı yöntem kullanılır (`trail.ribbon`).
- **Rota neden iz yüksekliğinde (kullanıcı kararı, 2 Aralık 2026):** Sabit kamera 45° eğik bakıyor. Rota zeminde, iz 2,5 m'de olsaydı ikisi ekranda kaymış görünür ve "İHA rotadan sapıyor" sanılırdı. Rota bu yüzden PX4'ün varsayılan kalkış irtifasında (2,5 m, `get_takeoff_altitude()` ile okundu, CLAUDE.md Aşama 1; `fly_task` bu irtifada uçuyor) çizilir. İzin 0,1 m üstünde çizilir; böylece iz ile üst üste gelince titreşme (z-fighting) olmaz. Rota İHA'nın kendi renginde; izden ayrımı kesik desen sağlar (3 Aralık 2026: açık ton iki İHA'da beyaz görünüyordu). Aktif/biten şerit vurgusu zeminde, gri şeridin üstünde kalır. Yükseklik `ROUTE_Z_M` ayarıyla değiştirilebilir.
- **Gri şerit neden boyanmıyor:** Gri şeritler dünya dosyasında (SDF). Çalışırken renkleri değiştirilemiyor (A0.4 tablosu). Bu yüzden üstüne işaretçi çizilir.
- **Sıfır uzunlukta şerit** (veri setinde var): `make_world.py` gibi küçük kare olarak çizilir.
- **Kesik çizgi bittiğinde silinmez:** Plan baştan sona görünür kalır, iz onun üstünden geçer. Böylece "plan ile gerçekleşen" yan yana görünür.

**Yeni görselleştirme ayarları** (`viz_config.py`; kaynağı yok, deney parametresi değil):
`ROUTE_DASH_M = 1.0`, `ROUTE_GAP_M = 0.6`, `ROUTE_WIDTH_M = 0.2`, `ROUTE_Z_M = 2.5`, `ROUTE_ABOVE_TRAIL_M = 0.1`, `ROUTE_LIGHTEN` (İHA rengini beyaza doğru açar; önce 0,5 idi, 3 Aralık 2026'da 0 yapıldı: iki rota da beyaz görünüyordu), `LANE_ACTIVE_WIDTH_M = 0.5`, `LANE_DONE_WIDTH_M = 0.35`, `LANE_Z_M = 0.03`, `LANE_DONE_COLOR = (0.20, 0.80, 0.25)`, `ROUTE_ENABLED = True` (`--no-route` ile kapanır).

**Dosyalar:**
- **Yeni:** `swarm_viz/route.py` (saf geometri, Gazebo'ya bağımlı değil):
  - `planned_legs(env, start, tasks, reversed)` → her görev için (geçiş köşeleri, şerit başı, şerit sonu)
  - `dashes(points, dash, gap)` → kesik parçalar
- **Değişen:** `swarm_viz/live_markers.py`. `127.0.0.1:15600` için UDP dinleyici eklenir (asyncio, standart kütüphane), yanında rota ve şerit durumu tutulur. `viz_config.py`'ye ayarlar eklenir.
- **Değişmeyen:** `fly_task.py`, `mission_events.py`, `make_world.py`, PX4 dosyaları.
- **Test:** `tests/test_route.py`:
  - Rota köşeleri `transit_waypoints` ile birebir aynı.
  - `reversed` şeridin uçlarını değiştiriyor.
  - Kesik parçaların hepsi yolun üstünde; toplam uzunluk ≈ yol × dash / (dash + gap).
  - Olay sırası doğru işleniyor: assignment → started → finished. Bilinmeyen görevde program çökmüyor.
  - `build_assignment` ile üretilen gerçek mesaj ayrıştırılıyor.

**Bilinen sınırlar ve riskler:**
- **Başlatma sırası:** `fly_task` atamayı yalnızca başta bir kez gönderiyor. `live_markers` ondan önce açık olmalı (CLAUDE.md §15'teki sıra zaten böyle). Sonra açılırsa rota çizilmez; şerit olayları gelince uyarı yazılır.
- **Port 15600 tek dinleyici:** İleride 2D harita (A0.1, henüz yok) aynı portu dinlemek isterse ikisi birden alamaz. O zaman ikinci bir port ya da yönlendirici gerekir. Şimdilik çakışma yok.
- **Renk çakışması:** Yeşil (biten şerit) İHA-3'ün rengine yakın. 1–2 İHA'da sorun yok; 3+ İHA'ya geçince İHA-3 rengi değiştirilecek.
- **2 İHA:** Başlangıç noktası `fly_task` gibi alan köşesi. İkinci İHA (0,3)'ten kalkarsa rotanın ilk ayağı 3 m kaymış görünür. Çok İHA'lı uçuş kodu yazılınca başlangıç, atama mesajına eklenir.

**Deneme yöntemi:**
1. `python -m pytest tests/ -v`
2. **Uçuşsuz deneme:** Gazebo + `live_markers` açık, PX4 kapalı. Küçük bir komut `MissionEventSender` ile sahte atama ve olay gönderir (görev 1–4). Beklenen: kesik rota hemen görünür; `task_started 1` → şerit 1 mavi; `task_finished 1` → şerit 1 yeşil.
3. **Uçuşlu deneme:** CLAUDE.md §15'teki tam sıra, `fly_task ... --tasks 1 2 3 4`. Beklenen: iz kesik rotanın üstünden geçer (yükseklik farkı dışında); her şerit taranırken renkli, bitince yeşil olur. Video çekilir.

**Süre:** ≈ 1 gün.

---

#### A0.4.2 — İki İHA, elle atama, eşzamanlı görev uçuşu · **Tamamlandı (3 Aralık 2026): uçuşsuz ve gerçek uçuş denemesi başarılı**

**Amaç:** İki İHA'nın kendilerine elle verilen görevleri aynı anda uçması ve Gazebo'da her birinin kendi renginde izlenmesi. Atama tek bir mesajla, `source: "manual"` olarak gönderilir. CBBA geldiğinde aynı mesaj `source: "cbba"` ile gelecek, yani uçuş ve çizim kodu aynı kalacak. Bu adım CBBA değildir: görevleri algoritma değil, biz seçiyoruz.

**Atama:**

| İHA | Sistem ID | Gazebo modeli / başlangıç | Görevler (sırayla) | Rota uzunluğu (plan) |
|---|---|---|---|---|
| İHA-1 | 1 | `x500_vis_0`, (0, 0) | 1, 2, 3, 4 (Deneme A ile aynı) | 215,8 m |
| İHA-2 | 2 | `x500_vis_1`, (0, 3) | 25, 44, 43, 41 | 310,9 m |

**İHA-2'nin görevleri neden kuzeybatıdan seçildi, neden güneyden değil (2 Aralık 2026 hesabı):**
- Görev 1–4, alanın ortasının doğusunda (y ≈ 46–53, x ≈ 52–90). İHA-1 kalkış köşesinden oraya yaklaşık 41°'lik bir çaprazla gidiyor.
- **Güney seçeneği** (görev 83, 82, 81, 80; y = 1,5–10,5, her biri 100 m) bu çaprazı kesiyor. Basit hız rampası modeliyle (v_max = 3 m/s, a_max = 1 m/s², her köşede durarak) iki İHA aynı anda yola çıkınca 2,8. saniyede aralarındaki mesafe **1,04 m**'ye düşüyor. İki İHA aynı irtifada (2,5 m) uçuyor ve Gazebo'da çarpışma kutuları var. Kodda çarpışmadan kaçınma yok. Bu yüzden güney seçeneği güvenli değil.
- **Kuzeybatı seçeneği** (25, 44, 43, 41): İHA-2 (0, 3)'ten dümdüz kuzeye gidiyor. İHA-1'in çaprazından ayrılıyor, ona yaklaşmıyor.
  - İki rota kesişmiyor. Başlangıç noktaları dışında aralarındaki en kısa mesafe **29,7 m**.
  - Aynı modelle zamana göre en küçük mesafe 3,0 m; bu, iki İHA'nın yerde birbirinden ayrı durduğu andaki başlangıç mesafesi. 5. saniyeden sonra mesafe hiç **10,3 m**'nin altına düşmüyor.
  - Görevler birbirine komşu şeritler (y = 82,5 / 85,5 / 88,5 / 91,5). Yön sırası İHA-1'deki gibi zikzak: 25 doğuya, 44 batıya, 43 doğuya, 41 batıya. Görev 25'ten 44'e geçerken İHA, engel 4'ün köşesinden dolaşıyor. Böylece K13'teki engelden kaçınma iki İHA'da da görünüyor.
  - İki İHA'nın tahmini süreleri birbirine yakın (köşe duruşları hariç ~102 s ve ~129 s), yani bir İHA diğerini uzun süre beklemiyor.
- Bu seçim bir test ayarıdır: amaç iki İHA'nın güvenle aynı anda uçtuğunu göstermek. Deney parametresi değil (kural 2). Bu hesap, kesişmeme ve en az mesafe koşuluyla birlikte bir teste yazılır.

**Renkler** (A0.4.1'deki kod zaten İHA'ya göre çiziyor; değişiklik yok):
- Kesik rota İHA'nın kendi renginde: İHA-1 mavi, İHA-2 turuncu. (Önce açık tondaydı; ikisi de beyaz göründüğü için 3 Aralık 2026'da `ROUTE_LIGHTEN = 0` yapıldı.)
- İz ve aktif şerit İHA renginde.
- Biten şerit iki İHA için de yeşil.

**Arayüz değişikliği (A0.0.5, geriye uyumlu):** Atama mesajına isteğe bağlı bir `start` alanı eklenir: `{"1": [0, 0], "2": [0, 3]}`. Bu, her İHA'nın başlangıç noktası (veri seti metresi). Alan yoksa eskisi gibi alanın sol alt köşesi kullanılır, yani `fly_task.py` aynen çalışır. Neden gerekli: İHA-2 (0, 3)'ten kalkıyor. `start` olmadan rotası (0, 0)'dan çizilirdi ve ilk ayak 3 m kaymış görünürdü. CBBA'da da her İHA'nın başlangıcı farklı olacağı için bu alan zaten gerekecek.

**Başlangıç noktaları:** `uav_model.py --count 2` modelleri (0, 0) ve (0, 3)'e koyar. 3 m, `multi_takeoff_land.py`'deki test ayarı (Gazebo'da iki model aynı noktada duramaz; Grøntved vd. ortak başlangıç kullanır). Uçuş programı kalkıştan önce her İHA'nın GPS'ten ölçülen konumunu beklenen noktayla karşılaştırır. Fark 1 m'den büyükse uyarı yazar, uçuşu durdurmaz. 1 m bir test ayarı.

**Dosyalar:**
- **Yeni `swarm_sim/fly_multi.py`:** İki İHA'lı görev uçuşu.
  - Bağlantı, aşamalar ve hata yönetimi `multi_takeoff_land.py`'den alınır (`UavLink`, `connect`, `run_phase`). Bir İHA'da hata olursa iki İHA için de güvenli durdurma çalışır.
  - Aşamalar: bağlantı → sağlık → arm → kalkış (ikisi birlikte) → **görevler (iki İHA aynı anda, birbirini beklemeden)** → iniş (ikisi birlikte; önce biten havada bekler).
  - Kullanım: `python -m swarm_sim.fly_multi ~/suruiha/scenarios/AC10_0000.json --uav1 1 2 3 4 --uav2 25 44 43 41`
- **`swarm_sim/fly_task.py` (davranışı değişmeden):** Görev döngüsü bir fonksiyona çıkarılır: `fly_mission(...)`. `fly_task` ve `fly_multi` aynı fonksiyonu kullanır; aynı uçuş kodunun iki kopyası olmaz. `fly_to`'ya çıktı önekini (`[IHA1]`) veren isteğe bağlı bir parametre eklenir. Tek İHA uçuşu (Deneme A) değişiklikten sonra bir kez yeniden denenir.
- **`swarm_sim/mission_events.py`:** `build_assignment(..., start=None)`.
- **`swarm_viz/route.py`:** Mesajda `start` varsa onu kullanır. `live_markers.py` değişmez.
- **`swarm_viz/fake_mission.py`:** `--two` seçeneği eklenir: yukarıdaki atama ve başlangıçlar tek mesajda gönderilir, iki İHA'nın olayları farklı hızlarda iç içe gelir (İHA-2'nin şeritleri daha uzun).
- **Testler:**
  - `start` alanı: mesaj oluşturma ve rota başlangıcı.
  - İki İHA'nın rotası iki ayrı işaretçi ve iki ayrı renk.
  - Seçilen atamada rotalar kesişmiyor; başlangıçtan 5 m ötede en az 10 m aralık var.
  - `fly_mission` çıkarıldıktan sonra `fly_task`'ın gönderdiği olay sırası aynı.

**SINIRLILIK — çarpışmadan kaçınma yok (kullanıcı onayı, 3 Aralık 2026):** İki İHA aynı irtifada (2,5 m) uçar ve kodda İHA'lar arası çarpışmadan kaçınma yoktur. Güvenlik yalnızca görev seçimine dayanır: seçilen atamada rotalar kesişmemeli ve yukarıdaki mesafe koşulları sağlanmalı (`tests/test_fly_multi.py`). Başka bir elle atama ya da ileride CBBA ataması bu koşulu kendiliğinden sağlamaz. Grøntved vd. (2023) de İHA'lar arası çarpışmayı modellemiyor. Bu, tezde sınırlılık olarak yazılacak.

**Bilinen sınırlar ve riskler:**
- Büyük modelle iki İHA (`x500_vis_1` + `px4 -i 1`) 3 Aralık 2026'da çalıştı.
- Çarpışmadan kaçınma yok. Güvenlik yalnızca görev seçimine ve yukarıdaki hesaba dayanıyor. Gerçek uçuş köşelerde durduğu için modelden yavaş; yine de rotalar kesişmediği için zaman farkı mesafeyi azaltmaz.
- İki PX4 ve iki büyük model RTF'yi düşürebilir. Uçuş sırasında Gazebo'daki RTF değeri not edilir.

**Deneme yöntemi:** Önce `pytest`. Sonra uçuşsuz deneme (`fake_mission --two`). Sonra gerçek uçuş (CLAUDE.md §15'e iki İHA'lı sıra eklenecek).

**Süre:** ≈ 1–1,5 gün.

---

### A0.5 — Performans ölçümü (RTF) · **CBBA öncesi**

- **Ölçüm:** `/world/<dünya>/stats` → `real_time_factor`, her senaryo için 60 s ortalama ve en düşük değer. Senaryo: iki İHA havada bekliyor (`multi_takeoff_land.py`).
- **CBBA öncesi karşılaştırma:**
  1. PX4 `default` dünyası (referans)
  2. `ac10_0000` dünyası
  3. `ac10_0000` + 2D harita açık
- A0.4 eklendiğinde her özellik (iz, ok, efekt, gölge) ayrı ayrı ölçülür. RTF'yi belirgin düşüren özellik `viz_config.py`'de varsayılan olarak kapalı yapılır.
- **Dosya:** `swarm_viz/measure_rtf.py` (sistem python3 ya da `gz topic -e` çıktısını ayrıştırma). Sonuçlar `docs/` altına tablo olarak yazılır.
- **Süre:** ≈ 0,5 gün.

### A0.6 — Metriklerin karıştırılmaması

- **Görev tamamlama oranı** = tamamlanan görev / toplam görev. Görev olaylarından gelir.
- **Fiziksel kapsama oranı (yaklaşık, panel için)** — *25 Kasım 2026 kararıyla A0'da ayrı kartta gösterilir* (A0.1.1 #15):
  `Σ (task_finished olayı gelmiş şeritlerin uzunluğu) × 3 m ÷ sınır alanı`
  - 3 m: CoverageTasks README ("sweep-width of 3 meters"). Sınır alanı veri setinden (AC10_0000: 10.000 m²).
  - **Sınırlar:** şerit uçlarındaki örtüşme ve engel alanı düşülmez; yarım kalan şerit sayılmaz. AC10_0000'da toplam şerit uzunluğu 3.206,4 m olduğundan bütün görevler bitince değer **%96,2**'de kalır (%100 olmaz). Payda engel dışı alan (8.577,2 m²) alınsaydı %112,1 çıkardı; bu yüzden payda bilerek sınır alanıdır. Panelde "yaklaşık" yazar ve üst sınır gösterilir.
  - Hesap yeri: `swarm_viz/mission_state.py` (saf Python, birim testli).
- **Kesin fiziksel kapsama** (uçulan gerçek izin 3 m genişlikteki tamponunun, engel dışı alanla kesişimi; `shapely`): deney metriği olarak A5 metrik tanımlarıyla birlikte yapılacak. Panel değeri deney sonucu olarak raporlanmaz.

### A0.7 — CBBA öncesi / sonrası

| Özellik | Ne zaman | Süre |
|---|---|---|
| 2D canlı harita + panel (atama girdisi, görev olayları dahil) — yerel web paneli önerisiyle (A0.1.2) | **CBBA öncesi** | ≈ 4 gün (olay arayüzü ✅) |
| Temel Gazebo dünyası (ızgara, sınır, şeritler, 1 m engeller) | **CBBA öncesi** | ≈ 2–2,5 gün |
| Sabit kamera | **CBBA öncesi** | ≈ 0,5 gün |
| Performans ölçümü (temel) | **CBBA öncesi** | ≈ 0,5 gün |
| Gazebo izleri, oklar, yeşile dönen şeritler, tarama efekti, planlanan rota | CBBA sonrası | ≈ 3–5 gün |
| Işık ayarları, kuş bakışı kamera | CBBA sonrası | ≈ 0,5 gün |
| İki İHA'ya görev verilen uçuş (ortak koordinat sistemi ile) | CBBA sonrası (CBBA çıktısıyla, Aşama 4) | ≈ 1–1,5 gün |

**CBBA öncesi toplam: ≈ 6–6,5 iş günü.** CBBA sonrası görselleştirme işleri: ≈ 4,5–7 gün.

### A0.8 Test ve commit planı (her parça ayrı commit)

1. `feat(viz): assignment and mission event interface` (`mission_events.py` + `fly_task.py` olayları) + test + tek İHA uçuşuyla doğrulama
2. `feat(viz): assignment parsing, mission state and geo helpers` + testler
3. `feat(viz): live web panel (server + page)` + sunucu testi + başsız tarayıcı ekran görüntüsü + uçuş sırasında elle doğrulama (A0.1.2 onaylanırsa; onaylanmazsa eski Tk planı)
4. `chore: ignore generated worlds` (`.gitignore`: `worlds/*.sdf`)
5. `feat(viz): GeoJSON to SDF world generator with 0.5 m obstacle inset` + XML testi
6. `feat(viz): fixed camera GUI config` (elle doğrulama)
7. `feat(viz): RTF measurement` + `docs` sonuç tablosu

Her commit'ten önce `pytest`; uçuşa dokunan değişikliklerden sonra simülasyonda uçuş.

### A0.9 Kararlar

| # | Karar | Durum |
|---|---|---|
| 1 | 2D pencere: matplotlib + Tk. `python3-tk` kullanıcı tarafından kurulacak. | ⏳ **Değişiklik önerildi (25 Kasım 2026):** yerel web paneli (`aiohttp` + HTML/CSS/JS), A0.1.2. Onay bekliyor. |
| 2 | Engel görsel yüksekliği 1,0 m, "görselleştirme ayarı" olarak işaretli. | ✅ Karar verildi |
| 3 | Yalnızca üretici betik commit edilir; `worlds/*.sdf` `.gitignore`'da. | ✅ Karar verildi |
| 4 | CBBA öncesi: 2D harita + panel, temel dünya, sabit kamera, performans ölçümü. Gerisi sonraya. | ✅ Karar verildi |
| 5 | 23 görev konusu risk değil: şeritler engel kenarları boyunca; engeller 0,5 m içeriden çizilir. | ✅ Karar verildi, doğrulandı |
| 6 | Görselleştirme, görev atamasını (`{iha_id: [görev_id sırası]}`) ve görev başladı/bitti olaylarını genel bir arayüzden alır (A0.0.5). Elle verilen atama "Manuel atama", CBBA çıktısı "CBBA" olarak etiketlenir; CBBA eklendiğinde görselleştirme kodu değişmez. | ✅ Karar verildi |
| 7 | Panel özellikleri A0.1.1 tablosundaki gibi; görev tamamlama ve fiziksel kapsama (yaklaşık, A0.6) ayrı kartlarda; panel İHA'ya komut göndermez; pil A4'e kadar boş. | ⏳ Onay bekliyor (maket: `docs/design/panel_maket.html`) |

### Daha sonra (isteğe bağlı, A0 kapsamı dışında)

- x500 modellerine farklı renklerde LED (model SDF'ini kopyalayıp renk ekleme; PX4 modeli değiştirilmez).
- Neon benzeri ışıklı rota efektleri.
- Gerçekçi arazi dokuları; ağaçlar yalnızca alan dışında, dekor olarak.
- ~~React + FastAPI + WebSocket kontrol paneli.~~ Hafif hâli A0.1.2'de öneriliyor (izleme paneli; kontrol yok).
- A4 enerji modelinden sonra pil ve enerji göstergeleri.

---

# CBBA — Dağıtık görev atama

> Durum: **Bütün kararlar alındı.** K1: Choi 2009 PDF'i mevcut (3 Aralık 2026); Tablo I, A1.4'te kodla satır satır karşılaştırılacak. K7 25 Kasım 2026'da kaynaklarıyla onaylandı. K16 aynı gün onaylandı (deney tasarımı, kaynak değil). CBBA kodu A1.1 ile başladı.

**Kaynaklar ve kısaltmalar:**
- **[G §V-A], [G Eq. 7]** = Grøntved, Lundquist, Christensen, "Decentralized Multi-UAV Trajectory Task Allocation in Search and Rescue Applications", ICAR 2023, DOI 10.1109/icar58858.2023.10406912. Yazarların kabul edilmiş son taslağı, 8 sayfa; `~/makaleler/Grontved2023.pdf` (repoda değil).
- **[T23 dosya:satır]** = yazarların açık kaynak uygulaması **trajallocpy**, makale dönemi sürümü: commit `13b7bb3` (4 Temmuz 2023, "tag"). Bu commit makaledeki Fig. 3, 4 ve 5'in dosyalarını ekliyor. `~/makaleler/trajallocpy_2023/` (salt okunur kopya, repoda değil).
- **[T-HEAD dosya:satır]** = trajallocpy güncel sürüm, commit `d3932cf` (16 Mayıs 2026). Son commit'te "Fix CBBA correctness, add hard time windows" yazıyor, yani algoritma makaleden sonra değişmiş. **Bu yüzden referans olarak T23 kullanılır**; T-HEAD yalnızca karşılaştırma için anılır.
- **[Choi 2009]** = Choi, Brunet, How, "Consensus-Based Decentralized Auctions for Robust Task Allocation", IEEE T-RO 25(4):912–926, 2009 (= makalenin [13] numaralı kaynağı). MIT açık erişim kopyası, 16 sayfa; `~/makaleler/Choi2009.pdf` (repoda değil; 3 Aralık 2026'da kullanıcı indirdi). **Tablo I** ("Action rule for agent i based on communication with agent k regarding task j"): PDF'in 7. sayfası, dergi s. 917. Tablo metin olarak değil, görüntü/çizim olarak gömülü; sayfa resme çevrilerek okundu. Eylemler (update / reset / leave) ve demet bırakma kuralı Eq. 6, dergi s. 916 (PDF s. 6).
- **Etiketler:** "MAKALEDE YOK" = makalede bulunamadı. Kodda bulunduysa kaynak T23 gösterilir; bulunamadıysa "karar gerekli" yazılır.

## C1. Problem tanımı

- Arama alanı, engelleri de içeren bir poligondur ve önceden **tarama şeritlerine (doğru parçaları)** bölünmüştür. Alanı taramak için her şerit bir İHA tarafından bir kez uçulmalıdır. Her İHA'ya birden çok şerit verildiği için problem çok-atamalıdır (multi-assignment). [G §IV]
- **Görev = iki uçlu tarama şeridi:** `j ≜ {u0, u1}` (giriş ve çıkış noktası). [G Eq. 4] Kodda `TrajectoryTask(start, end, trajectory)`. [T23 Task.py:8-23]
  - Nokta görevden farkı: görev bitince İHA diğer uçtadır. Bu yüzden görevler arası maliyet hem giriş hem çıkış noktasına bağlıdır. [G §IV]
  - `u0 = u1` özel durumu makalede anılıyor [G §IV]. h1.json'daki 9. görev buna örnek; nokta görev gibi işlenir (K11).
- **Yön seçimi:** Her şerit iki yönde uçulabilir. İHA, demetine şerit eklerken puanı en çok artıran yönü seçer. [G §IV-A, Eq. 8] Kodda görev yerel kopyada ters çevrilir. [T23 CBBA.py:264-266, Task.py:19-23]
  - Yön ve yol sırası diğer İHA'lara **gönderilmez**; yalnızca kazanan teklifler, kazanan İHA'lar ve zaman damgaları gönderilir. [G §IV-A; T23 CBBA.py:101-102]
- **Amaç:** tarama süresini en aza indirmek [G §IV]. Bu, zamana göre indirimli ödülün toplamını en büyüklemek olarak modellenir. [G Eq. 6]
- **Kapasite `L_t`** = azami uçuş süresi (saniye). [G §V] ⚠️ Orijinal CBBA'da `L_t` görev sayısıdır [G §III]. Kodda bu iki anlam karışmasın diye `capacity_s` adı kullanılacak.
  - **Kapasiteye neler girer:** depot'tan ilk göreve gidiş + görevler arası geçişler + her şeridin kendi uçuşu + **depot'a dönüş**. [T23 CBBA.py:107-118] Makale yalnızca "yol maliyetlerinin toplamı aşılamaz" diyor. [G §V]
- **Depot:** Her problemde rastgele seçilir ve bütün İHA'lar için ortaktır. [G §V-A] Nasıl seçildiği kodda: K4.

## C2. CBBA'nın iki aşaması

CBBA iki aşamayı dönüşümlü olarak tekrarlar: (i) **demet oluşturma**, (ii) **çakışma çözümü / uzlaşma**. Çakışmasız bir atama elde edilene kadar sürer. [G §III; Choi 2009 → G]

### C2.1 Choi 2009'dan gelenler (orijinal CBBA)

- Her İHA iki liste tutar:
  - **Demet `b_i`:** görevler eklenme sırasıyla.
  - **Yol `p_i`:** aynı görevler, puanı en çok artıran uçuş sırasıyla. [G §III; T23 CBBA.py:48-51]
- **Marjinal puan:** `c_ij[b_i] = 0` eğer `j ∈ b_i`; aksi halde `max_{n≤|p_i|} S_i^{p_i ⊕n {j}} − S_i^{p_i}`. [G Eq. 1]
- **Güncelleme:** `b_i = b_i ⊕end {J_i}`, `p_i = p_i ⊕_{n_i,J_i} {J_i}`. [G Eq. 2; T23 CBBA.py:252-272]
  - Kodda bir görev ancak teklifi, İHA'nın o görev için bildiği en yüksek tekliften büyükse eklenebilir. [T23 CBBA.py:255-260]
- **Azalan marjinal kazanç (DMG):** `c_ij[b_i] ≥ c_ij[b_i ⊕end b]`. [G Eq. 5]
- **Uzlaşma:** Her İHA kazanan teklifleri (`y`), kazanan İHA'ları (`z`) ve zaman damgalarını (`s`) gönderir. Çakışmalar yerel eylem kurallarıyla çözülür. [G §III → Choi 2009]
  - Kodda **17 kural** (güncelle / sıfırla / bırak) olarak uygulanmış. [T23 CBBA.py:274-404]
  - **Eşit tekliflerde küçük kimlikli İHA kazanır.** [T23 CBBA.py:308-310, 321, 354, 374-376]
  - ⚠️ K1 kararı "Choi 2009 tablosu aynen" olduğu için kurallar Choi PDF'iyle satır satır karşılaştırılacak. O zamana kadar T23 geçici referans.
- **Teklif kaybedilince:** Demette kaybedilen ilk görevden (`n̄`) sonraki görevler de çıkarılır. [G §III; T23 CBBA.py:406-427]
- **Karmaşıklık** `O(N_t·L_t)` [G Eq. 3]. **Yakınsama sınırı** `max{N_t, L_t·N_u}·D` [G §III]. %50 optimallik garantisi [G §III].

### C2.2 Grøntved 2023'ün katkısı (yörünge görevleri)

- **Yönlü marjinal puan:** `c_ij[b_i] = max_n max_dir S_i^{p_i ⊕n {j_dir}} − S_i^{p_i}`. [G Eq. 8]
- **Yön değiştirme kuralı:** `τ(p_{u1}) < τ(p_{u0})` ise `u0` ile `u1` yer değiştirir. [G §IV-A]
  - Kodda: eklenen görevin yalnızca **kendinden önceki** görevin çıkışına göre iki ucu karşılaştırılır; daha erken varılan uç giriş olur. [T23 CBBA.py:169-178, 198-205]
  - Görev yolun **başına** (n = 0) ekleniyorsa yön değerlendirilmez. [T23 CBBA.py:186, 199]
  - Sonraki görevle bağlantı yön seçiminde hesaba katılmaz.
  - Yani makaledeki "her yön için en büyük" ifadesinin kodda daraltılmış bir uygulaması var (K14).
- **İlk görev** eklenirken puan başlangıç konumuna göre hesaplanır. [G §IV-A; T23 CBBA.py:186]
- **Sınırlılık:** Makale, Eq. 8 ile DMG'nin korunduğunu kanıtlamıyor. A2'de deneysel olarak test edilecek (K10).

## C3. Puan fonksiyonu ve maliyet modeli

**Zamana göre indirimli ödül:**
```text
S_i^{p_i} = Σ_{j ∈ p_i}  λ^{τ_ij(p_i)} · c̄_j                                    (G Eq. 6)
```
- `τ_ij`: göreve varış süresi tahmini [G Eq. 6].
- `c̄_j`: sabit ödül, kodda `reward = 1` [T23 Task.py:13].
- `λ = 0.95` [G §V; T23 CBBA.py:69].

**Hız rampası** (görevler arasında tam duruş):
```text
             ⎧ sqrt( 4·d / a_max ),            d <  d_a
  τ(d)  =    ⎨                                                 d_a = v_max² / a_max      (G Eq. 7)
             ⎩ d / v_max  +  v_max / a_max,    d ≥ d_a
```
- Kodda birebir aynı. [T23 CBBA.py:149-151]
- `v_max = 3 m/s`, `a_max = 1 m/s²` ⇒ `d_a = 9 m`. [G §V; T23 CBBA.py:38-39]
- Kaynağı Bähnemann vd. 2021 [8] ve Agarwal & Akella 2022 [11]. [G §IV-A]
- Kontrol değerleri (A2 birim testi): `d = 4,5 m` → `4,243 s`; `d = 20 m` → `9,667 s`.

**Kodda netleşen ayrıntılar** (makale yazmıyor):

| Konu | trajallocpy (T23) | Karar |
|---|---|---|
| **Mesafe `d`** | Düz çizgi değil. **Engellerden kaçınan en kısa yol** (görünürlük grafiği, `extremitypathfinder` kütüphanesi). [T23 CBBA.py:139-141, CoverageProblem.py:27-50] | K13 |
| **Engel ve sınır ölçeği** | Yol planlamasında engeller merkezlerine göre **%95'e küçültülüyor**, alan sınırı **%101'e büyütülüyor**. [T23 main.py:71-80] Şeritler engel kenarlarında olduğu için (A0.2) bu gerekli. | K13 |
| **Rampa nerede uygulanıyor** | Her ayak ayrı: depot → ilk giriş, her geçiş (çıkış → sonraki giriş), her şeridin kendisi (giriş → çıkış), son çıkış → depot. [T23 CBBA.py:107-118] | K2 ✅ |
| **`τ_ij` neyi içeriyor** | Puan hesabında **yalnızca geçiş süreleri** toplanıyor; şeritlerin kendi uçuş süreleri `τ`'ya eklenmiyor. [T23 CBBA.py:181-211] | K2 (kod esas) |
| **Puanda depot'a dönüş** | Yeni görevli yolun puanına depot'a dönüş için bir terim daha ekleniyor [T23 CBBA.py:213-218], mevcut yolun puanında ise bu terim yer almıyor [T23 CBBA.py:159-167]. Marjinal puan bu iki hesabın farkı olduğu için terim yalnızca bir tarafta kalıyor. | K14 |
| **Kapasite kontrolü** | Kapasite, görev **eklenmeden önce** kontrol ediliyor [T23 CBBA.py:253]; son eklenen görevle rota kapasiteyi biraz geçebiliyor. Sonuç dosyasında gözlemlenen: 2 İHA × 1500 s dosyasında en uzun rota 1507,6 s. | K14 |

**Nokta görev karşılaştırması** (makaledeki %6 sonucu):
- Makale: "giriş noktasına Öklid uzaklığı". [G §V-A]
- Kod: aynı rampa ve görünürlük grafiği maliyeti kullanılıyor, yön optimizasyonu kapatılıyor (`use_single_point_estimation`). [T23 CBBA.py:192-196]
- ⚠️ T23'te komut satırındaki `--point_estimation` seçeneği okunuyor ama algoritmaya **iletilmiyor** [T23 main.py:134, 84-85]. Bu sürümle %6 deneyinin nasıl çalıştırıldığı belirsiz.

## C4. Parametre tablosu

| Parametre | Değer | Kaynak | Not |
|---|---|---|---|
| `λ` | **0,95** | [G §V]; [T23 CBBA.py:69] | **Karar: 0,95.** Güncel kodda 0,99 [T-HEAD trajallocpy/CBBA.py:86]. 0,99'a geçiş makaleden sonra, commit `7fdad3d` (15 Ağu 2024, "fixed floatingpoint error"). Makale dönemi kodu metinle aynı (0,95). |
| `v_max` | 3 m/s | [G §V]; [T23 CBBA.py:38] | Simülasyonda ölçülen 3,13 m/s (CLAUDE.md §13) |
| `a_max` | 1 m/s² | [G §V]; [T23 CBBA.py:39] | |
| `d_a` | 9 m | [G Eq. 7] türetilmiş | |
| `c̄_j` | 1 | [G §IV-A] "sabit"; [T23 Task.py:13] | K3 ✅ |
| `ω` (azami atama çarpanı) | 15 | [G §V] → Turner 2017; [T23 CBBA.py:72] `removal_threshold = 15` | Tanım koddan (K5 ✅) |
| Kapasite (D1) | 2 İHA × **1200 s** | [G §V-A, PDF s. 6: "using two agents with 1200 s capacity each" ve "two agents, each with a 1200 s capacity"; Fig. 2 (s. 6) ve Fig. 3 (s. 7) alt yazıları]. Yazarların kodu: `trajallocpy_2023/main.py:148` (`capacity = 1200`), `run_experiments.sh:3-4` (yorum satırı). Veri seti (CoverageTasks JSON) kapasite içermiyor. **Kaynak makale; bizim seçimimiz değil.** | ⚠️ Yazarların sonuç dosyalarında farklı değerler gözlemlendi (C10) |
| Kapasite (ölçeklenebilirlik) | 2: 1500 · 4: 750 · 6: 600 · 8/10/12/14: 500 s | [G Fig. 4–5 alt yazıları, PDF s. 7; tam metinden doğrulandı 9 Aralık 2026] | ⚠️ İHA sayıları 2'şer adımla. Deney betiğinde farklı değerler gözlemlendi (C10) |
| Ağ | Tam bağlı | [G §V]; [T23 Experiment.py:27] | |
| Depot | Rastgele, ortak | [G §V-A]; [T23 main.py:83-84, CoverageProblem.py:69-74] | K4 ✅ |
| Veri seti | AC300: 300 ortam, 10.000 m², 0–15 engel, 35–161 görev | [G §V] | |
| Sensör | "3 m² field-of-view" | [G §V] | CoverageTasks README'si "3 m sweep width" diyor |

## C5. Aşamalar

| Aşama | İçerik | Bitti sayılma koşulu |
|---|---|---|
| **A1** CBBA çekirdeği | `swarm_core`: rampa, görünürlük grafiğiyle mesafe (K13), puan, yönlü demet, 17 kurallı uzlaşma, senkron ağ simülasyonu | Çakışmasız atama; `swarm_core` Gazebo/MAVSDK/arayüzden bağımsız |
| **A2** h1 ile birim testler | Eq. 7 değerleri, yön seçimi, eşit teklif (küçük kimlik kazanır), demet kesme (`n̄`), `ω` eşiği, kapasite, sıfır uzunluklu görev, DMG kontrolü, yakınsama sınırı | `pytest` geçiyor (h1 birimsiz; yalnızca mantık testi) |
| **A3** AC300'de D1–D3 | Hem makale metnindeki değerlerle hem yazarların sonuç dosyalarından hesaplanan değerlerle karşılaştırma (C10) | C10'daki tablonun bizim sonuçlarımızla dolu hali |
| **A4** Enerji modeli | Zeng vd. 2019 güç modeli; Rodrigues vd. 2021 verisiyle kontrol | **Sınırlılık:** Rodrigues verisindeki araç x500 değil (kullanıcı notu); model adı ve özellikleri Rodrigues 2021'den doğrulanacak. İki kaynak henüz okunmadı. |
| **A5** Dayanıklılık | Paket kaybı (D4), İHA arızası ve yeniden atama, lider kaybı (D5) | Makalede gelecek çalışma olarak geçiyor [G §VI] |
| **A6** Gazebo | CBBA → A0 arayüzü (`source: "cbba"`, `reversed`) → uçuş (D6) | 5 İHA (WSL yetmezse 2 veya 4) |
| **A7** Kişi tespiti (sensör modeli) | HERIDAL; ResNet/DenseNet/ViT transfer öğrenme karşılaştırması; Grad-CAM; veri setine dayalı sensör simülasyonu; doğrulama görevi (A7 bölümü) | Sınıflandırma metrikleri raporlandı; simülasyonda `person_detected` → doğrulama görevi → CBBA ile atandı ve uçuldu. **Entegrasyon A3'ten sonra; eğitim yan hat.** |

## C6. Dosyalar ve mevcut kodla bağlantı

**Yeni (`swarm_core/`, Gazebo/MAVSDK/arayüz bağımlılığı yok):**

| Dosya | İçerik | Kaynak |
|---|---|---|
| `swarm_core/motion.py` | `ramp_time(d, v_max, a_max)` | G Eq. 7; T23 CBBA.py:149-151 |
| `swarm_core/environment.py` | Engellerden kaçınan en kısa yol (K13); engel %95, sınır %101 ölçeği | T23 CoverageProblem.py, main.py:71-80 |
| `swarm_core/scoring.py` | Yol süresi, puan, kapasite maliyeti; nokta puanlama modu | G Eq. 6; T23 CBBA.py:107-219 |
| `swarm_core/cbba.py` | `CbbaAgent`: demet/yol, yönlü teklif, 17 kural, `ω` sayacı | G Eq. 1, 2, 8; T23 CBBA.py; Choi 2009 |
| `swarm_core/network.py` | Senkron turlar, tam bağlı; A5'te paket kaybı ve İHA düşürme | T23 Experiment.py:102-157 |
| `swarm_core/allocation.py` | `run_cbba(...) → Allocation(assignment, reversed, iterations, costs)` | — |
| `swarm_core/params.py` | Deney parametreleri, her biri kaynağıyla | C4 |
| `tests/test_motion.py`, `test_scoring.py`, `test_cbba.py` | A2 | — |
| `experiments/` (repo içinde, `swarm_core` dışında) | D1–D5 çalıştırıcıları ve sonuç tabloları | — |

**Mevcut koddan kullanılacaklar:**
- `swarm_core/dataset.py` (`load_tasks`, `load_boundary`, `load_obstacles`) değişmez.
- `swarm_core/models.py`: `Task` ve `UAV` (başlangıç konumu) kullanılır. `UAV.battery` ve `UAV.is_leader` silinmez. CBBA'nın iç durumu `cbba.py` içinde tutulur. A7'de `Task`'a `kind` alanı (`"sweep"` / `"confirm"`, varsayılan `"sweep"`) eklenmesi planlandı (A7.4).
- `swarm_core/tasks.py` ve `coverage.py`: CBBA kullanmaz; legacy olarak işaretlenecek (kural 3).

**A0 arayüzüne bağlantı:**
```text
swarm_core.allocation.run_cbba(...) → Allocation(assignment={1: [5, 2, 9]}, reversed={1: [False, True, False]})
swarm_sim/cbba_mission.py           → mission_events.send_assignment(assignment, reversed=..., source="cbba")
A0 harita / Gazebo işaretçileri      → aynı kod; panelde "CBBA"
```
`reversed` alanı A0.0.5'e eklendi (K9 ✅).

### C6.1 A1 uygulama planı · **Onaylandı (3 Aralık 2026)**

**Kararlar (kullanıcı, 3 Aralık 2026):**
- Sıra: params + motion → scoring → teklif/demet → uzlaşma kuralları → network + allocation.
- Her adım kendi testiyle ayrı commit (kural 4). Bir adım testleri geçmeden sonrakine geçilmez.
- **Önce yalnızca `paper_compat`** (K14): T23'ün davranışı olduğu gibi uygulanır. `corrected` modu A1 bittikten sonra ayrı bir plan adımıyla eklenir; A1'de kodda yalnızca `mode` parametresinin yeri bırakılır (`"paper_compat"` dışındaki değer `NotImplementedError`).
- `fly_task.py`'deki `V_MAX` ve `A_MAX` `swarm_core/params.py`'den okunur; aynı değer iki yerde tanımlı olmaz.
- A2'deki birim testleri ayrı bir aşama olarak beklemez; her A1 adımının testi o adımla birlikte yazılır. A2 bölümündeki liste (C5) bu adımlara dağıtıldı.

**Genel kurallar:**
- `swarm_core/` Gazebo, MAVSDK ve arayüz kütüphanesi import etmez. Bunu bir test kontrol eder (A1.5).
- Her fonksiyonun yanında kaynağı yazılır: [G Eq./§], [T23 dosya:satır].
- T23'ün makaleden ayrılan ya da tuhaf görünen davranışları `paper_compat`'ta **aynen** uygulanır ve kodda "T23 davranışı" diye işaretlenir. Bulunanlar:
  - Kazanan İHA listesi başlangıçta İHA'nın kendi kimliğiyle dolduruluyor (−1 değil) [T23 CBBA.py:45].
  - `Experiment.solve` uzlaşmada son döngüdeki `Y` değişkenini kontrol ediyor [T23 Experiment.py:134-137]. Tam bağlı ağda etkisi yok, A5'te (kısmi ağ) yeniden ele alınır.
- Başlangıç noktası İHA başına verilebilir (Gazebo'da İHA'lar 3 m arayla duruyor). D1'de makaledeki gibi hepsine aynı depot verilir [G §V-A].

---

**A1.1 — `params.py` + `motion.py`** (commit 1) · ✅ **Tamamlandı (3 Aralık 2026)**
- `params.py`: `LAMBDA = 0.95`, `V_MAX_MS = 3.0`, `A_MAX_MS2 = 1.0`, `OMEGA = 15`, `REWARD = 1.0`, kapasiteler (D1: 1200 s, K15: 1500 s, D2 tablosu). Her birinin yanında C4'teki kaynak.
- `motion.py`: `ramp_time(d, v_max, a_max)` [G Eq. 7; T23 CBBA.py:149-151].
- `fly_task.py`: `V_MAX = params.V_MAX_MS`, `A_MAX = params.A_MAX_MS2`. Uçuş davranışı değişmez.
- **Testler (`tests/test_motion.py`):**
  - 4,5 m → 4,243 s; 20 m → 9,667 s (C3).
  - d = 0 → 0 s.
  - d_a = 9 m'de iki kol aynı değeri veriyor (6 s); süre mesafeyle artıyor.
  - `fly_task.V_MAX`/`A_MAX` params'taki değerlerle aynı.
  - Mevcut 96 test geçmeye devam ediyor.

**A1.2 — `scoring.py`** (commit 2) · ✅ **Tamamlandı (3 Aralık 2026)**
- `travel_time(env, a, b)`: engelden kaçınan yol uzunluğu (K13, `environment.py`) → `ramp_time`. Aynı nokta çifti için önbellek, çünkü AC300'de aynı yollar binlerce kez soruluyor.
- `path_cost(start, path)`: depot → ilk giriş + geçişler + şeritlerin kendisi + son çıkış → depot [T23 CBBA.py:107-118]. Kapasite kontrolünde kullanılır (K2, K12).
- `path_reward(start, path)`: `Σ λ^τ · c̄`. `τ` yalnızca birikmiş geçiş süresi, şerit süresi hariç [T23 CBBA.py:155-167; K2].
- `reward_with_task(start, path, task, n)`: görev `n`. sıraya eklenince puan ve seçilen yön. `paper_compat`:
  - Yön yalnızca önceki görevin çıkışına göre seçilir; `n = 0`'da yön seçilmez [T23 CBBA.py:169-205].
  - Depot dönüş terimi yalnızca bu tarafta var [T23 CBBA.py:213-218] (K14).
- **Testler (`tests/test_scoring.py`):**
  - Engelsiz küçük bir kare üzerinde elle hesaplanmış değerler (yol = düz çizgi).
  - Puan λ'nın kuvvetleri.
  - Yön seçimi: ters uç daha yakınsa `reversed = True`; `n = 0`'da yön seçilmiyor.
  - Depot terimi asimetrisi.
  - Sıfır uzunlukta görev (h1, 9. görev) hata vermiyor (K11).

**A1.3 — `cbba.py`: teklif ve demet oluşturma** (commit 3) · ✅ **Tamamlandı (8 Aralık 2026)**
- K18 kararı: `paper_compat` yazarların ters çevirme davranışını aynen taklit eder (şerit başına sayaç).
- `CbbaAgent`: `y` (kazanan teklifler), `z` (kazanan İHA'lar), demet `b`, yol `p`, yön bayrakları, zaman damgaları, ω sayacı [T23 CBBA.py:12-73].
- `bids()` → her görev için marjinal puan ve en iyi ekleme yeri [G Eq. 1, 8; T23 CBBA.py:225-250].
- `build_bundle()` [G Eq. 2; T23 CBBA.py:252-272]:
  - Kapasite eklemeden önce kontrol edilir (K14c).
  - Görev yalnızca teklif bilinen en yüksek tekliften büyükse eklenir.
  - ω eşiğini aşan görevlere teklif verilmez (K5).
- **Testler (`tests/test_cbba.py`, bölüm 1):**
  - Tek İHA, büyük kapasite: bütün görevleri alıyor, her görev bir kez.
  - Küçük kapasite: ekleme kapasite dolunca duruyor; T23'teki "biraz aşabilir" davranışı da aynen var.
  - Marjinal puan negatif değil.
  - ω sayacı eşiği aşan görev teklif almıyor.
  - Başkasının daha yüksek teklif verdiği görev eklenmiyor.

**A1.4 — `cbba.py`: uzlaşma kuralları** (commit 4) · ✅ **Tamamlandı (8 Aralık 2026)**; sonuç aşağıda, "A1.4 uygulama sonucu".
- `message()` / `receive(...)`: `y`, `z` ve zaman damgaları [T23 CBBA.py:101-105].
- `update_task()`: 17 kural (güncelle / sıfırla / bırak) [T23 CBBA.py:274-404].
- Demet kesme: kaybedilen ilk görevden (`n̄`) sonrakiler de çıkarılır; ω sayacı artar [T23 CBBA.py:406-427].
- Yakınsama bayrağı: bu turda görev kaybedilmediyse yakınsamış sayılır [T23 CBBA.py:431-436].
- **Eşit teklif (kullanıcı notu, 3 Aralık 2026):** Yalnızca Tablo I'e değil, Choi 2009'un **metnine** de bakılacak; eşitlik durumundan söz ediliyor mu, ediliyorsa nasıl çözülüyor. Sonuç K1 satırına yazılır.
- **K1:** Choi 2009 PDF'i mevcut. Kod, Tablo I'deki 17 satırla (gönderen k / i / m / none × alıcı durumu) satır satır karşılaştırılır; her satır için ayrı test yazılır ve testte satır numarası belirtilir. T23 [CBBA.py:274-404] ile Tablo I arasında fark çıkarsa `paper_compat` T23'ü izler, fark raporlanır. Not: Tablo I'de eşit teklif için kural yok (yalnızca `>`); "eşitlikte küçük kimlik" T23'ten gelir [T23 CBBA.py:308-310].
- **Testler (`tests/test_cbba.py`, bölüm 2):**
  - Tabloya dayalı: 17 kuralın her biri için gönderen/alıcı durumu → beklenen eylem (T23 satırlarından çıkarılır).
  - Eşit teklif → küçük kimlik kazanır.
  - `n̄`'dan sonraki görevler bırakılıyor ve sıfırlanıyor.
  - Zaman damgası güncelleniyor.

**A1.3 ek — `corrected` modda demet oluşturma (kullanıcı isteği, 8 Aralık 2026)**

`CbbaAgent(..., mode="corrected")`. **Puan da iki modlu (8 Aralık 2026, kullanıcı isteği):** `Scorer(env, mode="corrected")` [G Eq. 6, 8]: eklenen şeridin iki yönü de denenir (n = 0 dahil, eşitlikte verilen yön), sonraki ayak seçilen yönün çıkışından, depo dönüş terimi iki tarafta da yok (K14a, K14b düzeltildi). τ yalnızca geçiş süresi: K2 kararı iki modda geçerli. `corrected` ajanda kapasite, sığan (yer, yön) çiftleri arasından en iyisini seçerek uygulanır. Ajan ve `Scorer` aynı modda olmalı.

| | paper_compat (T23) | corrected | Kaynak / durum |
|---|---|---|---|
| (a) `z` başlangıcı | İHA'nın kendi kimliği [T23 45] | ∅ (−1) | Choi §IV-A · uygulandı |
| (b) Kapasite | Eklemeden **önce** kontrol; son görevle rota kapasiteyi aşabilir [T23 253] | Görev, eklendikten **sonraki** rota süresi kapasiteyi aşan ekleme yerine konmaz (gerçek İHA'da batarya sınırı aşılamaz) | G §III kısıt (rota süresi ≤ L_t) · uygulandı; test: 30 s örneğinde A eklenmiyor |
| (c) Ekleme yeri eşitliği, negatif puan | Eşitlikte sonraki yer; negatif seçilmez [T23 241-245] | Aynı | Kaynakta yok, uygulamadan alındı |
| (d) Teklif eşitliği | Küçük görev indeksi [T23 261] | Aynı | Choi §III (s. 915) "sözlüksel" önerir, kesin kural vermez |
| (e) ω | `removal_list > ω` [T23 238] | Aynı | ω = 15 Turner 2017; `>`/`≥` kaynakta yok, uygulamadan alındı |
| (f) Şerit ters çevirme | K18 sayacı: 1. "ters" kararı uçları değiştirmez | Her "ters" kararı uçları gerçekten değiştirir | G §IV-A · uygulandı |

**A1.4 uygulama sonucu (8 Aralık 2026)**

- `decide(j, k, y_kj, z_kj, s_k)` → (Tablo I satır no, update/reset/leave); `update_task(messages)` → zaman damgası, kurallar, demet kesme, yakınsama bayrağı.
- Tablo I PDF s. 7'den doğrudan okundu. 17 satırın hepsi kodda satır numarasıyla yorumlandı ve her biri için en az bir test var (`ROWS`, iki modda da çalışır).
- **Eşit teklif (Choi metni):** Choi §III (CBAA, PDF s. 5 / dergi s. 915): "ties ... are resolved in a systematic way. For example, a lexicographical tie-breaking heuristic based on the agent and the task identification numbers can be used." Metin eşitliği **anıyor**, ama yalnızca örnek veriyor; **kesin kural yok**. Tablo I'de de yok (yalnızca `>`). Bu nedenle eşitlikte küçük kimlik kuralı **kaynakta yok, uygulamadan alındı** [T23 308-310, 321, 354, 373-376]; eşitlik ölçütü |Δy| < makine epsilonu [T23 308].
- **paper_compat'ın Tablo I'den farkları (gözlemlenen):**

| | Tablo I (Choi) | T23 (paper_compat) | corrected |
|---|---|---|---|
| E1 Eşit teklif, satır 1, 3, 9, 12 | Kural yok (leave) | Küçük kimlik kazanır | T23 ile aynı (yukarıdaki gerekçe) |
| E2 Satır 3 eşitliği | — | `k < i` (gönderen, **alıcıyla** karşılaştırılır) [T23 321] | `k < m` (yarışan iki kazanan) |
| E3 Satır 9 zaman koşulu | `s_km > s_im` | `s_km ≥ s_im` [T23 351, 354] | `>` |
| E4 Satır 12, 3. koşul | → **reset** | → update [T23 377-378] | reset |

- Diğer 13 satır T23'te Tablo I ile aynı.
- Zaman damgası: kurallardan önce güncellenir [Choi Eq. 5; T23 278-287]. Demet kesme [Choi Eq. 6; T23 405-427]; ω sayacı yalnızca `b_n̄` için artar [T23 422-423]. İki mod aynı.
- `message()` kopya döner. T23'te zaman damgası sözlüğü kopyalanmadan gönderiliyor; etkisi A1.5'te ele alınacak (K19).

**A1.5 — `network.py` + `allocation.py`** (commit 5) · ✅ **Tamamlandı (8 Aralık 2026)**; sonuç bu bölümün sonunda.
- **K19 (karar 8 Aralık 2026, K18 ile aynı):** `paper_compat` aşağıdaki iki gözlemlenen davranışı aynen taklit eder, `corrected` doğrusunu yapar (1: kopya gönderilir [Choi Eq. 5]; 2: her İHA kendi komşu bilgisine bakar). T23 ağ döngüsünde iki gözlemlenen ayrıntı:
  1. `send_message()` zaman damgası sözlüğünü kopyalamadan gönderiyor [T23 CBBA.py:102]; aynı turda önce uzlaşan İHA'nın damgaları, sonra uzlaşan İHA'ya güncellenmiş haliyle ulaşıyor.
  2. Uzlaşma döngüsündeki `if Y is not None` önceki döngüden kalan son İHA'nın `Y`'sini kullanıyor [T23 Experiment.py:134-137]; tam bağlı ağda etkisi yok, kesintili ağda (A5) var.
- `network.py`: senkron turlar, tam bağlı ağ [T23 Experiment.py:102-157; K6]. Her tur: herkes demet oluşturur → mesajlar toplanır → herkes alır → herkes uzlaşır. Bütün İHA'lar yakınsayınca durur. Paket kaybı ve İHA düşmesi A5'te eklenir; arayüzde yeri bırakılır.
- **Sonsuz döngü koruması:** azami tur sayısı. **Test ayarı**, kaynağı yok. Aşılırsa hata verilir, sessizce sonuç dönülmez.
- `allocation.py`: `run_cbba(tasks, starts, capacity_s, env, mode="paper_compat") → Allocation(assignment, reversed, iterations, route_costs)`. Çıktı doğrudan `mission_events.send_assignment(..., reversed_flags=..., start=..., source="cbba")`'ya verilebilecek biçimde.
- **Testler (`tests/test_allocation.py`):**
  - h1, 2 İHA: çakışmasız (her görev en fazla bir İHA'da); kapasite büyükken her görev atanmış.
  - Aynı girdi → aynı sonuç (deterministik).
  - Tur sayısı makaledeki sınırın altında: `max{N_t, L_t·N_u}·D` [G §III]. Burada `L_t` görev sayısı anlamında; kapasitenin saniye olduğu durumda bu sınırın nasıl yorumlanacağı testte açıklanır.
  - AC10_0000, 2 İHA × 1200 s: çalışıyor, çakışmasız; süresi ölçülüp nota yazılır.
  - `swarm_core` içinde `mavsdk`/`gz` importu yok.
  - `Allocation` → `build_assignment(..., source="cbba")` mesajı geçerli.
- **A1.5 uygulama sonucu (8 Aralık 2026):**
  - `network.run(agents, graph)`: tur sayısını döner; `MAX_ROUNDS = 1000` (**test ayarı**) aşılırsa hata.
  - K19-1: `paper_compat` zaman damgası sözlüğünü kopyalamadan gönderir, `corrected` kopyalar. Testte hat grafı 0–1–2, 2. turdan sonra İHA-2'nin İHA-0 damgası: `paper_compat` 1, `corrected` 0 (Choi Eq. 5'e göre doğrusu 0).
  - K19-2: `paper_compat`'ta son İHA komşusuzsa kimse uzlaşmıyor; başka bir İHA komşusuzsa T23 çöküyor (burada açık hata). `corrected` her İHA'nın kendi komşularına bakıyor.
  - `allocation.run_cbba(...)` → `Allocation(assignment, reversed, start, route_costs, iterations, mode, source="cbba")`; `message_kwargs()` doğrudan `build_assignment`/`send_assignment`'a verilir. İHA numarası = ajan + 1 (fly_multi ile aynı).
  - Yakınsama ölçütü iki modda da T23'ünki (bir turda hiçbir İHA görev kaybetmedi). Tam bağlı ağda bu çakışmasızlığı sağlıyor; kesintili ağda (A5) yeniden ele alınacak.
  - **h1, 2 İHA:** iki mod da 9 tur, < 0,3 s, çakışmasız, 13 görevin hepsi atanmış; tur sınırı `N_t·N_u = 26` (D = 1, L_t ≤ N_t yorumu) altında.
  - **AC10_0000, 2 İHA × 1200 s [G §V-A, s. 6], başlangıç (0,0)/(0,3) (test ayarı):**

    | Mod | Tur | Süre | Görev (İHA-1 / İHA-2) | Rota süresi (s) | Çakışma |
    |---|---|---|---|---|---|
    | paper_compat | 46 | 192 s | 50 / 57 (107'nin hepsi) | 955,7 / 968,0 | 0 |
    | corrected | 44 | ~8 dk* | 53 / 54 (107'nin hepsi) | 788,8 / 1068,6 | 0 |

    \* Duvar saati 3310 s gösterdi; 9. turda WSL saati ~47 dk ileri atladı (bilgisayar uykusu; işlemci süresi bununla uyuşmuyor). 9. tur hariç tur toplamı 459 s.
  - Süre: en kısa yol hesapları (ilk turda ~15 bin uç çifti) ve `corrected`'da her ekleme yeri için iki yön + kapasite kontrolü. AC10 testi bu yüzden yalnızca `RUN_SLOW=1` ile çalışıyor. Hızlandırma (ör. önek/sonek toplamları) sonuçları değiştirmeden yapılabilir ama eşitlik durumlarını etkileyebilir; şimdilik yapılmadı.

**A1 bitti sayılma koşulu:** Beş commit testleriyle geçti; AC10_0000'da çakışmasız atama üretiliyor. K1 doğrulaması Choi PDF'ine bağlı ayrı bir maddedir.

**Sonra (A1 dışında, ayrı plan):** `corrected` modu; A3'te makale ve sonuç dosyalarıyla karşılaştırma (C10); A6'da `cbba_mission.py` ile Gazebo uçuşu.

**Açık konu:** T23'ü aynı girdide çalıştırıp sonucumuzu onunla karşılaştırmak en güçlü test olurdu. Ancak T23 eski bir kütüphane sürümüne (`extremityplanner`, eski `store` API) bağlı. Çalıştırılabilirliği **denenmedi**; A3 öncesinde ayrıca değerlendirilecek.

## C7. Deneyler ve İHA sayıları

**Alınan kararlar** (kullanıcı, 24 Kasım 2026):
1. **Python deneyleri (D1–D5)** makaledeki İHA sayıları ve kapasitelerle yapılır. **Gerekçe:** D1 makaleyle karşılaştırmadır.
   - D1: 2 İHA × 1200 s.
   - Ölçeklenebilirlik: 2/4/6/8/10/12/14 İHA × 1500/750/600/500 s [G §V, Fig. 4]. (Gözlemlenen farklar: C10.)
2. **D6 (Gazebo):** 5 İHA × 600 s. **MAKALEDE YOK – temkinli seçim:** 5 İHA için kapasite yok; 4 İHA (750 s) ile 6 İHA (600 s) arasından daha kısıtlayıcı olan seçildi. WSL yetmezse 2 veya 4 İHA ile yapılır ve sınırlılık olarak yazılır.
3. **λ = 0,95.**

| Deney | Soru | Koşullar | Makaledeki karşılığı |
|---|---|---|---|
| D1 | Bizim uygulamamız makaledeki sonuca ulaşıyor mu? | 2 İHA × 1200 s (+ K15: 1500 s), 300 ortam; yörünge ve nokta puanlama; `paper_compat` modu | İki ayrı karşılaştırma (C10): (1) makale metnindeki değerler: 554.920 s, %6, %1,9; (2) yazarların sonuç dosyalarından hesaplanan değerler, ortam ortam |
| D2 | Ölçeklenebilirlik | 2–14 İHA, 2'şer adım | 972 → 229 s [G Fig. 4] |
| D3 | Yakınsama | D2 ile aynı | [G Fig. 5] |
| D1-E | CBBA ile eşik tabanlı model (Bonabeau vd. 1996; Krieger vd. 2000) karşılaştırması | D1 koşulları; ölçütler A8 → "D1-E" | Makalede yok (katkı; proje tanımındaki "sürü zekası") |
| D4 | Paket kaybı | D1 koşulları + K7 | Makalede yok (katkı) |
| D5 | İHA arızası, yeniden atama, lider kaybı | D1/D2 + olaylar (K8, K16) | Makalede yok (katkı) |
| D6 | Gazebo gösterimi | AC10_0000, 5 İHA × 600 s | Makalede yok |
| D7 | İHA sayısı – bitiş süresi (makespan) | AC10_0000, 1/2/4/6 İHA (6 yalnızca ortak kalkış), corrected; ayrıntı: "D7 ve D8" bölümü | Makalede yok — **bizim genişletmemiz** |
| D8 | Şerit bölme (hocanın önerisi) | D7 koşulları, bölme açık/kapalı; ayrıntı: "D7 ve D8" bölümü | Makalede yok — **bizim genişletmemiz**; ilgili: Whitten vd. 2011 (CCBBA) |
| D9 | "Neden CBBA?" — Genetik Algoritma ile karşılaştırma (hocanın sorusu) | AC300'den sabit tohumla 30 harita, 2 İHA × 1500 s ve 4 İHA × 750 s; ayrıntı: "D9" bölümü | Makalede yok — **bizim genişletmemiz**; GA: Carter & Ragsdale 2006 |

## C8. "MAKALEDE YOK" maddeleri — kararlar ve trajallocpy karşılaştırması

| # | Konu | Durum | Karar ve kaynak |
|---|---|---|---|
| K1 | Uzlaşma kuralları, eşit teklif | ✅ Karar: Choi 2009 tablosu aynen. ✅ **PDF mevcut (3 Aralık 2026), A1.4'te satır satır karşılaştırılacak.** | Tablo I: `~/makaleler/Choi2009.pdf`, PDF s. 7 (dergi s. 917), 17 satır; T23'teki 17 kuralla sayıca uyuşuyor, içerik karşılaştırması A1.4'te. Tablo I eşit teklifi tanımlamıyor; Choi metni (§III, s. 915) yalnızca "sistematik, ör. sözlüksel" diyor → eşitlikte küçük kimlik **kaynakta yok, uygulamadan alındı** [T23 CBBA.py:308-310]. ✅ **Karşılaştırma yapıldı (8 Aralık 2026):** 13 satır aynı; farklar E1–E4 (C6.1, A1.4 uygulama sonucu). |
| K2 | Rampa nerede, `τ` neyi içeriyor | ✅ Kod esas | Her ayak ayrı rampa [T23 CBBA.py:107-118] — **önerimle aynı**. `τ_ij` = yalnızca birikmiş **geçiş** süreleri, şerit süreleri hariç [T23 CBBA.py:181-211] — **önerimden farklı** (ben şerit sürelerinin de dahil olmasını önermiştim). Kapasitede şerit süreleri dahil. |
| K3 | `c̄_j` | ✅ | 1 [T23 Task.py:13] — önerimle aynı. |
| K4 | Depot | ✅ Kod esas | Sınır kutusunda düzgün dağılım; alan dışı ve engel içi noktalar reddediliyor [T23 CoverageProblem.py:69-74]. Ortam başına 1 depot, bütün İHA'lar için ortak [T23 main.py:83-84]. Tohum: bütün çalışma için tek tohum, `random.seed(1352323)` [T23 main.py:126-128]; ortamlar sırayla aynı rastgele diziden. **Önerimden farkı:** ben ortam başına ayrı tohum önermiştim. D1 kodu taklit eder. 5 tohumlu duyarlılık analizi ek olarak kalır (test ayarı). |
| K5 | `ω = 15` tanımı | ✅ Koddan | Bir İHA bir görevi demetinden ilk kaybedilen görev olarak `ω`'dan fazla kez kaybederse, o görev için artık teklif vermez [T23 CBBA.py:72, 238, 421-423]. Turner 2017 gerekmedi; tanım Turner'la ayrıca karşılaştırılmadı. **Önerimden farklı:** ben `ω`'yu kullanmamayı önermiştim. |
| K6 | Senkron/asenkron, iterasyon | ✅ | Senkron: her turda bütün İHA'lar demet oluşturur → mesajlar toplanır → bütün İHA'lar uzlaşır. 1 tur = 1 iterasyon. Bütün İHA'lar o turda hiç görev kaybetmediyse yakınsamış sayılır [T23 Experiment.py:102-157, CBBA.py:431-436]. **Önerimle aynı.** |
| K7 | Paket kaybı oranları | ✅ **Onaylandı (25 Kasım 2026)** | **%0** (temel durum), **%10, %30** [Aznar 2026 §5.1, §6.4.2], **%50** [Liu 2026 §VI-F-1]. Metinden doğrulandı: Aznar 2026'da temel durum paket kaybı %0 (parametre tablosu, "Packet Loss Probability 0%"); senaryolar "probabilistic packet loss set at 10% and 30%, which also included bandwidth limitations" (§5.1) ve "packet loss (10% and 30%, with bandwidth limits)" (§6.4.2). Liu 2026'da "each delivery of a broadcast to one in-range receiver is dropped independently with probability p ∈ {0.1, 0.3, 0.5}" (§VI-F-1); sonuçlar %30 ve %50 için ayrıca verilmiş. **Kayıp modeli:** Liu 2026'daki tanım alınır: her mesajın her alıcıya teslimi bağımsız olarak `p` olasılıkla düşer. Aznar 2026 kaybı yalnızca "bir mesajın kaybolma olasılığı" olarak tanımlıyor ve bant genişliği sınırıyla birlikte uyguluyor; bant sınırı bizim deneyimizde **yok**, bu fark raporda belirtilir. **Bağlam farkı (sınırlılık):** iki çalışma da Grøntved'in senaryosundan farklı (Aznar: 20 yer robotu, SimPy, 3000 s, olay tetiklemeli CBBA; Liu: 10 İHA, 30 görev, 250 m iletişim yarıçapı, çevrimiçi atama). Oranlar "literatürde CBBA türevlerinde denenmiş kayıp düzeyleri" olarak alınır, sonuçlar doğrudan karşılaştırılmaz. Oran başına 10 tohum: **test ayarı.** Sao vd. 2025 bu karar için kaynak değil (paket kaybı deneyi yok); ilgili çalışma olarak C9'da. |
| K8 | Lider | ✅ | Yalnızca izleme/raporlama; atama kararı vermez. Kayıpta en küçük kimlikli canlı İHA lider olur; D5'te atamanın etkilenmediği gösterilir. |
| K9 | Yön bilgisi | ✅ | `reversed` alanı A0.0.5'e eklendi. |
| K10 | DMG | ✅ | A2'de deneysel test; bozuluyorsa sınırlılık. |
| K11 | Sıfır uzunluklu görev | ✅ | Nokta görev gibi. |
| K12 | Depot'a dönüş kapasitede mi | ✅ Kod esas | **Dahil** [T23 CBBA.py:116-117]; raporlanan rota maliyetlerinde de dahil [T23 Experiment.py:43]. **Önerimden farklı** (ben dahil değil demiştim). |
| **K13** | Mesafe nasıl hesaplanacak | ✅ **Onaylandı** | Engellerden kaçınan en kısa yol, yazarlar gibi `extremitypathfinder` ile (pip; lisansı kurulumda kontrol edilecek). Engel %95 ve sınır %101 ölçeği de taklit edilir. **Gerekçe:** D1 karşılaştırması aynı maliyet modelini gerektirir. Alternatif: shapely + networkx ile kendi görünürlük grafiğimiz (daha çok iş, aynı sonucu verdiği ayrıca test edilmeli). | **Uygulandı (26 Kasım 2026):** `swarm_core/environment.py`, extremitypathfinder **4.0.0** (MIT; yazarlar eski `store` API'sini kullanıyor, burada `from_shapely`). **Bulgu:** içbükey engel 1, ağırlık merkezine göre %95 küçültülünce görev 61 ve 105'in başlangıcı engelin 3,4 cm içinde kalıyor; `verify=False` ile kütüphane bu noktadan engelin içinden geçen yol veriyor (örnek: 21,9 m). Düzeltme: nokta en yakın kenarın 1 mm dışına taşınır (`snap_out`). Yazarların kodunda bu düzeltme yok; D1 karşılaştırmasında (`paper_compat`, K14) bu fark ayrıca incelenecek — **etkisi doğrulanmadı.** Kontrol: AC10_0000'daki 45.562 uç çiftinde engel içine giren en uzun parça 6,7 cm (yalnızca taşıma bağlantısı), hiçbir yol düz çizgiden kısa değil.
| **K14** | Kodun makale metninden ayrıldığı noktalar: (a) yön yalnızca önceki göreve göre seçiliyor, başa eklemede seçilmiyor; (b) depot dönüş terimi puan hesabının yalnızca bir tarafında; (c) kapasite eklemeden önce kontrol ediliyor | ✅ **Onaylandı: iki mod** |  **`paper_compat`** (D1–D3): T23'ün davranışını olduğu gibi uygular; makale ve sonuç dosyalarıyla karşılaştırma bununla yapılır. **`corrected`** (D4–D6): makale metnine (Eq. 8) göre her iki yön ve her ekleme yeri, iki puan hesabında aynı terimler, kapasite aşılmaz; iki mod arasındaki fark ayrıca raporlanır. **Gerekçe:** Makalenin yayımlanan sayıları T23 ile üretildi; projenin kendi deneyleri makale metnindeki tanıma uygun bir uygulamayla yapılmalı. |
| **K15** | D1 kapasitesi | ✅ **Onaylandı** | Ana tablo **1200 s** (makale metni); ek olarak **1500 s** (sonuç dosyası). **Gerekçe:** C10'da gözlemlenen farkı açıkça göstermek. |
| **K16** | İHA arızası (D5) | ✅ **Onaylandı (25 Kasım 2026): belirlenmiş senaryo.** ⚠️ **Deney tasarımı — kaynak değil, bizim seçimimiz.** | **Arıza anı:** kapasitenin (`L_t`) **%25, %50, %75**'i (erken / orta / geç arıza). Kapasiteye oransal olduğu için D2'deki farklı `L_t` değerlerinde (1500/750/600/500 s) karşılaştırılabilir. **Düşen İHA:** (1) **en etkili durum:** arıza anında en çok kalan görevi olan İHA (kalan görev = yolunda olup henüz başlanmamış görevler; eşitlikte küçük kimlik, K1/K8 ile tutarlı — bu eşitlik kuralı da bizim seçimimiz); (2) **rastgele seçilen İHA**, 10 tohum: **test ayarı.** Olasılıklı arıza modeli kullanılmıyor; Aznar 2026'nın olasılıkları (adım süresi tanımsız) kullanılmadı, yalnızca C9'da ilgili çalışma olarak anılıyor. |
| **K17** | Doğrulama görevinin ödülü ve bekleme süresi (A7) | ⏳ Açık | Tarama görevlerinde `c̄_j = 1` (K3). Doğrulama görevi için kaynak aranacak; bulunamazsa deney tasarımı olarak işaretlenir. |

### K18 — T23'te şerit ters çevirmenin gözlemlenen davranışı (3 Aralık 2026) · ✅ **Karar: seçenek 1 (kullanıcı, 8 Aralık 2026)**

- **Bulgu:** Görevler `TrajectoryTask(id, trajectory, start=coords[0], end=coords[-1])` ile oluşturuluyor [T23 CoverageProblem.py:30]. `Task.reverse()` [T23 Task.py:19-23] önce çizgiyi ters çeviriyor, sonra `end = coords[0]`, `start = coords[-1]` atıyor. Sonuç:
  - **1. çağrı:** çizgi ters döner ama `start`/`end` **değişmez**;
  - **2. çağrı:** `start`/`end` yer değiştirir, çizgi ilk haline döner; bu böyle sürer.
  - Kısa bir denemeyle doğrulandı (shapely, aynı kod).
- **Etkisi:** Puan ve kapasite hesapları `start`/`end`'i kullanıyor [T23 107-219], çizgiyi kullanmıyor. Bu yüzden bir İHA bir şeridi **ilk kez** "ters" seçtiğinde, sonraki hesaplar şeridi hâlâ eski yönde sayıyor. Yön seçimi ancak aynı şerit ikinci kez ters seçilince etkili oluyor. `getTravelPath` [T23 77-87] de `start`/`end` kullandığı için raporlanan rotalar da bundan etkileniyor. Makaledeki %6 iyileşme sonucu bu kodla üretildi.
- **Seçenekler:**
  1. `paper_compat` bunu **aynen** taklit eder (her şerit için ters çevirme sayacı; `start`/`end` yalnızca çift sayıda çağrıdan sonra yer değiştirmiş olur). `corrected` modunda yön doğru uygulanır. D1'de fark raporlanır.
  2. `paper_compat`'ta da doğru uygulanır ve bu tek fark not edilir.
- **Karar (8 Aralık 2026): seçenek 1.** `paper_compat` gözlemlenen davranışı aynen taklit eder (şerit başına ters çevirme sayacı); doğru yön uygulaması `corrected` modunda. İki mod arasındaki fark D1'de raporlanır.
- **Tekrar üretilebilir kanıt:** `tools/evidence_t23_reverse.py` (yazarların `Task.py`'sini yerel klondan yükler, repoya kopyalamaz). Çıktı: `docs/evidence/t23_task_reverse.txt` (commit `13b7bb3`, `Task.py` SHA-256 `e8ef63a5…`).
- `scoring.py` bundan etkilenmez: yönü dışarıdan (İHA'nın yerel durumu) alır. Karar `cbba.py`'deki yerel durumu belirler.

## C9. Kaynak notları

- **Yazar adı:** Makale PDF'inde yazarlar "Kasper A. R. Grøntved, **Ulrik P. S. Lundquist**, Anders Lyhne Christensen". CLAUDE.md §12 ve `scenarios/README.md` buna göre düzeltildi (24 Kasım 2026). CoverageTasks README'sindeki BibTeX'te hâlâ "Schultz, Ulrik Pagh" yazıyor.
- Elimizdeki makale yazarların kabul edilmiş son taslağı (SDU Research Portal). Bölüm ve denklem numaraları buna göre.
- trajallocpy klonu: `~/makaleler/trajallocpy/` (güncel sürüm) ve `~/makaleler/trajallocpy_2023/` (`git worktree`, commit `13b7bb3`). İkisi de repo dışında; yalnızca okumak için.
- **Eksik PDF'ler:**
  - ~~Choi 2009~~: 3 Aralık 2026'da kullanıcı indirdi (OneDrive klasörüne kaydolmuştu), `~/makaleler/Choi2009.pdf` olarak kopyalandı.
  - Turner 2017: K5 koddan çözüldüğü için şimdilik gerekmiyor.
  - Zeng 2019 ve Rodrigues 2021: A4'ten önce gerekli.
- **K7 kaynakları** (arXiv'den indirildi, 25 Kasım 2026):
  - **[Aznar 2026]** = Aznar, Pujol, Díez, "Event-Triggered Adaptive Consensus for Multi-Robot Task Allocation", arXiv:2604.06813 (v1, 2026), `~/makaleler/Aznar2026_EventTriggeredCBBA.pdf`.
  - **[Liu 2026]** = Liu, Zhang, "CC-OPI: Online Distributed Task Allocation for UAV Swarms under Communication Constraints", arXiv:2609.19208 (v1, 2026), `~/makaleler/Liu2026_CCOPI.pdf`.
  - İkisi de arXiv ön baskısı (hakem onayından geçmemiş olabilir); raporda bu belirtilir.
- **İlgili çalışma (arıza, K16 kaynağı değil):** Aznar 2026 kalıcı ajan arızasını olasılıklı modelliyor: "0.01% and 0.1% per step after an initial 500s grace period" (§5.1, §6.4.2). "Adım" süresi tanımlı değil (SimPy ayrık olay simülasyonu) ve 500 s bekleme bizim kapasitelerimizle (500–1500 s) uyumsuz; bu yüzden D5'te kullanılmadı.
- **İlgili çalışma (K7 kaynağı değil):** Sao, Ho, Bhore, Sujit, "Event Driven CBBA with Reduced Communication", arXiv:2509.06481 (2025), `~/makaleler/Sao2025_EventDrivenCBBA.pdf`. Olay tetiklemeli CBBA ile yayın sayısını %52'ye kadar azaltıyor (§IV: 100 m × 100 m, 5–50 İHA, 100 Monte Carlo). Paket kaybı deneyi yok; kayıp yalnızca motivasyon (§III) ve gelecek çalışma (§V) olarak geçiyor.

- **A7 kaynakları** (25 Kasım 2026 web araması; PDF'ler henüz indirilmedi):
  - **[HERIDAL]** Božić-Štulić, Marušić, Gotovac, IJCV 127(9):1256–1278, 2019, DOI 10.1007/s11263-019-01177-1 (dblp + Springer).
  - Pyrrö (Aalto), Zenodo DOI 10.5281/zenodo.5662351 (HERIDAL türevi, CC BY 3.0).
  - Pyrrö vd., arXiv:2111.09406 (2021) — etiket sayıları.
  - Gotovac vd., *Remote Sensing* 12(20):3295 (2020) — parça sayısı.
  - IPSAR sayfası okunamadı (ECONNRESET); lisans A7.1'de açık.

## C10. Gözlemlenen farklar: makale metni ve yazarların sonuç dosyaları

Yazarların sonuç dosyaları (`benchmarks/AC300/*.csv`) ve deney betiği (`run_experiments.sh`) T23 sürümünde yer alıyor. Dosyaları okuyup topladım ve makale metnindeki değerlerle karşılaştırdım. Aşağıdaki tablo yalnızca **gözlemleri** içerir; farkların nedeni doğrulanmadı. Grafikler ayrı bir işlemle, farklı bir ölçütle ya da bu depoda bulunmayan dosyalarla üretilmiş olabilir.

| Makale metni | Sonuç dosyası / betik | Gözlem |
|---|---|---|
| D1: 2 İHA × **1200 s**, toplam **554.920 s** [G §V] | `2robots_1500capacity_AC300.csv` toplamı **554.921 s** (300 ortam). Bu depoda 1200 s'lik bir yörünge sonuç dosyası yok. | Makaledeki toplam, 1500 s dosyasının toplamıyla sayısal olarak aynı. |
| Merkezi yöntem **544.592 s** [G §V] | `agarwal_AC300_1200_Capacity.csv` toplamı **544.592 s**, **320 ortam** (AC0–AC15, her birinden 20). | Yörünge dosyası 300 ortam içeriyor; iki toplam farklı sayıda ortamdan. |
| 6 İHA × **600 s** [G Fig. 4–5 açıklaması] | Dosya `6robots_500capacity`; betikte `--capacity=500` [T23 run_experiments.sh:39] | Kapasite değeri farklı. |
| 8/10/12/14 İHA × **500 s** [G Fig. 4–5 açıklaması] | 8 İHA: `--capacity=500`. 10/12/14 İHA: `--capacity=400`, dosya adları `500capacity` [T23 run_experiments.sh:35-38] | 10/12/14 için komut satırı değeri ile dosya adı farklı. 10 ve 12 İHA dosyaları 177 ve 162 ortam içeriyor (300 değil). |
| Ortalama en uzun İHA süresi: 2 İHA **972 s**, 14 İHA **229 s** [G §V-A] | Dosyalardan hesaplanan ortalama `maxRouteCost`: 2 İHA **1059,8 s**, 14 İHA **259,9 s** | Değerler farklı; grafikte kullanılan ölçüt dosyalardan belirlenemedi. |

**D1'de iki ayrı karşılaştırma yapılacak** (K15 ile birlikte):
1. **Makale metnindeki değerlerle:** 554.920 s, merkezi 544.592 s (%1,9), nokta puanlamaya göre %6, 972/229 s.
2. **Sonuç dosyalarından hesaplanan değerlerle, ortam ortam:**
   - Bizim 1200 s ve 1500 s sonuçlarımız, yazarların `2robots_1500capacity` dosyasıyla.
   - Merkezi yöntem, `agarwal_AC300_1200_Capacity.csv` içindeki ortam başına `Sum of Costs of Routes` değerleriyle; yalnızca iki dosyada da bulunan ortamlar üzerinden.
   - Ölçeklenebilirlik (D2), dosyalardaki kapasite değerleriyle de ayrıca çalıştırılıp karşılaştırılır.

Raporda iki karşılaştırma ayrı tablolarda verilir ve bu bölümdeki gözlemler sınırlılık olarak belirtilir.

---

## A7 — Derin öğrenme tabanlı kişi tespiti: İHA'nın sensör modeli

> Durum: **plan, onay bekliyor (25 Kasım 2026).** Kod yok. Entegrasyon CBBA A3'ten sonra; veri hazırlığı ve eğitim yan hat (A7.6).

### A7.0 Amaç ve projedeki yeri

- Grøntved vd. 2023'te sensör **soyuttur**: bir şerit uçulunca 3 m genişliğindeki alan "taranmış" sayılır (CoverageTasks README: "sweep-width of 3 meters"). Taramanın neyi aradığı modellenmez.
- A7 bu soyut sensörün yerine **gerçek görüntü + gerçek model kararı** koyar ve taramanın amacını somutlaştırır: arama-kurtarmada kişi bulmak.
- **Ayrı bir proje değildir.** Tespit, CBBA'nın dinamik görev ekleme/yeniden atama mekanizmasını (A5) gerçek bir tetikleyiciyle çalıştırır: tespit → doğrulama görevi → dağıtık atama.
- Danışmanın alanıyla bağlantı: CNN/ViT, transfer öğrenme, açıklanabilir YZ.

### A7.1 Veri seti: HERIDAL

| | Durum | Bilgi |
|---|---|---|
| Künye | ✅ Doğrulandı (dblp, Springer DOI) | Božić-Štulić, D., Marušić, Ž., Gotovac, S. (2019). "Deep Learning Approach in Aerial Imagery for Supporting Land Search and Rescue Missions". *International Journal of Computer Vision*, 127(9), 1256–1278. DOI: 10.1007/s11263-019-01177-1. Not: CROSBI kaydı sayfaları 1–23 veriyor (çevrimiçi ön yayın numaralandırması olabilir); kaynakçada dblp/Springer'deki 1256–1278 kullanılır. |
| Makaledeki sonuç (yalnız bağlam) | ✅ Arama özetinden | Önerdikleri yöntem (görsel dikkat ile arama alanını daraltma + CNN) %88,9 tespit oranı, %34,8 kesinlik; Faster R-CNN biraz daha düşük. **PDF bu oturumda okunmadı**; rapora girmeden önce makaleden doğrulanacak. |
| Barındırma | ⚠️ Okunamadı | IPSAR (FESB, Split Üniversitesi): `http://ipsar.fesb.unist.hr/HERIDAL%20database.html`. 25 Kasım 2026'da iki denemede bağlantı sıfırlandı (ECONNRESET). |
| **Erişim / lisans** | ❌ **Doğrulanmadı** | Orijinal sayfa okunamadığı için HERIDAL'ın kendi kullanım koşulları bilinmiyor. Aramada "yalnızca akademik araştırma; yeniden dağıtım, değiştirme ve ticari kullanım izinsiz yasak" koşullu bir erişim formu çıktı, ama **HERIDAL'a ait olduğu doğrulanamadı.** |
| Türev kopya | ✅ Doğrulandı (Zenodo sayfası) | Pyrrö (Aalto Üniversitesi), "HERIDAL dataset in keras-retinanet PASCAL VOC format", DOI: 10.5281/zenodo.5662351, 2021, 8,3 GB, **CC BY 3.0 Unported**. Açıklama: "Modified version of the HERIDAL dataset". Bu lisans **türev için** verilmiş; orijinal HERIDAL'ın lisansını belirtmiyor. |
| İçerik | ⚠️ Kısmen | 3.229 kişi etiketi (2.892 eğitim, 337 test) [Pyrrö vd., "Rethinking Drone-Based Search and Rescue with Aerial Person Detection", arXiv:2111.09406, 2021 — sayı arama özetinden, yazar listesi sayfadan okunmadı]. "68.750'den fazla görüntü parçası" [Gotovac vd., *Remote Sensing* 12(20):3295, 2020 — arama özetinden]. **Parça boyutu, pozitif/negatif parça sayıları ve görüntü çözünürlüğü doğrulanmadı**; IJCV makalesinden alınacak. |

**Kararlar (öneri):**
1. Kullanıcı IPSAR sayfasını tarayıcıdan açar (bizim bağlantımız sıfırlandı); koşullar okunur ve buraya alıntılanır. Sayfa açılmazsa yazarlara e-posta.
2. **Koşullar netleşmeden veri indirilmez.** Repoya hiçbir HERIDAL görüntüsü ve model ağırlığı konmaz; yalnızca dosya yolları/kimlikleri (`.gitignore`).
3. Zenodo türevi (CC BY 3.0) yedek seçenektir; orijinal koşullarla çelişmediği doğrulanmadan kullanılmaz.

### A7.2 Yöntem: parça sınıflandırma, transfer öğrenme, açıklanabilirlik

- **Görev:** görüntü parçasında kişi **var / yok** ikili sınıflandırması. Nesne tespiti (kutu) yerine sınıflandırma, çünkü sensör modeli hücre başına bir karar ister (A7.3) ve hesap maliyeti düşüktür.
- **Modeller (karşılaştırma):** ImageNet ön eğitimli **ResNet-50**, **DenseNet-121** ve **ViT-B/16**. Seçim **bizim seçimimiz** (yaygın, hazır ağırlıkları var); HERIDAL üzerinde sınıflandırma yapan çalışmalar ayrıca taranıp ilgili çalışma olarak eklenecek.
- **Transfer öğrenme:** iki düzey karşılaştırılır: (1) gövde dondurulur, yalnız sınıflandırıcı eğitilir; (2) ince ayar (tüm ağ). Öğrenme oranı, dönem sayısı, veri artırma: **test ayarı** (kaynaklı değer bulunursa güncellenir).
- **Değerlendirme kümeleri:** HERIDAL'ın kendi eğitim/test ayrımı; doğrulama kümesi eğitimden ayrılır (oran test ayarı). Test kümesi model seçiminde kullanılmaz. Sınıf dengesizliği raporlanır.
- **Açıklanabilirlik:** CNN'ler için **Grad-CAM** (Selvaraju vd., ICCV 2017); ViT için Grad-CAM uyarlaması ya da attention rollout (Abnar & Zuidema, 2020). *Künyeler bu oturumda doğrulanmadı.* Amaç: modelin kişiye mi arka plana mı baktığını göstermek ve yanlış alarmların nedenini incelemek.
- **Ortam:** eğitim Google Colab (GPU); simülasyonda çıkarım yerel CPU'da (yeterli hız ölçülecek). Kütüphaneler yalnızca bu modülde: PyTorch, torchvision, timm (ViT), pytorch-grad-cam.
- **Modül:** `detection/` (repo içinde, ayrı paket). `swarm_core` `detection`'ı import etmez; `detection` da `swarm_core`'u import etmez. Planlanan dosyalar: `detection/heridal.py` (parça yükleyici), `train.py`, `evaluate.py`, `explain.py` (Grad-CAM), `sensor.py` (`classify(parça) → (etiket, güven)`), `notebooks/train_colab.ipynb`.

### A7.3 Simülasyona bağlama: veri setine dayalı sensör simülasyonu

1. **Hücreler:** alan hücrelere bölünür. Hücre boyutu tarama genişliğiyle (3 m) uyumlu seçilir. ⚠️ HERIDAL parçasının yerde kapladığı alan (yer örnekleme aralığı × piksel) ve çekim irtifası bilinmeden kesinleşmez; uçuş irtifamız 2,5 m (PX4 varsayılanı) HERIDAL'ın çekim irtifasından çok farklı olabilir → **sınırlılık olarak yazılır.** Hücre boyutu şimdilik test ayarı.
2. **Parça eşleme:** her hücreye HERIDAL **test** kümesinden gerçek bir parça eşlenir: kişi yerleştirilen hücrelere pozitif, diğerlerine negatif parça. Eğitimde görülen parçalar kullanılmaz (veri sızıntısı olmaması için).
3. **Kişi yerleşimi:** ⚠️ **Deney tasarımı — kaynak değil, bizim seçimimiz.** Kişi sayısı ve konumları tohumla rastgele (engel içi hariç); tohum ve sayı test ayarı.
4. **Tarama:** İHA'nın 3 m tarama izi bir hücreyle kesiştiğinde o hücrenin parçası gerçek modele verilir. Her hücre bir kez değerlendirilir.
5. **Karar:** güven ≥ eşik ise (eşik doğrulama kümesinin ROC eğrisinden seçilir; test ayarı) `person_detected` olayı gönderilir ve o nokta için bir **doğrulama görevi** oluşturulur (`confirm_task_created`, A0.0.5). Görev CBBA'ya **dinamik görev** olarak eklenir ve A5'teki dinamik ekleme/yeniden atama mekanizmasıyla atanır. Yer gerçeği bilindiği için her tespit doğru/yanlış alarm olarak işaretlenir.
6. Python deneyleri (Gazebo'suz) ve Gazebo gösterimi **aynı sensör modülünü** kullanır.
- **Neden Gazebo kamerası değil:** Gazebo sahnesinde kişi modeli ve gerçekçi arazi yok; sentetik kamera görüntüsü modeli anlamlı biçimde sınamaz. Veri setine dayalı sensör, gerçek hava görüntüsü kullanır. **Sınırlılık:** parçalar sahnenin geometrisi ve aydınlatmasıyla tutarlı değildir.

### A7.4 Görev modeli: doğrulama görevi (nokta görev)

- `swarm_core/models.py`'deki `Task`'a **tür** alanı planlanır: `kind = "sweep"` (varsayılan; mevcut kod değişmeden çalışır) veya `"confirm"`.
- Doğrulama görevinin `waypoints` listesi tek noktadır (başlangıç = bitiş). K11 ("sıfır uzunluklu görev nokta görev gibi işlenir") sayesinde CBBA'da ayrı bir yol gerekmez.
- Kimlikler 1000'den başlar (A0.0.5; arayüz ayarı).
- **Açık karar (K17, MAKALEDE YOK):** doğrulama görevinin ödülü (`c̄_j`; tarama görevleri için 1, K3) ve noktada bekleme süresi.
- Kod A7 entegrasyonunda (A3 sonrası) yazılır; şimdi `models.py` değişmez.

### A7.5 Metrikler

- **Sınıflandırma** (HERIDAL test kümesi, model başına): doğruluk, kesinlik, duyarlılık, F1; ek olarak karışıklık matrisi, ROC-AUC, parametre sayısı ve parça başına çıkarım süresi.
- **Görev düzeyi** (simülasyon):
  - **İlk tespit süresi:** görev başlangıcından ilk doğru `person_detected` olayına kadar geçen süre.
  - **Yanlış alarm başına boşa giden uçuş süresi:** yanlış alarm için oluşturulan doğrulama görevine harcanan geçiş + bekleme süresi, yanlış alarm sayısına bölünür.
  - Ek: bütün kişilerin bulunma süresi, kaçırılan kişi sayısı, toplam görev süresine etkisi.
- Kesin tanımlar A5 metrikleriyle birlikte yazılır.

### A7.6 Sıra ve süre

| İş | Ne zaman | Bağımlılık |
|---|---|---|
| HERIDAL erişim/lisans netleştirme | **Hemen** (yan hat) | Kullanıcı: IPSAR sayfası / yazarlara e-posta |
| Literatür: HERIDAL'da sınıflandırma çalışmaları; Grad-CAM ve ViT açıklanabilirlik künyeleri | Yan hat | — |
| Veri hazırlığı, eğitim, model karşılaştırması, Grad-CAM (Colab) | Yan hat, CBBA A1–A3 ile paralel | Lisans |
| Sensör simülasyonu, doğrulama görevi, `person_detected` / `confirm_task_created` gönderimi | **CBBA A3'ten sonra**, A5 dinamik ekleme ile birlikte | A3, A5 |
| Panelde "Tespitler" sekmesi/kartı | Entegrasyonla | A0.1 |

**Kaba süre tahmini:** yan hat ≈ 5–7 iş günü (Colab GPU süresine bağlı), entegrasyon ≈ 2–3 iş günü.

### A7.7 Açık kararlar

| # | Konu |
|---|---|
| 1 | HERIDAL kullanım koşulları (A7.1) — **engelleyici** |
| 2 | Hücre boyutu ve HERIDAL çekim irtifası / yer örnekleme aralığı uyumu |
| 3 | Kişi sayısı ve yerleşim (deney tasarımı) |
| 4 | Karar eşiği |
| 5 | Doğrulama görevi ödülü ve bekleme süresi (K17) |
| 6 | Kesin model listesi ve eğitim ayarları |


## A6.1 — CBBA atamasını iki İHA'lı Gazebo uçuşuna bağlama (8 Aralık 2026)

- **Kullanıcı isteği:** `fly_multi --cbba MODE --tasks ...`: görevleri elle vermek yerine `run_cbba` çalışsın, atama `source="cbba"` ile gönderilsin, iki İHA uçsun. Uçuş için görev alt kümesi (varsayılan: A0.4.2'deki 8 görev, **test ayarı**).
- **Kod:**
  - `swarm_sim/cbba_assign.py`: `plan_cbba` (alt küme veri seti sırasında → `run_cbba`), `oriented` (ters şerit için waypoint'leri çevirir), `planned_routes`, `safety_report`.
  - `swarm_sim/separation.py`: `tests/test_fly_multi.py`'deki mesafe hesabı uçuş koduna taşındı (aynı model, aynı eşikler: kesişme yok, 5. s'den sonra ≥ 10 m; **test ayarı**).
  - `fly_multi`: `--cbba`, `--tasks`, `--capacity` (varsayılan 1200 s, kaynak yukarıda), `--allow-close`. Uçuştan önce mesafe kontrolü **her atamada** (elle de) çalışır; güvensizse MAVSDK'ya bağlanmadan durur.
  - `fake_mission --two --cbba MODE [--tasks ...]`: aynı atamayı uçuşsuz gönderir, mesafe sonucunu yazdırır.
- **Gözlem (8 görev, başlangıç (0,0)/(0,3), 1200 s):**

  | Mod | Tur | İHA-1 (0,0) | İHA-2 (0,3) | Rota süresi (s) |
  |---|---|---|---|---|
  | paper_compat | 6 | 25, 44, 43, 41 | 1, 3, 2, 4 | 161,1 / 126,1 |
  | corrected | 8 | 25, 44, 43, 41 | 1, 2, 4, 3 (1 ve 2 ters) | 161,1 / 116,1 |

  CBBA, elle atamanın tersini seçiyor: kuzeybatı görevleri (0,0)'daki İHA-1'e gidiyor. İHA-1 kuzeye uçarken İHA-2'nin kalkış noktası (0,3) üzerinden geçiyor: rotalar kesişiyor, en kısa mesafe **2,72 m (1,7. s)**, 5. s'den sonra en kısa 8,1 m < 10 m → **güvensiz**; `fly_multi` uçuşu başlatmıyor.
  - **Neden:** Makalede iki İHA'nın başlangıcı ortak [G §V]; puan, İHA'ların birbirine göre konumunu ve zamanlamasını içermez. Kalkış noktalarının 3 m aralığı bizim test ayarımız.
  - **Sınırlılık (tezde yazılacak):** CBBA çakışmasız GÖREV ataması üretir, çakışmasız ROTA üretmez. Çarpışmadan kaçınma bu projenin kapsamında değil (CLAUDE.md §15).
  - **Seçenekler (karar kullanıcıda):** (1) `--allow-close` ile yalnızca simülasyonda bilerek uçmak; (2) kalkış düzenini değiştirmek: aynı iki görev kümesi İHA'lar arasında yer değiştirseydi (elle atamadaki düzen) rotalar kesişmiyor, 5. s sonrası en kısa 10,14 m (güvenli, eşiğin hemen üstünde); ancak kalkış noktaları değişince CBBA'nın yeni sonucu ayrıca kontrol edilmeli; (3) farklı uçuş irtifaları; (4) uçuş için başka bir görev alt kümesi.

### A6.1 ek — farklı irtifa ve 3B mesafe kontrolü (kullanıcı kararı, 8 Aralık 2026: seçenek 3)

- **Karar:** İHA-1 PX4 kalkış irtifasında (2,5 m), İHA-2 bunun **+5 m** üstünde uçar. Değer `params.SIM_ALT_STEP_M`, komut satırında `--alt-step`. Güvenlik kontrolü 3 boyutlu mesafeyle yapılır; eşik `params.SIM_MIN_SEPARATION_M = 10 m` aynen kalır. **İkisi de bizim seçimimiz (simülasyon güvenlik ayarı): akademik kaynağı yok, deney parametresi değil.** CBBA ataması değişmedi.
- **Uçuş:** Kalkıştan sonra yeni aşama "4b. Irtifa ayari": iki İHA offboard'a geçer, İHA-2 bulunduğu yerde ek irtifaya çıkar (PX4 konum denetleyicisi). İki İHA da kendi irtifasına varmadan görevler başlamaz; böylece kontroldeki "irtifa farkı sabit" varsayımı uçuşta da sağlanır. Varış ölçütü 0,3 m ve dikey hız < 0,2 m/s (**test ayarı**).
- **Kontrol (`swarm_sim/separation.py`):** 3B mesafe = sqrt(yatay² + dz²).
  - dz = 0: eski ölçüt aynen (yatayda kesişme yok VE 5. s'den sonra ≥ 10 m).
  - dz > 0: 5. s'den sonra 3B mesafe ≥ 10 m. Yatay kesişme yine raporlanır.
- **Sonuç (8 görev, CBBA ataması):**

  | İrtifa farkı | 5. s sonrası en kısa 3B mesafe (corrected / paper_compat) | Kontrol |
  |---|---|---|
  | 0 m | 8,11 / 8,15 m | güvensiz |
  | **5 m (varsayılan)** | **9,53 / 9,56 m** | **güvensiz** |
  | 6 m | 10,09 / 10,12 m | güvenli (eşiğin hemen üstü) |

  Eşik için gereken en küçük fark: sqrt(10² − 8,11²) = 5,85 m. Elle atama (A0.4.2) 5 m'de güvenli (sqrt(10,3² + 5²) = 11,4 m).
- **Sınırlılıklar:**
  1. Yatay kesişme noktasında (İHA-2'nin kalkış noktası (0,3)) iki rota arasındaki 3B mesafe yalnızca dz'dir. Gerçek uçuşta zamanlama modelden saparsa en zayıf nokta burasıdır.
  2. **Tarama genişliği:** Görselde ve hesapta şerit genişliği 3 m kalır (veri seti: "sweep-width of 3 meters", CoverageTasks README; `viz_config.FOOTPRINT_DIAMETER_M`). Gerçek bir kamerada yerdeki görüş genişliği irtifayla orantılı büyür (sabit görüş açısında genişlik = 2·h·tan(FOV/2)). Bu nedenle farklı irtifada uçan iki İHA'nın gerçek tarama genişliği aynı olmaz; veri setindeki 3 m'lik şerit aralığı yalnızca tek bir irtifa için doğrudur. Bu projede tarama genişliği değiştirilmedi; tezde sınırlılık olarak yazılacak.

## Proje tanımı karşılaştırması (8 Aralık 2026, tam metne göre güncellendi)

Kaynak: `docs/proje_tanimi.md` (13 numaralı projenin tam metni). Tablo metni cümle cümle izler; her satırda metindeki ifade, şu anki durum ve adım var. ✅ var · 🟡 kısmen · ❌ yok.

| # | Tanımdaki ifade | Şu anki durum | Adım |
|---|---|---|---|
| 1 | "birden fazla İHA'nın karmaşık bir görevi (**arama-kurtarma, alan tarama**) … gerçekleştirmesi" | ✅ Alan tarama: CoverageTasks şeritleri (Grøntved vd. 2023, arama-kurtarma bağlamında). 🟡 Arama-kurtarmaya özgü kişi tespiti/doğrulama görevi yok | Tamamlandı; kişi tespiti A7 (planlı) |
| 2 | "**merkezi bir kontrol birimi olmadan**" | ✅ CBBA (A1.1–A1.5): her İHA kendi teklifini ve uzlaşmasını hesaplıyor; AC10'da 107 görev çakışmasız | Tamamlandı; deneyler A3 |
| 3 | "**kendi aralarında haberleşerek**" | 🟡 CBBA mesajları (y, z, zaman damgası) tek Python sürecinde ajanlar arasında aktarılıyor; uçuşta iki İHA'nın telemetrisi tek yer istasyonu betiğinden paylaştırılıyor. İHA'lar arası doğrudan haberleşme yok | Satır 11 (MAVLink veri takası) |
| 4 | "**sürü zekası (Swarm Intelligence)** … dağıtık bir mimaride" | 🟡 Üç katmanlı bağlantı (A8 planı): **hareket katmanında** Reynolds sürü kuralları (ayrılma, hizalanma, bir arada kalma; Reynolds 1987) ve ORCA (A6.2); **görev katmanında** CBBA (açık artırma tabanlı, dağıtık); **karşılaştırma için** sosyal böceklerden gelen eşik tabanlı görev seçimi modeli (Bonabeau vd. 1996; robotlarda Krieger vd. 2000), deney D1-E. Şu an yalnızca CBBA ve ORCA kodda var | Adım 2 (A8) + deneyler (A3) |
| 5 | "**sürü lideri seçim algoritmaları**" | ❌ Yok (CBBA lidersiz) | Adım 2 (A8) |
| 6 | "**ROS** (Robot Operating System) … kullanılarak" | ❌ Yok: MAVSDK + gz Python | Adım 5 (A10) |
| 7 | "… ve **Gazebo** simülasyon ortamı … sürü davranışları test edilecektir" | ✅ Gazebo Harmonic + PX4 SITL, 2 İHA, canlı rota/şerit çizimi; CBBA ataması uçuşa bağlı (A6.1) | Tamamlandı; 5 İHA D6'da |
| 8 | "İHA'lar arasındaki **çarpışma önleme** … gerçek zamanlı" | ✅ A6.2: ORCA katmanı (uçuşsuz testli); irtifa ayrımı ek katman. Gazebo'da henüz uçulmadı | Adım 1 (A6.2) — Gazebo doğrulaması kullanıcıda |
| 9 | "**formasyon koruma manevraları** gerçek zamanlı" | ❌ Yok | Adım 2 (A8) |
| 10a | "İHA'ların birbirleriyle olan **mesafelerini** … gözeterek görev dağılımını" | 🟡 CBBA puanı İHA'nın kendi konumundan göreve uçuş süresini kullanıyor; İHA'lar arası mesafe atamada yok (yalnızca uçuş öncesi kontrol ve ORCA'da) | **A5'te yapılacak** (yöntem önerisi: A5 → "İHA'lar arası mesafe"; Ponda vd. 2012) |
| 10b | "… **enerji durumlarını** gözeterek" | 🟡 Kapasite L_t = azami uçuş süresi (enerji bütçesi) atamada var; uçuş sırasında batarya izlenmiyor | Adım 3 (A5) |
| 10c | "görev dağılımını **dinamik olarak güncellemesi**" | ❌ Atama uçuştan önce bir kez yapılıyor; uçuş sırasında yeniden atama (İHA arızası, batarya, iletişim kesintisi) yok. Altyapı: `network.py` haberleşme grafı alıyor, K16 arıza senaryosu onaylı | Adım 3 (A5) |
| 11 | "**MAVLink protokolü üzerinden İHA'lar arası veri takası**" | ❌ PX4 ↔ betik arasında MAVLink telemetrisi var (MAVSDK), ama İHA'lar arası veri takası yok: telemetri ve CBBA mesajları tek betikten paylaşılıyor | Adım 4 (A9) |
| 12 | "**Python tabanlı kontrol betikleri**" | ✅ `swarm_sim/` (MAVSDK Python), `swarm_core/` (CBBA) | Tamamlandı |
| 13 | "TUSAŞ LIFT-UP ve TEKNOFEST Sürü İHA kategorisi için başvuru niteliği" | Bağlam; teknik gereksinim içermiyor. Yarışma şartnameleri ayrıca okunmadı | — |

**Yol sırası (kullanıcı kararı, 8 Aralık 2026).** Her adım kendi planıyla (önce plan, sonra kod; CLAUDE.md §14) başlar. Projenin ana konusu dağıtık görev paylaşımı olarak kalır (CLAUDE.md §10, madde 9); formasyon ve ROS bu konunun önüne geçmez.

1. **Çarpışma önleme (A6.2)** — ORCA eklendi; Gazebo uçuşuyla doğrulanacak.
2. **Lider seçimi + formasyon koruma (A8).** Ayrıntılı plan: aşağıdaki "A8" bölümü.
   - *Lider seçimi:* CBBA lidersiz; lider yalnızca koordinasyon işleri için (formasyon referansı, yeniden atama turunu başlatma). Öneri: en küçük kimlik ya da en yüksek batarya ölçütlü basit bir dağıtık seçim (ör. Bully); iletişim kesintisi ve İHA arızasıyla birlikte test edilir. Seçim ölçütü kaynakla gerekçelendirilecek.
   - *Formasyon koruma:* Görevle çatışmaması için yalnızca geçiş ayaklarında (tarama şeridinde değil), lider–takipçi ya da sanal yapı (virtual structure) tabanlı bir ofset kontrolü. Formasyon hızı ORCA'ya "tercih edilen hız" olarak verilir; çarpışma önleme her zaman son katman kalır. Yöntem kaynak taramasıyla seçilecek.
3. **Enerji + dinamik güncelleme (A5).** Uçuş sırasında batarya ve İHA arızası izlenir; gerektiğinde kalan görevler CBBA ile yeniden paylaştırılır (K16 senaryosu). İletişim kesintisi `network.py` grafıyla; K19 davranışları burada önem kazanır. İHA'lar arası mesafenin atamaya katılması burada değerlendirilir.
4. **MAVLink veri takası (A9).** CBBA mesajları ve konum/hız bilgisi İHA'lar arasında MAVLink üzerinden (ör. her İHA'nın kendi betiği, MAVLink mesajlarıyla yayın) aktarılır; "tek betikten paylaştırma" sınırlılığı kalkar. Hangi MAVLink mesajlarının kullanılacağı ayrıca araştırılacak.
5. **ROS 2 (A10).** PX4'ün ROS 2 köprüsü (uXRCE-DDS) ile `swarm_core` değişmeden ROS 2 düğümlerine sarılır; her İHA ayrı düğüm, CBBA mesajları konu (topic) üzerinden. Kurulum mevcut PX4/Gazebo'yu bozmadan ayrı bir çalışma alanında denenecek.

## A6.2 — Gerçek zamanlı çarpışma önleme: ORCA (8 Aralık 2026)

- **Yöntem:** ORCA (Optimal Reciprocal Collision Avoidance) — van den Berg, J., Guy, S. J., Lin, M., Manocha, D. (2011). Reciprocal n-body collision avoidance. *Robotics Research: The 14th International Symposium ISRR*, Springer Tracts in Advanced Robotics, vol. 70, pp. 3–19. DOI: 10.1007/978-3-642-19457-3_1. (Künye kullanıcı tarafından verildi, 8 Aralık 2026.)
- **Neden ORCA:**
  1. Dağıtık ve karşılıklı: her İHA yalnızca komşunun konum/hızıyla kendi hızını seçer; kaçınmanın yarısını üstlenir (projenin merkezsiz fikriyle uyumlu).
  2. Hız komutu üretir: `fly_to` zaten hız komutu gönderiyor, kod yeniden yazılmadan araya katman olarak takılıyor.
  3. Tercih edilen hıza en yakın güvenli hızı seçer: tehlike yokken komut değişmez, tehlike geçince İHA kendiliğinden rotasına döner.
  4. Yerleşik ve yaygın (açık kaynak RVO2 kütüphanesi); velocity obstacle (VO) ailesinin, salınım sorununu gideren karşılıklı sürümü.
- **Uygulama:** `swarm_sim/avoidance.py` (sıfırdan yazıldı; yapı RVO2'deki computeNewVelocity / linearProgram1-3 akışını izler).
  - `AvoidingOffboard`: `fly_mission`'a verilen offboard nesnesinin önüne takılır. `set_velocity_ned` → ORCA → PX4; `set_position_ned` (hedefe son 0,5 m) ve `start/stop` aynen geçer.
  - `Board` + `track()`: her İHA'nın konumu/hızı MAVLink telemetrisinden (`position_velocity_ned`) 10 Hz okunur, veri seti koordinatına çevrilir, diğer İHA'ya verilir.
  - Görevi biten (Hold'daki) İHA "kaçınmıyor" işaretlenir; diğeri düzeltmenin tamamını üstlenir (share = 1).
  - 3B: İHA'lar küre; irtifa farkı dz iken yatay bileşik yarıçap sqrt((2r)² − dz²) (geometrik türetme, yeni parametre değil). İrtifa ayrımı (A6.1) ek katman olarak kalır.
  - `fly_multi`: varsayılan AÇIK; `--no-avoid` yalnızca karşılaştırma için. Uçuş öncesi 3B mesafe kontrolü artık **uyarı** verir, uçuşu engellemez (`--allow-close` kaldırıldı).
- **Parametreler (`params.py`):** Makale bunları problem bağımlı serbest parametre olarak bırakır; hepsi **bizim seçimimiz (simülasyon güvenlik ayarı)**.

  | Parametre | Değer | Gerekçe |
  |---|---|---|
  | `AVOID_RADIUS_M` (r) | 5,5 m | Bileşik 2r = 11 m = eşik 10 m + 1 m pay (PX4 takip hatası, telemetri gecikmesi; hız sınırının %6 aşıldığı ölçülmüştü, CLAUDE.md §13) |
  | `AVOID_TIME_HORIZON_S` (τ) | 10 s | a_max = 1 m/s² ile kaçınmaya erken başlamak için; benzetimde 5–15 s aynı sonucu verdi |
  | `AVOID_SYMMETRY_BREAK_RAD` | 0,05 rad | Tam kafa kafaya simetrik kilitlenmeyi kırmak için tercih edilen hızın hafif sağa dönüşü |
  | `SIM_MIN_SEPARATION_M` | 10 m | Değişmedi (A6.1) |

- **Uçuşsuz testler (`tests/test_avoidance.py`, nokta İHA, 10 Hz, ivme ≤ 1 m/s²):**
  - Aynı irtifa, kafa kafaya 60 m: kaçınmasız en kısa mesafe < 1 m; ORCA ile **11,0 m ≥ 10 m**, ikisi de hedefe ulaşıyor.
  - Dik kesişme: 11,0 m. Telemetri 0,2 / 0,5 s gecikmeli: ≥ 11,0 m. Hold'da bekleyen İHA: ≥ 10 m. dz = 5 m: ≥ 10 m.
- **Sınırlılıklar:**
  1. Telemetri tek yer istasyonu betiğinde paylaştırılıyor (İHA'lar arası doğrudan haberleşme yok); karar yine her İHA için ayrı hesaplanıyor.
  2. Hedefe son 0,5 m'de (konum tutma) ve iniş/kalkışta kaçınma yok.
  3. Kaçınma sırasında İHA tarama şeridinden sapar; o kısım şerit boyunca taranmamış olur (kapsama ölçümünde dikkate alınmalı).
  4. Benzetim nokta modeli; PX4 dinamiği Gazebo'da doğrulanmalı.

## A8 — Lider seçimi ve formasyon koruma (PLAN, 8 Aralık 2026; lider seçimi kodu A8.1, 12 Aralık 2026; formasyon kodu A8.2, 14 Aralık 2026)

Durum: **plan onaylandı (kullanıcı, 8 Aralık 2026); kod henüz yok.** Lider kalp atışı zaman aşımı: 1 s → 3 s → **5 s** (kullanıcı, 8 Aralık 2026; kaynaklı, aşağıda). Kullanıcı kararları (8 Aralık 2026): formasyon iki katmanlı (lider–takipçi + Reynolds kuralları); senaryo kalkış → formasyonla gidiş → dağılma ve CBBA görevleri → toplanma → formasyonla dönüş; lider seçim algoritmasıyla belirlenir, düşerse yeniden seçilir; formasyonda da ORCA açık.

### Kaynaklar (künyeler doi.org / Crossref kaydından doğrulandı, 8 Aralık 2026)

| Kısa ad | Künye | Kullanıldığı yer |
|---|---|---|
| Reynolds 1987 | Reynolds, C. W. (1987). Flocks, herds and schools: A distributed behavioral model. *ACM SIGGRAPH Computer Graphics* (SIGGRAPH '87), 21(4), 25–34. DOI: 10.1145/37402.37406 | Katman 2: ayrılma, hizalanma, bir arada kalma |
| Desai vd. 2001 | Desai, J. P., Ostrowski, J. P., Kumar, V. (2001). Modeling and control of formations of nonholonomic mobile robots. *IEEE Transactions on Robotics and Automation*, 17(6), 905–908. DOI: 10.1109/70.976023 | Katman 1: lider–takipçi formasyon |
| Garcia-Molina 1982 | Garcia-Molina, H. (1982). Elections in a distributed computing system. *IEEE Transactions on Computers*, C-31(1), 48–59. DOI: 10.1109/TC.1982.1675885 | Lider seçimi (Bully algoritması) |
| Bonabeau vd. 1996 | Bonabeau, E., Theraulaz, G., Deneubourg, J.-L. (1996). Quantitative study of the fixed threshold model for the regulation of division of labour in insect societies. *Proceedings of the Royal Society B*, 263(1376), 1565–1569. DOI: 10.1098/rspb.1996.0229 | Karşılaştırma: eşik tabanlı görev seçimi |
| van den Berg vd. 2011 | A6.2'deki ORCA künyesi | Her fazda son güvenlik katmanı |

Notlar:
- Reynolds 1987'nin 1998'de *Seminal Graphics* kitabında yeniden basımı var (DOI 10.1145/280811.281008); asıl kaynak olarak 1987 kullanılır.
- Künyeler doğrulandı; makalelerin **tam metni okunmadı**. Aşağıdaki "makaleden" denilen ayrıntılar (ör. Desai vd.'nin l-ψ denetleyicisi, Reynolds'ın kural sırası) PDF okunarak sayfa numarasıyla teyit edilmeli → **doğrulanmalı**.
- Desai vd. 2001 **tekerlekli (holonomik olmayan) yer robotları** için. Biz kavramı (takipçinin konumunun lidere göre "şekil değişkenleriyle" tanımlanması) alıyoruz; çok rotorlu İHA hız komutuyla her yöne gidebildiği için denetleyici basitleşir. Bu uyarlama tezde açıkça yazılacak.
- Bonabeau vd. 1996 böcek toplulukları için bir biyoloji modeli. İHA görev atamasına uyarlanmış bir kaynak (karşılaştırma deneyinde kullanılacak biçim) ayrıca taranacak → **doğrulanmalı**.

### Senaryo (fazlar)

| Faz | Ne olur | Formasyon | CBBA | ORCA |
|---|---|---|---|---|
| F0 Kalkış | Tüm İHA'lar kalkar, irtifa katmanlarına çıkar; **lider seçimi** yapılır | — | Atama hesaplanır (A6.1'deki gibi) | Açık (kalkış/iniş dikeyi hariç, A6.2 sınırlılığı) |
| F1 Formasyonla gidiş | Lider, kalkış noktasından tarama alanının giriş noktasına uçar; takipçiler formasyonu korur | **Açık** | — | Açık |
| F2 Dağılma + görev | Formasyon bırakılır; her İHA CBBA'dan aldığı şeritlere geçer | Kapalı | Açık (A5'te dinamik yeniden atama) | Açık |
| F3 Toplanma | Görevini bitiren İHA toplanma noktasına gider ve bekler; hepsi gelince formasyon yeniden kurulur | Kuruluyor | — | Açık |
| F4 Formasyonla dönüş | Lider kalkış noktasına döner; takipçiler formasyonda | **Açık** | — | Açık |
| F5 İniş | Tüm İHA'lar iner | — | — | Kapalı (dikey) |

- **Giriş noktası ve toplanma noktası:** Veri setinde yok. Öneri: giriş = CBBA atamasındaki ilk görevlerin ortalama giriş noktası; toplanma = tarama alanının kalkışa en yakın köşesi. → **bizim seçimimiz** (onaylandı). Gerekçe: giriş noktası İHA'ları ilk görevlerine kısa yoldan dağıtır; kalkışa en yakın köşe dönüş yolunu kısaltır.
- Görev katmanı formasyondan bağımsız kalır: formasyon yalnızca F1 ve F4'te, görev puanını değiştirmez. Projenin ana konusu (dağıtık görev paylaşımı) böylece korunur (CLAUDE.md §10, madde 9).
- **Ölçüm etkisi:** F1/F4 süresi görev tamamlama süresine dahil edilmez, ayrı raporlanır; Grøntved vd. 2023 ile karşılaştırma yalnızca F2 üzerinden yapılır.

### Formasyon: iki katman + ORCA

Her kontrol adımında (A6.2'deki 10 Hz döngüsü) takipçi için hız şöyle hesaplanır:

1. **Katman 1 — lider–takipçi (Desai vd. 2001 kavramı):** Takipçi i'nin hedefi `p_hedef = p_lider + R(ψ_lider) · d_i`. `d_i` liderin gövde ekseninde sabit ofset; `ψ_lider` liderin hareket yönü. Hız: `v_1 = v_lider + k_p · (p_hedef − p_i)`, `v_max` = 3 m/s ile sınırlı (Grøntved vd. 2023). Lider katman 1'i uygulamaz, kendi rotasını uçar.
2. **Katman 2 — Reynolds kuralları (Reynolds 1987):** Komşu İHA'lara göre:
   - ayrılma (separation): çok yakındaki komşudan uzaklaşma,
   - hizalanma (alignment): komşuların ortalama hızına yaklaşma,
   - bir arada kalma (cohesion): komşuların ortalama konumuna yönelme.
   `v_2 = w_s·v_ayrılma + w_a·v_hizalanma + w_c·v_bir_arada`.
3. **Birleştirme:** `v_tercih = v_1 + v_2` (v_max ile sınırlı) → ORCA'ya "tercih edilen hız" olarak verilir → ORCA güvenli hızı seçer → PX4'e gider.

Neden iki katman: Katman 1 formasyon **şeklini** belirler (hangi İHA nerede). Katman 2 şekil bozulduğunda (ör. ORCA bir İHA'yı ittiğinde, lider ani dönüş yaptığında) grubun dağılmadan yumuşak toparlanmasını sağlar. Reynolds'ın "ayrılma" kuralı yumuşak bir itme; **çarpışma garantisi ORCA'dadır**, ayrılma kuralı ona güvenlik payı katmaz.

Parametreler (kaynağı yok → hepsi **bizim seçimimiz**, kullanıcı 8 Aralık 2026'da onayladı; kodda "bizim seçimimiz" yorumuyla `params.py`'ye girecek):

| Parametre | Değer (bizim seçimimiz) | Kısa gerekçe |
|---|---|---|
| Formasyon şekli | 2 İHA: yan yana; 3+ İHA: V | Yaygın şekiller; kaynakla gerekçelendirilecek → doğrulanmalı |
| Ofset `|d_i|` | 15 m | ORCA birleşik yarıçapı 11 m (A6.2) + pay; formasyonda ORCA sürekli devreye girmesin |
| İrtifa | A6.1 ek'teki katmanlar (İHA başına +5 m) korunur | Kalkış/iniş güvenliği aynı kalsın |
| `k_p` | 0,5 1/s | Ofset hatası 2 s içinde yarıya insin; Gazebo'da ayarlanacak |
| `w_s, w_a, w_c` | 1,0 / 0,5 / 0,3 | Ayrılma en baskın (güvenlik), hizalanma formasyon yönünü korur, bir arada kalma en zayıf (lider–takipçi katmanı zaten toplar); Gazebo'da ayarlanacak |
| Komşuluk yarıçapı (Reynolds) | 30 m | Formasyon ofsetinin 2 katı |

### Lider seçimi

- **Algoritma:** Bully (Garcia-Molina 1982). Her İHA'nın bir önceliği var; en yüksek öncelikli canlı İHA lider olur. Lider kalp atışı (heartbeat) mesajı göndermeyi keserse, onu fark eden İHA seçim başlatır.
- **Öncelik ölçütü:** önce batarya yüzdesi, eşitlikte küçük İHA kimliği. Batarya modeli A5'te gelecek; o zamana kadar yalnızca kimlik kullanılır. → **bizim seçimimiz** (onaylandı). Gerekçe: dönüşü yönetecek liderin en uzun dayanacak İHA olması gerekir; kimlik eşitliği belirlenimci (her İHA aynı sonucu bulur) kılar.
- **Lider düşerse:**
  - F1/F4'te: yeni lider seçilir; takipçiler yeni liderin konumuna göre ofsetleri yeniden hesaplar (formasyondaki boş yer kapanır). Yeni lider rotaya kaldığı yerden devam eder.
  - F2'de: liderin rolü yalnızca toplanma/dönüş için gerekli olduğundan seçim yapılır, ama görev etkisi A5'in konusudur (düşen İHA'nın şeritleri CBBA ile yeniden paylaştırılır, K16).
- **Kalp atışı zaman aşımı:** **5 s** (kullanıcı kararı, 8 Aralık 2026). **Kaynaklı:** MAVLink Heartbeat/Connection Protocol belgesi (https://mavlink.io/en/services/heartbeat.html, 8 Aralık 2026'da okundu): "On RF telemetry links, components typically publish their heartbeat at 1 Hz and consider another system to have disconnected if four or five messages are not received." 1 Hz × 5 kayıp = 5 s (aralığın üst ucu: yanlış alarm, yani boşuna yeniden seçim, daha az).
  - Aynı belge: yayın hızı ve kayıp sayısı "kanala bağlıdır (MAVLink tanımlamaz)". Belgedeki değer radyo bağlantıları için tipik örnek; simülasyonda bağlantı UDP. Tezde bu ayrım yazılacak.
  - İsteğe bağlı: D5'te 3 s ile 5 s karşılaştırılabilir (yeniden seçim süresi ve yanlış alarm sayısı).
- **Haberleşme:** A9'a kadar seçim mesajları tek betik içinde (A6.2'deki `Board` gibi) aktarılır; bu sınırlılık A9'da MAVLink'e taşınır.
- **Not:** Bully tam bağlı ağ varsayar. İletişim kesintisi (A5) altında ağın bölünmesi iki lider doğurabilir; bu durum test edilecek ve tezde tartışılacak.

### A8.1 — Lider seçimi kodu (12 Aralık 2026; kod var)

Plandaki onaylı kararlarla yazıldı:
- Bully algoritması (Garcia-Molina 1982).
- Kalp atışı 1 Hz; 5 s duyulmazsa lider düşmüş sayılır (MAVLink Heartbeat belgesi).
- Öncelik şimdilik İHA numarası (küçük numara kazanır). Pil modeli gelince önce pil, eşitlikte numara; kod buna hazır.

**Kod:**
- `swarm_core/leader.py`: `BullyNode` (bir İHA'nın seçim durumu) ve `Swarm` (uçuşsuz sürücü).
- `swarm_core/comms.py`: ince mesaj arayüzü.
  - CBBA'nın haberleşmesi `network.py`'de graf üzerinden senkron turlarla yapılıyor; ayrı bir gönder/al arayüzü yok.
  - `Transport` (send / broadcast / receive) aynı graf biçimini ve aynı komşuluk kuralını (`network.neighbours`) kullanıyor.
  - A9'da aynı arayüzün MAVLink sürümü yazılınca lider seçimi değişmeden taşınır. CBBA'nın bu arayüze geçmesi A9'un işi; CBBA koduna dokunulmadı.
- `swarm_core/params.py`: `LEADER_HEARTBEAT_PERIOD_S` = 1 s, `LEADER_HEARTBEAT_TIMEOUT_S` = 5 s (ikisi de kaynaklı).
- Seçim bekleme süreleri: cevap 1 s, lider ilanı 2 s. Bully bir bekleme süresi varsayıyor ama değerini vermiyor. Bu değerler **bizim seçimimiz**, simülasyon ayarı, **doğrulanmalı**.

**Bizim uyarlamalarımız** (Garcia-Molina'nın ders kitabı özetinden farkı; makalenin tam metni okunmadı, doğrulanmalı):
1. Öncelik mesajlarda taşınır ve SEÇİM mesajı herkese gönderilir. Pil değişken olacağı için gerekli; kimlik sabitken sonuç klasik Bully ile aynı, yalnızca mesaj sayısı biraz artar.
2. Kendinden düşük öncelikli bir İHA'nın lider ilanını ya da kalp atışını duyan İHA seçim başlatır. Böylece birleşen ağ parçaları tek lidere iner. Garcia-Molina bölünmüş ağlar için ayrı bir "Invitation" algoritması öneriyor (doğrulanmalı); o yazılmadı.

**Ölçülen süreler** (uçuşsuz; 4 İHA, adım 0,1 s, mesaj gecikmesi 1 adım):

| Durum | Süre |
|---|---|
| İlk seçim (hepsi aynı anda açılır) | 1,2 s'de İHA-1 lider |
| Lider düşer | son duyulan kalp atışından 6,2 s sonra İHA-2 lider (5 s zaman aşımı + 1 s cevap bekleme + gecikme) |
| Eski lider geri gelir | 1,2 s'de liderliği geri alır |
| Ağ ikiye bölünür | 5,3 s sonra iki lider |
| Ağ yeniden birleşir | 0,9 s'de tek lider |

**Testler** (`tests/test_leader.py`, 11 test):
- Normal seçim (2, 4 ve 6 İHA).
- Pil önceliği.
- Lider düşünce 5 s dolmadan kimse seçim başlatmıyor; 5 s'den sonra yeni lider çıkıyor.
- Eski lider geri gelince devralıyor (Bully kuralı). Düşük öncelikli bir İHA geri gelince lider değişmiyor.
- Üç İHA aynı anda seçim başlatınca hiçbir anda iki lider olmuyor.
- **Ağ bölünmesinde iki lider çıkıyor** (bilinen sınırlılık, testte gösteriliyor).
- Mesaj katmanı düşmüş İHA'nın ve kesik bağlantının mesajını iletmiyor.

#### Etkileşimler ve sınırlar (neyi kapsamıyor)
- **Ağ bölünmesi iki lider doğurur.**
  - Bully tam bağlı ağ varsayar. Bölünen her parça 5 s sonra kendi liderini seçer; ağ birleşene kadar iki lider kalır.
  - Bu sürede formasyon (F1/F4) iki ayrı gruba ayrılabilir.
  - Ağ birleşince tek lidere iniliyor, ama bu bizim ekleme kuralımızla; Garcia-Molina'nın Invitation algoritması değil.
  - A5'teki iletişim kesintisi deneylerinde ölçülecek.
- **Eski lider geri gelince liderlik el değiştirir.** Bully kuralı gereği daha yüksek öncelikli İHA her döndüğünde devralır. Bağlantısı gidip gelen bir İHA liderliği sık sık değiştirebilir. Bunu önleyecek bir kural (ör. kararlılık süresi) yok.
- **Düşük öncelikli İHA'lar seçim sırasında kısa bir süre "lider yok" görüyor.** Formasyon kodu bu ara durumu ele almalı (A8.2).
- **Lider seçimi henüz uçuşa bağlı değil.**
  - `fly_multi` ve `fake_mission` bunu kullanmıyor.
  - Formasyon (A8.2) ve fazlar (F0–F5) henüz yok.
  - Lider seçimi şu an yalnızca uçuşsuz testlerde çalışıyor.
- **Haberleşme gerçek değil.**
  - Mesajlar tek bir Python süreci içinde aktarılıyor; gecikme sabit 1 adım, paket kaybı yok.
  - Gerçek MAVLink/UDP'de gecikme ve kayıp değişken. Bekleme süreleri (1 s / 2 s) orada yeniden değerlendirilmeli (A9).
- **CBBA ile ortak katman yalnızca graf düzeyinde.**
  - CBBA hâlâ kendi senkron turlarını `network.run_round` ile yapıyor; mesajları `comms.Bus` üzerinden geçmiyor.
  - İkisi aynı graf biçimini kullandığı için A5'teki bağlantı kesintileri ikisine de aynı biçimde uygulanabilir.
  - Tek taşıyıcıya geçiş A9'da.
- **Lider seçiminin CBBA'ya etkisi yok.** CBBA lidersiz; lider yalnızca formasyon ve toplanma/dönüş için. Liderin düşmesi görev atamasını değiştirmez. Düşen İHA'nın görevlerinin yeniden paylaştırılması A5'in konusu.
- **Kötü niyetli ya da yanlış öncelik bildiren İHA (Bizans hatası) kapsam dışı.**

### A8.2 — Formasyon kodu (14 Aralık 2026; kod var, Gazebo'da henüz uçulmadı)

**Senaryo** (plan fazları F0–F2; toplanma ve dönüş şimdilik yok):
1. Kalkış ve irtifa katmanları.
2. Lider seçimi: A8.1'deki `leader.py` (Bully).
3. **Kurulum:** Lider bekler, takipçiler formasyondaki yerlerine geçer. Her takipçinin hatası 1 m'nin altına inince kurulum bitmiş sayılır.
4. **Gidiş:** Lider engelden kaçan geçiş yoluyla alanın giriş noktasına uçar; takipçiler formasyonda izler.
5. **Dağılma:** Lider girişe varınca formasyon bırakılır; her İHA CBBA görevlerine bulunduğu yerden başlar.

**Kararlar** (plandaki onaylı değerler `params.py`'de, "bizim seçimimiz"):
- Ofset 15 m.
- k_p = 0,5.
- Reynolds katsayıları w_s / w_a / w_c = 1,0 / 0,5 / 0,3.
- Komşuluk yarıçapı 30 m.
- ORCA son katman olarak açık.
- Giriş noktası = her İHA'nın ilk görevinin giriş noktalarının ortalaması.

**Kod:**
- `swarm_sim/formation.py`: hesap fonksiyonları + uçuşsuz benzetim (`python -m swarm_sim.formation`).
- `swarm_sim/formation_flight.py`: PX4 tarafı.
- `swarm_sim/fly_multi.py --formation`.
- `swarm_core`'a yalnızca parametreler eklendi; CBBA koduna dokunulmadı.

**Plandan sapmalar ve eklemeler** (benzetimde görülen sorunlar yüzünden; hepsi bizim seçimimiz):
1. **Formasyon yönü (ψ) liderin hızından değil, liderin izlediği rota ayağından alınıyor.**
   - Kurulumda ORCA lideri itince hızdan alınan yön dönüyordu ve formasyon yanlış yöne kuruluyordu (gidişte 30 m hata).
   - Lider bu yönü bildiriyor; A9'da kalp atışı mesajıyla taşınabilir.
2. **Reynolds kuralları formasyona göre ayarlandı.**
   - Ayrılma yalnızca 15 m'den yakınken çalışıyor.
   - Bir arada kalma, komşuların ortalamasına değil formasyondaki yerlere göre çekiyor.
   - Böylece formasyon tam kurulduğunda bu katman sıfır ve şekli bozmuyor (testle gösterildi). Asıl Reynolds kuralı 15 m'lik ofseti sürekli daraltırdı.
3. **Takipçilere engel kısıtı her zaman açık.** A6.4'te kısıt yalnızca ORCA devredeyken ekleniyordu. Takipçinin formasyondaki yeri bir engelin içine düşebiliyor ve takipçinin planlanmış bir yolu yok.
4. **Takipçinin yerine düz yol engele çarpıyorsa engelin etrafından dolaşıyor.** A6.5'teki yöntemle, dolaşma yolu saniyede bir yeniden hesaplanıyor.
5. **Takipçilere yer en yakınlığa göre veriliyor** (şekil ve aynası denenir). Lider düşünce takipçi yeni liderin önünden karşıya geçmek zorunda kalmıyor; önceki kuralla varışa kadar yetişemiyordu.
6. **Lider alanın dışındaysa** (kalkışta ORCA itmesi) yol önce alanın içindeki en yakın noktaya bağlanıyor. Yol planlayıcı alan dışından yol bulamıyor.

**Uçuşsuz benzetim sonuçları** (nokta İHA, adım 0,1 s, irtifa katmanları 5 m; açık alanda giriş (60, 80); AC10'da 8 görevlik CBBA örneğinin girişi (30,8, 67,5) — *hatalı hesap, doğrusu (26,13, 64,79); güncel tablo A8.2b'de*):

| Durum | Kurulum biter (s) | Varış (s) | Gidişte en büyük hata (m) | Varışta hata (m) | En yakın 3B mesafe: bütün / gidiş (m) | Engel içine giriş (m) | ORCA gidişte (adım) |
|---|---|---|---|---|---|---|---|
| Açık alan, 2 İHA | 12,4 | 50,4 | 0,98 | 0,23 | 5,84 / 15,76 | 0 | 1 / 760 |
| Açık alan, 3 İHA | 18,4 | 56,1 | 0,97 | 0,30 | 5,84 / 15,55 | 0 | 12 / 1131 |
| Açık alan, 4 İHA | 29,0 | 66,6 | 0,99 | 0,39 | 5,83 / 15,62 | 0 | 6 / 1504 |
| Açık alan, 3 İHA, lider gidişin 10. s'sinde düşer | 18,4 | 65,9 | 0,97 (düşmeden önce) | 1,46 | 5,84 / 15,55 | 0 | 59 / 1425 |
| AC10 engelli, 2 İHA | 15,2 | 56,3 | 24,55 | 24,41 | 5,84 / 15,47 | 0 | 58 / 822 |
| AC10 engelli, 3 İHA | 17,6 | 59,6 | 13,27 | 13,29 | 5,84 / 15,66 | 0 | 97 / 1260 |

**Sonuçların yorumu:**
- **Lider düşünce:** Yeni lider (İHA-2) 5,9 s sonra seçildi (5 s kalp atışı zaman aşımı + seçim).
- **5,84 m:** Kalkıştaki aralık (yatay 3 m, irtifa farkı 5 m). Bütün uçuşta bundan yakına gelinmedi.
- **AC10'daki büyük hata:** Lider engellerin arasından geçerken takipçinin yeri engelin öbür yanına düşüyor ve takipçi engelin etrafından dolaşıyor.
  - Açık bölümlerde hata 1,5 m'nin altında; büyük hata engellerin yanında ve varışa doğru oluşuyor.
  - Güvenlik korunuyor: engel içine giriş yok, İHA'lar arası en az 15 m.

**ORCA etkileşimi:**
- **Normal formasyonda ORCA nadiren devrede.** Ofset 15 m, ORCA'nın yatay mesafesinden (5 m irtifa farkında ~9,8 m) büyük. Gidişte adımların %1'inden azında devreye giriyor.
- **ORCA'nın asıl devreye girdiği yer kurulum.** İHA'lar 3 m arayla kalkıyor ve yerlerine geçerken birbirine yaklaşıyor.
- **Formasyon güvensiz bir yer isterse ORCA baskın çıkıyor.** Ofset bilerek 6 m yapılınca:
  - ORCA takipçide sürekli devrede ve mesafe 5,84 m'nin altına inmiyor.
  - Formasyon kurulamıyor; uçuşta 90 s sonra adım hata verir.
  - Testle gösteriliyor.

**Testler** (`tests/test_formation.py`, 14 test):
- Şekil geometrisi.
- Mükemmel formasyonda katman 2'nin sıfır olması.
- Reynolds kuralları tek komşuyla.
- Lider değişince takipçinin aynı tarafta kalması.
- Açık alanda 2/3/4 İHA.
- ORCA etkileşimi (iki test).
- Lider düşmesi.
- AC10'da engel ve mesafe güvenliği (2/3 İHA).
- Alan dışından yol.
- `formation_flight`'ın sahte PX4 ile uçtan uca çalışması: lider seçimi, kurulum, gidiş, lider girişte, takipçi 15 m yanında.

**Gazebo komutu** (2 İHA; Terminal 0–4 CLAUDE.md §15'teki CBBA uçuşuyla aynı):
```bash
cd ~/suruiha && source .venv/bin/activate
python -m swarm_sim.fly_multi ~/suruiha/scenarios/AC10_0000.json --cbba corrected --tasks 1 2 3 4 25 44 43 41 --formation
```

**Uçuşta beklenen:**
1. "5a. Lider secimi": İHA-1 lider.
2. "5b-5c": İHA-2 liderin yanına geçer, "Formasyon kuruldu" yazar, ardından alana gidiş başlar.
3. Giriş noktası (26,13, 64,79) — A8.2'de yazılan (30,8, 67,5) hatalıydı, bkz. A8.2b. A8.2b'den sonra dar geçitte tek sıraya geçilir.
4. "5. Gorevler": her İHA görevlerine bulunduğu yerden başlar.

#### Etkileşimler ve sınırlar (neyi kapsamıyor)
- **Engelli alanda katı formasyon bozuluyor.** *(A8.2b'de tek sıra geçişiyle ele alındı.)*
  - 15 m'lik formasyon AC10'daki engellerin arasından geçemiyor; takipçi dolaşıyor ve formasyon hatası 13–25 m'ye çıkıyor.
  - Formasyonun genişliğini daraltmak ya da yolu engelden uzak seçmek gibi bir uyarlama yok.
  - Formasyonun anlamlı olduğu yer açık alan (kalkıştan alana gidiş).
- **Kurulum ORCA ile çatışabilir.** Ofset ORCA mesafesinden küçük olsaydı kurulum hiç bitmezdi. 15 m'de sorun yok, ama irtifa katmanları değişirse (ör. irtifa farkı 0) ORCA mesafesi 11 m'ye çıkar ve pay azalır.
- **Ön kontrol formasyonu bilmiyor.** *(A8.2b'de CBBA ve uçuş öncesi kontroller dağılma noktasından; çizim hâlâ kalkıştan.)*
  - CBBA ataması kalkış noktalarına göre yapıldı; görevler giriş noktası çevresinden başlıyor. Bu fark atamaya yansımıyor.
  - Uçuş öncesi mesafe kontrolü (`check_phases`) ve rota çizimi de formasyonu ve görevlere yeni başlangıç noktasından geçişi bilmiyor.
- **Takipçinin ileri yöndeki hata payı yok.** Takipçi en fazla v_max hızla gidebiliyor; lider de v_max ile uçarken takipçi geride kalırsa yetişemiyor.
  - Benzetimde açık alanda sorun olmadı (hata < 1 m).
  - Dönüşlerde dıştaki takipçi daha hızlı gitmesi gerektiği için geride kalabilir. Lider her rota köşesinde durduğu için etkisi küçük.
- **Lider düşmesi yalnızca benzetimde denendi.** `fly_multi`'de bir İHA'nın hatası bütün uçuşu durduruyor (mevcut güvenlik davranışı). Takipçi tarafında "lider yok → yerinde bekle" kuralı var, ama uçuşta denenmedi.
- **Yalnızca 2 İHA uçuşu var.** `fly_multi` iki İHA için yazılmış; 3+ İHA (V şekli) yalnızca benzetimde. *(A8.3'te N İHA'ya genelleştirildi.)*
- **Toplanma (F3) ve formasyonla dönüş (F4) yok.**
- **`fake_mission` (uçuşsuz Gazebo çizimi) formasyonu göstermiyor.** *(A8.2c'de `--formation` eklendi.)*
- **Haberleşme tek betik içinde.** Konum ve hız Board'dan, lider seçimi `comms.Bus`'tan geliyor. A9'da MAVLink'e taşınacak.
- **Formasyon süresi görev tamamlama süresine dahil değil** (plan: F1 ayrı raporlanır). Grøntved karşılaştırması yalnızca F2 üzerinden.
- **Formasyon CBBA'yı etkilemiyor.** Formasyon yalnızca gidişte; görev puanı ve atama değişmiyor. Projenin ana konusu dağıtık görev paylaşımı olarak kalıyor.

### A8.2b — Dar geçitte tek sıra ve formasyonu bilen CBBA (14 Aralık 2026; kod var, Gazebo'da henüz uçulmadı)

Kullanıcı isteği: A8.2'de yan yana (15 m) formasyon AC10 engellerinin arasından geçemiyordu (hata 13–25 m). İki düzeltme: (1) dar geçitte tek sıra, açıkta yan yana; (2) `--formation` açıkken CBBA başlangıç noktası = dağılma noktası.

**Düzeltme (A8.2 tablosu için):** A8.2 tablosunda AC10 girişi (30,76, 67,5) yazıldı. Bu hatalı hesaptı: İHA-2'nin ilk görevi görev 1 (ters), görev 2 değil. Uçuşun kullandığı giriş (26,13, 64,79). Aşağıdaki tablo doğru girişle.

#### Kaynak (formasyon değişimi)
- **Desai, Ostrowski, Kumar 2001** (IEEE T-RA 17(6) 905–908, DOI 10.1109/70.976023). Özet: *"maintaining a desired formation and changing formations when required ... the coordination of transitions between any two formations"*. Formasyonu "kontrol grafiği" H ile tanımlar; formasyon değişimi = bir kontrol grafiğinden ötekine geçiş.
- **Das, Fierro, Kumar, Ostrowski, Spletzer, Taylor 2002** (IEEE T-RA 18(5) 813–825, DOI 10.1109/TRA.2002.803463). Özet: *"a paradigm for switching between simple decentralized controllers that allows for changes in formation"*.
- **Doğrulama düzeyi:** Özetler OpenAlex kaydından okundu (14 Aralık 2026). **Tam metinler okunmadı.** Bu yüzden kaynaklardan aldığımız yalnızca kavram: "engel varken formasyon gerektiğinde değiştirilir, geçiş iki formasyon arasında denetleyici değiştirerek yapılır". Aşağıdaki geçiş kuralı ve eşikler **bizim seçimimiz**; makalelerdeki kuralla aynı olduğu iddia edilmiyor (doğrulanmalı).
- Bizim karşılığımız: iki "kontrol grafiği" — **yan** (takipçi liderin yanındaki yere bağlı, A8.2) ve **sıra** (takipçi liderin izinde k·15 m geride, tek sıra).

#### Geçiş kuralı ve eşikler
- **Koridor kontrolü:** Liderin önündeki yol 1 m aralıkla örneklenir. Her örnek noktada lider ile yan yerdeki takipçi arasındaki doğru parçası, 0,92 m büyütülmüş engellere (A6.3 payı, `params.OBSTACLE_INFLATE_M`, Lozano-Pérez 1983) değiyorsa "yan yana sığmıyor". Koridor genişliği böylece dolaylı ölçülür: engel, lider–takipçi bandına (15 m) girerse koridor formasyondan dar demektir.
- **yan → sıra:** Önde **LOOKAHEAD ≈ 23,2 m** içinde sığmayan nokta varsa.
  - Gerekçe: takipçinin 15 m geri düşmesi a_max = 1 m/s² ile en az 2·√(15/1) ≈ 7,7 s sürer (hızlan–yavaşla). Bu sürede lider v_max = 3 m/s ile ≈ 23 m ilerler [G §V hareket modeli]. Geçit bu mesafeden yakınsa geçiş geçide yetişmez.
- **sıra → yan:** Önde **2 × LOOKAHEAD ≈ 46,5 m** boyunca yan yana sığıyorsa. Kalan yol bundan kısaysa tek sırada kalınır.
  - Gerekçe: histerezis (iki mod arasında sık gidip gelme olmasın) ve geri dönüşten hemen sonra yeniden geçide girmemek. 2 katı **bizim seçimimiz**.
- **Kontrol sıklığı:** saniyede bir (dolaşma noktasıyla aynı, test ayarı).
- **Geçişte lider yavaşlar:** formasyon hatası 1 m'den büyükken lider en çok v_max/2 = 1,5 m/s (**bizim seçimimiz**). Neden: takipçi lider v_max'la giderken yetişemiyordu (A8.2 sınırı).
- **Lider önceliği (ORCA):** Formasyonda lider ORCA uygulamaz; takipçiler lideri "kaçınmayan" komşu sayar ve kaçınma payının tamamını üstlenir (A6.2'deki kaçınmayan komşu kuralı). Neden: tek sırada takipçi liderin hemen arkasında; ORCA iki tarafa paylaştırınca lider rotadan itiliyor ve 3 İHA'da geçitte tıkanma oldu (benzetimde 186 s'de varış, hata 6 m). Kural sonrası 57,8 s, 0,66 m.
- **Tek sıra hedefi:** Liderin uçtuğu yol saklanır (`Trail`, 0,5 m aralık); k. takipçinin hedefi bu yolda k·15 m geride, ileri besleme = |v_lider| · iz yönü. Böylece takipçi liderle aynı yolu izler (engelden kaçan yol).

#### Benzetim sonuçları (AC10, giriş (26,13, 64,79); eski = A8.2 kodu aynı girişle)

| Durum | Kod | Süre yan / sıra (s) | Geçiş süresi (s) | Geçiş dışı en büyük hata yan / sıra (m) | Gidişte en büyük hata (m) | Varışta hata (m) | Varış (s) | En yakın 3B, gidiş (m) | Engel içi (m) | Gidişte ORCA (adım) |
|---|---|---|---|---|---|---|---|---|---|---|
| AC10, 2 İHA | eski (A8.2) | yalnız yan | – | – | 22,75 | **22,85** | 49,2 | 15,47 | 0 | 42 / 680 |
| AC10, 2 İHA | yeni (A8.2b) | 13,1 / 26,3 | 10,9 | 5,58 / 2,55 | 21,22 | **1,14** | 55,3 | 12,97 | 0 | 29 / 788 |
| AC10, 3 İHA | eski (A8.2) | yalnız yan | – | – | 11,63 | **10,94** | 52,3 | 15,66 | 0 | 72 / 1041 |
| AC10, 3 İHA | yeni (A8.2b) | 15,8 / 23,8 | 10,1 | 6,18 / 2,10 | 22,05 | **0,66** | 57,8 | 12,85 | 0 | 183 / 1188 |
| Açık alan, 2 İHA | yeni | 36,7 / 0 | – | 0,98 / – | 0,98 | 0,29 | 49,7 | 15,71 | 0 | 0 |
| Açık alan, 3 İHA | yeni | 36,6 / 0 | – | 0,97 / – | 0,97 | 0,31 | 58,7 | 15,50 | 0 | 0 |
| Açık alan, 4 İHA | yeni | 36,6 / 0 | – | 1,00 / – | 1,00 | 0,41 | 70,0 | 15,61 | 0 | 0 |

- "Geçiş süresi": mod değiştikten sonra hatanın yeniden 1 m'nin altına inmesine kadar geçen süre. "Gidişte en büyük hata" geçiş anını da içerir: yan → sıra anında hedef 15 m'den fazla sıçrar (yandan arkaya), bu yüzden ~21 m. Bu bir hata değil, hedefin değişmesi.
- **Sonuç:** AC10'da formasyon artık girişe **bozulmadan** varıyor (varışta hata 22,9 → 1,1 m; 10,9 → 0,7 m). Bedeli: varış 6 s geç (geçişte lider yavaşlıyor) ve İHA'lar arası en yakın mesafe 15,5 → 13,0 m (tek sırada takipçi arkada, irtifa farkı 5 m; ORCA sınırının üstünde).
- **Geçiş dışı yan hatası 5,6–6,2 m:** İlk rota köşesinde (geçitten önce) dış taraftaki takipçi geride kalıyor. Açık alanda (tek ayak) bu yok.
- AC10'da geçit girişe kadar sürdüğü için **yan yanaya dönüş AC10'da görülmüyor.** Dönüş, yapay bir geçitle (12 m aralık, x = 60–80 m, giriş (170, 0)) gösterildi: 2 İHA'da yan → sıra (10,8 s) → yan (19,6 s), 3 İHA'da 9,8 s / 22,9 s; geçişler dışında hata ≤ 1,02 m, engel içine giriş yok.

#### Formasyonu bilen CBBA (madde 2)
- **Dağılma noktası:** Lider (İHA-1, Bully'de küçük numara) giriş noktasında. Takipçi girişteki moda göre: yan → son rota ayağının yönüne göre 15 m yanda; sıra → liderin yolunda 15 m geride. Girişteki mod, geçiş kuralı yol boyunca uygulanarak bulunur (`formation.dispersal_points`). AC10 örneğinde: İHA-1 (26,13, 64,79), İHA-2 (19,53, 51,32), tek sıra. Benzetimdeki gerçek varış konumu bundan < 1,5 m farklı (test).
- **Döngü sorunu:** Giriş noktası atamaya bağlı (ilk görevlerin ortalaması, plan A8), dağılma noktası da girişe bağlı. Sabit nokta yinelemesi (atama → giriş → dağılma → atama ...) denendi; AC10 8 görevde **salınıyor**, yakınsamıyor (4 yinelemede 4 farklı giriş).
- **Kural (bizim seçimimiz):** tek geçiş. (1) Kalkış noktalarından CBBA → giriş noktası **sabitlenir**. (2) Dağılma noktaları hesaplanır. (3) CBBA dağılma noktalarından yeniden çalışır; uçulan atama budur. Formasyon (1)'deki girişe uçar. Böylece CBBA'nın varsaydığı başlangıç ile uçuştaki başlangıç aynı. CBBA'nın iç koduna dokunulmadı (`cbba_assign.plan_cbba_formation` yalnızca `starts` girdisini değiştirir; test: sonuç düz `plan_cbba(dağılma noktaları)` ile aynı).
- **Karşılaştırma** (AC10, 8 görev, corrected, kapasite 1200 s). "Dönüşsüz": rota süresinden başlangıca dönüş ayağı çıkarılmış (uçuşta dönüş yok). Puan: CBBA'nın amaç fonksiyonu (indirimli ödül toplamı, λ = 0,95).

| Atama | Başlangıç | İHA-1 görevleri | İHA-2 görevleri | Rota süresi İHA-1 / İHA-2 (s, dönüş dahil) | Dönüşsüz (s) | Toplam puan |
|---|---|---|---|---|---|---|
| Eski (kalkıştan) | kalkış | 25, 44, 43, 41 | 1ᵗ, 2ᵗ, 4, 3 | 161,1 / 116,1 | 127,6 / 77,4 | 1,426 |
| Eski (kalkıştan) | dağılma (uçuşta gerçekte olan) | aynı | aynı | 126,1 / 92,7 | 110,6 / 66,0 | 2,891 |
| Yeni (dağılmadan) | kalkış (karşılaştırma için) | 44, 25, 43ᵗ, 41ᵗ | 1ᵗ, 2ᵗ, 3ᵗ, 4ᵗ | 172,5 / 114,3 | 134,2 / 76,0 | 1,334 |
| **Yeni (dağılmadan)** | **dağılma (uçulacak)** | 44, 25, 43ᵗ, 41ᵗ | 1ᵗ, 2ᵗ, 3ᵗ, 4ᵗ | 126,4 / 91,2 | 111,2 / 64,6 | **3,034** |

ᵗ = görev veri setine göre ters yönde uçulur.

- **Atama değişti:** İHA-1'de görev sırası (44 önce), İHA-2'de görev 3–4 sırası ve 3 görevin yönü değişti. Görev kümesi (kim hangi görevleri alıyor) aynı kaldı.
- **Rota süreleri neredeyse aynı:** Dağılma noktasından uçulunca eski ve yeni atama arasında fark ≤ 1,5 s (en uzun dönüşsüz rota 110,6 → 111,2 s, 0,6 s uzun). Toplam puan %5 yüksek (2,891 → 3,034): CBBA puanı (erken bitirilen görev daha değerli) en büyüklüyor, en uzun rotayı (makespan) değil (Choi 2009; A6 notu).
- **Asıl kazanç tutarlılık:** Eskiden CBBA kalkıştan (0, 0) uçulacağını varsayıyordu (rota 161,1 s); gerçekte İHA'lar görevlere girişten başlıyor. Artık CBBA'nın rota süresi, kapasite kontrolü ve uçuş öncesi mesafe kontrolü gerçekte uçulacak başlangıçla hesaplanıyor.
- Çıktıda `fly_multi --formation` iki atamayı da yazdırır; atama değiştiyse "[ATAMA DEGISTI]" satırı çıkar. `run.json`'a `formation_plan` (giriş, dağılma noktaları) yazılır.

**Testler** (`tests/test_formation.py`, +10 test, toplam 24): koridor algılama; izde 15 m geri nokta (köşe dahil); geçiş kuralı ve histerezis; yapay geçitte yan → sıra → yan (2/3 İHA); açık alanda geçiş yok; AC10'da tek sırada varış (hata < 1,5 m, 2/3 İHA); dağılma noktası ≈ benzetimdeki varış; formasyonlu CBBA = dağılma noktalarından düz CBBA çağrısı ve atamanın değiştiği.

**Uçuşta beklenen** (komut A8.2 ile aynı, `--formation`): CBBA iki atamayı yazdırır; giriş (26,13, 64,79). Gidişte "Formasyon: yan yana", ~engellere yaklaşınca "Formasyon: tek sira (dar gecit)". İHA-2 girişte (19,5, 51,3) civarında olur ve görevlerine oradan başlar.

#### Etkileşimler ve sınırlar (neyi kapsamıyor)
- **Eşikler kaynaksız.** Bakış mesafesi (23,2 m) hareket modelinden türetildi; histerezis katsayısı 2, geçişte lider hızı v_max/2 ve kontrol sıklığı 1 s bizim seçimimiz. Desai 2001 / Das 2002'nin tam metnindeki geçiş kuralıyla karşılaştırılmadı (doğrulanmalı).
- **Koridor genişliği dolaylı ölçülüyor.** Gerçek koridor genişliği hesaplanmıyor; "lider–yan yer bandı engele değiyor mu" bakılıyor. Takipçinin yeri sağ ya da solsa yalnızca o taraf kontrol edilir; karşı taraf açıksa aynayı (sol yer) denemek yok.
- **Yalnızca iki şekil:** yan yana (V) ve tek sıra. Ara genişlik (ofseti daraltmak) yok. 3+ İHA'da V'nin bir kolu engele değerse hepsi tek sıraya geçer.
- **Geçiş anında hata sıçrıyor** (hedef yandan arkaya ~21 m yer değiştiriyor) ve ~10 s'de 1 m'nin altına iniyor. Bu sürede formasyon "yok" sayılmalı.
- **Lider önceliği ORCA'nın simetrisini bozuyor.** Lider takipçilerden kaçınmıyor; takipçi kaçınamazsa (ör. takipçi engel ile lider arasında sıkışırsa) güvenlik takipçinin kaçınmasına kalıyor. Benzetimde en yakın mesafe 12,85 m (gidiş), sorun görülmedi. Kurulum ve gidiş dışında (görev aşaması) ORCA eskisi gibi simetrik.
- **Formasyonlu CBBA tek geçiş.** Giriş noktası kalkıştan atamayla sabitleniyor; yeni atamanın ilk görevleri bu girişin ortalaması olmayabilir (AC10 örneğinde yeni atamanın girişi (50,28, 66,29) olurdu). Sabit nokta yinelemesi salındığı için kullanılmadı.
- **Dağılma noktası tahmin.** Lider = İHA-1 varsayılıyor (Bully, eşit pil). Uçuşta lider değişirse (İHA-1 düşerse) CBBA'nın varsaydığı başlangıç tutmaz; atama yeniden yapılmıyor. Benzetimdeki gerçek varış < 1,5 m farklı.
- **`fake_mission` ve `live_markers` formasyonu bilmiyor:** çizilen rota hâlâ kalkıştan başlıyor (başlangıç noktası `send_assignment`'ta kalkış). *(A8.2c'de düzeltildi.)*
- **CBBA'nın iç kodu ve D7 deneyleri değişmedi**; D7 formasyonsuz.

### A8.2c — Gazebo çizimi `--formation` uçuşuna uyumlu (14 Aralık 2026; uçuşsuz denendi, Gazebo'da görülmedi)

Kullanıcı isteği: (1) liderin formasyonla gidiş yolu ayrı çizgi, (2) CBBA görev rotaları dağılma noktalarından, (3) şekil değişince live_markers terminalinde ve mümkünse Gazebo'da kısa yazı. Var olan çizimler değişmedi.

- **Arayüz (A0.0.5'e ek, isteğe bağlı):** yeni mesaj türü `formation` (`swarm_sim/mission_events.py`):
  - `event: "path"`: lider kimliği + gidiş yolu (liderin o anki konumu dahil, `formation.leader_path`). Lider yolu planlayınca bir kez gönderilir (`formation_flight.leader_leg`).
  - `event: "mode"`: `"yan"` / `"sira"` + liderin o anki konumu. Şekil değişince gönderilir (`formation_flight._update_mode`; ilk şekil de).
  - Eski alıcılar bu türü "bilinmeyen mesaj" diye uyarıp geçer; eski mesajlar değişmedi.
- **(1) Gidiş yolu:** lider renginin açık tonunda (`FORMATION_PATH_LIGHTEN` 0,35), **noktalı** (0,4 m çizgi / 0,8 m boşluk) ve görev rotasından kalın (0,35 m). Görev rotası kesik (1 m / 0,6 m, 0,2 m) olarak kaldı. Kimlik: İHA aralığında `+51` (rota `+50`'nin yanı).
- **(2) Görev rotaları dağılma noktasından:** `fly_multi --formation` atama mesajındaki `start`'ı dağılma noktalarıyla gönderir (A8.2b'deki `formation_plan`). Formasyonsuz uçuşta `start` eskisi gibi kalkış noktası.
- **(3) Şekil yazısı:**
  - Terminal: live_markers `>>> Formasyon: TEK SIRA (dar gecit) (lider IHA 1, (8.5, 22.8))` satırını yazar.
  - Gazebo: değişimin olduğu yerde zemine "YAN YANA" (beyaz) / "TEK SIRA" (sarı) yazısı, 2,5 m harf. Eski yazılar kalır; değişimlerin nerede olduğu görünür. Aynı şekil tekrar bildirilirse yeni yazı çıkmaz.
  - **Neden işaretçinin TEXT türü değil:** Gazebo Harmonic ogre2 ile çiziyor; gz-rendering'de yazı nesnesi (`OgreText`) yalnızca ogre1 kütüphanesinde var (`strings` ile sembol kontrolü). TEXT işaretçisinin görünmeyeceği tahmin ediliyor; **denenmedi.** Bunun yerine harfler çizgi parçalarıyla (4 × 6 ızgara, `swarm_viz/label.py`) zemine üçgen listesi olarak çizilir.
- **Uçuşsuz deneme:** `python -m swarm_viz.fake_mission --two --cbba corrected --tasks 1 2 3 4 25 44 43 41 --formation`. CBBA dağılma noktalarından çalışır, gidiş `formation.simulate` ile hesaplanır ve 4 kat hızlı oynatılır (test ayarı `FAKE_FORMATION_SPEEDUP`). Sonra görev olayları gelir. 14 Aralık'ta gerçek UDP üzerinden bir dinleyiciyle (MissionView) denendi: 22 çizim isteği, uyarı yok; yazılar (0,0, −1,2)'de YAN YANA ve (8,5, 22,8)'de TEK SIRA. **Gazebo açık değildi; görüntü kullanıcı tarafından kontrol edilmeli.**
- **Testler** (`tests/test_formation_viz.py`, 6 test; `test_formation.py` uçtan uca testine mesaj kontrolü eklendi): mesaj biçimi ve hatalı şekil; yazı parçalarının kutu içinde kalması ve bütün harflerin tanımlı olması; MissionView istekleri (tekrar eden şekilde yazı yok); işaretçi kimliklerinin çakışmaması ve yeni atamada silinmesi; fake_mission uçtan uca (sıra: atama → kalkış → yol → şekiller → görevler; `start` = dağılma noktası); `--formation`'ın yalnız `--two --cbba` ile çalışması.

#### Etkileşimler ve sınırlar (neyi kapsamıyor)
- **Gazebo'da görülmedi.** Renk, kalınlık ve yazı boyutu sabit kamerada denenmeden seçildi (görselleştirme ayarı); okunmazsa `viz_config` "Formasyon" bölümünden değiştirilir.
- **Yalnızca liderin yolu çiziliyor.** Takipçinin formasyondaki gerçek yolu canlı izde (iz şeridi) görünür; planlanmış bir takipçi yolu yok.
- **Yol uçuş başında bir kez gönderiliyor.** Gidişte lider değişirse (lider düşerse) yeni liderin yolu gönderilmiyor; `formation_flight` yolu da yeniden planlamıyor (A8.2 sınırı).
- **Dağılma noktası tahmin** (A8.2b): görev rotasının başı (İHA-2 için (19,5, 51,3)) İHA'nın gerçek varış konumundan ~1 m farklı olabilir; rota çizgisi o noktadan başlar.
- **Yazı yönü sabit** (+x boyunca, kamera güneyden bakıyor). Kamera döndürülürse yazı ters ya da yan görünebilir.
- **fake_mission'daki gidiş benzetimden**, PX4 dinamiği yok; zamanlar 4 kat hızlı.
- **`live_markers` kapanınca** formasyon çizimleri de silinir (bütün grup); yeni atama mesajı da siler.

### A8.3 — Uçuş tarafı N İHA'ya genelleştirildi (14 Aralık 2026; uçuşsuz denendi, Gazebo'da henüz uçulmadı)

Kullanıcı isteği: formasyonu Gazebo'da 3 İHA ile göstermek. CBBA, ORCA, lider seçimi ve formasyon kodu zaten N İHA'lıydı; 2'ye bağlı olan `fly_multi`, uçuş öncesi mesafe kontrolü ve `fake_mission` idi.

- **Kalkış noktası ve irtifa (bizim seçimimiz):** İHA i (1'den) → (0, 3(i−1)) ve ek irtifa 5(i−1) m. Mevcut düzenin (`params.SIM_START_SPACING_M` = 3 m, `SIM_ALT_STEP_M` = 5 m) devamı.
  - Neden: komşu İHA'lar arasındaki kalkış aralığı 2 İHA'daki gibi kalır (yatay 3 m + dikey 5 m = 5,83 m 3B). Yeni bir değer seçilmedi.
  - İHA-3 kalkışı (0, 6), uçuş irtifası 12,5 m. PX4: `-i 2`, MAVSDK portu 14542, Sistem ID 3. `uav_model --count 3` bunu zaten yapıyordu.
- **fly_multi:**
  - Elle atamada her İHA için bir `--uav`; CBBA'da `--n N`. Eski `--uav1/--uav2` 2 İHA için aynen çalışır.
  - Bütün aşamalar N İHA için (bağlantı, hazırlık, arm, kalkış, irtifa, formasyon, görevler, iniş). Aynı görev iki İHA'ya verilirse herhangi bir çiftte yakalanır.
- **Uçuş öncesi mesafe kontrolü** her İHA çifti için ayrı (`cbba_assign.phase_reports`); irtifa farkı çiftin katman farkı (İHA-1/İHA-3: 10 m). 2 İHA'da tek çift ve metin eskisiyle aynı.
- **Formasyon:** 3 İHA'da V (`formation.slots`, A8.2), dar geçitte tek sıra (15 m ve 30 m geride), lider İHA-1.
- **Renk:** İHA-3 yeşilden pembeye alındı. Yeşil, biten şeridin rengiyle karışıyordu (`viz_config` notu bunu bekliyordu).
- **fake_mission:** `--n 3` (`--two`'yu içerir; 2'den fazla İHA yalnızca `--cbba` ile).

**Hata düzeltmesi (A8.2b'den kalan):** `--formation --cbba` ile `fly_multi` uçuş öncesi kontrolde çöküyordu. Dağılma noktaları 15 m aralıklı olduğundan mesafe baştan 10 m'nin üstündeydi ve `describe_phases` boş değeri yazdıramıyordu. Komut A8.2b'den beri Gazebo'da çalıştırılmadığı için fark edilmemişti. Düzeltildi; testle gösteriliyor.

**2 İHA davranışı değişmedi:** Değişiklikten önce ve sonra `fly_multi`'nin bağlantıya kadarki çıktısı ve `run.json` 4 durumda (elle, CBBA corrected, CBBA + formasyon, paper_compat + alt-step 6) karşılaştırıldı: **bayt bayt aynı.** Önceki çıktı hata düzeltmesinden sonra alındı. Ayrıca testler: `--uav1/--uav2` = `--uav --uav`; `alt_offsets(5) = [0, 5]`; çiftli kontrol 2 İHA'da eski metinle aynı; 2 İHA `run.json` biçimi; formasyonun sahte PX4 uçtan uca testi 2 ve 3 İHA ile.

**3 İHA sonuçları (uçuşsuz, AC10, 8 görev, corrected):**
- CBBA kalkıştan: İHA-1 [3, 41], İHA-2 [1, 2, 4], İHA-3 [25, 44, 43].
- Formasyonla: giriş (38,62, 59,69), girişte tek sıra; dağılma noktaları (38,6, 59,7), (43,3, 45,5), (38,3, 32,4).
- Dağılmadan CBBA: İHA-1 [44, 25], İHA-2 [1, 2, 3, 4], İHA-3 [43ᵗ, 41ᵗ]; rota süreleri 71,8 / 75,1 / 88,7 s.
- Çiftli kontrol: üç çift de GÜVENLİ. En kısa mesafe 11,05 m (İHA-2/İHA-3); İHA-1/İHA-3 ile İHA-2/İHA-3 rotaları yatayda kesişiyor (irtifa farkı 10 m ve 5 m).
- Formasyon benzetimi:
  - Kurulum 18,2 s, varış 68,0 s.
  - V → tek sıra 37. s'de, geçiş 10,1 s.
  - Varışta hata 1,41 m; gidişte en yakın 3B mesafe 12,86 m; engel içine giriş yok.
  - Dağılma tahmini benzetimdeki varıştan en çok 1,42 m farklı.
  - Geçiş dışı V hatası 13,4 m: ilk rota köşesinde dıştaki takipçi geride kalıyor (2 İHA'da 5,6 m idi).
- Uçuşsuz Gazebo çizimi (`fake_mission --n 3`, gerçek UDP + dinleyici): 3 rota, formasyon yolu, YAN YANA → TEK SIRA, 16 şerit olayı, uyarı yok.

**Testler:** `tests/test_multi_n.py` (13 test) + `test_formation.py`'de uçtan uca test 2/3 İHA. Toplam 374 geçti, 2 atlandı.

#### Etkileşimler ve sınırlar (neyi kapsamıyor)
- **Gazebo'da uçulmadı.** 3 PX4 + Gazebo'nun gerçek zaman oranı (RTF) ve bellek kullanımı ölçülmedi. Tahmin: toplam ~2,5–4 GB, WSL'de 7,6 GiB var (CLAUDE.md §15).
- **İHA-3 12,5 m'de**, görsel yasak bölge kutuları 12 m. Kutular "iki İHA'nın da üstünde" olsun diye seçilmişti (`viz_config.OBSTACLE_ZONE_HEIGHT_M`); İHA-3 kutuların hemen üstünden geçiyormuş gibi görünebilir (yalnızca görsel; fizik yok). Değiştirmek dünya dosyasını yeniden üretmeyi gerektirir; yapılmadı. *(A8.4: yükseklik İHA sayısına göre otomatik, `make_world --uavs 3` → 17 m; pay 4,5 m eski 12 m seçiminden türetildi, bizim seçimimiz, görselleştirme.)*
- **Uçuş raporu (`tools.flight_report`) hâlâ 2 İHA'lık** (`--ulog1/--ulog2`). 3. İHA'nın kaydı rapora girmiyor. *(A8.5'te N İHA'ya genelleştirildi.)*
- **Elle atamada 3+ İHA için güvenli varsayılan atama yok.** `DEFAULT_ASSIGNMENT` 2 İHA'lık; `fake_mission`'da 3+ İHA yalnızca CBBA ile.
- **Uçuş öncesi kontrol çiftleri ayrı ayrı değerlendiriyor.** Üç İHA'nın aynı anda aynı yere gelmesi ayrıca incelenmiyor; çiftler güvenliyse üçlü de güvenli sayılır (her çift ≥ eşik).
- **Kalkış düzeni tek sıra (x = 0).** N büyüdükçe İHA'lar alanın batı kenarı boyunca kuzeye diziliyor; 5+ İHA'da kalkış noktaları görev şeritlerine yaklaşabilir (kontrol edilmedi).
- **Bir İHA'da hata olursa** bütün İHA'lar için güvenli durdurma çalışır (2 İHA'daki kural, değişmedi).
- **CBBA'nın iç kodu, D7 deneyleri ve lider seçimi değişmedi.**

### A8.5 — Uçuş raporu N İHA ve formasyon aşaması (14 Aralık 2026; sentetik kayıtla denendi, gerçek 3 İHA uçuşu yok)

Kullanıcı isteği: `tools.flight_report`'u N İHA'ya genelleştirmek ve formasyon aşamasını ayrı raporlamak.

- **N İHA:** her İHA için engel girişi (gerçek boyut), rota sapması (takip hatası), yol uzunluğu, ORCA aralıkları; her İHA ÇİFTİ için aşamalı mesafe kontrolü (separation.check_phases kuralı). Kayıtlar: `--ulogs` (sırayla) ya da her İHA için `rootfs/<i-1>` altındaki en yeni .ulg.
- **Formasyon kaydı:** `fly_multi --formation` uçuş kaydına (`orca_events.csv`) yeni olaylar yazar:
  - `formation_start` / `formation_end`: her İHA.
  - `formation_assembled`: lider.
  - `formation_mode`: lider; yeni `value` sütununda "yan"/"sira" ve liderin konumu.
  - `formation_err`: her takipçi, saniyede bir; denetleyicinin ölçtüğü hata.
  - Eski kayıtlar (value sütunu yok) okunmaya devam eder.
- **Formasyon bölümü:**
  - Kurulum ve gidiş süreleri, şekil değişimleri (zaman, şekil, yer).
  - Takipçi başına formasyon hatası: ortalama, %95, en büyük, şekil değişimi dışı en büyük, varışta. "Şekil değişimi dışı" tanımı benzetimdekiyle aynı: değişimden hata yeniden < 1 m olana kadarki ölçümler hariç.
  - Gidişte çift çift en kısa 3B mesafe.
  - Şekil `<ad>_formation.png`: takipçi başına hata (İHA rengi), tek sıra aralıkları soluk sarı, 1 m çizgisi.
- **Formasyon uçuşunda görev rotaları** dağılma noktalarından (run.json `formation_plan`) çizilir; yukarıdan bakışta dağılma noktası eşkenar dörtgenle gösterilir. Takip hatası yalnızca görev aşamasında (`mission_start` → `mission_end`) ölçülür, çünkü formasyon gidişi görev rotası değildir. Mesafe bölümünde görev öncesi aşamanın adı "Kalkis + formasyon asamasi" olur.
- **Renk:** İHA-3 `#d6458f` (pembe). Doğrulama betiği Node.js istiyor, makinede yok; aynı ölçüler Python'da hesaplandı (Machado 2009 benzetimi + OKLab ΔE×100, betiğin eşikleri):
  - Mavi/turuncu/pembe/ORCA kırmızısı her çiftte normal görüş ≥ 17,1 (eşik 15), protan/deutan ≥ 13,1 (hedef 8).
  - Tritan en düşük 7,0 (turuncu–pembe; betikte yalnızca raporlanan kontrol); efsane ve etiketler kimliği ayrıca taşır.
  - Mor `#9d4fd0` mavi ile deutan 3,1 verdiği için seçilmedi.
  - 4+ İHA için doğrulanmış renk yok (gri).
- **2 İHA davranışı değişmedi:** gerçek 9 Aralık 2026 uçuşunda (`docs/evidence/flight_2026-12-09`, aynı iki .ulg) rapor metni ve iki şekil (PNG) değişiklikten önce ve sonra **bayt bayt aynı**.
- **Sentetik 3 İHA uçuşu** (`tests/test_flight_report_n.py`, 6 test): kalkış → engelden kaçan yolla dağılma noktalarına gidiş → CBBA rotaları; olaylar fly_multi'nin yazacağı gibi. Rapor 3 çift, 3 İHA ve formasyon bölümünü veriyor. Ölçümün boş olmadığı da gösteriliyor: engelden kaçmayan düz gidiş 7,6 m engel girişi olarak yakalanıyor.

#### Etkileşimler ve sınırlar (neyi kapsamıyor)
- **Gerçek 3 İHA uçuşu ve gerçek formasyon kaydı yok.** Bölüm yalnızca sentetik kayıtla denendi. Gazebo uçuşunda olay zamanlaması (PX4 saati) ilk kez sınanacak.
- **Formasyon hatası uçuştaki denetleyicinin kendi ölçümü** (Board'daki konumlarla, saniyede bir). .ulg'den bağımsız olarak yeniden hesaplanmıyor; hedef konum (ψ, iz, şekil) kayıtta yok.
- **Lider uçuş sırasında değişirse** (düşerse) bölüm ilk lideri gösterir; lider değişimi kaydedilmiyor.
- **Yukarıdan bakışta formasyon gidişi ayrı renkte değil** (uçulan iz İHA renginde, bütün uçuş). Gidişin ne zaman olduğu formasyon şeklinde ve mesafe şeklindeki gri aralıkta görülür.
- **Mesafe şekli 3+ İHA'da yalnızca 3B mesafeyi çiziyor** (yatay mesafe çizilmiyor; okunurluk için). 2 İHA'da eskisi gibi ikisi de var.
- **4+ İHA'da renkler gri** (doğrulanmış palet yok); kimlik efsane ve etiketlerle.

### Test planı (kod yazılınca)

1. Lider–takipçi: lider düz giderken takipçinin ofset hatası < 1 m'ye iner (nokta model, uçuşsuz).
2. Reynolds: üç kural ayrı ayrı (tek komşuyla) beklenen yönü verir.
3. Formasyon + ORCA: hiçbir anda 3B mesafe < 10 m olmaz (A6.2 eşiği).
4. Lider seçimi: en yüksek öncelikli İHA lider olur; lider düşürülünce 5 s zaman aşımından sonra (daha önce değil) bir sonraki lider seçilir; formasyon yeniden kurulur.
5. Faz geçişleri: F1 → F2 → F3 → F4 sırası, uçuşsuz `fake_mission` ile.
6. Gazebo: 2 İHA, kullanıcı başlatır.

### Karşılaştırma: eşik tabanlı görev seçimi (D1-E deneyi)

Durum: **plan; kod yok.**

#### Kaynaklar

| Kısa ad | Künye | Ne alınıyor |
|---|---|---|
| Bonabeau vd. 1996 | A8 kaynak tablosundaki künye (DOI 10.1098/rspb.1996.0229) | Sabit eşikli tepki fonksiyonu |
| Krieger vd. 2000 | Krieger, M. J. B., Billeter, J.-B., Keller, L. (2000). Ant-like task allocation and recruitment in cooperative robots. *Nature*, 406(6799), 992–995. DOI: 10.1038/35023164 (doi.org/Crossref kaydından doğrulandı, 8 Aralık 2026) | Eşik modelinin **gerçek robotlarda** uygulanması; robotlar arası eşik farklılığı |
| Grøntved vd. 2023 | CLAUDE.md §12 | Ortamlar (AC300), hareket modeli, λ, kapasite — CBBA ile aynı koşullar |

- Krieger vd. 2000 (yayın özeti ve ikincil kaynaklardan): karınca kolonilerinden esinlenen merkezi olmayan denetimle çalışan robot grupları, yiyecek toplamada tek robotlardan daha verimli; robotların birbirini çağırabildiği (recruitment) gruplar, yiyecek kümelendiğinde daha verimli. Ayrıntılar (robotun yuvadan çıkma kuralı "yuva enerjisi robotun kendi eşiğinin altına düşünce"; eşiklerin robotlar arasında farklı olması) hafızadan → **tam metinden doğrulanmalı**.
- Bonabeau vd. 1996'daki tepki fonksiyonu `T_θ(s) = s² / (s² + θ²)` hafızadan yazıldı → **tam metinden (denklem numarasıyla) doğrulanmalı**.
- Her iki kaynak da İHA şerit taraması için değil; uyarlama bizim. İHA görev atamasında eşik modelini kullanan bir çalışma bulunursa uyarlama ona göre gözden geçirilecek → **doğrulanmalı**.

#### Şerit tarama görevlerine uyarlama

Eşik modeli **çevrim içi** (uçarken karar veren) bir yöntemdir; CBBA gibi baştan plan yapmaz. Her İHA boşta kaldığında (kalkışta ya da bir şeridi bitirince) şunu yapar:

1. **Uyarı (stimulus) s_j:** her açık şerit j için, şeridin açık kaldığı süreyle büyür: `s_j(t) = s_0 + δ · t_bekleme`. Uzun süre kimsenin almadığı şerit giderek "çağırır".
2. **Eşik θ_ij:** İHA i'nin şerit j'nin yakın ucuna rampa modeliyle uçuş süresi (s), İHA'ya özgü bir katsayıyla çarpılır: `θ_ij = k_i · τ_ij`. `k_i` robotlar arası eşik farkı fikrinden gelir (Krieger vd. 2000); uzak şeridin eşiği yüksek olur, yani İHA yakın şeritleri tercih eder.
3. **Tepki:** `P_ij = s_j² / (s_j² + θ_ij²)` (Bonabeau vd. 1996). İHA her karar adımında (Δt) açık şeritleri P_ij'ye göre rastgele dener; ilk "evet" çıkan şeridi alır. Hiçbiri çıkmazsa yerinde bekler ve bir sonraki adımda tekrar dener (uyarılar bu arada büyür).
4. **Yön:** İHA şeride yakın uçtan girer (CBBA `corrected` modundaki giriş seçimiyle aynı fikir).
5. **Kapasite:** Yalnızca "şeridi bitirdikten sonra toplam uçuş süresi ≤ L_t" olan şeritler aday olur (Grøntved vd. 2023, CBBA ile aynı kısıt).
6. **Duyuru:** Şeridi alan İHA herkese tek bir "şerit j alındı" mesajı gönderir (tam bağlı ağ, ω yok); alan şerit diğer İHA'lar için kapanır. Krieger vd.'deki "çağırma" (recruitment) kullanılmaz: tarama şeritleri kümelenmiş bir kaynak değil, her şerit tek İHA'lık iş.
7. **Çakışma:** Aynı karar adımında iki İHA aynı şeridi seçerse ikisi de duyurur; küçük kimlikli İHA şeridi tutar, diğeri vazgeçer ve yeniden seçer. Vazgeçene kadar geçen süre kayıp sayılır. (Mesaj gecikmesi D4'te eklenirse çakışma daha sık olur.)
8. **Bitiş:** Açık şerit kalmayınca ya da hiçbir şerit kapasiteye sığmayınca İHA durur (D1'de depoya dönüş yok; CBBA ile aynı, K14).
9. Sıfır uzunluklu şerit (h1 görev 9 gibi) nokta görev olarak işlenir.

Rastgelelik olduğu için her ortam birden çok tohumla (seed) çalıştırılır; ortalama ve standart sapma raporlanır.

#### Parametrelerin kaynağı

| Parametre | Değer | Kaynak |
|---|---|---|
| Tepki fonksiyonu biçimi, üs n = 2 | `s²/(s²+θ²)` | Bonabeau vd. 1996 (**doğrulanmalı**: denklem/sayfa) |
| Robotlar arası farklı eşik fikri | `k_i` | Krieger vd. 2000 (**doğrulanmalı**: tam metin) |
| Ortamlar | AC300, 300 ortam | Grøntved vd. 2023 |
| v_max, a_max, rampa modeli | 3 m/s, 1 m/s² | Grøntved vd. 2023 |
| İHA sayısı, kapasite | 2 × 1200 s (+ K15: 1500 s) | Grøntved vd. 2023 §V-A |
| Başlangıç noktası | Ortak depo | Grøntved vd. 2023 §V-A |
| λ (puan hesabı için) | 0,95 | Grøntved vd. 2023 |
| Başlangıç uyarısı s_0 | 1 | **bizim seçimimiz**: ölçek; θ ile oranı önemli |
| Uyarı artış hızı δ | 0,1 1/s | **bizim seçimimiz**: 10 s bekleyen şeridin uyarısı iki katına çıksın |
| Eşik katsayısı k_i | 0,8–1,2 arası düzgün dağılım, İHA başına bir kez | **bizim seçimimiz**: ±%20 bireysel fark |
| Karar adımı Δt | 1 s | **bizim seçimimiz**: rampa modelinde 1 s'de en çok 3 m yol |
| Tohum sayısı | ortam başına 10 | **bizim seçimimiz**: hesaplama süresi ile istatistik dengesi |
| Çakışma kuralı | küçük kimlik kazanır | **bizim seçimimiz**: CBBA'nın eşitlik kuralıyla (E1) tutarlı |

s_0, δ ve k_i için D1-E'den önce küçük bir duyarlılık taraması yapılır (ör. δ ∈ {0,05; 0,1; 0,2}) ve sonuç tezde raporlanır. En iyi değer seçilmez, tarama olduğu gibi verilir (eşik modeline haksız avantaj ya da dezavantaj sağlamamak için).

#### D1-E: CBBA ile karşılaştırma

- **Koşullar:** D1 ile aynı (AC300, 300 ortam, 2 İHA × 1200 s, ortak depo, rampa modeli). Python'da, uçuşsuz. CBBA her iki modda (`paper_compat`, `corrected`).
- **Adil karşılaştırma:** CBBA planı da aynı rampa modeliyle zaman adımlı olarak "uçurulur", böylece iki yöntemin süreleri aynı saatle ölçülür.

| Ölçüt | Tanım | CBBA'da nasıl sayılır | Eşik modelinde nasıl sayılır |
|---|---|---|---|
| **Tamamlanan görev** | Kapasite içinde bitirilen şerit sayısı ve tüm şeritlere oranı (%) | Atanan ve rotası L_t'ye sığan şeritler | Bitirilen şeritler |
| **Toplam süre** | (a) en uzun İHA süresi (makespan, Grøntved Fig. 4'teki ölçüt); (b) tüm İHA'ların toplam uçuş süresi; ek olarak λ'lı puan (Grøntved'in amaç fonksiyonu) | Rota maliyetleri | Benzetimdeki gerçek süreler (bekleme dahil) |
| **Çakışma** | (a) sonda birden fazla İHA'ya ait görünen şerit sayısı; (b) uçuş sırasında aynı şeride yönelen İHA çifti sayısı ve bunun kaybettirdiği süre | (a) uzlaşmadan sonra; beklenen 0. (b) plan uzlaşmadan sonra uçulduğu için 0 | (a) 0 olmalı (duyuru kuralı); (b) aynı adımda seçimler |
| **Mesaj sayısı** | Gönderilen İHA→İHA mesajı (yönlü) toplamı | Her turda her ajan her komşusuna 1 mesaj × tur sayısı (`network.py`) | "Şerit alındı" duyurusu × alıcı sayısı |
| **Tarama oranı** | Taranan şerit uzunluğu / toplam şerit uzunluğu (%) | Tamamlanan şeritlerin uzunluğu | Aynı |

- İstatistik: ortam başına sonuçlar; ortalama, standart sapma, ortamların yüzde kaçında hangi yöntemin daha iyi olduğu. Anlamlılık testi (ör. eşleştirilmiş Wilcoxon) kullanılacaksa kaynakla seçilecek → **doğrulanmalı**.
- Mesaj sayısı tek başına adil değil: CBBA mesajı bir vektör (y, z, zaman damgası), eşik modeli mesajı tek bir şerit numarası. Mesaj boyutu (bayt) ayrıca raporlanır.
- **Beklenti (hipotez, sonuç değil):** CBBA daha kısa toplam süre ve yüksek tarama oranı; eşik modeli çok daha az mesaj ve plan gerektirmeyen esneklik. Sonuç deneyden sonra yazılır.

## A5 — Dayanıklılık ve dinamik güncelleme: plan notları (8 Aralık 2026; kod yok)

Durum: **not; ayrıntılı A5 planı (paket kaybı D4, İHA arızası ve lider kaybı D5, batarya) ayrıca yazılacak.** Kapsam C5'teki A5 satırıyla aynı; bu bölüm proje tanımından gelen bir eksiği ekliyor.

### İHA'lar arası mesafenin görev dağılımına katılması

**Neden:** Proje tanımı (`docs/proje_tanimi.md`): "Proje, İHA'ların birbirleriyle olan mesafelerini ve enerji durumlarını gözeterek görev dağılımını dinamik olarak güncellemesini kapsar." Şu an CBBA puanında yalnızca her İHA'nın **kendi** konumundan görevlere uçuş süresi var (Grøntved vd. 2023). İHA'lar arası mesafe yalnızca uçuş öncesi kontrolde (`separation.py`) ve ORCA'da (A6.2) kullanılıyor; atamayı etkilemiyor (proje tanımı tablosu, satır 10a).

**Önerilen yöntem: iletişim menzili kısıtlı CBBA (Ponda vd. 2012).**

| Kısa ad | Künye (doi.org/Crossref kaydından doğrulandı, 8 Aralık 2026) |
|---|---|
| Ponda vd. 2012 | Ponda, S. S., Johnson, L. B., Kopeikin, A. N., Choi, H.-L., How, J. P. (2012). Distributed planning strategies to ensure network connectivity for dynamic heterogeneous teams. *IEEE Journal on Selected Areas in Communications*, 30(5), 861–869. DOI: 10.1109/JSAC.2012.120603 |
| Ponda vd. 2010 (öncülü) | Ponda, S., Redding, J., Choi, H.-L., How, J. P., Vavrina, M., Vian, J. (2010). Decentralized planning for complex missions with dynamic communication constraints. *Proc. 2010 American Control Conference*, 3998–4003. DOI: 10.1109/ACC.2010.5531232 |
| Johnson vd. 2011 (dinamik güncelleme) | Johnson, L., Ponda, S., Choi, H.-L., How, J. (2011). Asynchronous decentralized task allocation for dynamic environments. *Infotech@Aerospace 2011*, AIAA 2011-1441. DOI: 10.2514/6.2011-1441 |

- **Seçim gerekçesi:** CBBA'yı geliştiren grubun (Choi, How) yöntemi; doğrudan CBBA üzerine kurulu. Bu yüzden mevcut `cbba.py`'yi değiştirmeden eklenebilecek bir katman olması beklenir. İHA'lar arası mesafeyi atamaya **iletişim menzili** üzerinden katar: atanan rotalar boyunca İHA'lar arası mesafeler tahmin edilir; ağ kopacaksa plan buna göre düzeltilir (ör. bir İHA'nın "röle" görevi alması ya da görevin bırakılması).
- **Doğrulama durumu:** Künyeler doğrulandı; makalelerin **tam metni okunmadı**. Yukarıdaki işleyiş özeti (rota boyunca bağlantı tahmini, röle görevi) başlık ve özete dayanıyor → **tam metinden doğrulanmalı**. Uyarlama tam metin okunduktan sonra ayrıntılandırılacak.
- **Bizim uyarlamamız (öneri):** Atama sonrası, A6.1'deki rampa modeliyle her İHA çiftinin rota boyunca mesafesi hesaplanır (`separation.py` zaten alt sınır için bunu yapıyor). İki sınır var:
  - **Üst sınır, iletişim menzili R_c:** Ponda vd. 2012'deki bağlantı koşulu. R_c değeri için kaynak (radyo modeli ya da yarışma şartnamesi) bulunacak → **doğrulanmalı**; bulunana kadar test ayarı.
  - **Alt sınır, güvenlik mesafesi (10 m):** Bu sınır bizim ek önerimiz, Ponda vd.'de yok. Rotaları sık sık yakınlaşan atamalara ceza verilebilir → **bizim seçimimiz**, ayrıca onay gerekir.
- **Dinamik güncelleme ile ilişki:** Uçuş sırasında yeniden atama (İHA arızası, batarya) için Johnson vd. 2011'in asenkron CBBA'sı (ACBBA) incelenecek; mesafe kontrolü her yeniden atamada tekrar çalışır.

**ORCA ile ilişkisi:**

| | Atamada mesafe (A5, öneri) | ORCA (A6.2, kodda var) |
|---|---|---|
| Katman | Görev/plan | Hareket |
| Zaman ölçeği | Tüm rota (yüzlerce saniye), atama anında | Önümüzdeki 10 s, her 0,1 s'de |
| Ne sağlar | (a) İHA'lar haberleşme menzilinde kalır; (b) rotalar baştan seyrek yakınlaşır | Anlık çarpışma önleme garantisi (nokta modelde) |
| Ne sağlamaz | Anlık güvenlik: tahmin rampa modeline dayanır, gerçek uçuş sapar | Haberleşme menzili; ORCA uzaklaşmayı değil yalnızca yaklaşmayı sınırlar |

- İki katman birbirinin yerine geçmez. ORCA her durumda son güvenlik katmanı olarak açık kalır.
- Atamada mesafeyi gözetmek ORCA'nın daha seyrek devreye girmesini sağlar. Bu önemli, çünkü her ORCA kaçınması İHA'yı şeritten saptırıyor ve o kısım taranmamış kalıyor (A6.2 sınırlılık 3). Ölçülecek: ORCA devreye girme sayısı, en küçük 3B mesafe, ağın bağlı kaldığı süre oranı, tarama oranı. Mesafe katmanı açık/kapalı karşılaştırılır.
- Haberleşme menzili kopunca CBBA mesajları gitmez (D4/D5 senaryosu). Ponda vd.'nin yöntemi bunu baştan önlemeye çalışır; K19 davranışları ve `network.py`'nin haberleşme grafı burada kullanılır.

## A6.3 — Uçuş sonrası analiz, engel güvenlik payı, 11 m kalkış aralığı (9 Aralık 2026)

**Neden:** 8 Aralık 2026 iki İHA'lı CBBA (corrected) + ORCA uçuşunun videosunda İHA-2'nin izi engellerin üstünden geçiyor gibi göründü. Kayıtlardan yapılan ölçüm (`docs/evidence/flight_2026-12-08/report.txt`):
- **Görüntüdeki kaymanın büyük kısmı bakış açısındandı.** 45° kamerada 7,5 m'deki iz, engel tabanına göre ortalama 6,4 m kaymış görünüyor; rota ise 2,6 m'de çizildiği için iz ile rota arasında ~4,8 m görünür fark oluşuyordu.
- **Gerçek bir küçük taşma da vardı.** Planlayıcı engelleri %95 küçülttüğü için (T23 `main.py:76`) planlanan rota gerçek engelin köşesine en fazla 0,49 m giriyor. Uçuşta takip hatasıyla en fazla 0,52 m.
- **ORCA engelleri bilmiyor** (`avoid()` yalnızca komşu İHA'ları kullanıyor). Bu uçuşta ORCA'nın devrede olduğu anlarda engel ihlali olmadı. Engele taşmalar, diğer İHA ≥ 40 m uzaktayken oldu.
- **ORCA'nın kaç kez devreye girdiği** PX4 kaydında yok; yalnızca terminalde.

**Kullanıcı kararları (9 Aralık 2026) ve yapılanlar:**

| # | Karar | Kod | Kaynak / gerekçe |
|---|---|---|---|
| 1 | Analiz betiği repoda, .ulg'den tekrar üretilebilir | `tools/flight_report.py` | — |
| 2a | Uçuş sonrası iki şekil, `docs/figures/` | `flight_report.plot_top`, `plot_distance` | — |
| 2b | ORCA aralıkları kayıttan tahmin edilmez; fly_multi yazar | `swarm_sim/flight_log.py` → `logs/flight_<zaman>/orca_events.csv` | PX4 saati: MAVLink ATTITUDE `time_boot_ms` (MAVSDK `attitude_euler().timestamp_us`); yedek: arm anından hizalama |
| 2c | Gazebo'da iz ve rota aynı yükseklikte | `viz_config.TRAIL_Z_M = ROUTE_Z_M = 0,10 m` (zemin) | Görselleştirme ayarı. Zemin seçildi, çünkü iz gri şeritlerin ve engel tabanlarının tam üstüne düşüyor |
| 3 | corrected modda uçuştaki geçiş yolları engeller dışa büyütülerek; paper_compat aynen %95 | `Environment(obstacle_inflate_m=...)`, `cbba_assign.flight_inflate_m` | Lozano-Pérez, T. (1983). Spatial planning: A configuration space approach. *IEEE Trans. Computers*, C-32(2), 108–120. DOI 10.1109/TC.1983.1676196 (doi.org kaydından doğrulandı) |
| 4 | ~~Kalkış noktaları ≥ 10 m arayla~~ **geri alındı (aynı gün):** (0,0), (0,3) | `params.SIM_START_SPACING_M = 3` | **Bizim seçimimiz** (aşağıda, "A6.3 ek") |
| 5 | ORCA'ya engel kısıtı: şimdi kod yok, ayrı adım | A6.4 (aşağıda) | van den Berg vd. 2011 §5.4 (tam metinden doğrulandı) |

**Büyütme miktarı** `params.OBSTACLE_INFLATE_M = 0,92 m` = İHA yarıçapı + ölçülen takip hatası:
- `UAV_RADIUS_M = 0,386 m`. Kaynak: PX4 `Tools/simulation/gz/models/x500_base/model.sdf`. Pervane merkezleri (±0,174, ±0,174) m, yani merkeze 0,246 m; pervane çarpışma kutusunun uzunluğu 0,2792 m, yani yarıçap 0,140 m.
- `TRACK_ERROR_M = 0,53 m`. 8 Aralık uçuşunda planlanan rotaya en büyük yatay uzaklık; uçuş irtifasında, arm'dan sonraki ilk 40 s (kalkış bölgesinde ORCA ve rotaya dönüş) hariç; 31.760 ölçüm. İHA-1 0,48 m, İHA-2 0,53 m. `tools/flight_report.py` ile yeniden üretilir.
- Bu değerler akademik kaynaktan gelmiyor, model dosyası ve ölçümden geliyor. Yöntem kaynaklı (Lozano-Pérez 1983); deney parametresi değil.
- Köşeler sivri ("mitre") büyütülür, yani şekil daire tabanlı tam Minkowski toplamını içerir (güvenli yönde). Değen büyütülmüş engeller birleşir: AC10'da 10 engel 8 parçaya iniyor (0–1 arası 1,72 m, 6–9 arası 1,55 m'lik boşluklar kapanıyor).
- Şerit uçları engel kenarlarında olduğu için büyütülmüş engelin içinde kalır. `snap_out` bunları kenarın dışına taşır; son birkaç on santimetre şerit başına düz gidilir. AC10'da bütün şerit uçlarına yol bulunuyor ve hiçbiri gerçek engele girmiyor (test).
- **CBBA puanı değişmez** (%95 ortamla hesaplanır). Uçulan yol, puanın varsaydığından biraz uzun olur; tezde yazılacak.

**Uçulan yolun uzaması** (8 görev, corrected): geçerli (0,0)/(0,3) ile İHA-1 313,9 → 321,4 m (+7,5 m, %2,4); İHA-2 167,4 → 174,9 m (+7,5 m, %4,5). (11 m denemesinde: +7,4 m / +7,5 m.) AC10'da kalkıştan şerit uçlarına: ortalama +2,0 m, en çok +8,2 m.

**LEGACY — Kalkış aralığı 11 m (A6.3'te denendi, aynı gün geri alındı; bkz. "A6.3 ek").**
- En az 10 m (kullanıcı kararı, güvenlik eşiği).
- 11 m, ORCA'nın bileşik yarıçapına (2 × 5,5 m) eşit. Görev başında ORCA İHA'ları "çarpışmış" görmez: 8 Aralık'ta 3 m aralık ve 4,8 m irtifa farkıyla yatay bileşik yarıçap 9,9 m'ydi, İHA'lar 3 m aradaydı.
- Eski 3 m: `fly_multi.LEGACY_SPAWN_SPACING_M`. A0.4.2 testleri bu değerle duruyor.

**CBBA yeni kalkış noktalarıyla** (8 görev, kapasite 1200 s):

| Mod | Kalkış | İHA-1 (0,0) | İHA-2 | Rotalar kesişiyor mu | En kısa 3B (dz 5 m) |
|---|---|---|---|---|---|
| corrected | (0,0), (0,3) | 25, 44, 43, 41 | 1, 2, 4, 3 (1, 2 ters) | evet | 5,69 m; 5 s sonra 9,53 m (güvensiz) |
| corrected | (0,0), (0,11) | **1, 3, 4, 2** (1, 2 ters) | **25, 44, 43, 41** | **hayır** | **12,08 m** (güvenli) |
| paper_compat | (0,0), (0,3) | 25, 44, 43, 41 | 1, 3, 2, 4 | evet | 5,69 m; 5 s sonra 9,56 m |
| paper_compat | (0,0), (0,11) | 25, 44, 43, 41 | 1, 3, 2, 4 (aynı) | evet | 10,85 m (güvenli) |

- corrected'da atama **değişti**: görev grupları İHA'lar arasında yer değiştirdi ve 1–4'ün sırası 1, 3, 4, 2 oldu. paper_compat'ta değişmedi.
- Puan yine İHA'ların birbirine göre konumunu bilmiyor (A5 notu, Ponda vd. 2012). Güvenli sonuç kalkış noktalarının yerinden geliyor, atamanın bir özelliği değil.
- Elle atama (A0.4.2) da yeni noktalarla güvenli: en kısa 3B 12,08 m (dz 5 m).

**Şekiller ve renkler:**
- (a) yukarıdan bakış: gerçek boyutta engeller (gri), güvenlik payı (kesikli gri), planlanan rota (kesikli), uçulan iz, ORCA etkin kısımlar (koyu kırmızı ve kalın).
- (b) zaman–mesafe: 3B ve yatay mesafe, 10 m eşik, ORCA aralıkları (İHA başına ayrı tarama deseni).
- İHA renkleri Gazebo'daki tonlar (mavi `#257de0`, turuncu `#f47230`); ORCA `#b0181b`.
- Renk farkı OKLab ΔE×100 ile hesaplandı (Python; doğrulama betiği Node.js istiyor, makinede yok). Normal görüşte ve protan/deutan/tritan benzetiminde (Machado 2009 matrisleri) her çift ≥ 17 (hedef ≥ 8). Açık kırmızı `#ec4647` turuncuyla deutan 7,1 verdiği için seçilmedi.
- 8 Aralık uçuşunun şekilleri: `docs/figures/flight_2026-12-08_top.png`, `..._distance.png`. Bu uçuşta ORCA kaydı yok; şekillerin başlığında yazıyor.

**Sınırlılıklar:**
1. Güvenlik payı yalnızca geçiş yollarında; şerit uçuşu engel kenarında kalır (veri seti tasarımı). Takip hatası şeritte de ~0,5 m taşma yapabilir.
2. Takip hatası tek uçuştan ölçüldü (iki İHA, 8 görev). Başka hızlar veya rüzgârda farklı olabilir; yeni uçuşlarla `flight_report` güncellenmeli.
3. ORCA kaçınması engel bilmez (A6.4'e kadar).
4. Kalkış ve irtifa ayarı sırasında ORCA çalışmaz (A6.2 sınırlılık 2); 11 m aralık bu aşamayı da eşiğin üstünde tutar.

## A6.4 — ORCA'ya statik engel kısıtı (plan 9 Aralık 2026; **onaylandı, kararlar aşağıda "A6.4 kararları"**)

**Kaynak (tam metinden doğrulandı, 9 Aralık 2026):**
- van den Berg, Guy, Lin, Manocha (2011), §5.4 "Static Obstacles", Denklem 11, Şekil 6. Yazarların sitesindeki PDF'in (gamma.cs.unc.edu/ORCA/publications/ORCA.pdf) 12–13. sayfaları. Künye A6.2'de.
- Makaledeki noktalar (alıntı):
  - Engeller hareket etmediği için "the robots should take full responsibility of avoiding collisions with them". Yani payın tamamı İHA'da (share = 1).
  - Engeller çizgi parçalarıyla modellenir. VO^τ_A|O = {v | ∃t ∈ [0, τ] :: tv ∈ O ⊕ −D(p_A, r_A)} (Denklem 11). Yarım düzlem, VO'nun v_opt'a en yakın sınır noktasındaki teğetidir; engeller için **v_opt = 0**. Böylece her zaman geçerli bir hız (durmak) vardır.
  - Engeller için diğer robotlara göre "smaller value of τ" kullanılabilir.
  - Engel kısıtları "hard"dır: doğrusal program çözümsüz kalınca robot kısıtları gevşetilir, **engel kısıtları gevşetilmez**.
  - Bu kısıtlar yalnızca çarpışmayı önler, engelin etrafından dolaştırmaz. Hedefe giden yön tercih edilen hızda olmalıdır ("global path planning"). Bizde bu, büyütülmüş engellerle hesaplanan geçiş yolu (A6.3).

**Plan (onaylandı 9 Aralık 2026; 3. madde "A6.4 kararları"nda kesinleşti):**
1. `avoidance.py`'ye `obstacle_lines(p, obstacles, r, tau_obs)`: İHA'ya yakın engel kenarlarından yarım düzlemler (§5.4, share = 1, v_opt = 0). Engel şekli: **gerçek boyutta** engeller + İHA yarıçapı. Büyütülmüş engeller kullanılmaz, çünkü şeritler gerçek kenarda; büyütülmüş engelle şerit uçuşu da yasak olur.
2. `new_velocity`: engel kısıtları önce ve hiç gevşetilmeden; robot kısıtları sonra (RVO2 kütüphanesindeki `linearProgram3(..., numObstLines, ...)` yapısı; §5.1–5.4).
3. Parametreler: τ_engel (makale yalnızca "daha küçük" diyor; değer **bizim seçimimiz**, ör. 2 s, gerekçesiyle) ve yalnızca bu mesafedeki kenarlar (performans).
4. Testler: (a) engel yokken davranış A6.2 ile aynı; (b) iki İHA kaçınırken biri engel kenarına doğru itilince engele girmez; (c) engele doğru tercih edilen hızda durur, içeri girmez.
5. Sonra Gazebo uçuşu + `flight_report` ile ORCA sırasında engel ihlali ölçümü.

### A6.3 ek — Kalkış noktaları geri alındı; mesafe kontrolü aşamalara ayrıldı (9 Aralık 2026)

**Karar (kullanıcı):** İHA'lar yine (0,0) ve (0,3)'ten kalkar. `params.SIM_START_SPACING_M = 3`, **bizim seçimimiz** (simülasyon güvenlik ayarı). Gerekçe:
- Kalkışta İHA'lar birbirine yaklaşmaz, sabit 3 m aralıkta dikey yükselir. x500 çapı 2 × 0,386 = 0,77 m (`UAV_RADIUS_M`, PX4 model dosyası), gövdeler arasında ~2,2 m boşluk kalır.
- Grøntved vd. 2023'te de bütün İHA'lar ortak bir noktadan kalkar (§V; CLAUDE.md §13).
- 10 m eşik (`SIM_MIN_SEPARATION_M`) görev uçuşu sırasındaki yakınlaşma içindir.

11 m değeri `params.A6_3_START_SPACING_M` olarak duruyor (LEGACY); testleri geçmiş kayıt olarak kaldı. Engel güvenlik payı (0,92 m), ORCA kaydı ve şekiller değişmedi.

**Mesafe kontrolü aşamalara ayrıldı.** Uçuş öncesinde `separation.check_phases` (`fly_multi`, `fake_mission`), uçuş sonrasında `flight_report.phase_verdict` aynı kuralı uygular:

| Aşama | Ne zaman | Kural |
|---|---|---|
| Kalkış | arm → İHA-2 kendi irtifasına ulaşır (`mission_start` olayı) | Eşik **uygulanmaz**; yatay aralık **bilgi** olarak raporlanır |
| Görev | `mission_start` → son `mission_end` | 10 m eşik yakınlaşmaya uygulanır (aşağıda) |
| İniş | son `mission_end` → disarm | Eşik uygulanmaz; yatay aralık bilgi |

**Görev aşaması kuralı (bizim seçimimiz; kullanıcının "10 m eşik yakınlaşma için" gerekçesinden):**
- Görev başında iki İHA hâlâ kalkış noktalarının üstündedir. Mesafe d0 = √(3² + 5²) = 5,83 m kalkıştan devralınır; bu bir yakınlaşma değildir ve tek başına ihlal sayılmaz.
- Mesafe ilk kez 10 m'yi geçene kadar d0'dan daha yakına gelinmemeli (tolerans: uçuş öncesinde 0,01 m, kayıtta ölçüm gürültüsü için 0,05 m).
- 10 m'yi geçtikten sonra mesafe 10 m'nin altına düşmemeli.
- Neden düz "görevde hep ≥ 10 m" değil: 3 m'lik kalkış aralığı ve 5 m irtifa farkıyla bu kural her uçuşu, rotalar hiç yaklaşmasa bile ilk anda ihlal sayardı.
- Eski kontrol (`separation.check`, 5 s bekleme payı) LEGACY olarak duruyor.

**CBBA (0,0)/(0,3) ile yeniden** (8 görev, 1200 s):
- **corrected:** İHA-1 25, 44, 43, 41; İHA-2 1, 2, 4, 3 (1 ve 2 ters). Önceki atamanın aynısı.
- **paper_compat:** İHA-1 25, 44, 43, 41; İHA-2 1, 3, 2, 4.
- **Rotaların kesişmesi** (iki modda da): tek kesişme noktası **(0,00, 3,00)**, yani İHA-2'nin kalkış noktası. İHA-2 görev başında (0. s) oradan ayrılır; İHA-1 kuzeye giderken 2,4. s'de aynı noktanın 5 m altından geçer.
- **Uçuş öncesi kontrol: GÜVENSİZ** (yalnızca uyarı). Mesafe 0,4. s'den itibaren başlangıçtaki 5,83 m'nin altına iner, en az 5,68 m (0,15 m yakınlaşma). 5,2. s'de 10 m'yi geçer, sonra en az 10,19 m. ORCA uçuşta açık.
- **Elle atama (A0.4.2): GÜVENLİ.** 4,4. s'de 10 m'yi geçer, sonra en az 10,15 m; kesişme yok.

**8 Aralık uçuşu yeni kurala göre** (`docs/evidence/flight_2026-12-08/report.txt`):
- Kalkışta yatay aralık 2,96–3,04 m (bilgi).
- Görev aşaması arm'dan 18,9 s sonra başlıyor. Bu eski kayıtta `mission_start` olayı yok; başlangıç, her İHA'nın uçuş irtifasına (ortanca irtifa − 0,3 m) ilk ulaştığı anlardan sonuncusu alındı.
- Görev aşaması **GÜVENLİ**: başlangıçta 5,68 m, 1,9. s'de 10 m'yi geçiyor, sonra en az 10,35 m.
- Şekil (b) kalkış/iniş aralıklarını gri gölgeliyor; 10 m eşik çizgisi yalnızca görev aşamasında.


## A6.4 kararları (kullanıcı onayı, 9 Aralık 2026)

| # | Karar | Gerekçe / kaynak |
|---|---|---|
| 1 | Engel kısıtları **yalnızca ORCA bir komşu İHA yüzünden devredeyken** eklenir | Şeritler veri setinde engel kenarında (CoverageTasks). Kısıt hep açık olsaydı, şerit uçuşunda İHA engele "değiyor" sayılırdı. Normal uçuşta engelden kaçınmayı geçiş yolu planlayıcısı yapar (A6.3, büyütülmüş engeller). Makale de engel kısıtının yalnızca çarpışmayı önlediğini, yönü global planın vermesi gerektiğini söylüyor (§5.4). |
| 2 | **τ_engel = 3 s** (`params.AVOID_OBST_TIME_HORIZON_S`) | Kısıt v·n ≤ (d − r)/τ: izin verilen yaklaşma hızı mesafeyle doğrusal azalır. Gereken yavaşlama en fazla v/τ ≤ v_max/τ. Bunun a_max'ı aşmaması için τ ≥ v_max/a_max = 3 / 1 = **3 s** (Grøntved vd. 2023 hareket modeli, CLAUDE.md §13). 3 s < 10 s (robotlar için τ), makalenin "smaller value of τ" koşulu da sağlanıyor. Sayı türetilmiş, uydurulmamış; yine de deney parametresi değil, simülasyon güvenlik ayarı. |
| 3 | Yalnızca **d − r < τ_engel · v_max = 9 m** olan kenarlar | Daha uzaktaki kenarın yarım düzlemi bütün hız dairesini (|v| ≤ v_max) içerir, yani hiçbir hızı yasaklamaz. Performans için atlanır; sonuç değişmez. |
| 4 | Engel şekli: gerçek boyutta poligon; İHA yarıçapı r = `UAV_RADIUS_M` (0,386 m) | Plan 1. madde. Büyütülmüş engel (0,92 m) kullanılmaz. |

**Uygulama (§5.4'ün kenar başına uygulanması):**
- Makale engelleri çizgi parçalarıyla modelliyor. Her kenar için İHA'ya göre en yakın nokta q bulunur, d = |q|, n = q/d. Kenar ⊕ D(0, r) dışbükey bir "kapsül"dür. v_opt = 0 iken VO^τ'nun 0'a en yakın noktası (d − r)·n/τ'dur. Bu noktadaki teğet yarım düzlem: **v·n ≤ (d − r)/τ**. Dışbükeylikten, kenarın VO'sunun tamamı yasak tarafta kalır, yani kısıt güvenli yönde.
- Durmak (v = 0) her kısıtı sağlar. Bu yüzden engel kısıtları kendi aralarında hiçbir zaman çelişmez.
- **Zaten çok yakınsa** (d ≤ r): kısıt v·n ≤ 0, yani daha fazla yaklaşamaz ama dışarı itilmez (RVO2'deki "collision with obstacle" durumu). Şerit kenarında uçuşa böylece izin verilir.
- **İHA merkezi engelin içindeyse** (ölçülen takip hatası: 0,5 m'ye kadar): o engelin kısıtları atlanır. Yoksa her kenar dışarı çıkışı da yasaklar ve İHA kilitlenir. Sınırlılık olarak yazılır.
- Doğrusal program: engel satırları önce gelir. `_lp3` yalnızca robot satırlarını gevşetir, engel satırları projeksiyonda değişmeden kalır (RVO2 `linearProgram3(..., numObstLines, ...)`).
- Bu uygulama RVO2'den biraz daha temkinli. RVO2 köşelerde ayrıca bacaklar kuruyor; biz her kenarı ayrı ele alıyoruz ve bütün yarım düzlemlerin kesişimini alıyoruz.

**Testler** (`tests/test_avoidance_obstacles.py`):
- (a) Engel listesi boşken `avoid` A6.2 ile birebir aynı sonucu verir.
- (b) İki İHA kaçınırken biri engel kenarına doğru itilir, ama engele girmez.
- (c) Tercih edilen hız engele doğruysa İHA kenardan önce durur, içeri girmez.

**Sınırlılık (testte görüldü, 9 Aralık 2026):** Engel kısıtı ORCA devredeyken İHA'yı engelin r kadar önünde tutar. ORCA bitince `fly_to` sıradaki noktaya **bulunduğu yerden düz** gider; bu düz gidiş engellere göre kontrol edilmez. Kafa kafaya testinde (b) ORCA'dan sonraki düz dönüş engelin köşesini 0,46 m kesti. Gerçek uçuşta sıradaki nokta büyütülmüş engellerle planlanmış geçiş yolunun bir köşesi olduğu için risk daha küçük, ama sıfır değil. Çözüm adayı (şimdi kod yok): ORCA bitince kalan geçiş yolunu bulunulan konumdan yeniden planlamak. **12 Aralık 2026: A6.5 ile düzeltildi** (aşağıda).

**Kod:** `swarm_sim/avoidance.py` (`obstacle_lines`, `new_velocity(..., num_obst)`, `avoid(..., obstacles=)`, `AvoidingOffboard(..., obstacles=)`), `swarm_core/params.AVOID_OBST_TIME_HORIZON_S`, `fly_multi` engelleri senaryodan verir. Testler: `tests/test_avoidance_obstacles.py` (9 test).

**Bu uçuşa (9 Aralık) etkisi:** ORCA yalnızca kalkış bölgesinde, (0,0)–(0,8) arasında devredeydi. 9 m içinde hiç engel kenarı yoktu. A6.4 bu uçuşu değiştirmezdi; şerit ucundaki taşmalar ORCA kapalıyken oldu (aşağıda).

## A6.5 — ORCA'dan sonra rotaya dönüş (12 Aralık 2026, kullanıcı isteği; kod var)

**Sorun:** A6.4'te bulunan sınırlılık. ORCA bitince `fly_to` bulunulan yerden sıradaki noktaya düz gidiyordu ve bu düz gidiş engellere bakmıyordu. Kafa kafaya testinde uçuşun tamamı ölçülünce İHA merkezi engelin içine girdi: engel üst kenarı −1 m'deyken 1,05 m, −2 m'deyken 0,48 m. (A6.4 sırasında 0,46 m not edilmişti; o ölçümün ayarı kayıtlı olmadığı için burada yeniden ölçüldü.)

**Çözüm (kullanıcının tarifi):**
- ORCA biter bitmez (etkin → etkin değil geçişi) `AvoidingOffboard` bir bayrak kurar.
- `fly_to` bir sonraki adımda bulunulan noktadan sıradaki noktaya giden düz parçayı kontrol eder. Ölçü: her engelden en az İHA yarıçapı r = 0,386 m uzak mı? Bu, ORCA'nın kullandığı gerçek engel + r ölçüsüyle aynı.
- **Düz gidiş güvenliyse:** hiçbir şey değişmez, eski davranış sürer.
- **Güvenli değilse:** uçuşun geçiş yolu planlayıcısıyla (`Environment.shortest_path`; corrected modda engeller 0,92 m büyütülmüş, A6.3) bulunulan noktadan sıradaki noktaya engelden kaçan yol hesaplanır. İHA bu yolun köşelerinden geçer.
- Her köşede durur; bu, geçiş yollarındaki köşe davranışıyla aynı.

**Kod:**
- `swarm_sim/avoidance.py`: `straight_is_clear`, `rejoin_waypoints`, `AvoidingOffboard(..., env=)`, `needs_rejoin`.
- `swarm_sim/fly_task.fly_to`: küçük kanca. Bayrağı yalnızca `AvoidingOffboard` kurar; çıplak offboard'da bayrak hiç yok.
- `swarm_sim/fly_multi.py`: geçiş ortamını katmana verir.
- `swarm_core`'a dokunulmadı.

**Testler** (`tests/test_avoidance_rejoin.py`, 6 test):
- Kafa kafaya köşe kesme düzeldi (üst kenar −1 m ve −2 m). Eski giriş 1,05 m / 0,48 m; yeni durumda merkez engelden ≥ 0,43 m uzakta ve iki İHA da hedefe varıyor.
- Engel uzaksa yörünge birebir aynı.
- `rejoin_waypoints` birim testi.
- **ORCA'sız uçuşta değişiklik yok:** sahte PX4 ile `fly_to`'nun komut dizisi, çıplak offboard ile ORCA katmanı açık ama hiç devreye girmemiş durumda birebir aynı (katman kapalıyken de).
- `fly_to` gerçekten dönüş yolunun köşesinden geçiyor ve hedefe varıyor.

### Etkileşimler ve sınırlar (neyi kapsamıyor)
- **Pay küçük:** Dönüş yolu büyütülmüş engellerle (0,92 m) planlanıyor. Ama ORCA İHA'yı engelin yalnızca r = 0,386 m önüne bırakabiliyor. Dönüşün ilk parçası engelden r kadar uzakta başlıyor ve yolun başındaki küçük düzeltme (`snap_out`) bu açığı tam kapatmıyor. Testte merkez engelden 0,43 m uzakta kaldı: gövde değmiyor, ama A6.3'ün 0,92 m'lik payı (takip hatası dahil) bu kısa parçada yok.
- **Yalnızca ORCA bittiği anda bakılır.** ORCA devredeyken engel kısıtı A6.4 ile sağlanıyor; dönüş yolu uçulurken ORCA yeniden başlarsa döngü tekrar eder.
- **Konum tutma aşaması kapsamda değil:** son 0,5 m'de PX4 konum denetleyicisi çalışıyor. Bu aşamada ne ORCA ne dönüş planı var (A6.2'den bilinen sınırlılık).
- **Engel kontrolü gerçek engel + r ile, plan büyütülmüş engellerle yapılıyor.**
  - Düz gidiş engelden r ile 0,92 m arasında geçiyorsa plan yapılmaz ve düz gidilir. Bu bilerek seçildi: şerit uçlarının engele değdiği veri seti durumunda (9 Aralık gözlemi) gereksiz dolaşmalar olmasın.
  - Sıradaki nokta şerit ucuysa ve şerit engele r'den yakınsa, dönüş yolu ucun yakınına dolaşır. Bu durum testte yok.
- **Zaman aşımı:** Dönüş yolu ve köşelerdeki duruşlar adımı birkaç saniye uzatır. Adım başına 60 s sınırı (`STEP_TIMEOUT_S`) değişmedi; çok uzun bir dolaşmada adım zaman aşımına düşebilir.
- **Yol bulunamazsa** düz gidilir ve uyarı yazılır (eski davranış).
- **paper_compat modunda** geçiş ortamı engelleri %95 küçültüyor. Dönüş yolu o ortamla planlanır, yani payı daha da küçük.
- **Diğer İHA'lar dönüş planında hesaba katılmaz.** Dönüş yolu yalnızca statik engellere göre çiziliyor; İHA'lar arası güvenliği yine ORCA sağlıyor.
- **CBBA maliyeti değişmedi.** Dolaşma süresi atamaya yansımıyor; ORCA'nın kendisi gibi planlanmamış bir sapma.
- **Gerçek uçuşta (Gazebo) henüz denenmedi.** Testler yalnızca nokta İHA benzetimi ve sahte PX4 ile.

## 9 Aralık 2026 uçuşu — gözlemler (iki İHA, CBBA corrected + ORCA, engel payı 0,92 m)

Kayıt: `docs/evidence/flight_2026-12-09/` (run.json, orca_events.csv, report.txt). Şekiller: `docs/figures/flight_2026-12-09_top.png`, `..._distance.png`. Atama: İHA-1 25, 44, 43, 41; İHA-2 1, 2, 4, 3 (1 ve 2 ters).

### Gözlemlenen davranış: görev başında İHA-1 geri gidiyor (kullanıcı kararı: olduğu gibi kalır, tezde yazılır)
- Görev başında iki İHA kalkış noktalarının üstünde: yatayda 3 m, dikeyde 5 m.
- ORCA'nın yatay bileşik yarıçapı √(11² − 5²) = 9,8 m, yani 3 m'den büyük. ORCA bu yüzden İHA'ları zaten çakışmış sayıyor ve "bir adımda ayrıl" kuralını uyguluyor (`orca_line`, çakışma dalı):
  - İHA-2 kuzeye itiliyor: (0; 3,0) → (0; 6,3), 1,7 s.
  - İHA-1 güneye, **geriye** itiliyor: (0; 0) → (−0,17; −4,52), 3,5 s.
- **İHA-1 alanın 4,5 m dışına çıktı** (alan sınırı y = 0). Rotaya en büyük uzaklık 5,23 m (görev başından 2,7 s sonra).
- Nedeni: CBBA İHA-1'e kuzeydeki şeritleri verdi. İHA-1'in yolu İHA-2'nin kalkış noktası (0,3)'ten geçiyor (A6.3 ek'teki kesişme; uçuş öncesi kontrol GÜVENSİZ uyarmıştı).
- Mesafe kuralı ihlal edilmedi: görev aşaması GÜVENLİ (başlangıç 5,66 m, 1,6. s'de 10 m'yi geçiyor, sonra en az 10,47 m).
- Tezde ORCA'nın görünür bir örneği olarak yazılacak. Sınırlılık: ORCA alan sınırını bilmiyor.

### Şerit uçlarındaki engel taşması: veri seti özelliği (kullanıcı kararı: şimdilik düzeltme yok)
Ölçüm aynı kayıttan yapıldı, 0,10 m'den derin bütün girişler (10 giriş, her biri 1,5–2,6 s):

| İHA | Engel | Merkezin en derin girişi | Planlanan rotanın oradaki derinliği | Takip hatası (rotaya uzaklık) | Gövde örtüşmesi (merkez + r) |
|---|---|---|---|---|---|
| 1 | 3 | 0,41 m | 0,00 m | 0,46 m | 0,80 m |
| 2 | 4 | 0,40 m | 0,00 m | 0,50 m | 0,78 m |
| 2 | 9 | 0,52 m | 0,00 m | 0,52 m | 0,90 m |

- **Raporlanan 0,41–0,52 m'nin tamamı takip hatası.** Bu sayı İHA *merkezinin* derinliği. Planlanan rotanın derinliği her noktada 0; şerit uçları tam kenarda.
- Bütün girişler **şerit ucundaki dönüş noktasında** oluyor: rotaya uzaklık, en yakın rota köşesine uzaklığa eşit. Yani İHA durma sırasında hedef noktayı geçiyor. Hiçbiri ORCA devredeyken olmadı.
- **İHA yarıçapı bu sayıda yok; üstüne eklenir.** Şerit ucu kenarda olduğu için, takip hatası sıfır olsa bile gövde engele r = 0,386 m girer. Örnek: engel 9'daki 0,90 m'lik örtüşmenin 0,39 m'si (%43) yarıçaptan, 0,52 m'si (%57) takip hatasından.
- **Veri seti özelliği:** CoverageTasks (Grøntved vd. 2023) şerit uçlarını engel kenarına koyuyor. Geçiş yollarında güvenlik payı var (A6.3), şeritlerde yok (A6.3 sınırlılık 1).
- Engellerde çarpışma geometrisi yok (görselleştirme), bu yüzden simülasyonda temas olmuyor.

### Takip hatası: ORCA dahil ve hariç (kullanıcı sorusu)
- Rapordaki 0,52 m **ORCA'yı içermiyor.** ORCA aralıkları ve bitişten sonraki 15 s (`flight_report.AFTER_ORCA_S`) çıkarılıyor.
- Rapor artık ikisini de yazıyor:

| İHA | Hariç: ort / %95 / en büyük | **Dahil:** ort / %95 / en büyük | 1 m'den büyük sapma |
|---|---|---|---|
| 1 | 0,12 / 0,41 / 0,52 m | 0,22 / 0,42 / **5,23 m** (görev başından 2,7 s) | 0,9–4,8. s (geri gitme ve dönüş) |
| 2 | 0,08 / 0,27 / 0,52 m | 0,29 / 2,16 / **4,00 m** (görev başından 2,7 s) | 1,0–14,6. s (çapraz bacak) |

(Raporda süreler arm'dan itibaren; görev arm'dan 15,2 s sonra başlıyor.)
- **Videodaki gözlem doğrulandı.** ORCA İHA-2'yi (0; 6,3)'e itti. ORCA bitince `fly_to` sıradaki noktaya, geçiş yolunun (41, 35) köşesine, **bulunduğu yerden düz** gidiyor. Kesikli rota ise (0,3)'ten çizilmiş. İki doğru köşeye kadar birleşmiyor, en büyük fark 4,0 m. Sapma 1 m'nin altına görev başından 14,6 s sonra iniyor.
- Sınırlılık: ORCA sonrası rotaya dönüş "sıradaki noktaya düz" yapılıyor, planlanan doğruya geri dönülmüyor. Geçiş yolunda bu düz gidiş büyütülmüş engellere göre kontrol edilmiyor. Bu uçuşta engele yaklaşılmadı (çapraz bacak açık alanda).

## D7 ve D8 — İHA sayısı–bitiş süresi deneyi ve şerit bölme (PLAN, 9 Aralık 2026; kod yok)

> **Bizim genişletmemiz.** İki deney de Grøntved vd. 2023'te yok. Hareket modeli, puan ve CBBA makaledeki gibi kalır (C3, C4); yeni olan deney tasarımı ve şerit bölme. Sıra: **önce D7, sonra D8** (kullanıcı kararı). Bu bölüm onaylanmadan kod yazılmaz (§14.1).

**İlgili literatür:**
- Whitten, A. K., Choi, H.-L., Johnson, L. B., How, J. P. (2011). Decentralized task allocation with coupled constraints in complex missions. *Proceedings of the 2011 American Control Conference*, 1642–1649. DOI 10.1109/ACC.2011.5990917.
  - Künye Crossref kaydından doğrulandı (9 Aralık 2026). Tam metin henüz okunmadı.
  - Bildiğimiz kadarıyla (tam metinden doğrulanacak): CBBA'yı görevler arası bağlı kısıtlarla (ör. iki görevin birlikte ya da belli bir zaman sırasıyla yapılması) genişleten CCBBA'yı tanıtıyor.
  - D8'deki "ortada kafa kafaya gelme" bu tür bir bağlı kısıttır. İlk sürümde CCBBA uygulanmayacak; daha basit bir zaman ayrımı kullanılacak (aşağıda).

### D7 — İHA sayısı ve bitiş süresi (önce bu)

**Soru:** AC10_0000 aynı CBBA ile 1, 2 ve 4 İHA'ya dağıtılınca en uzun rota süresi (makespan) nasıl değişiyor?

| Ayar | Değer | Kaynak / gerekçe |
|---|---|---|
| Ortam | AC10_0000 (107 görev, 10 engel) | Veri seti (§12). Gazebo uçuşlarıyla aynı ortam |
| İHA sayısı | **1, 2, 4, 6** | Kullanıcı kararı (9 Aralık 2026). 6 İHA yalnızca ortak kalkış (0,0) ve sınırsız kapasite. 8 İHA çıkarıldı (aşağıda "D7 ek kararlar") |
| Mod | `corrected` | K14: projenin kendi deneyleri |
| Hareket modeli, λ, ω | v_max 3 m/s, a_max 1 m/s², λ 0,95, ω 15 | [G §V], C4 |
| Başlangıç | Bütün İHA'lar için ortak depot (0,0) | Ortak depot [G §V-A, K4]. Yer (0,0) **bizim seçimimiz**: Gazebo kalkış noktası. Rastgele depot (K4 kuralı, 5 tohum) duyarlılık analizi olarak eklenebilir (test ayarı) |
| Kapasite (ana koşu) | **Sınırsız** | **Bizim seçimimiz.** Soru, bütün alan tarandığında bitiş süresi. Kapasite sınırı görev bıraktırırsa İHA sayıları karşılaştırılamaz |
| Kapasite (ek koşu) | 2 İHA: 1200 s ve 1500 s; 4 İHA: 750 s | 1200 s: [G §V-A, PDF s. 6] ve Fig. 2–3 alt yazıları. **1500 s (2 İHA) ve 750 s (4 İHA): [G Fig. 4 ve Fig. 5 alt yazıları, PDF s. 7] — tam metinden doğrulandı (9 Aralık 2026):** "across 2 to 14 agents in steps of 2 agents with the capacity constraints set to 1500 s, 750 s, 600 s and the remaining to 500 s, respectively". İHA sayısı–kapasite eşlemesi "respectively" sırasından (2→1500, 4→750, 6→600, 8–14→500). Tamamlanan görev sayısıyla birlikte raporlanır |
| 1 İHA kapasitesi | Makalede yok | Ek koşu yapılmaz. Not: şeritlerin toplam uzunluğu 3206,4 m; hız rampası modeliyle (`motion.ramp_time`) yalnızca şeritleri uçmak 1383,5 s sürer, geçişler hariç. Yani tek İHA 1200 s'ye sığmaz |

**Ölçütler:**
- **Makespan:** en uzun İHA rota süresi. Tanım D2'deki "en uzun İHA süresi" ile aynı [G Fig. 4]; depoya dönüşün dahil olup olmadığı D2'deki tanımdan alınır.
- Toplam uçuş süresi (bütün İHA'lar).
- İHA başına görev sayısı ve süresi (denge).
- Hızlanma T₁/T_N ve verim T₁/(N·T_N).
- Tamamlanan görev sayısı (ek koşuda).
- CBBA tur ve mesaj sayısı (D3 gibi).

**Not:** CBBA makespan'ı en aza indirmiyor; zamana göre indirimli toplam ödülü en büyütüyor (C3). Makespan bir sonuç ölçütü, amaç fonksiyonu değil. Tezde böyle yazılacak.

**Beklenen kontroller (test):**
- N = 1'de bütün görevler tek İHA'da.
- Makespan N arttıkça artmamalı. Artarsa, nedeni (amaç fonksiyonu farkı) raporlanır, gizlenmez.
- Her N'de 107 görevin her biri tam bir İHA'da.

**D7 ek kararlar (kullanıcı, 9 Aralık 2026):**
- Hocanın sorusu: "İHA'lar daha fazla olursa ne olur?" Bu yüzden 6 İHA eklendi. Yalnızca ortak kalkış (0,0) ve sınırsız kapasiteyle koşuluyor; rastgele kalkış yok.
- **8 İHA çıkarıldı.** Neden hesap süresi: 2 İHA 65 turda yakınsadı (1124 s, tur başına ~17 s). 6 ve 8 İHA'nın ilk 10 turu ise 19 dakikayı aştı. 107 görev ve sınırsız kapasiteyle her İHA her turda büyük bir demet kuruyor.
- Ek ölçütler, hepsi kayıtlı atamalardan (koşuyu tekrarlamadan) hesaplanır (`experiments/d7_report.py`):
  - **Mesaj sayısı** = tur × N × (N − 1). Ağ tam bağlı [G §V]; her turda her İHA her komşusuna bir mesaj bırakır (`network.run_round`).
  - **Toplam mesaj boyutu.** Mesaj (y, z, s) [Choi 2009 §IV-B]. Bizim ölçü tanımımız: 8 bayt/değer, sıkıştırma ve başlık yok; bir mesaj = 8·2·n_görev + 16·N bayt. Gerçek bir telsiz protokolünün boyutu değildir.
  - **Hesap süresi:** duvar saati, Python, tek çekirdek. Koşular paralel çalıştığı için makinenin yüküne bağlıdır.
  - **Yakınlaşma sayısı.** Rotalar hız rampası modeliyle, ortak kalkıştan aynı anda başlatılır; görevini bitiren İHA son noktasında bekler (depoya dönüş dahil değil). Bir çiftin mesafesi 10 m'nin üstündeyken altına inerse 1 sayılır. Ortak kalkıştaki ilk ayrılma sayılmaz. Yatay mesafe kullanılır (Python deneyinde irtifa katmanı yok; en kötü durum).
- Ek grafik: İHA sayısı – mesaj sayısı (`docs/figures/d7_messages.png`).
- **Çalıştırma:** koşular paralel ve oturumdan bağımsız çalışır. Her koşunun sonucu bitince hemen kendi dosyasına yazılır (`experiments/results/d7/`).
  - Bir oturum kesintisinde kaydedilmemiş sonuçlar kaybolmuştu. Bu yüzden 1 ve 2 İHA yeniden koşuluyor.
  - Yeniden koşunun ilk koşuyla aynı çıkması gerekiyor (1 İHA 1812,6 s / 1 tur; 2 İHA 1075,5 s / 65 tur). CBBA deterministik; bu bir tekrarlanabilirlik kontrolüdür.

**D7 sonuçlar (14 Aralık 2026: 22/22 koşu bitti; `ana_n6` 13 Aralık'ta 338 turda bitti, makespan 440,1 s).** Getiri 4 → 6 İHA'da azalıyor (verim 0,84 → 0,69; eklenen İHA başına kazanç 268 s → 49 s); 6 İHA'da kaybın ~78 s'si yük dengesizliğinden, ~60 s'si tekrarlanan kalkış–dönüş yolundan. Ayrıntı `docs/evidence/d7/yorum.md`.

*12 Aralık ara notu (tarihçe):*
- Tam tablo: `docs/evidence/d7/results.md`. Şekiller: `docs/figures/d7_makespan.png`, `docs/figures/d7_messages.png`.
- 22 koşudan 21'i bitti.
- `ana_n6` 10 Aralık'ta 65. turdayken bilgisayar kapandı ve koşu baştan başladı (ara kayıt yok, aşağıya bakın).
- Tekrarlanabilirlik geçti: yeni koşular ilk koşuyla birebir aynı (1 İHA 1812,6 s / 1 tur; 2 İHA 1075,5 s / 65 tur).
- Sade dille yorum: `docs/evidence/d7/yorum.md` (results.md her rapor çalıştırmasında yeniden yazıldığı için ayrı dosya). 6 İHA bitince rapor yeniden üretilecek ve yorum güncellenecek.

**Ara kayıt (checkpoint) — İLERİDE YAPILACAK (12 Aralık 2026, kullanıcı notu; henüz kod yok).**
- Sorun: Uzun koşuların sonucu yalnızca koşu bitince yazılıyor. `ana_n6` ~2 saat ilerlemişken bilgisayar kapandı ve bütün ilerleme kayboldu.
- Öneri:
  - Her K turda bir, her İHA'nın CBBA durumu ve tur sayacı t kaynak koşunun `state/` klasörüne atomik olarak yazılır (geçici dosya + yeniden adlandırma; `write_json_atomic` gibi).
  - CBBA durumu: y, z, s, demet, yol, ω sayacı (`removal_list`).
  - Yeniden başlatmada ara kayıt varsa koşu oradan sürer.
- Doğrulama: CBBA deterministik. Kesilip devam ettirilen bir koşu, kesilmeyen koşuyla aynı sonucu vermeli (makespan, tur, atama). Bu bir test olur.
- Dikkat: tur döngüsü `swarm_core/network.run` içinde. `on_round` geri çağrısı yalnızca (t, yakınsayan sayısı) veriyor, ajanların durumunu vermiyor. Ara kayıt için ya `swarm_core`'a küçük bir ek gerekir (ör. `on_round`'a ajanları da vermek ve başlangıç durumundan devam etmek), ya da koşucu tur döngüsünü kendisi yürütür. Hangisi seçilirse önce plan, sonra kod.
- K değeri bizim seçimimiz olacak (ör. her tur: 6 İHA'da tur ~90 s, yazma maliyeti önemsiz).

### D8 — Şerit bölme (sonra bu)

**Fikir (hocanın önerisi):** Uzun bir şeridi iki İHA birlikte tarayabilir mi?
- Şerit ortadan ikiye bölünür ve iki ayrı yörünge görevi olur.
- İki yarının birleşimi asıl şeridin kendisi; tarama alanı değişmez, boşluk ya da üst üste binme yok.
- Giriş yönünü CBBA seçer: her yarı, diğer yörünge görevleri gibi iki yönde de değerlendirilir (corrected modda her ekleme yeri ve her yön, K14). Bu yüzden bir İHA baştan, diğeri sondan girebilir; ayrıca kod yazmaya gerek yok.
- İki yarı aynı İHA'ya da düşebilir. O zaman şerit ortada bir duruşla uçulur; maliyet bir ek rampa, v_max/a_max = 3 s.

**Bölme kuralı (öneri):**
1. **Alt sınır (hareket modelinden): L ≥ 2·v_max²/a_max = 18 m.**
   - Her yarı en az v_max²/a_max = 9 m olmalı. Bu, hız rampası modelinde İHA'nın 3 m/s'ye çıkıp yeniden durabildiği mesafe [G §V].
   - Daha kısa yarıda İHA hiç tam hıza çıkamaz; bölme yalnızca duruş maliyeti ekler.
   - AC10'da 62 şerit bu sınırı geçiyor.
2. **Eşik L_bölme, deney değişkeni (bizim genişletmemiz):**

   | L_bölme | AC10'da bölünen şerit sayısı | Açıklama |
   |---|---|---|
   | ∞ | 0 | Kapalı (D7 ile aynı) |
   | 100 m | 9 | Yalnızca alanı boydan boya geçen şeritler |
   | 60 m | 17 | |
   | 30 m | 30 | |

   - Bu eşiklerin akademik kaynağı yok. Uzunluk dağılımından seçildi (ortanca 22,5 m, en uzun 100 m). Deney sonucu hangi eşiğin işe yaradığını gösterecek.
   - Hepsi 1. maddedeki 18 m alt sınırının üstünde.
3. Bölme yalnızca bir kez yapılır (ikiye). Üç ve daha çok parça ilk sürümde yok.

**Ortada kafa kafaya gelme: güvenlik.** İki yarı farklı İHA'lara düşerse dört durum var:

| Giriş | Ne olur | Risk |
|---|---|---|
| İkisi de dış uçlardan (ortada buluşur) | İki İHA da ortadaki aynı noktaya gider | **Yüksek:** aynı hedef nokta |
| İkisi de ortadan (dışa doğru) | Ortadan ayrılırlar | Yalnızca ikisi aynı anda ortadaysa |
| Aynı yönde (arka arkaya) | Biri diğerinin bitirdiği noktadan başlar | Zaman örtüşürse |
| Zamanları örtüşmüyor | Biri bitirip uzaklaştıktan sonra diğeri gelir | Yok |

Katmanlar (önerilen):
1. **Uçuş öncesi çakışma kontrolü (deterministik).**
   - Hareket modeliyle her İHA'nın orta noktaya D_güv = `SIM_MIN_SEPARATION_M` = 10 m'den yakın olduğu zaman aralığı hesaplanır.
   - Farklı İHA'ların aralıkları örtüşüyorsa "çakışma" sayılır.
   - Mevcut `separation.check_phases` bütün rotalarda bunu zaten yakalar; D8 ayrıca orta nokta çakışmalarının sayısını raporlar.
2. **Zaman ayrımı: bekleme (önerilen çözüm).**
   - Orta noktaya geç varacak İHA, orta noktaya D_güv + d_dur = 10 + 4,5 = **14,5 m** kala, kendi şeridi üzerinde bekler (Hold).
   - Diğer İHA 10 m bölgesinden çıkınca devam eder.
   - d_dur = v_max²/(2·a_max) = 4,5 m, durma mesafesi [G §V hareket modeli]. Bekleme noktası, İHA'nın tam hızdan durup 10 m bölgesinin dışında kalabileceği yer.
   - Bekleme süresi o İHA'nın rota süresine ve makespan'a eklenir. CBBA puanı beklemeyi bilmez; bu fark raporlanır.
3. **İrtifa farkı tek başına yetmez.**
   - Mevcut 5 m fark (`SIM_ALT_STEP_M`) ile orta noktada 3B mesafe 5 m, yani 10 m eşiğinin altında.
   - ORCA'nın iki İHA'yı yok sayması için dz ≥ 2·5,5 = 11 m gerekir. 4 İHA'da bu 0–33 m arası katmanlar demek; seçilmedi.
   - İrtifa farkı ek katman olarak kalır.
4. **ORCA son güvenlik katmanı, çözüm değil.**
   - Hedef nokta ortak olduğunda ORCA iki İHA'yı en az yatay 9,8 m'de tutar (dz 5 m). Bu yüzden hedefe varamayan İHA kilitlenebilir.
   - Ayrıca hedefe son 0,5 m'de konum komutu gönderiliyor ve bu komut ORCA'dan geçmiyor (A6.2 sınırlılığı).
   - Kafa kafaya simetri kırma (`AVOID_SYMMETRY_BREAK_RAD`) var. Engel kısıtı (A6.4) da var; şeritler engel kenarında olduğu için önemli.
5. **İleride: CCBBA (Whitten vd. 2011).**
   - İki yarı arasına "aynı anda orta bölgede olmama" kısıtı CBBA'nın içinde verilir. Böylece çakışma atama sırasında önlenir, sonradan bekletilmez.
   - İlk sürümde yok; tezde gelecek çalışma olarak yazılır.

**Deney tasarımı:**
- D7 koşulları (AC10_0000, 1/2/4 İHA, sınırsız kapasite, corrected), L_bölme ∈ {∞, 100, 60, 30} m.
- Ölçütler: D7'dekiler, ayrıca orta nokta çakışma sayısı, toplam bekleme süresi, iki yarısı farklı İHA'lara düşen şerit sayısı, bölünen şeritlerin kaçının ikiden fazla İHA'da tarandığı (her zaman 0 olmalı).
- **Kontrol:** N = 1'de bölmenin makespan'ı kısaltmaması beklenir; yalnızca duruş maliyeti ekler (bölünen şerit başına ≤ 3 s, CBBA sıra değiştirirse daha farklı olabilir). Bu, uygulamanın doğruluk testi olarak kullanılır.
- Gazebo gösterimi isteğe bağlı: 2 İHA, bölünmüş tek bir 100 m şerit, bekleme kuralıyla.

**Kararlar (kullanıcı onayı, 9 Aralık 2026):**
1. D7 ana koşu sınırsız kapasite; makale kapasiteleri ek koşu. ✅
2. Bölme alt sınırı 18 m, L_bölme ∈ {∞, 100, 60, 30} m. ✅
3. Orta noktada 14,5 m'de bekleme kuralı; CCBBA gelecek çalışma. ✅
4. Ortak kalkış (0,0) + **5 rastgele kalkış noktasıyla duyarlılık analizi.** ✅
   - Kural K4: sınır kutusunda düzgün dağılım; alan dışı ve engel içi noktalar reddedilir [T23 CoverageProblem.py:69-74].
   - Tohum sabit ve kayıtlı: tek rastgele dizi, `random.Random(1352323)` (T23'ün tohumu, K4). Beş nokta bu diziden sırayla çekilir; tohum ve noktalar sonuç dosyasına yazılır.

**Önceki açık kararlar (artık onaylı):**
1. D7 ana koşusunda sınırsız kapasite.
2. Bölme alt sınırı 18 m ve L_bölme taraması {∞, 100, 60, 30}.
3. Güvenlik için bekleme kuralı (14,5 m), CCBBA'nın gelecek çalışmaya bırakılması.
4. Depot (0,0) ve rastgele depot duyarlılık analizinin yapılıp yapılmayacağı.

## D9 — "Neden CBBA?": Genetik Algoritma ile karşılaştırma (PLAN, 15 Aralık 2026; onaylandı)

**Kararlar (kullanıcı onayı, 15 Aralık 2026):**
1. Hızlı puanlayıcı (a), `swarm_core`'a dokunmadan. D7 bilinen sonuçlarında ve seçilen haritalarda, iki modda, eski puanlayıcıyla bit bit aynı sonuç testle gösterilir. GA bütçesi: hızlandırılmış CBBA corrected'ın CPU süresinin 1× ve 5×'i. ✅
2. Wilcoxon için `.venv`'e scipy kurulur. ✅
3. [CR06] ve [Y13] tam metinleri kullanıcı tarafından aranıyor. O zamana kadar kaynağı doğrulanamayan GA parametreleri "bizim seçimimiz / doğrulanmalı"; PDF gelince güncellenir. ✅
4. AC300, CoverageTasks deposundan indirilir (commit `1208372`, MIT lisansı); lisans ve commit belgeye yazılır. ✅
5. D9 koşuları D8 koşuları bittikten sonra başlar. ✅

> **Bizim genişletmemiz.** Hocanın sorusu: "Neden CBBA?" Grøntved vd. 2023 CBBA'yı yalnızca merkezi bir kesin/yaklaşık yöntemle (Agarwal & Akella 2022) karşılaştırıyor, metasezgiselle karşılaştırmıyor. Bu bölüm onaylanmadan kod yazılmaz (§14.1). Sonuç CBBA aleyhine çıksa da olduğu gibi raporlanır.

**Soru:** Aynı görevler, aynı puan, aynı hareket modeli, aynı kapasite ve aynı kalkışla, merkezi çalışan bir Genetik Algoritma (GA) CBBA'dan daha iyi atama buluyor mu? Bulursa bunun bedeli ne (hesap süresi, merkezde toplanması gereken veri, tek nokta arızası)?

### Kaynaklar (künyeler Crossref kaydından doğrulandı, 15 Aralık 2026; tam metinler henüz okunmadı)
- **[CR06]** Carter, A. E., Ragsdale, C. T. (2006). A new approach to solving the multiple traveling salesperson problem using genetic algorithms. *European Journal of Operational Research*, 175(1), 246–257. DOI 10.1016/j.ejor.2005.04.027. İki parçalı kromozom (görev sırası + İHA başına görev sayısı).
- **[Y13]** Yuan, S., Skinner, B., Huang, S., Liu, D. (2013). A new crossover approach for solving the multiple travelling salesmen problem using genetic algorithms. *EJOR*, 228(1), 72–82. DOI 10.1016/j.ejor.2013.01.043. İki parçalı kromozom için çaprazlama (TCX).
- **[W45]** Wilcoxon, F. (1945). Individual comparisons by ranking methods. *Biometrics Bulletin*, 1(6), 80–83. DOI 10.2307/3001968. Eşleştirilmiş işaretli sıralar testi.
- **[D06]** Demšar, J. (2006). Statistical comparisons of classifiers over multiple data sets. *Journal of Machine Learning Research*, 7, 1–30. Algoritmaları birden çok veri kümesinde karşılaştırırken Wilcoxon işaretli sıralar testini öneriyor. **DOI yok; künye doğrulanmalı.**
- **[H79]** Holm, S. (1979). A simple sequentially rejective multiple test procedure. *Scandinavian Journal of Statistics*, 6(2), 65–70. Çoklu test düzeltmesi. **DOI yok; künye doğrulanmalı.**
- **Doğrulanmalı:** GA işleçlerinin (seçim, çaprazlama, mutasyon) ve parametrelerinin [CR06]/[Y13]'teki tam tanımları. Tam metin okunmadan kod yazılmaz; erişilemeyen her değer "bizim seçimimiz" olarak işaretlenir.

### Benchmark
| Ayar | Değer | Kaynak / gerekçe |
|---|---|---|
| Veri | CoverageTasks AC300 (300 harita, 35–161 görev; ortalama 89,8) | §12; depo commit'i `1208372` (AC10_0000 ile aynı) |
| Harita seçimi | 300 haritadan **30**, `random.Random(20261215).sample(sorted(adlar), 30)` | Sayı kullanıcı kararı; tohum **bizim seçimimiz**; tohum ve liste `docs/evidence/d9/maps.json`'a yazılır |
| İHA ve kapasite | 2 İHA × 1500 s, 4 İHA × 750 s | [G Fig. 4–5]; yazarların sonuç dosyaları da tam bu ikisi (`2robots_1500capacity`, `4robots_750capacity`) |
| Hareket, λ, ω | v_max 3 m/s, a_max 1 m/s², λ 0,95, ω 15 | [G §V], C4 |
| Kalkış | Harita başına ortak rastgele depot, K4 kuralı ve T23 tohumu (1352323); bütün yöntemlerde aynı | K4. Yazarlarla karşılaştırma için T23'ün rastgele dizisi, yazarların dosyasındaki harita sırasıyla yeniden üretilir (aşağıda) |

### Yöntemler
1. **CBBA corrected** (projenin modu, K14) ve **CBBA paper_compat** (makaleyle uyumlu). `swarm_core`'a dokunulmaz.
2. **GA (merkezi)**, ayrı modül `baselines/ga.py` + `tests/test_ga.py`:
   - Kodlama: iki parçalı kromozom [CR06]. 1. parça bütün görevlerin bir permütasyonu; 2. parça İHA başına görev sayısı (toplamı = görev sayısı).
   - Çözme (bizim seçimimiz): her İHA kendi görevlerini sırayla uçar. Şeride giriş yönü, CBBA'nın kuralıyla seçilir: yakın uca gir [G §IV-A]. Bu yüzden yön için ayrı gen yok. Kapasiteyi aşacak görev atlanır ve atanmamış sayılır.
   - Uygunluk: aşağıdaki ortak puan, yani CBBA'nın amacıyla aynı.
   - Çaprazlama, mutasyon, seçim, nüfus, oranlar: [CR06] ya da [Y13] tam metninden. Erişilemeyen değerler "bizim seçimimiz".
   - Başlangıç nüfusu rastgele. CBBA çözümüyle tohumlanmaz, karşılaştırma bağımsız kalsın diye (bizim seçimimiz).
   - **10 tohum:** 1–10, kayıtlı.
   - **Hesap bütçesi:** aynı haritada ve aynı İHA sayısında CBBA corrected'ın CPU süresinin (1) 1 katı, (2) 5 katı. Süre `time.process_time` ile ölçülür (tek çekirdek). Böylece paralel koşular birbirinin bütçesini etkilemez.
     - Tek koşu 5× bütçeyle yapılır; en iyi çözüm 1× anında da kaydedilir. GA bütçeden bağımsız çalıştığı için bu iki ayrı koşuyla aynı sonucu verir; koşu sayısı 6'dan 5 kata iner.
3. **Eşik tabanlı model (D1-E):** henüz kodda yok, **D9'a girmez.** Hazır olunca aynı benchmark'ta eklenebilir.

### Ölçütler
- **Toplam puan:** Σ_İHA Σ_görev λ^τ, [G Eq. 6]. τ = depodan girişe kadar birikmiş geçiş süresi. Bütün yöntemlerin sonucu **aynı değerlendiriciyle** (swarm_core.scoring, corrected tanımı, depo terimi yok) yeniden puanlanır.
- **Makespan:** en uzun rota süresi, depoya dönüş dahil (K12).
- Toplam rota süresi ve atanmamış görev sayısı.
- **Çakışma:** aynı görevin birden çok İHA'da olması. GA'da yapı gereği 0; CBBA'da 0 olmalı.
- **Hesap süresi:** CPU (process_time) ve duvar saati.
- **İletişim** (bizim ölçü tanımımız, 8 bayt/değer, D7 ile aynı):
  - CBBA: mesaj sayısı = tur × N × (N−1); boyut = 8·2·n_görev + 16·N bayt/mesaj.
  - GA: merkeze N İHA durumu (kalkış x, y, kapasite: 24 bayt), görevler merkezde bilinmiyorsa 32·n_görev bayt. Geri dönüşte her İHA'ya kendi yolu: görev başına sıra + yön, 16 bayt.
  - İki sayı aynı tabloda verilir. Ayrıca nitel fark yazılır: GA'da merkeze herkesin ulaşması gerekir (tek nokta arızası); CBBA'da gerekmez.

### Eşleştirilmiş karşılaştırma ve istatistik
- **Birim:** harita. Her harita ve ayarda GA'nın 10 tohumunun **ortancası**, CBBA'nın tek (deterministik) sonucuyla eşleştirilir. Ayrıca GA'nın en iyi tohumu da gösterilir; bu GA'yı kayıran bir bilgidir.
- **Kazanma oranı:** kaç haritada GA > CBBA, eşit, GA < CBBA.
- **Fark:** ortalama ve ortanca; yüzde fark da verilir.
- **Test:** Wilcoxon işaretli sıralar, iki yönlü [W45]; algoritma karşılaştırmasında önerilen test [D06].
  - Karşılaştırma sayısı: 2 İHA sayısı × 2 bütçe × 2 CBBA modu × 2 ana ölçüt (puan, makespan) = 16 test. p değerleri Holm ile düzeltilir [H79].
  - `scipy.stats.wilcoxon` (karar 2).
- **Yazarların sonuçlarıyla karşılaştırma (paper_compat):** `benchmarks/AC300/2robots_1500capacity_AC300.csv` ve `4robots_750capacity_AC300.csv`.
  - Bu dosyalarda puan yok. Karşılaştırılan ölçütler maxRouteCost, totalRouteCosts ve iterations; harita harita fark ve oran.
  - Depot: T23 `random.seed(1352323)` bir kez çağırıyor; haritalar `os.listdir` sırasıyla işleniyor ve bu sıra CSV'deki satır sırası. Sınır 1,01 büyütülüyor. Bizim kopyamız bu diziyi CSV sırasıyla yeniden oynatır.
  - **Risk:** dizide bizim görmediğimiz başka rastgele çağrılar varsa kalkışlar tutmaz. O zaman fark olduğu gibi raporlanır ve neden yazılır.

### Süre tahmini (ölçümlerden)
- **Bizim CBBA'mız AC10_0000'da (107 görev):** 2 İHA × 1500 s, corrected 989 s; 4 İHA × 750 s 794 s (D7 ek koşu). paper_compat ilk 3 turda corrected'ın ~0,58'i kadar sürdü (63 s'ye 110 s).
- **AC300 ortalama ölçek:** CBBA süresi kabaca görev sayısının küpüyle büyüyor (profil aşağıda). E[(T/107)³] = 0,81 (yazarların dosyasındaki görev sayılarından).
- **Harita başına CPU:** CBBA corrected ≈ 800 + 640 s; paper_compat ≈ 460 + 370 s; toplam ≈ 2.300 s. 30 haritada ≈ **19 CPU-saat**.
- **GA:** 10 tohum × 5 × (800 + 640) s × 30 harita ≈ 2,16 milyon s ≈ **600 CPU-saat**.
- **12 paralel işle** (D7 ile aynı sınır) yaklaşık **52 saat (2+ gün)**. Bu çok uzun. Aşağıdaki hızlandırma önerilir.

### Hızlandırma önerisi (CBBA'nın sonucunu değiştirmeden)
**Profil (AC10_0000, 2 İHA, corrected, 3 tur, 15 Aralık 2026):**
- Sürenin %93'ü `Scorer.path_cost` (67 s) ve `Scorer.path_reward` (76 s) içinde. Her aday ekleme (görev × yer × yön) için rotanın tamamı baştan hesaplanıyor: demet başına O(n_görev · L²).
- Yol uzunlukları zaten önbellekte (`Environment`); darboğaz toplama işlemleri.

**Seçenekler:**
1. **Artımlı ekleme hesabı + kesin yeniden hesap (önerilen).**
   - Rotanın önek süreleri ve λ^τ toplamları bir kez hesaplanır. Bir eklemenin puanı ve süresi O(1)'de bulunur: ekleme sonrası kısım λ^Δ ile çarpılır.
   - Kayan nokta toplama sırası değiştiği için değerler son basamakta farklı olabilir. Eşitlik bozulmasın diye ikinci adım var: her görev için en iyiye ε (ör. 10⁻⁹·|S|) kadar yakın adaylar ve kapasite sınırına ε kadar yakın olanlar mevcut fonksiyonlarla **kesin** olarak yeniden hesaplanır. Seçim eski kuralla yapılır (`<=`, kesinlikle büyükse ters).
   - Böylece teklifler bit bit aynı kalır.
   - `swarm_core`'a dokunmadan yapılır: `baselines/fast_scorer.py` içinde `Scorer` alt sınıfı; CBBA ajanları deney kodunda bu puanlayıcıyla kurulur.
   - Tahmini hızlanma 10–30× (ölçülecek).
2. **Paralel:** haritalar ve tohumlar ayrı işlemlerde (D7 gibi). Sonucu hiç değiştirmez; zaten planda.
3. Bir turdaki ajanları paralel çalıştırmak: ajanlar tur içinde bağımsız. Sonucu değiştirmez ama işlem başına ek yük var; 1. seçenekten sonra gerekirse.

**Doğrulama testi:**
- Hızlı ve eski puanlayıcı aynı girdilerde **aynı** atamayı, yönleri, tur sayısını ve rota sürelerini vermeli (`==`, tolerans yok):
  - AC10_0000: D7 altın değerleri (1 İHA 1812,6 s / 1 tur; 2 İHA 1075,5 s / 65 tur; 4 İHA 538,8 s / 133 tur; kapasiteli 2×1500, 4×750), iki modda.
  - 30 haritanın her birinde 2 ve 4 İHA, iki modda. Eski puanlayıcıyla koşu zaten "CBBA referansı" olarak gerekecek; olmazsa ilk 5 harita.
- Rastgele özellik testi: rastgele rota + ekleme için artımlı değer, tam hesaba 10⁻⁹ içinde.

**Önemli yan etki (karar 1: (a) seçildi):** GA'nın bütçesi CBBA'nın hesap süresine bağlı. CBBA 20 kat hızlanırsa GA'nın bütçesi de 20 kat küçülür. Bu adildir (iki yöntem de en iyi uygulamasıyla), ama sonuç uygulamanın verimliliğine bağlı olur. Seçenekler:
- (a) Bütçe = hızlandırılmış CBBA'nın süresi (önerilen; GA da aynı hızlı değerlendiriciyi kullanır).
- (b) Bütçe = eski, yavaş CBBA'nın süresi (GA'ya daha cömert; hesap ~600 CPU-saat).

**Hızlandırmayla tahmin (a):** CBBA ~1–2 CPU-saat + GA ~20–60 CPU-saat; 12 paralelde **3–6 saat**. Kod ve testler ~1 gün iş. Hızlanma 10×'un altında kalırsa süre yeniden bildirilir.

### Çıktılar
- `docs/evidence/d9/maps.json` (tohum + harita listesi + kalkışlar), `results.md` + `results_all.json`, sade yorum `yorum.md`.
- Şekiller (`docs/figures/`):
  - `d9_score_paired.png`: harita başına CBBA ve GA puanı, eşleştirilmiş.
  - `d9_makespan_paired.png`.
  - `d9_compute_comm.png`: hesap süresi ve iletişim.
  - `d9_authors.png`: bizim paper_compat ile yazarların makespan değerleri.

### Etkileşimler ve sınırlar (planlanan)
- **GA merkezi:** iletişim kaybı ve İHA arızası (D4/D5) GA için tanımsız. D9 yalnızca atama kalitesini ve bedelini karşılaştırır; CBBA'nın dağıtık olmasının değeri nitel olarak yazılır.
- **Hesap bütçesi Python uygulamasına bağlı.** Sonuç "bu uygulamalarla, bu bütçede" diye yazılır.
- **30 harita AC300'ün tamamı değil:** sonuç bu örneklem için geçerli. Tohum kayıtlı olduğu için genişletilebilir.
- **Yön kararı GA'da çözme kuralıyla veriliyor** (yakın uç). corrected CBBA iki yönü de değerlendiriyor; bu GA'yı biraz kısıtlar. İstenirse yön geni eklenebilir.

### D9 uygulama durumu (15 Aralık 2026; kod hazır, koşular D8 bitince başlıyor)
- **Kod:**
  - `baselines/fast_cbba.py`: hızlı puanlayıcı; `CbbaAgent` alt sınıfı, swarm_core değişmedi.
  - `baselines/ga.py`: GA.
  - `experiments/d9_benchmark.py`: harita seçimi, kalkış dizisinin yeniden oynatılması, tek koşu, ortak değerlendirme.
  - `experiments/d9_runner.py`: koşu yöneticisi; D8 yöneticisi çalıştığı sürece bekler.
  - `experiments/d9_report.py`: tablolar, Wilcoxon + Holm, şekiller.
  - Testler: `tests/test_fast_cbba.py`, `test_ga.py`, `test_d9.py`.
- **Hızlı puanlayıcı:**
  - AC10_0000 alt kümelerinde iki modda eski `run_cbba` ile bit bit aynı (atama, yön, tur, rota süreleri; `==`).
  - Artımlı değerler kesin değere 1e-9 içinde. corrected modda ~10× hızlı, paper_compat'ta 2–5×.
  - Tam boy doğrulama koşu yöneticisinde:
    - 12 `verify_*` koşusu: AC10_0000'da D7'nin 6 durumu × 2 mod; corrected D7 kayıtlarıyla, paper_compat aynı koşuda eski puanlayıcıyla.
    - 20 `ref_*` koşusu: ilk 5 harita × 2/4 İHA × 2 mod, eski puanlayıcıyla.
- **Kalkış dizisinin yeniden oynatılması doğrulandı:**
  - Yazarların kodu her haritada kalkıştan sonra her ajan için 3 `random.uniform` daha çağırıyor (ajan rengi, T23 CBBA.py:28-33). Bu da yeniden oynatılıyor.
  - Denenen 3 küçük haritanın 2'sinde (AC1_0017, AC2_0005) bizim paper_compat sonucumuz yazarların dosyasıyla 2 ve 4 İHA'da **birebir aynı**: makespan, toplam süre ve tur. AC1_0012'de farklı (2 İHA: 823,8 / 811,4 s; tur 49 / 42). Neden henüz incelenmedi; raporda harita harita yazılır.
- **Gözlem (önceden var olan davranış):** eski `run_cbba` 1 İHA'lı paper_compat'ta yakınsamıyor (AC10 ilk 25 görev, 1000 tur). D9'da 1 İHA yok; testte iki sürümün aynı hatayı verdiği kontrol ediliyor. Nedeni incelenmedi.
- **GA parametreleri** (nüfus 100, turnuva 3, çaprazlama 0,9, mutasyon 0,2, seçkin 2, işleçler OX + ters çevirme/yer değiştirme): **bizim seçimimiz / doğrulanmalı.** [CR06]/[Y13] PDF'leri gelince güncellenecek.
- **İş sayısı:** 752 koşu. 600'ü GA: 30 harita × 2 İHA ayarı × 10 tohum; her koşu 5× bütçe, 1× kontrol anıyla.

### D9 ek: GA parametre kaynağı ve duyarlılık taraması (kullanıcı isteği, 15 Aralık 2026)
- **Parametre kaynağı (açık erişim, tam metin okundu):** Mahmoudinazlou, S., Kwon, C. (2023). A Hybrid Genetic Algorithm for the min-max Multiple Traveling Salesman Problem. arXiv:2307.07120v3, DOI 10.48550/arXiv.2307.07120. Yayın yeri belirtilmemiş. Sayfalar arXiv v3 PDF'inin sayfaları:
  - s. 18 (Bölüm 4 girişi): µ = 10, λ = 20, k_turnuva = 2, P_remove = 0,1.
  - s. 8–9 (Bölüm 3, Algoritma 1): nüfus µ ile µ+λ arasında. Her yinelemede turnuvayla iki ebeveyn seçiliyor, bir çaprazlama yapılıyor, bir çocuk üretiliyor (satır 4–8). Nüfus µ+λ olunca en iyi µ birey kalıyor (satır 9–11).
  - Çaprazlama her çifte uygulanıyor (satır 5). Bu yüzden **çaprazlama oranı 1,0**; bu bizim okumamız, kaynakta ayrı bir oran yok.
  - s. 14 (Bölüm 3.4): kesişme giderme P_remove = 0,1 olasılıkla uygulanıyor ve "can be considered a mutation" deniyor. Bu yüzden **mutasyon olasılığı 0,1**. Mutasyon işleci bizim.
  - Carter & Ragsdale 2006 ve Yuan 2013 bu makalede de anılıyor (s. 5, Tablo 1 s. 8), ama parametreleri verilmiyor. İkisi yapı kaynağı olarak künyede kalıyor; PDF'ler gelince güncellenecek.
- **Kaynaktan farklar (bizim seçimimiz, gerekçeleriyle; `baselines/ga.py` başı):**
  - Kodlama iki parçalı [CR06]. Kaynak tek tur + Split kullanıyor.
  - Kaynağın yerel aramaları yok (s. 14–16), çeşitlilik terimli uygunluk ve çeşitlendirme de yok. Bu, GA'mızı kaynaktaki HGA'dan zayıf kılar; sonuç "yerel aramasız GA" için geçerli.
  - Başlangıç nüfusu rastgele (kaynak sezgisellerle tohumluyor, s. 12–13).
  - Durma CPU bütçesiyle (kaynak: 2500 nesil iyileşmeme, s. 19).
  - İlk sürümün nesil tabanlı döngüsü (kaynaksız: nüfus 100 vb.) LEGACY olarak duruyor; D9 kullanmıyor.
- **Duyarlılık taraması:**
  - Bir seferde bir parametre değiştiriliyor, kaynaktaki değer merkezde:
    - µ/λ: 5/10, **10/20**, 20/40 (λ = 2µ oranı korunur).
    - Çaprazlama: 0,8, 0,9, **1,0**. Kaynak değeri üst sınır olduğu için merkezde olamıyor; iki değer altında.
    - Mutasyon: 0,05, **0,1**, 0,2.
  - İlk 5 harita (ref haritaları) × 2/4 İHA × 10 tohum × 6 varyant = 600 koşu. Ana koşulardan sonra kuyrukta.
  - Sonuçlar olduğu gibi ayrı tabloda raporlanır. **Ana karşılaştırmada kaynaktaki değerler kullanılır; en iyi değer sonradan seçilmez.**
