# Sürü İHA Bitirme Projesi — Claude İçin Proje Devam Notları
**Son durum: 18 Kasım 2026**

## 1. Projenin amacı

Kırıkkale Üniversitesi Bilgisayar Mühendisliği 4. sınıf öğrencisiyim. Bitirme projemin konusu:

**Sürü İHA'lar İçin Dağıtık Görev Paylaşımı Algoritması**

Projenin amacı, birden fazla insansız hava aracının (İHA) merkezi bir kontrol birimine bağlı olmadan, kendi aralarında haberleşerek görevleri paylaşmasıdır.

Örnek uygulama alanları:
- Arama-kurtarma
- Alan tarama
- Keşif ve gözetleme
- Bir İHA devre dışı kaldığında görevlerin yeniden dağıtılması

Temel hedef yalnızca İHA'ları uçurmak değil, **dağıtık görev atama algoritması geliştirmek ve bunu simülasyonda göstermek.**

Planlanan temel algoritma: **CBBA (Consensus-Based Bundle Algorithm)**. Bu algoritma, İHA'ların görevler için teklif oluşturmasını ve dağıtık şekilde uzlaşarak görevleri paylaşmasını sağlar.

Ayrıca lider seçimi ve iletişim kesintisi gibi durumları incelemek istiyoruz. Ancak bunların ayrıntılı tasarımı henüz tamamlanmadı.

## 2. Danışman hocanın beklentileri

Danışmanım Enes Ayan.

Hocanın özellikle üzerinde durduğu iki konu var:

**1. Görsel simülasyon:** Projenin yalnızca terminalde çalışan bir Python uygulaması olmasını istemiyor. İHA'ların gerçekten hareket ettiğinin görülebildiği bir simülasyon bekliyor. Bunun için Gazebo ve PX4 kullanmaya başladık.

**2. Görevlerin akademik dayanağı:** Hoca, görevleri neden bizim belirlediğimizi ve literatürde tanımlı görev türleri veya standart senaryolar olup olmadığını sordu.

Bu nedenle görev tanımlarını ve senaryo parametrelerini rastgele seçmek istemiyorum. Akademik yayınlara dayalı, gerekçelendirilebilir bir yapı oluşturmak istiyorum.

İncelenmesi önerilen temel çalışmalar:
- Gerkey & Matarić (2004): *A Formal Analysis and Taxonomy of Task Allocation in Multi-Robot Systems*
- Choi, Brunet & How (2009): *Consensus-Based Decentralized Auctions for Robust Task Allocation*

Bu çalışmaların kullanacağımız görev tanımları ve deney parametreleriyle ilişkisi ayrıca doğrulanmalı.

**Önemli:** Mevcut 20 görev, 5 İHA, 500 × 400 metre alan ve 20 metre tarama aralığı henüz akademik olarak doğrulanmış standartlar değil. İlk prototip için seçilmiş örnek değerler.

## 3. GitHub ve geliştirme ortamı

GitHub deposu:
https://github.com/Sevvalgungorr/distributed-uav-task-allocation

Geliştirme ortamı:
- Windows 11
- WSL2 üzerinde Ubuntu 24.04.5 LTS
- Visual Studio Code, WSL bağlantısıyla
- Python 3.12
- Python sanal ortamı: `.venv`
- Git
- CMake
- Gazebo Harmonic
- PX4-Autopilot
- MAVSDK Python 4.2.0

Ana proje dizini: `/home/sevval/suruiha`

PX4 dizini: `/home/sevval/PX4-Autopilot`

PX4, bitirme projesinin dışında ayrı bir klasöre kuruldu.

## 4. Mevcut proje dosyaları

```text
suruiha/
├── swarm_core/
│   ├── models.py
│   ├── coverage.py
│   └── tasks.py
├── swarm_sim/
├── scenarios/
│   └── h1.json
├── docs/
├── tests/
│   ├── test_coverage.py
│   └── test_task.py
├── main.py
├── CLAUDE.md
├── README.md
├── .gitignore
└── .venv/
```

### models.py

İki temel veri modeli oluşturuldu:

**UAV**
- `uav_id`
- `x`
- `y`
- `battery = 100.0`
- `is_leader = False`
- `distance_to()` fonksiyonu

**Task**
- `task_id`
- `x`
- `y`
- `priority = 1`
- `status = "OPEN"`
- `waypoints = []`

### tasks.py

`create_tasks()` fonksiyonu oluşturuldu.

Mevcut örnek senaryo:
- 500 × 400 metre alan
- 100 × 100 metrelik bölgeler
- 5 sütun, 4 satır
- Toplam 20 görev

Bölge merkezleri örneğin `(50,50)`, `(150,50)` şeklinde hesaplanıyor.

### coverage.py

`generate_zigzag()` fonksiyonu oluşturuldu.

Bir bölgeyi zikzak şeklinde taramak için waypoint noktaları üretiyor.

Mevcut örnek:
- Bölge boyutu: 100 metre
- Tarama çizgileri arası mesafe: 20 metre
- 5 paralel tarama çizgisi
- Toplam 10 waypoint

Bu tarama aralığının gerçek sensör özelliklerine göre gerekçelendirilmesi gerekiyor.

### main.py

Şu anda:
- 5 İHA oluşturuyor.
- 20 görev oluşturuyor.
- Görevleri terminalde gösteriyor.

Henüz gerçek CBBA görev atama algoritması tamamlanmadı.

### Testler

`pytest` kullanıyoruz. Son bilinen durumda 5 test başarıyla geçti.

Test komutu:

```bash
cd ~/suruiha
source .venv/bin/activate
python -m pytest tests/ -v
```

Son bilinen Git commit: `f357ce3` — `refactor: organize task generation and improve coverage paths`

Bu commit GitHub'a gönderildi. Daha sonraki yerel değişiklikler varsa Git durumuyla kontrol edilmeli.

## 5. Gazebo kurulumu — TAMAMLANDI

Gazebo Harmonic, Ubuntu WSL2 üzerine kuruldu. Windows üzerinde WSLg sayesinde Gazebo'nun grafik arayüzü açılabiliyor.

`gz sim -v 4 empty.sdf` komutuyla Gazebo arayüzünün çalıştığı doğrulandı. Ardından PX4 ile Gazebo bağlantısı kuruldu.

## 6. PX4 kurulumu — ÇALIŞIYOR

PX4-Autopilot GitHub'dan indirildi. Kurulum sırasında eksik bağımlılıklar nedeniyle hatalar alındı ve sırayla giderildi (`ccache`, `cyclonedds-tools`, `python3-kconfiglib`, `python3-empy`, `pyros-genmsg`, `libopencv-dev`, Python `lark` modülü). Bazı `apt` işlemlerinde IPv4 zorlaması kullanıldı.

PX4'ü çalıştıran komut:

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500
```

**Bu komut başarıyla çalıştı.** Gazebo'da `x500_0` isimli bir quadcopter göründü ve PX4 terminalinde `pxh>` komut ekranı açıldı.

Görülen uyarılar:
- `Preflight Fail: No connection to the GCS`
- `Preflight Fail: No heading reference`
- `Preflight Fail: height estimate not stable`

Bu uyarılar henüz tamamen incelenmedi. Güvenli arm/takeoff henüz doğrulanmadı.

**Önemli:** `pxh>` terminali Ubuntu Bash terminali değildir. `cd`, `python3` gibi Linux komutları burada çalışmaz. Bunun için VS Code'da yeni Bash terminali açılmalıdır.

## 7. MAVSDK kurulumu — TAMAMLANDI

MAVSDK proje sanal ortamına kuruldu (`python -m pip install mavsdk`), sürüm **4.2.0**. `python -c "import mavsdk; print('MAVSDK hazir')"` komutu başarılı.

**MAVSDK ile PX4 arasında gerçek bağlantı testi henüz yapılmadı.**

## 8. TAM OLARAK NEREDE KALDIK?

Bağlantı testi başarılı (Sistem ID: 1). Çalışan kod: `swarm_sim/connect_uav.py`. MAVSDK 4.x API kullanılıyor (`Mavsdk`, `add_any_connection`, `first_autopilot`, `udpin://0.0.0.0:14540`). Bilinen sorun: program kapanırken 'Bad file descriptor' uyarısı çıkıyor, bağlantıyı etkilemiyor.

## 9. Bundan sonraki teknik yol haritası

**Aşama 1 — Tek İHA bağlantısı — TAMAMLANDI (19 Kasım 2026):** MAVSDK bağlantısı (`swarm_sim/connect_uav.py`), sağlık kontrolü ve kontrollü kalkış–bekleme–iniş (`swarm_sim/takeoff_land.py`) simülasyonda başarıyla test edildi. Kalkış irtifası kodda belirlenmedi; PX4'ün varsayılan değeri (2,5 m) `get_takeoff_altitude()` ile okundu.

**Aşama 2 — Çoklu İHA simülasyonu:** Gazebo'da birden fazla x500, her İHA için ayrı PX4 örneği, Python'dan her İHA'yı ayrı kontrol. Önce 2–3 İHA, sonra 5 İHA.
- *İlk adım tamamlandı:* 2 İHA (`-i 0` → 14540 / Sistem ID 1, `-i 1` → 14541 / Sistem ID 2, Gazebo konumları (0,0) ve (0,3)) ile eşzamanlı kalkış–bekleme–iniş (`swarm_sim/multi_takeoff_land.py`) simülasyonda başarıyla çalıştı.
- *Gazebo kamera notu (2 Aralık 2026'da Deneme A'da kullanıldı, bkz. bölüm 15):* PX4 her İHA'yı başlatırken Gazebo kamerasını ona kilitliyor (`px4-rc.gzsim`). Aynı betik `PX4_GZ_NO_FOLLOW` ortam değişkeni tanımlıysa takibi hiç başlatmıyor; PX4 başlatma komutlarının başına `PX4_GZ_NO_FOLLOW=1` eklemek bunu önlemeli. Önce betiği okuyarak çıkarıldı; kullanıcı Deneme A'da bu değişkenle çalıştırdı.

**Aşama 3 — Dağıtık görev atama:** CBBA'yı Python'da geliştirmek, teklif ve maliyet fonksiyonları, görev çakışmalarını engellemek, merkezi karar verici olmadan paylaşım, birim testleri.

**Aşama 4 — Gazebo entegrasyonu:** CBBA sonucunu İHA'lara aktarmak, waypoint noktalarına gitmek, görev tamamlanma durumunu izlemek.

**Aşama 5 — Deneyler:** Görev tamamlama süresi, alan kapsama oranı, İHA başına görev dağılımı, tahmini enerji tüketimi, iletişim kesintisinin etkisi, İHA devre dışı kalınca yeniden paylaşım. Metriklerin kesin tanımları ve deney koşulları henüz belirlenmedi.

## 10. Çalışma şeklimle ilgili önemli bilgiler

1. **Adım adım ilerle.** Aynı anda çok fazla komut veya işlem verme.
2. Bir komut verdiğinde önce çıktısını göndermemi bekle.
3. Kodları VS Code'a doğrudan yapıştırabileceğim şekilde, doğru dosya yollarıyla ver.
4. Gereksiz karmaşık mimariler kurma. Kararlı ve anlaşılır çözümler tercih et.
5. Mevcut proje dosyalarını ve GitHub geçmişini koru.
6. Kodları GitHub'a göndermeden önce test et.
7. Akademik konularda kaynak göster; görevleri ve senaryo parametrelerini uydurma.
8. Açıklamaları Türkçe, anlaşılır ve bilgisayar mühendisliği öğrencisine uygun yap.
9. Bitirme projesinin ana konusu **dağıtık görev paylaşımıdır**. Sadece İHA uçurma veya formasyon uçuşu projesine dönüşmemeli.
10. Mevcut Gazebo/PX4 kurulumunu gereksiz yere silme veya baştan kurdurma.

## 11. Danışman hocanın beklentisi

Hocanın akademik görev tanımlarıyla ilgili beklentisi sonraki aşamalarda mutlaka ele alınmalı.

## 12. Görev veri seti kararı (18 Kasım 2026)

Hocanın "görevlerin akademik dayanağı" sorusu için görevleri CoverageTasks veri setinden alıyoruz:
- Kaynak: Grøntved, Lundquist, Christensen, "Decentralized Multi-UAV Trajectory Task Allocation in Search and Rescue Applications", ICAR 2023. DOI: 10.1109/icar58858.2023.10406912
- Veri seti: https://github.com/kasperg3/CoverageTasks (MIT lisansı, DOI: 10.5281/zenodo.7763104)
- Her görev bir tarama çizgisidir (iki nokta). İHA'nın çizgiyi hangi yönde uçacağı da atama sırasında seçilir.
- Başlangıç senaryosu: `scenarios/h1.json` (13 görev). Asıl deneyler için daha sonra AC300 kullanılacak.
  - **h1.json'un birimi belirsiz** (Huang 2001 örnek poligonu, alan 7 × 7 birim); yalnızca testler için kullanılacak. Grøntved vd. deneylerde yalnızca AC300 kullanıyor (10.000 m², metre cinsinden).
  - **h1.json'daki 9. görev sıfır uzunlukta** (`(7,0) → (7,0)`); veri setinin kendisinden geliyor. Yükleyici (`swarm_core/dataset.py`) bu görevi silmiyor; CBBA bunu nokta görev gibi işleyecek.
- Eski 20 bölgelik örnek senaryo (`tasks.py`) silinmeyecek, şimdilik kalacak.
- Projenin katkısı: makalede olmayan iletişim kaybı, İHA arızası sonrası yeniden atama, lider seçimi ve batarya ile görev devri.

## 13. Doğrulanmış deney parametreleri (Grøntved vd. 2023 tam metninden)

- **Hareket modeli:** v_max = 3 m/s, a_max = 1 m/s², hız rampası modeli (görevler arasında tam duruş).
  - *Simülasyonda bilinen küçük sapma:* Sınır 3 m/s; koddaki hız komutu 3 m/s ile sınırlı. `swarm_sim/fly_task.py` ile AC10_0000 görev 1–4 uçuşlarında ölçülen en yüksek yatay hız:
    - 19 Kasım 2026: **3,13 m/s** (son görevde; sınırın ~%4 üstü)
    - 25 Kasım 2026: **3,18 m/s** (görev 1 ve 2'de; sınırın ~%6 üstü)
    - Aşım %4–6 aralığında. PX4 hız denetleyicisinin takip sapmasından kaynaklandığı düşünülüyor; **nedeni doğrulanmadı.**
- **Puan:** zamana göre indirimli ödül, λ = 0.95. (trajallocpy kodunda 0.99 yazıyor, makale 0.95 kullanıyor.) Ödüller sabit.
- **Kapasite:** L_t = azami uçuş süresi (saniye).
  - Ana karşılaştırma: 2 İHA → 1200 s
  - Ölçeklenebilirlik deneyi: 2 İHA 1500 s, 4 İHA 750 s, 6 İHA 600 s, 8–14 İHA 500 s
- **Ağ:** tamamen bağlı; ω = 15 (Turner vd. 2017); başlangıç noktası rastgele ve tüm İHA'lar için ortak.
- **Veri seti:** yalnızca AC300 kullanılmış (10.000 m², 0–15 engel, 35–161 görev).
- **Merkezi karşılaştırma:** Agarwal & Akella, IEEE RA-L 2022.
- **Sonuçlar:**
  - Merkezi yönteme göre %1,9 fark
  - Nokta görevlere göre %6 iyileşme
  - En uzun İHA süresi: 2 İHA'da 972 s, 14 İHA'da 229 s
- **Yazarların gelecek çalışma olarak belirttikleri:** dinamik İHA kayıpları, kesintili haberleşme, gerçekçi simülasyon. Bu projenin katkısı tam olarak bu boşluk.

## 14. Çalışma kuralları

1. **Önce plan, sonra kod:** Yeni bir bileşene (ör. CBBA) kod yazmadan önce `docs/` altında bir plan dosyası yazılır. Plandaki her karar ve parametre kaynağıyla birlikte belirtilir (makale, bölüm/denklem). Plan onaylanmadan kod yazılmaz.
2. **Kaynaksız değer deney parametresi olamaz:** Kaynağı olmayan bir değer deney parametresi olarak kullanılmaz. Yalnızca test ayarı olarak kullanılabilir ve kodda "test ayarı" diye işaretlenir.
3. **Eski kod silinmez:** Kullanılmayacak kod silinmez, legacy olarak işaretlenir.
4. **Küçük, test edilmiş commit'ler:** Her parça test edilir ve ayrı commit edilir.

## 15. Çalıştırma talimatı (2 Aralık 2026'da doğrulandı)

### Bilinen tuzaklar
- **Gazebo her zaman önce `source ~/PX4-Autopilot/build/px4_sitl_default/gz_env.sh` ile açılmalı.** Yoksa PX4'ün sensör eklentileri yüklenmiyor. Belirtisi PX4'te `Preflight Fail: No valid data from Accel/Gyro` ve `barometer missing`.
- **`--gui-config` tam yolla verilmeli** (`~/suruiha/worlds/...`). Göreli yolla (`worlds/...`) XMLError verdi.
- **Arkada kalmış Gazebo kontrolü:** `pgrep -af "gz sim"`. (`pgrep -a gz` Gazebo'yu göstermiyor.) Çıktı boş değilse önce `pkill -f "gz sim"`. Aynı anda iki Gazebo açıksa yeni pencere eski Gazebo'daki modelleri de gösterir.
- **WSLg penceresi donarsa** (başlıkta "copy mode", `/mnt/shared_memory` yok, `/mnt/wslg/weston.log`'da `rdp_allocate_shared_memory ... Input/output error`): çözüm **bilgisayarı yeniden başlatmak**. `wsl --shutdown` yetmedi.
- `pxh>` terminali Bash değildir; her adım ayrı bir Bash terminalinde çalıştırılır.

### Büyük İHA ile tam başlatma sırası (tek İHA, Deneme A; 3 Aralık 2026'da ortak fonksiyonla yeniden doğrulandı)
Her terminal ayrı. Bir adım hazır olmadan sonrakine geçilmez.

```bash
# Terminal 0 — Gazebo (bizim dünyamız)
pgrep -af "gz sim"                      # boş olmalı
source ~/PX4-Autopilot/build/px4_sitl_default/gz_env.sh
gz sim -r ~/suruiha/worlds/ac10_0000.sdf --gui-config ~/suruiha/worlds/ac10_0000.gui.config

# Terminal 1 — büyütülmüş İHA'yı sahneye koy (Gazebo penceresi açıldıktan sonra)
cd ~/suruiha && source .venv/bin/activate
python -m swarm_viz.uav_model --count 1  # x500_vis_0 -> (0,0)

# Terminal 2 — PX4, hazır modele bağlanır (.venv KAPALI)
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL_NAME=x500_vis_0 PX4_GZ_NO_FOLLOW=1 ./build/px4_sitl_default/bin/px4 -i 0
# PX4_GZ_NO_FOLLOW=1: Gazebo kamerası İHA'ya kilitlenmez, sabit görünüm kalır (kullanıcının Deneme A komutu)

# Terminal 3 — canlı çizim (iz; daire için --footprint)
cd ~/suruiha && source .venv/bin/activate
python -m swarm_viz.live_markers

# Terminal 4 — görev uçuşu (PX4'te "Ready for takeoff" görüldükten sonra)
cd ~/suruiha && source .venv/bin/activate
python -m swarm_sim.fly_task ~/suruiha/scenarios/AC10_0000.json --tasks 1 2 3 4
```

- Dünya dosyası yoksa ya da senaryo değiştiyse: `python -m swarm_viz.make_world ~/suruiha/scenarios/AC10_0000.json`. 3 İHA için `--uavs 3` ekle (A8.4).
- **9 Aralık 2026'dan beri** engeller 12 m yarı saydam yasak bölge (görselleştirme, collision yok); eski 1 m görünüm: `--low-obstacles`. Bu değişiklikten önce üretilmiş dünya dosyası için `make_world` yeniden çalıştırılmalı ve Gazebo yeniden açılmalı. `live_markers` İHA'dan izine dikey irtifa çizgisi çizer (`--no-alt-line` ile kapanır).
- Büyük İHA istenmezse Terminal 1 atlanır; Terminal 2'de `PX4_GZ_MODEL_NAME=x500_vis_0` yerine `PX4_SIM_MODEL=gz_x500` yazılır.
### İki İHA, elle atama (A0.4.2) — 3 Aralık 2026'da bu sırayla başarıyla uçuldu
Terminal 0 aynı. Sonra:

```bash
# Terminal 1 — iki büyük model: x500_vis_0 -> (0,0), x500_vis_1 -> (0,3)
cd ~/suruiha && source .venv/bin/activate
python -m swarm_viz.uav_model --count 2

# Terminal 2 — PX4, İHA-1 (.venv KAPALI)
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL_NAME=x500_vis_0 PX4_GZ_NO_FOLLOW=1 ./build/px4_sitl_default/bin/px4 -i 0

# Terminal 3 — PX4, İHA-2 (.venv KAPALI)
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL_NAME=x500_vis_1 PX4_GZ_NO_FOLLOW=1 ./build/px4_sitl_default/bin/px4 -i 1

# Terminal 4 — canlı çizim (uçuştan ÖNCE)
cd ~/suruiha && source .venv/bin/activate
python -m swarm_viz.live_markers

# Terminal 5 — iki İHA'lı uçuş (iki PX4'te de "Ready for takeoff" görüldükten sonra)
cd ~/suruiha && source .venv/bin/activate
python -m swarm_sim.fly_multi ~/suruiha/scenarios/AC10_0000.json --uav1 1 2 3 4 --uav2 25 44 43 41
```

- Uçuşsuz deneme: Terminal 0 + 4, sonra `python -m swarm_viz.fake_mission --two`.

### Üç İHA, CBBA + formasyon (A8.3, 14 Aralık 2026; uçuşsuz denendi, Gazebo'da henüz uçulmadı)
Her terminal ayrı; bir adım hazır olmadan sonrakine geçilmez. Terminal 0 (Gazebo) yukarıdakiyle aynı.

**Bir kez, Gazebo'yu açmadan önce (A8.4):** 3 İHA için dünya dosyasını yeniden üret (engel sütunları 17 m; İHA-3 12,5 m'de uçar). Gazebo açıksa kapatıp yeniden açın.
```bash
cd ~/suruiha && source .venv/bin/activate
python -m swarm_viz.make_world ~/suruiha/scenarios/AC10_0000.json --uavs 3
```
- Yükseklik = en yüksek uçuş irtifası + 4,5 m (bizim seçimimiz, görselleştirme): 2 İHA 12 m (eski dosyayla bayt bayt aynı), 3 İHA 17 m. 2 İHA'ya dönmek için `--uavs 2` (ya da seçeneksiz). 17 m'lik dünya 2 İHA ile de kullanılabilir (yalnızca görsel).

```bash
# Terminal 1 — üç büyük model: x500_vis_0 -> (0,0), x500_vis_1 -> (0,3), x500_vis_2 -> (0,6)
cd ~/suruiha && source .venv/bin/activate
python -m swarm_viz.uav_model --count 3

# Terminal 2 — PX4, İHA-1 (.venv KAPALI): port 14540, Sistem ID 1
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL_NAME=x500_vis_0 PX4_GZ_NO_FOLLOW=1 ./build/px4_sitl_default/bin/px4 -i 0

# Terminal 3 — PX4, İHA-2 (.venv KAPALI): port 14541, Sistem ID 2
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL_NAME=x500_vis_1 PX4_GZ_NO_FOLLOW=1 ./build/px4_sitl_default/bin/px4 -i 1

# Terminal 4 — PX4, İHA-3 (.venv KAPALI): port 14542, Sistem ID 3
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL_NAME=x500_vis_2 PX4_GZ_NO_FOLLOW=1 ./build/px4_sitl_default/bin/px4 -i 2

# Terminal 5 — canlı çizim (uçuştan ÖNCE); İHA-3 pembe
cd ~/suruiha && source .venv/bin/activate
python -m swarm_viz.live_markers

# Terminal 6 — üç İHA'lı uçuş (üç PX4'te de "Ready for takeoff" görüldükten sonra)
cd ~/suruiha && source .venv/bin/activate
python -m swarm_sim.fly_multi ~/suruiha/scenarios/AC10_0000.json --cbba corrected --n 3 --tasks 1 2 3 4 25 44 43 41 --formation
```

- Uçuşsuz deneme: Terminal 0 + 5, sonra `python -m swarm_viz.fake_mission --n 3 --cbba corrected --tasks 1 2 3 4 25 44 43 41 --formation`.
- Uçuş sonrası rapor: `python -m tools.flight_report ~/suruiha/logs/flight_<zaman>` (üç PX4'ün en yeni .ulg'leri otomatik; A8.5).
- **Kalkış (0,6) ve irtifa +10 m, bizim seçimimiz:** mevcut 3 m aralık düzeni (`params.SIM_START_SPACING_M`, İHA i → (0, 3(i−1))) ve 5 m irtifa katmanları (İHA i → +5(i−1) m) sürdürüldü. Komşu İHA'lar arasında kalkıştaki 3B aralık 2 İHA'daki gibi 5,83 m; İHA-1 ile İHA-3 arası 11,66 m. İHA-3 12,5 m'de uçar; dünya `--uavs 3` ile üretilmezse 12 m'lik yasak bölge kutularının üstünde görünür (yalnızca görsel).
- Elle atama: her İHA için bir `--uav` (`--uav 1 2 3 4 --uav 25 44 43 41 --uav ...`). Eski `--uav1/--uav2` 2 İHA için aynen çalışır.
- Formasyon: 3 İHA'da V (iki takipçi liderin 15 m sağ-arka ve sol-arkasında), dar geçitte tek sıra (15 m ve 30 m geride).
- **Bellek (tahmin, ölçülmedi):** WSL'de 7,6 GiB bellek + 2 GiB takas var (`free -h`, 14 Aralık 2026). Tahmini kullanım: Gazebo sunucu + arayüz ~1–2 GB, PX4 başına ~0,1–0,2 GB (3 tane ~0,3–0,6 GB), Python betikleri (fly_multi + live_markers) ~0,3–0,5 GB, VS Code sunucusu ~0,5–1 GB. Toplam yaklaşık **2,5–4 GB**; sığması beklenir. Uçuş sırasında ölçmek için: `free -h` ve `ps -eo rss,args --sort=-rss | head -12` (RSS kB).

### İki İHA, CBBA ataması (A6.1, 8 Aralık 2026)
Terminal 0–4 yukarıdakiyle aynı. Terminal 5'te elle atama yerine:
```bash
cd ~/suruiha && source .venv/bin/activate
python -m swarm_sim.fly_multi ~/suruiha/scenarios/AC10_0000.json --cbba corrected --tasks 1 2 3 4 25 44 43 41
```
- Uçuşsuz deneme: `python -m swarm_viz.fake_mission --two --cbba corrected --tasks 1 2 3 4 25 44 43 41`.
- İHA-2, İHA-1'den `--alt-step` m (varsayılan 5 m, `params.SIM_ALT_STEP_M`; simülasyon güvenlik ayarı) yukarıda uçar. Kalkıştan sonra "4b. Irtifa ayari" aşaması var.
- Uçuştan önce mesafe kontrolü çalışır (`separation.check_phases`); **yalnızca uyarır**, uçuşu engellemez. İki aşama: *kalkış* (yatay aralık 3 m, yalnızca bilgi) ve *görev* (10 m eşik yakınlaşmaya: 10 m'yi aşana kadar görev başındaki 5,83 m'den daha yakına gelinmez, sonra 10 m'nin altına inilmez). Bu 8 görevde CBBA rotaları İHA-2'nin kalkış noktası (0,3)'te kesişir; mesafe 5,68 m'ye iner, yani GUVENSIZ uyarısı beklenir.
- **A6.3 (9 Aralık 2026):** Kalkış noktaları (0,0) ve (0,3) (`params.SIM_START_SPACING_M`, bizim seçimimiz; aynı gün denenen 11 m geri alındı). corrected modda uçuştaki geçiş yolları engeller 0,92 m dışa büyütülerek hesaplanır (`params.OBSTACLE_INFLATE_M`, Lozano-Pérez 1983); uçuştan önce rotanın ne kadar uzadığı yazdırılır. Gazebo'da iz ve rota zeminde, aynı yükseklikte çizilir.
- **Uçuş sonrası rapor ve şekiller:** fly_multi `logs/flight_<zaman>/` yazar (run.json + orca_events.csv). Uçuştan sonra:
  ```bash
  cd ~/suruiha && source .venv/bin/activate
  python -m tools.flight_report ~/suruiha/logs/flight_<zaman>
  ```
  Her İHA için `rootfs/<i-1>` altındaki en yeni .ulg otomatik seçilir (başka kayıt için 2 İHA'da `--ulog1 ... --ulog2 ...`, N İHA'da `--ulogs a.ulg b.ulg c.ulg`). Şekiller `docs/figures/`, rapor kayıt klasöründe `report.txt`. **A8.5:** N İHA (her çift için mesafe, her İHA için engel girişi ve rota sapması, İHA-3 pembe); `--formation` uçuşunda ayrıca formasyon bölümü ve `<ad>_formation.png` (formasyon hatası, şekil değişimleri). 2 İHA'da rapor ve şekiller eskisiyle aynı.
- **ORCA engel kısıtı (A6.4, 9 Aralık 2026):** ORCA devredeyken engeller de kısıt olur (gerçek boyut + İHA yarıçapı, τ_engel = 3 s = v_max/a_max). Normal uçuşta engelden kaçınmayı geçiş yolu yapar. Görev başında İHA-1'in ~4,5 m geri gitmesi bilinen ORCA davranışı (bkz. `docs/cbba_plan.md` "9 Aralık 2026 uçuşu").
- **Lider seçimi (A8.1, 12 Aralık 2026):** Bully (Garcia-Molina 1982), `swarm_core/leader.py` + ince mesaj arayüzü `swarm_core/comms.py` (A9'da MAVLink). A8.2 ile `fly_multi --formation` uçuşunda kullanılıyor. Ağ bölünmesinde iki lider çıkar (bilinen sınırlılık). Ayrıntı: `docs/cbba_plan.md` "A8.1".
- **Formasyon (A8.2, 14 Aralık 2026; Gazebo'da henüz uçulmadı):** `--formation` ekle: kalkış → lider seçimi (Bully) → kurulum → alana formasyonla gidiş (lider–takipçi + Reynolds + ORCA) → her İHA CBBA görevlerine bulunduğu yerden. Örnek: `python -m swarm_sim.fly_multi ~/suruiha/scenarios/AC10_0000.json --cbba corrected --tasks 1 2 3 4 25 44 43 41 --formation`. Uçuşsuz benzetim: `python -m swarm_sim.formation ~/suruiha/scenarios/AC10_0000.json --n 2 --entry 30.76 67.5`. **A8.2b:** dar geçitte tek sıra (takipçi liderin izinde 15 m geride), açıkta yan yana (Desai 2001 / Das 2002 formasyon değişimi; eşikler bizim seçimimiz); `--formation` ile CBBA başlangıç noktası = dağılma noktası (giriş + formasyon yeri), iki atama da yazdırılır. Ayrıntı: `docs/cbba_plan.md` "A8.2", "A8.2b". **A8.2c (çizim):** live_markers liderin gidiş yolunu noktalı çizer, görev rotaları dağılma noktalarından başlar, şekil değişince terminalde `>>> Formasyon:` satırı ve zeminde "YAN YANA"/"TEK SIRA" yazısı. Uçuşsuz: `python -m swarm_viz.fake_mission --two --cbba corrected --tasks 1 2 3 4 25 44 43 41 --formation`. **A8.3:** N İHA (`--n 3`, `--uav` ×N); 3 İHA başlatma sırası yukarıda.
- **ORCA sonrası dönüş (A6.5, 12 Aralık 2026):** ORCA bitince düz gidiş engele r'den yakınsa İHA bulunduğu yerden sıradaki noktaya geçiş yolu planlayıcısıyla (0,92 m pay) engelden kaçan yolu izler; çıktıda "ORCA sonrasi donus" satırı görünür. Sınırlar: `docs/cbba_plan.md` "A6.5".
- **Gerçek zamanlı çarpışma önleme (A6.2):** görev uçuşunda ORCA katmanı varsayılan AÇIK (`swarm_sim/avoidance.py`); İHA'lar birbirini MAVLink telemetrisinden izler, yaklaşınca hız ayarlanır. Çıktıda "Carpisma onleme BASLADI / bitti" satırları görünür. `--no-avoid` yalnızca karşılaştırma için. `--allow-close` kaldırıldı.
- **SINIRLILIK (A6.2'ye kadar): Çarpışmadan kaçınma yoktu; elle atamada artık ORCA katmanı da çalışır.** İki İHA aynı irtifada uçar; güvenlik yalnızca görev seçimine dayanır. Yeni bir elle atama yapılmadan önce rotaların kesişmediği ve birbirinden uzak kaldığı kontrol edilmeli (`tests/test_fly_multi.py`'deki hesap). Güney şeritleri (83–80) bu yüzden reddedildi: İHA-1'in çaprazını kesiyor, mesafe ~1 m'ye iniyor. CBBA ataması da bu koşulu kendiliğinden sağlamaz; tezde sınırlılık olarak yazılacak.
