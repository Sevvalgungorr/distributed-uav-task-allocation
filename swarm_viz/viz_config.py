"""Görselleştirme ayarları (docs/cbba_plan.md, A0.0.4).

Buradaki HER değer "görselleştirme ayarı"dır: yalnızca görüntüyü etkiler,
deney parametresi değildir ve deney sonuçlarını değiştirmez.
Deney parametreleri CLAUDE.md bölüm 13'te kalır.
"""

# --- Engeller (A0.2) ---
# LEGACY (9 Aralık 2026'ya kadar varsayılan; make_world --low-obstacles ile hâlâ çizilir): 1 m, opak blok.
# Uçuş irtifasından alçak olduğu için İHA'lar engelin üstünden geçiyor gibi görünüyordu.
OBSTACLE_HEIGHT_M = 1.0   # görselleştirme ayarı; 2,5 m uçuş irtifasından düşük
# Engel = YASAK BÖLGE (9 Aralık 2026, kullanıcı kararı). BİZİM SEÇİMİMİZ (görselleştirme): yükseklik iki
# İHA'nın uçuş irtifasından da yüksek (İHA-1 2,5 m PX4 kalkış irtifası, İHA-2 2,5 + 5 = 7,5 m), yarı saydam
# (arkadaki İHA ve iz görünsün), gölgesiz. YALNIZCA görsel: <collision> yok, fizik değişmez.
OBSTACLE_ZONE_HEIGHT_M = 12.0   # 2 İHA'daki değer; A8.4'ten beri obstacle_zone_height(n) ile hesaplanır
# A8.4 (14 Aralık 2026): yükseklik İHA SAYISINA göre otomatik. BİZİM SEÇİMİMİZ (görselleştirme):
#   yükseklik = en yüksek uçuş irtifası + pay = PX4 kalkış irtifası + (n − 1)·SIM_ALT_STEP_M + OBSTACLE_ZONE_MARGIN_M
#   pay = 12 − 7,5 = 4,5 m: 2 İHA'daki 12 m değişmesin diye eski seçimden türetildi. 3 İHA -> 17 m.
PX4_TAKEOFF_ALT_M = 2.5          # PX4 varsayılanı (get_takeoff_altitude, CLAUDE.md §9); yalnızca bu hesap için
OBSTACLE_ZONE_MARGIN_M = 4.5


def obstacle_zone_height(n_uavs=2, alt_step_m=None):
    """Yasak bölge kutusunun yüksekliği (m): n İHA'nın en yüksek uçuş irtifasının OBSTACLE_ZONE_MARGIN_M üstü."""
    if alt_step_m is None:
        from swarm_core.params import SIM_ALT_STEP_M
        alt_step_m = SIM_ALT_STEP_M
    return PX4_TAKEOFF_ALT_M + (max(1, int(n_uavs)) - 1) * alt_step_m + OBSTACLE_ZONE_MARGIN_M


OBSTACLE_ZONE_TRANSPARENCY = 0.55  # SDF <transparency>: 0 = opak, 1 = görünmez
OBSTACLE_INSET_M = 0.5    # görselleştirme ayarı; engel kenarındaki şeritler blokların altında kalmasın
OBSTACLE_COLOR = (0.62, 0.60, 0.56)  # beton grisi

# --- Zemin, şeritler, sınır (A0.2) ---
GROUND_COLOR = (0.22, 0.25, 0.23)    # koyu zemin: gri şeritler ve beyaz sınır seçilebilsin
GROUND_SIZE_M = 500.0                # PX4 default.sdf ile aynı görsel boyut
STRIP_WIDTH_M = 0.15                 # çizgi kalınlığı (tarama genişliği değil; o 3 m ve veri setinden gelir)
STRIP_HEIGHT_M = 0.01
STRIP_COLOR = (0.70, 0.70, 0.70)
BOUNDARY_WIDTH_M = 0.30
BOUNDARY_HEIGHT_M = 0.02
BOUNDARY_COLOR = (0.95, 0.95, 0.95)
MIN_STRIP_LENGTH_M = 0.05            # bundan kısa şerit kutu yerine küçük kare olarak çizilir

# --- Sabit kamera (A0.3) ---
# Alanın güneyinden kuzeye bakan çapraz-üst görünüm. Kamera, alanın dört köşesi ekrana
# sığacak EN YAKIN noktaya otomatik konur (make_world.camera_pose). Aynı görüş açısında
# güneyden bakış, güneybatıdan çapraz bakışa göre merkeze ~%30 daha yakın (26 Kasım 2026 hesabı).
CAMERA_HFOV_DEG = 60.0          # yatay görüş açısı; Gazebo varsayılanı daha geniş ve her şeyi küçültüyor
CAMERA_ELEVATION_DEG = 45.0     # bakış eğimi (0 = yatay, 90 = tam tepeden)
CAMERA_AZIMUTH_DEG = 90.0       # kameranın merkeze göre geldiği yön: 90 = güneyden kuzeye bakış
CAMERA_ASPECTS = (16 / 9, 1000 / 845)  # sığma kontrolü: geniş ekran ve Gazebo varsayılan pencere oranı
CAMERA_FIT_MARGIN = 0.95        # köşeler ekran kenarının %95'ine kadar

# --- Canlı Gazebo çizimleri (A0.4; swarm_viz/live_markers.py) ---
TELEMETRY_URL = "udpin://0.0.0.0:14550"   # PX4 her örnekten (18570+i) yer istasyonu telemetrisini buraya yollar
MARKER_NAMESPACE = "swarm"                # Gazebo'daki işaretçi grubu; çıkışta bu grup silinir
MARKER_RATE_HZ = 5.0                      # işaret/iz güncelleme sıklığı (RTF'yi düşürmemek için düşük)
MARKER_TIMEOUT_MS = 5                     # /marker tek yönlü (yanıt yok); kısa bekleme yeterli, 50/50 istek çizildi
# İHA renkleri (Sistem ID -> RGB). 1 mavi, 2 turuncu (maket ve A0.1 paneliyle aynı); sonrası döngüyle.
# A8.3 (14 Aralık 2026): İHA-3 yeşilden PEMBEYE alındı; yeşil biten şeridin rengiyle (LANE_DONE_COLOR) karışıyordu.
# LEGACY İHA-3 rengi: (0.30, 0.85, 0.45).
UAV_COLORS = {1: (0.30, 0.62, 1.00), 2: (1.00, 0.62, 0.26), 3: (1.00, 0.40, 0.70),
              4: (0.85, 0.40, 0.95), 5: (1.00, 0.85, 0.25)}
# İHA üstündeki işaret: 0,5 m'lik x500 sabit kamerada birkaç piksel kalıyor (kullanıcı denemesi, 26 Kasım 2026)
# LEGACY (30 Kasım 2026): küre+çubuk kaldırıldı, yerine büyütülmüş İHA modeli (UAV_VISUAL_SCALE). Kullanılmıyor.
MARKER_SPHERE_DIAMETER_M = 1.8
MARKER_HEIGHT_ABOVE_M = 1.5               # kürenin merkezi İHA'nın bu kadar üstünde
MARKER_STEM_DIAMETER_M = 0.08             # kürenin altından yere inen ince çubuk (yükseklik algısı için)
# Geçilen iz: zemine paralel ince şerit (Gazebo'da çizgiler 1 piksel çizildiği için şerit kullanılır)
TRAIL_SPACING_M = 0.5                     # iz noktası en az bu kadar ilerleyince eklenir (performans)
TRAIL_WIDTH_M = 0.4
TRAIL_CHUNK_POINTS = 200                  # bir işaretçideki en fazla nokta; dolunca yeni parça başlar
TRAIL_MIN_ALT_M = 0.5                     # bu irtifanın altında (yerde) iz kaydedilmez
# İrtifa çizgisi (9 Aralık 2026): İHA'dan zemindeki izine ince dikey çizgi; iz zeminde çizildiği için
# hangi izin hangi yükseklikteki İHA'ya ait olduğunu gösterir. Görselleştirme ayarı; --no-alt-line ile kapanır.
ALT_LINE_ENABLED = True
ALT_LINE_DIAMETER_M = 0.08
ALT_LINE_ALPHA = 0.8

# --- Büyütülmüş İHA görüntüsü (swarm_viz/uav_model.py) ---
# Görselleştirme ayarı: YALNIZCA görüntü büyür; kütle, çarpışma ve eylemsizlik PX4'ün x500'üyle aynı.
UAV_VISUAL_SCALE = 4.0

# --- Zemindeki tarama izi dairesi ve yön oku (swarm_viz/footprint.py) ---
# Daire ÇAPI veri setinden gelir (CoverageTasks README: "sweep-width of 3 meters"); görselleştirme ayarı DEĞİL.
FOOTPRINT_DIAMETER_M = 3.0
# Aşağıdakiler görselleştirme ayarı.
# Varsayılan KAPALI (Deneme A kararı, 2 Aralık 2026: büyütülmüş İHA + iz yeterli). Kod duruyor;
# komut satırında --footprint ile açılır.
FOOTPRINT_ENABLED = False         # daire + ok açık/kapalı (komut satırında --footprint / --no-footprint)
FOOTPRINT_RIM_WIDTH_M = 0.06      # ince kenar çizgisi
FOOTPRINT_RIM_ALPHA = 0.85
FOOTPRINT_FILL_ALPHA = 0.10       # çok düşük opaklık; 0 verilirse dolgu çizilmez
FOOTPRINT_Z_M = 0.05              # zeminin hemen üstü: şeritlerin (0,01 m) ve sınırın (0,02 m) üstünde
FOOTPRINT_SEGMENTS = 48
ARROW_LENGTH_M = 0.6
ARROW_WIDTH_M = 0.45
ARROW_GAP_M = 0.15                # daire kenarı ile ok tabanı arasındaki boşluk
ARROW_MIN_SPEED_MS = 0.3          # bundan yavaşken (havada asılı / dururken) ok gizlenir

# --- Planlanan rota, aktif şerit, biten şerit (A0.4.1; swarm_viz/route.py) ---
# Görselleştirme ayarları; atama ve olaylar A0.0.5 arayüzünden (mission_events) gelir.
ROUTE_ENABLED = True              # komut satırında --route / --no-route
# Rota iz yüksekliğinde (kullanıcı kararı, 2 Aralık 2026): eğik kamerada iz ile üst üste görünsün.
# A6.3 (9 Aralık 2026, kullanıcı kararı): iz ve rota İHA irtifasında DEĞİL, ikisi de zeminin hemen
# üstünde (TRAIL_Z_M) çizilir. Neden: 45° kamerada yüksekteki çizim kameradan uzağa kayar; 8 Aralık
# uçuşunda 7,5 m'deki İHA-2 izi engel üstüne göre ort. 6,4 m kaymış göründü ve engelin üstünden
# geçiyor sanıldı (gerçekte en fazla 0,5 m). Zeminde çizilince iz gri şeritlerin ve engel tabanlarının
# tam üstüne düşer; kayma kalmaz.
# LEGACY: eski değer ROUTE_Z_M = 2.5 (PX4 varsayılan kalkış irtifası) ve iz İHA irtifasında.
TRAIL_Z_M = 0.10                  # zemin: şeritlerin (0,03 m) ve dairenin (0,05 m) üstü
ROUTE_Z_M = TRAIL_Z_M
ROUTE_ABOVE_TRAIL_M = 0.1         # izin biraz üstünde: iz üstüne gelince kesikler titreşmesin
# İHA rengini beyaza doğru açar (0 = aynı renk, 1 = beyaz). 0,5 iken iki rota da beyaz göründü ve
# ayırt edilemedi (fake_mission --two denemesi, 3 Aralık 2026). İzden ayrımı kesik desen sağlıyor.
ROUTE_LIGHTEN = 0.0
ROUTE_DASH_M = 1.0
ROUTE_GAP_M = 0.6
ROUTE_WIDTH_M = 0.2
LANE_Z_M = 0.03                   # zemin; gri şeridin (0,01 m) üstü, daireden (0,05 m) altı
LANE_ACTIVE_WIDTH_M = 0.5         # taranan şerit: İHA renginde
LANE_DONE_WIDTH_M = 0.35          # biten şerit: yeşil
LANE_DONE_COLOR = (0.20, 0.80, 0.25)   # A8.3: İHA-3 artık pembe; yeşil yalnızca biten şerit

# --- Formasyon (A8.2c; swarm_viz/route.py, label.py) ---
# Liderin formasyonla gidiş yolu: görev rotasından ayırt edilsin diye NOKTALI (kısa çizgi, uzun boşluk) ve
# daha kalın, lider renginin açık tonunda. Görselleştirme ayarları.
FORMATION_PATH_ENABLED = True
FORMATION_PATH_DASH_M = 0.4
FORMATION_PATH_GAP_M = 0.8
FORMATION_PATH_WIDTH_M = 0.35
FORMATION_PATH_LIGHTEN = 0.35
# Şekil değişince zemine yazı: değişimin olduğu yerde (lider konumu) bırakılır, eskileri kalır (geçmiş görünsün).
FORMATION_LABEL_HEIGHT_M = 2.5            # harf yüksekliği; AC10 (100 m) sabit kamerada okunur boyut
FORMATION_LABEL_STROKE_M = 0.3
FORMATION_LABEL_OFFSET_M = (2.0, 2.0)     # lider konumundan sağ-üste kaydırma (yazı rotayı örtmesin)
FORMATION_LABEL_Z_M = 0.12                # rota ve izin (0,10–0,20 m) arasında/üstünde
FORMATION_LABEL_TEXT = {"yan": "YAN YANA", "sira": "TEK SIRA"}
FORMATION_LABEL_COLOR = {"yan": (0.95, 0.95, 0.95), "sira": (1.00, 0.85, 0.25)}
