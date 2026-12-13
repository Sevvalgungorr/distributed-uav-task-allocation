"""Deney parametreleri — her birinin kaynağıyla (docs/cbba_plan.md C4, C7).

Kural (CLAUDE.md §14.2): Kaynağı olmayan değer deney parametresi olamaz. Bu dosyada yalnızca
kaynağı olan değerler durur; test ayarları kendi dosyalarında "test ayarı" diye işaretlenir.

Kısaltmalar:
  [G]   Grøntved, Lundquist, Christensen, ICAR 2023, DOI 10.1109/icar58858.2023.10406912
  [T23] yazarların kodu trajallocpy, commit 13b7bb3 (makale dönemi)
"""

# --- Hareket modeli: hız rampası (G Eq. 7) ---
V_MAX_MS = 3.0     # azami hız, m/s          [G §V]; [T23 CBBA.py:38]
A_MAX_MS2 = 1.0    # azami ivme, m/s²        [G §V]; [T23 CBBA.py:39]

# --- Puan fonksiyonu: zamana göre indirimli ödül (G Eq. 6) ---
LAMBDA = 0.95      # indirim katsayısı       [G §V]; [T23 CBBA.py:69]
                   # (güncel trajallocpy'de 0,99; makale metni ve makale dönemi kodu 0,95 — C4)
REWARD = 1.0       # sabit görev ödülü c̄_j   [G §IV-A] "sabit"; [T23 Task.py:13] (K3)

# --- CBBA ---
OMEGA = 15         # azami atama çarpanı ω: bir görev demetten ilk kaybedilen görev olarak
                   # ω'dan fazla kez kaybedilirse artık teklif verilmez
                   # [G §V] -> Turner 2017; tanım [T23 CBBA.py:72, 238, 421-423] (K5)

# --- Kapasite L_t = azami uçuş süresi, saniye [G §V] ---
CAPACITY_D1_S = 1200.0      # D1, 2 İHA                         [G §V-A, PDF s. 6: "two agents with 1200 s
                            #   capacity each"; Fig. 2 (s. 6), Fig. 3 (s. 7) alt yazıları]. Yazarların
                            #   kodunda da varsayılan: trajallocpy main.py:148. Veri setinde kapasite YOK.
CAPACITY_D1_ALT_S = 1500.0  # D1 ek karşılaştırma (K15)         yazarların sonuç dosyası
                            #   2robots_1500capacity_AC300.csv (C10)
CAPACITY_SCALABILITY_S = {  # D2/D3, İHA sayısı -> kapasite    [G Fig. 4–5 açıklaması]
    2: 1500.0, 4: 750.0, 6: 600.0, 8: 500.0, 10: 500.0, 12: 500.0, 14: 500.0,
}                           #   (betikteki farklı değerler: C10)
# D6 (Gazebo, 5 İHA): 600 s — MAKALEDE YOK, temkinli seçim (C7 karar 2): 5 İHA için
# makalede kapasite yok; 4 İHA (750 s) ile 6 İHA (600 s) arasından daha kısıtlayıcı olanı.
CAPACITY_D6_S = 600.0

# --- Simülasyon güvenlik ayarları (iki İHA'lı Gazebo uçuşu, A6.1) ---
# BİZİM SEÇİMİMİZ (simülasyon güvenlik ayarı): akademik kaynağı YOKTUR, deney parametresi DEĞİLDİR.
# Çarpışmadan kaçınma olmadığı için (CLAUDE.md §15) iki İHA'yı farklı irtifada uçurmak ve uçuştan
# önce 3 boyutlu mesafeyi kontrol etmek için kullanılır. CBBA atamasını ETKİLEMEZ.
SIM_ALT_STEP_M = 5.0          # İHA-2'nin İHA-1'e (PX4 kalkış irtifası) göre ek irtifası (m)
SIM_MIN_SEPARATION_M = 10.0   # kalkıştan GRACE_S sonra iki İHA arasındaki en kısa 3B mesafe (m)
# Gerçek zamanlı çarpışma önleme: ORCA [van den Berg vd. 2011]. Makale bu değerleri problem
# bağımlı serbest parametre olarak bırakır; aşağıdakiler BİZİM SEÇİMİMİZ (simülasyon güvenlik ayarı).
AVOID_RADIUS_M = 5.5             # İHA başına güvenlik yarıçapı r; bileşik 2r = 11 m = SIM_MIN_SEPARATION_M + 1 m pay
                                 #   (pay: PX4 hız takip hatası ve telemetri gecikmesi; A6.1 3,18 m/s gözlemi)
AVOID_TIME_HORIZON_S = 10.0      # τ: bu süre içinde çarpışacak hızlar yasak
AVOID_SYMMETRY_BREAK_RAD = 0.05  # kafa kafaya simetriyi kırmak için tercih edilen hızın sağa dönüşü (~2,9°)

# --- Uçuşta engel güvenlik payı (A6.3, 9 Aralık 2026) ---
# Yöntem: konfigürasyon uzayı [Lozano-Pérez, T. (1983). Spatial planning: A configuration space approach.
# IEEE Trans. Computers, C-32(2), 108-120. DOI 10.1109/TC.1983.1676196]: İHA'yı bir nokta saymak için
# engeller İHA'nın boyutu (+ takip hatası) kadar DIŞA büyütülür. Yalnızca corrected modda, yalnızca
# UÇUŞTAKİ geçiş yollarında kullanılır; CBBA puanı ve paper_compat (%95 küçültme, T23) DEĞİŞMEZ.
# Değerler akademik kaynaktan değil, model dosyası ve ölçümden gelir (deney parametresi değil):
UAV_RADIUS_M = 0.386      # x500 yarıçapı: pervane merkezi sqrt(0,174² + 0,174²) = 0,246 m + pervane yarıçapı
                          #   0,2792/2 = 0,140 m. Kaynak: ~/PX4-Autopilot/Tools/simulation/gz/models/
                          #   x500_base/model.sdf (rotor_0..3 <pose>, rotor_*_collision <box><size>).
                          #   Büyütülmüş görsel model (uav_model.py) fiziği değiştirmez.
TRACK_ERROR_M = 0.53      # Ölçülen en büyük yatay takip hatası (planlanan rotaya uzaklık), 8 Aralık 2026
                          #   iki İHA'lı CBBA+ORCA uçuşu, uçuş irtifasında, arm'dan sonraki ilk 40 s (kalkış
                          #   bölgesinde ORCA + rotaya dönüş) hariç, 31.760 ölçüm: İHA-1 0,48 m, İHA-2 0,53 m
                          #   (%95: 0,43 / 0,26 m). Yeniden üretim: python -m tools.flight_report
                          #   docs/evidence/flight_2026-12-08 --ulog1 ... --ulog2 ... (report.txt).
OBSTACLE_INFLATE_M = 0.92  # = UAV_RADIUS_M + TRACK_ERROR_M = 0,916 -> 0,92 m (yukarı yuvarlandı)

# --- ORCA statik engel kısıtı (A6.4, 9 Aralık 2026; kullanıcı onayı) ---
# [van den Berg vd. 2011, §5.4]: engeller için robotlara göre "smaller value of τ". Değer TÜRETİLDİ:
# kısıt v·n <= (d - r)/τ izin verilen yaklaşma hızını mesafeyle doğrusal azaltır; gereken yavaşlama en fazla
# v_max/τ. a_max'ı aşmaması için τ >= v_max/a_max = 3 s [G §V hareket modeli]. 3 s < AVOID_TIME_HORIZON_S (10 s).
# Simülasyon güvenlik ayarı (deney parametresi değil). Engel şekli: gerçek poligon + UAV_RADIUS_M.
AVOID_OBST_TIME_HORIZON_S = V_MAX_MS / A_MAX_MS2   # = 3,0 s

# --- Kalkış noktaları ---
# BİZİM SEÇİMİMİZ (simülasyon güvenlik ayarı; kullanıcı kararı 9 Aralık 2026): (0,0) ve (0,3), 3 m aralık.
# Gerekçe: kalkışta İHA'lar birbirine yaklaşmaz, sabit 3 m aralıkta dikey yükselir; x500 çapı 2 × 0,386 =
# 0,77 m (UAV_RADIUS_M), yani gövdeler arasında ~2,2 m boşluk kalır. Grøntved vd. 2023'te de bütün İHA'lar
# ortak bir noktadan kalkar (§V, CLAUDE.md §13). SIM_MIN_SEPARATION_M (10 m) görev aşamasındaki
# yakınlaşma içindir, kalkışa uygulanmaz (swarm_sim/separation.check_phases).
# LEGACY: A6.3'te kısa süre 11 m denendi (aynı gün geri alındı); değer A6_3_START_SPACING_M.
SIM_START_SPACING_M = 3.0
A6_3_START_SPACING_M = 11.0

# --- Lider seçimi (A8.1, 12 Aralık 2026; plan: docs/cbba_plan.md "A8", kullanıcı onayı 8 Aralık 2026) ---
# Kalp atışı: MAVLink Heartbeat/Connection Protocol (https://mavlink.io/en/services/heartbeat.html,
# 8 Aralık 2026'da okundu): "components typically publish their heartbeat at 1 Hz and consider another system
# to have disconnected if four or five messages are not received" -> 1 s aralık, 5 kayıp = 5 s (aralığın üst
# ucu, kullanıcı kararı). Not: belge bunu RF telemetri bağlantıları için tipik örnek olarak veriyor; simülasyon UDP.
LEADER_HEARTBEAT_PERIOD_S = 1.0
LEADER_HEARTBEAT_TIMEOUT_S = 5.0
# Bully [Garcia-Molina 1982] cevap ve koordinatör bekleme süreleri: algoritma bir T üst sınırı varsayar,
# değerini vermez. BİZİM SEÇİMİMİZ (simülasyon ayarı, deney parametresi değil; doğrulanmalı):
# cevap = 1 kalp atışı aralığı; koordinatör = 2 aralık (cevap veren daha yüksek öncelikli İHA'nın kendi
# seçimini bitirmesine süre).
ELECTION_ANSWER_TIMEOUT_S = LEADER_HEARTBEAT_PERIOD_S
ELECTION_COORDINATOR_TIMEOUT_S = 2.0 * LEADER_HEARTBEAT_PERIOD_S

# --- Formasyon (A8.2, 14 Aralık 2026; plan: docs/cbba_plan.md "A8", kullanıcı onayı 8 Aralık 2026) ---
# Katman 1: lider–takipçi [Desai vd. 2001 kavramı], katman 2: Reynolds 1987 kuralları, son katman ORCA.
# Değerlerin akademik kaynağı yok -> BİZİM SEÇİMİMİZ (simülasyon ayarı, deney parametresi değil).
FORMATION_OFFSET_M = 15.0          # |d_i|: ORCA bileşik çapı 11 m (AVOID_RADIUS_M) + pay
FORMATION_KP = 0.5                 # k_p (1/s): ofset hatası ~2 s'de yarıya
REYNOLDS_W_SEP = 1.0               # ayrılma (en baskın, güvenlik)
REYNOLDS_W_ALI = 0.5               # hizalanma
REYNOLDS_W_COH = 0.3               # bir arada kalma (en zayıf)
REYNOLDS_NEIGHBOUR_RADIUS_M = 30.0  # komşuluk yarıçapı = 2 × ofset
FORMATION_READY_ERROR_M = 1.0      # kurulum bitti sayılır: her takipçinin hatası < 1 m (A8 test planı madde 1)
