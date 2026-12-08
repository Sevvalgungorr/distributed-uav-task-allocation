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
