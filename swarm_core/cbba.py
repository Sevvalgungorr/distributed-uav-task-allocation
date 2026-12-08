"""CBBA ajanı: teklif verme, demet oluşturma (A1.3) ve uzlaşma kuralları (A1.4).

Plan: docs/cbba_plan.md C2, C6.1 (A1.3, A1.4). İki mod (K14):
  paper_compat: yazarların makale dönemi kodu [T23 = trajallocpy commit 13b7bb3,
                task_allocation/CBBA.py] olduğu gibi.
  corrected:    makale metni ve Choi 2009 Tablo I'e göre; farklar aşağıdaki tablolarda.
                Puan formülleri de iki modlu (scoring.py); ajan ve Scorer aynı modda olmalı.

Kısaltmalar: [G] Grøntved vd. 2023; [Choi] Choi, Brunet, How 2009; [T23 satır] = CBBA.py satırı.

Terimler:
- Demet b_i: görevler EKLENME sırasıyla.  Yol p_i: aynı görevler UÇUŞ sırasıyla [G §III; T23 48-51].
- y_i: her görev için bilinen en yüksek teklif;  z_i: o teklifi veren İHA [Choi; T23 45, 47].
- Marjinal puan c_ij = max_n S(p ⊕_n j) − S(p)  [G Eq. 1, 8; T23 225-250].

DEMET OLUŞTURMA — T23 DAVRANIŞI (paper_compat) ve corrected karşılığı:
  (a) z_i başlangıçta İHA'nın KENDİ kimliğiyle doldurulur (−1 / "kimse" değil) [T23 45].
      corrected: z_i = ∅ (NONE = −1) [Choi §IV-A, y_i, z_i başlangıçta boş].
  (b) Kapasite görev EKLENMEDEN ÖNCE kontrol edilir; son eklenen görevle rota kapasiteyi
      aşabilir [T23 253] (K14c).
      corrected: görev, EKLENDİKTEN SONRAKİ rota süresi kapasiteyi aşıyorsa o ekleme yerine
      konmaz [G §III kısıt: rota süresi ≤ L_t] (gerçek İHA'da batarya sınırı aşılamaz).
  (c) Marjinal puan karşılaştırması `c[j] <= c_ijn` (0'dan başlar): eşitlikte SONRAKİ ekleme yeri
      seçilir; negatif marjinal puan hiç seçilmez, 0 olur [T23 241-245].
      corrected: aynı (eşitlikte ekleme yeri kaynakta yok, uygulamadan alındı).
  (d) Teklifler arasından en büyüğü seçilirken eşitlikte KÜÇÜK görev indeksi kazanır
      (numpy.argmax ilk en büyüğü verir) [T23 261].
      corrected: aynı; Choi "sözlüksel eşitlik bozma" önerir [Choi §III, s. 915], kesin kural vermez.
  (e) ω: bir görev `removal_list[j] > ω` ise teklif almaz (kesin büyüklük) [T23 238] (K5).
      corrected: aynı (ω = 15 [Turner 2017]; > ya da ≥ kaynakta yok, uygulamadan alındı).
  (f) K18 (gözlemlenen davranış, docs/evidence/t23_task_reverse.txt): şerit "ters" seçildiğinde
      Task.reverse() çağrılır [T23 264-266]; bu çağrı 1., 3., 5. ... seferde giriş/çıkışı
      DEĞİŞTİRMEZ, 2., 4. ... seferde yer değiştirir. Burada şerit başına sayaçla taklit edilir.
      Yerel yönelim kalıcıdır (görev demetten çıksa da sıfırlanmaz).
      corrected: her "ters" kararı giriş/çıkışı gerçekten değiştirir [G §IV-A].

UZLAŞMA — Choi 2009 Tablo I (PDF s. 7, dergi s. 917), 17 satır; `decide()` satır numarasını döndürür.
  Gönderen k, alıcı i, görev j; m, n ∉ {i, k}; s_km: k'nin m hakkındaki zaman damgası.
  Varsayılan eylem: leave. paper_compat'ın Tablo I'den farkları [T23 274-436]:
  E1  Eşit teklif (|y_kj − y_ij| < ε, ε = makine epsilonu) satır 1, 3, 9, 12'de küçük kimliğe
      verilir. TABLODA YOK. Choi metni yalnızca "sistematik, ör. sözlüksel" der [Choi §III, s. 915];
      kesin kural kaynakta yok, uygulamadan alındı [T23 308-310, 321, 354, 373-376]. İki modda da kullanılır.
  E2  Satır 3 eşitliğinde T23 k'yi ALICI i ile karşılaştırır [T23 321]; corrected, yarışan iki
      kazanan k ve m'yi karşılaştırır.
  E3  Satır 9: T23 s_km ≥ s_im [T23 351, 354]; Tablo I s_km > s_im (corrected).
  E4  Satır 12, üçüncü koşul: Tablo I → reset; T23 → update [T23 377-378]. corrected: reset.
  Zaman damgaları kurallardan ÖNCE güncellenir [T23 278-287; Choi Eq. 5]; iki mod aynı.
  Demet kesme n̄ = min{n : z_{i,b_n} ≠ i}; n > n̄ sıfırlanır, n ≥ n̄ demetten çıkar [Choi Eq. 6;
  T23 405-427]; ω sayacı yalnızca b_n̄ için artar [T23 422-423].

Bu modül Gazebo, MAVSDK veya arayüz kütüphanesi import etmez.
"""

import sys

from swarm_core.params import OMEGA

MODES = ("paper_compat", "corrected")
NONE = -1                       # "kimse" (∅) [T23 450]
EPS = sys.float_info.epsilon    # T23: np.finfo(float).eps [T23 308]
UPDATE, RESET, LEAVE = "update", "reset", "leave"


def _tie(a, b):
    return abs(a - b) < EPS


class CbbaAgent:
    """Bir İHA'nın CBBA durumu. Görevler 0..N−1 indeksleriyle tutulur (allocation.py kimliklere çevirir)."""

    def __init__(self, agent_id, start, lanes, capacity_s, scorer, n_agents, omega=OMEGA, mode="paper_compat"):
        """
        agent_id: 0..n_agents−1 (T23 gibi; eşit teklifte küçük kimlik kazanır, A1.4)
        start:    kalkış/depo noktası (x, y)
        lanes:    [(giriş, çıkış), ...] veri setindeki yönde (T23: coords[0], coords[-1]) [CoverageProblem.py:30]
        """
        if mode not in MODES:
            raise ValueError(f"bilinmeyen mod {mode!r}; {MODES}")
        if scorer.mode != mode:
            raise ValueError(f"ajan modu {mode!r}, Scorer modu {scorer.mode!r}: ayni olmali")
        self.mode = mode
        self.paper = mode == "paper_compat"
        self.id = agent_id
        self.start = (float(start[0]), float(start[1]))
        self.lanes = [((float(a[0]), float(a[1])), (float(b[0]), float(b[1]))) for a, b in lanes]
        self.n_tasks = len(self.lanes)
        self.capacity = float(capacity_s)
        self.scorer = scorer
        self.omega = omega
        self.y = [0.0] * self.n_tasks                       # kazanan teklifler [T23 47]
        self.z = [agent_id if self.paper else NONE] * self.n_tasks   # kazanan İHA'lar, (a) [T23 45]
        self.bundle = []                                    # [T23 49]
        self.path = []                                      # [T23 51]
        self.reverse_calls = [0] * self.n_tasks             # (f) K18 sayacı
        self.removal_list = [0] * self.n_tasks              # ω sayacı [T23 71]
        self.time_step = 0                                  # yerel saat [T23 59] (A1.4)
        self.timestamps = {a: 0 for a in range(n_agents)}   # [T23 61] (A1.4)

    # ---------- yerel şerit yönelimi (K18) ----------
    def lane(self, j):
        """Hesaplarda kullanılan (giriş, çıkış).

        paper_compat: yalnızca çift sayıda (>0) reverse() çağrısından sonra çevrik (K18).
        corrected:    tek sayıda çağrıdan sonra çevrik (her çağrı gerçekten çevirir).
        """
        a, b = self.lanes[j]
        k = self.reverse_calls[j]
        flipped = (k > 0 and k % 2 == 0) if self.paper else (k % 2 == 1)
        return (b, a) if flipped else (a, b)

    def _reverse(self, j):
        """T23 Task.reverse() [Task.py:19-23] — gözlemlenen etkisi `lane()` ile uygulanır."""
        self.reverse_calls[j] += 1

    def path_lanes(self):
        return [self.lane(j) for j in self.path]

    def path_reversed(self):
        """Yoldaki her görev veri setine göre ters mi uçulacak (uçuşa ve A0 arayüzüne verilecek yön)."""
        return [self.lane(j) != self.lanes[j] for j in self.path]

    def path_cost(self):
        return self.scorer.path_cost(self.start, self.path_lanes())

    # ---------- teklifler ----------
    def bids(self):
        """Her görev için (en iyi ekleme yeri, marjinal puan, ters mi)  [G Eq. 1, 8; T23 225-250]."""
        lanes = self.path_lanes()
        s_p = self.scorer.path_reward(self.start, lanes)              # [T23 230]
        best_pos = [0] * self.n_tasks
        c = [0.0] * self.n_tasks
        reverse = [False] * self.n_tasks
        for j in range(self.n_tasks):
            if j in self.bundle or self.removal_list[j] > self.omega:  # (e) [T23 238-239]
                continue                                               # c = 0
            for n in range(len(self.path) + 1):
                if self.paper:
                    s_pj, rev = self.scorer.reward_with_task(self.start, lanes, self.lane(j), n)
                else:                           # corrected: kapasiteye sığan yönlerin en iyisi (b) [G Eq. 8]
                    fits = [(s, r) for s, r in self.scorer.insertion_options(self.start, lanes, self.lane(j), n)
                            if self._fits(lanes, j, n, r)]
                    if not fits:
                        continue
                    s_pj, rev = fits[0]
                    if len(fits) == 2 and fits[1][0] > s_pj:        # ters yalnızca kesinlikle büyükse
                        s_pj, rev = fits[1]
                c_ijn = s_pj - s_p
                if c[j] <= c_ijn:                                      # (c) [T23 245]
                    c[j], best_pos[j], reverse[j] = c_ijn, n, rev
        return best_pos, c, reverse

    def _fits(self, lanes, j, n, rev):
        """corrected (b): j, n. sıraya (seçilen yönle) eklenince rota süresi ≤ kapasite mi."""
        a, b = self.lane(j)
        temp = list(lanes)
        temp.insert(n, (b, a) if rev else (a, b))
        return self.scorer.path_cost(self.start, temp) <= self.capacity

    def build_bundle(self):
        """Demet oluşturma  [G Eq. 2; Choi Alg. 3; T23 252-272]."""
        while not self.paper or self.path_cost() <= self.capacity:   # (b) paper: [T23 253]
            best_pos, c, reverse = self.bids()
            h = [c[j] > self.y[j] for j in range(self.n_tasks)]       # [T23 255]
            if not any(h):                                            # [T23 257-258]
                break
            masked = [c[j] if h[j] else 0.0 for j in range(self.n_tasks)]   # [T23 260]
            best = max(masked)
            J = masked.index(best)                                    # (d) ilk en büyük [T23 261]
            if reverse[J]:                                            # (f) [T23 265-266]
                self._reverse(J)
            self.bundle.append(J)                                     # [T23 268]
            self.path.insert(best_pos[J], J)                          # [T23 269]
            self.y[J] = c[J]                                          # [T23 271]
            self.z[J] = self.id                                       # [T23 272]

    # ---------- uzlaşma (A1.4) ----------
    def message(self):
        """Komşulara gönderilen (y, z, s)  [Choi §IV-B; T23 101-102].

        y, z her zaman kopya (T23: .tolist()). Zaman damgası sözlüğü:
          paper_compat: KOPYALANMADAN gönderilir (K19-1, gözlemlenen T23 davranışı [T23 102]);
                        aynı turda önce uzlaşan İHA'nın damgaları alıcıya güncellenmiş haliyle ulaşır.
          corrected:    kopya; alıcı gönderildiği andaki damgaları görür [Choi Eq. 5].
        """
        return list(self.y), list(self.z), (self.timestamps if self.paper else dict(self.timestamps))

    def decide(self, j, k, y_kj, z_kj, s_k):
        """Choi 2009 Tablo I: k'den gelen j bilgisi için (satır no, eylem)  [T23 290-436]."""
        i, z_ij, y_ij, s_i = self.id, self.z[j], self.y[j], self.timestamps

        def newer(a):                                    # s_ka > s_ia
            return s_k[a] > s_i[a]

        if z_kj == k:                                    # gönderen: kazanan benim (k)
            if z_ij == i:                                # satır 1
                if y_kj > y_ij:
                    return 1, UPDATE
                if _tie(y_kj, y_ij) and k < i:           # E1 [T23 308-310]
                    return 1, UPDATE
                return 1, LEAVE
            if z_ij == k:                                # satır 2
                return 2, UPDATE
            if z_ij != NONE:                             # satır 3 (z_ij = m)
                m = z_ij
                if newer(m) or y_kj > y_ij:
                    return 3, UPDATE
                if _tie(y_kj, y_ij) and k < (i if self.paper else m):   # E1, E2 [T23 321]
                    return 3, UPDATE
                return 3, LEAVE
            return 4, UPDATE                             # satır 4 (z_ij = ∅)
        if z_kj == i:                                    # gönderen: kazanan alıcı (i)
            if z_ij == i:                                # satır 5
                return 5, LEAVE
            if z_ij == k:                                # satır 6
                return 6, RESET
            if z_ij != NONE:                             # satır 7 (z_ij = m)
                return 7, (RESET if newer(z_ij) else LEAVE)
            return 8, LEAVE                              # satır 8
        if z_kj != NONE:                                 # gönderen: kazanan m ∉ {i, k}
            m = z_kj
            if z_ij == i:                                # satır 9
                fresh = s_k[m] >= s_i[m] if self.paper else newer(m)   # E3 [T23 351]
                if fresh and y_kj > y_ij:
                    return 9, UPDATE
                if fresh and _tie(y_kj, y_ij) and m < i:               # E1 [T23 354]
                    return 9, UPDATE
                return 9, LEAVE
            if z_ij == k:                                # satır 10
                return 10, (UPDATE if newer(m) else RESET)
            if z_ij == m:                                # satır 11
                return 11, (UPDATE if newer(m) else LEAVE)
            if z_ij != NONE:                             # satır 12 (z_ij = n)
                n = z_ij
                if newer(m) and newer(n):
                    return 12, UPDATE
                if newer(m) and y_kj > y_ij:
                    return 12, UPDATE
                if newer(m) and _tie(y_kj, y_ij) and m < n:            # E1 [T23 373-376]
                    return 12, UPDATE
                if newer(n) and s_i[m] > s_k[m]:
                    return 12, (UPDATE if self.paper else RESET)       # E4 [T23 377-378]
                return 12, LEAVE
            return 13, (UPDATE if newer(m) else LEAVE)   # satır 13
        if z_ij == i:                                    # gönderen: kazanan yok; satır 14
            return 14, LEAVE
        if z_ij == k:                                    # satır 15
            return 15, UPDATE
        if z_ij != NONE:                                 # satır 16
            return 16, (UPDATE if newer(z_ij) else LEAVE)
        return 17, LEAVE                                 # satır 17

    def update_task(self, messages):
        """Uzlaşma aşaması. messages: {k: (y_k, z_k, s_k)} komşu sırasıyla.

        Döner: True = bu turda demetten görev çıkmadı (yerel yakınsama) [T23 274-436].
        """
        ids = [self.id] + list(messages)
        for a in self.timestamps:                        # Choi Eq. 5; [T23 278-287]
            if a in ids:
                self.timestamps[a] = self.time_step
            elif messages:
                self.timestamps[a] = max(s_k[a] for _, _, s_k in messages.values())
        for j in range(self.n_tasks):                    # [T23 290-291]: önce görev, sonra komşu
            for k, (y_k, z_k, s_k) in messages.items():
                _, action = self.decide(j, k, y_k[j], z_k[j], s_k)
                if action == UPDATE:
                    self.y[j], self.z[j] = y_k[j], z_k[j]
                elif action == RESET:
                    self.y[j], self.z[j] = 0.0, NONE
        # demet kesme  [Choi Eq. 6; T23 405-427]
        n_bar = next((n for n, b in enumerate(self.bundle) if self.z[b] != self.id), len(self.bundle))
        for b in self.bundle[n_bar + 1:]:
            self.y[b], self.z[b] = 0.0, NONE
        removed = self.bundle[n_bar:]
        if removed:
            self.removal_list[removed[0]] += 1           # ω sayacı [T23 422-423]
        del self.bundle[n_bar:]
        self.path = [t for t in self.path if t not in removed]
        self.time_step += 1                              # [T23 429]
        return not removed
