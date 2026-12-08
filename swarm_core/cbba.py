"""CBBA ajanı: teklif verme ve demet oluşturma (A1.3). Uzlaşma kuralları A1.4'te eklenecek.

Plan: docs/cbba_plan.md C2, C6.1 (A1.3). Yalnızca `paper_compat` modu (K14): yazarların makale
dönemi kodunu [T23 = trajallocpy commit 13b7bb3, task_allocation/CBBA.py] olduğu gibi uygular.

Kısaltmalar: [G] Grøntved vd. 2023; [Choi] Choi, Brunet, How 2009; [T23 satır] = CBBA.py satırı.

Terimler:
- Demet b_i: görevler EKLENME sırasıyla.  Yol p_i: aynı görevler UÇUŞ sırasıyla [G §III; T23 48-51].
- y_i: her görev için bilinen en yüksek teklif;  z_i: o teklifi veren İHA [Choi; T23 45, 47].
- Marjinal puan c_ij = max_n S(p ⊕_n j) − S(p)  [G Eq. 1, 8; T23 225-250].

T23 DAVRANIŞI (paper_compat'ta aynen):
  (a) z_i başlangıçta İHA'nın KENDİ kimliğiyle doldurulur (−1 / "kimse" değil) [T23 45].
  (b) Kapasite görev EKLENMEDEN ÖNCE kontrol edilir; son eklenen görevle rota kapasiteyi
      aşabilir [T23 253] (K14c).
  (c) Marjinal puan karşılaştırması `c[j] <= c_ijn` (0'dan başlar): eşitlikte SONRAKİ ekleme yeri
      seçilir; negatif marjinal puan hiç seçilmez, 0 olur [T23 241-245].
  (d) Teklifler arasından en büyüğü seçilirken eşitlikte KÜÇÜK görev indeksi kazanır
      (numpy.argmax ilk en büyüğü verir) [T23 261].
  (e) ω: bir görev `removal_list[j] > ω` ise teklif almaz (kesin büyüklük) [T23 238] (K5).
  (f) K18 (gözlemlenen davranış, docs/evidence/t23_task_reverse.txt): şerit "ters" seçildiğinde
      Task.reverse() çağrılır [T23 264-266]; bu çağrı 1., 3., 5. ... seferde giriş/çıkışı
      DEĞİŞTİRMEZ, 2., 4. ... seferde yer değiştirir. Burada şerit başına sayaçla taklit edilir.
      Yerel yönelim kalıcıdır (görev demetten çıksa da sıfırlanmaz).

Bu modül Gazebo, MAVSDK veya arayüz kütüphanesi import etmez.
"""

from swarm_core.params import OMEGA


class CbbaAgent:
    """Bir İHA'nın CBBA durumu. Görevler 0..N−1 indeksleriyle tutulur (allocation.py kimliklere çevirir)."""

    def __init__(self, agent_id, start, lanes, capacity_s, scorer, n_agents, omega=OMEGA):
        """
        agent_id: 0..n_agents−1 (T23 gibi; eşit teklifte küçük kimlik kazanır, A1.4)
        start:    kalkış/depo noktası (x, y)
        lanes:    [(giriş, çıkış), ...] veri setindeki yönde (T23: coords[0], coords[-1]) [CoverageProblem.py:30]
        """
        self.id = agent_id
        self.start = (float(start[0]), float(start[1]))
        self.lanes = [((float(a[0]), float(a[1])), (float(b[0]), float(b[1]))) for a, b in lanes]
        self.n_tasks = len(self.lanes)
        self.capacity = float(capacity_s)
        self.scorer = scorer
        self.omega = omega
        self.y = [0.0] * self.n_tasks                       # kazanan teklifler [T23 47]
        self.z = [agent_id] * self.n_tasks                  # kazanan İHA'lar, (a) [T23 45]
        self.bundle = []                                    # [T23 49]
        self.path = []                                      # [T23 51]
        self.reverse_calls = [0] * self.n_tasks             # (f) K18 sayacı
        self.removal_list = [0] * self.n_tasks              # ω sayacı [T23 71]
        self.time_step = 0                                  # yerel saat [T23 59] (A1.4)
        self.timestamps = {a: 0 for a in range(n_agents)}   # [T23 61] (A1.4)

    # ---------- yerel şerit yönelimi (K18) ----------
    def lane(self, j):
        """Hesaplarda kullanılan (giriş, çıkış): yalnızca çift sayıda (>0) reverse() çağrısından sonra çevrik."""
        a, b = self.lanes[j]
        k = self.reverse_calls[j]
        return (b, a) if k > 0 and k % 2 == 0 else (a, b)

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
                s_pj, rev = self.scorer.reward_with_task(self.start, lanes, self.lane(j), n)
                c_ijn = s_pj - s_p
                if c[j] <= c_ijn:                                      # (c) [T23 245]
                    c[j], best_pos[j], reverse[j] = c_ijn, n, rev
        return best_pos, c, reverse

    def build_bundle(self):
        """Demet oluşturma  [G Eq. 2; Choi Alg. 3; T23 252-272]."""
        while self.path_cost() <= self.capacity:                      # (b) [T23 253]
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
