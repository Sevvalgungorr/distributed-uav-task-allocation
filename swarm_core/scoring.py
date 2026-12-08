"""CBBA puanlama: yol süresi, rota maliyeti (kapasite), zamana göre indirimli puan, şerit yönü (A1.2).

Plan: docs/cbba_plan.md C3, C6.1 (A1.2). İki mod (K14):
  paper_compat: yazarların makale dönemi kodu [T23 = trajallocpy commit 13b7bb3,
                task_allocation/CBBA.py] olduğu gibi; aşağıdaki (a)–(f).
  corrected:    makale metni [G Eq. 6, 8]:
                - eklenen şeridin İKİ yönü de denenir, puanı büyük olan seçilir; n = 0 dahil
                  (eşitlikte verilen yön kalır) [G Eq. 8] — (b), (c) düzeltilir;
                - sonraki ayak SEÇİLEN yönün çıkışından hesaplanır;
                - depoya dönüş terimi iki tarafta da YOK [G Eq. 6: S = Σ_j λ^τ_j c̄_j] — (d) düzeltilir;
                - τ yalnızca geçiş süresi: K2 kararı ("kod esas") iki modda da geçerli — (a) aynı.

Kısaltmalar: [G] Grøntved vd. 2023; [T23 satır] = task_allocation/CBBA.py satırı.

Görev gösterimi: her şerit, İHA'nın O ANKİ yerel yönelimiyle bir (giriş, çıkış) nokta çifti.
T23'te bir şerit ters seçilince İHA'nın yerel kopyası kalıcı olarak ters çevrilir
[T23 264-266, Task.py:19-23]; bu durum A1.3'te (cbba.py) tutulur. Bu modül yalnızca kendisine
verilen yönelimle hesap yapar.

T23 DAVRANIŞI (paper_compat'ta aynen; makale metninden farklı ya da makalede yok — K2, K14):
  (a) τ yalnızca birikmiş GEÇİŞ süresidir; şeritlerin kendi uçuş süresi τ'ya eklenmez
      [T23 159-167, 181-211] (K2).
  (b) Yön yalnızca eklenen görevden ÖNCEKİ görevin çıkışına göre seçilir; görev başa (n = 0)
      eklenirse yön seçilmez [T23 186, 199-205] (K14a).
  (c) Yön seçildiğinde bile, eklenen görevden SONRAKİ ayak ve depoya dönüş, görevin
      çevrilmemiş (verilen) çıkışından hesaplanır [T23 207-217] (K14a'nın sonucu).
  (d) Depoya dönüş terimi yalnızca yeni görevli puanda var, mevcut yolun puanında yok
      [T23 159-167 ile 213-218] (K14b).
  (e) İki uç eşit uzaklıktaysa yön değişmez (yalnızca kesin büyüklükte ters) [T23 169-179].
  (f) Puan terimlerindeki ödül, sıradaki değil o anki döngü görevinin ödülüdür [T23 166, 211];
      bütün ödüller sabit c̄ = 1 olduğu için (K3) sonucu değiştirmez; burada tek REWARD kullanılır.

Bu modül Gazebo, MAVSDK veya arayüz kütüphanesi import etmez.
"""

from functools import lru_cache

from swarm_core.motion import ramp_time
from swarm_core.params import A_MAX_MS2, LAMBDA, REWARD, V_MAX_MS

MODES = ("paper_compat", "corrected")


class Scorer:
    """Bir ortam (engeller) için puan ve maliyet hesapları; yol süreleri önbellekte tutulur."""

    def __init__(self, env, mode="paper_compat", lam=LAMBDA, reward=REWARD, v_max=V_MAX_MS, a_max=A_MAX_MS2):
        if mode not in MODES:
            raise ValueError(f"bilinmeyen mod {mode!r}; {MODES}")
        self.env, self.mode = env, mode
        self.lam, self.reward, self.v_max, self.a_max = lam, reward, v_max, a_max
        self._travel = lru_cache(maxsize=None)(self._travel_uncached)   # [T23 139: @cache]

    # ---------- yol süresi ----------
    def _travel_uncached(self, a, b):
        _, dist = self.env.shortest_path(a, b)           # engelden kaçınan en kısa yol (K13)
        return ramp_time(dist, self.v_max, self.a_max)   # [G Eq. 7]; [T23 139-153]

    def travel_time(self, a, b):
        """a -> b, duruştan duruşa uçuş süresi (s): engelden kaçınan yolun uzunluğu + hız rampası."""
        return self._travel((float(a[0]), float(a[1])), (float(b[0]), float(b[1])))

    # Aşağıdaki iç hesaplar self._travel'ı doğrudan çağırır (performans: AC10'da milyonlarca çağrı).
    # Noktalar sayı ikilisi (tuple) olmalı; cbba.py şeritleri ve depoyu float tuple'a çevirir.

    def discounted(self, tau):
        """λ^τ · c̄  [G Eq. 6]; [T23 155-157]."""
        return self.lam ** tau * self.reward

    # ---------- kapasite ----------
    def path_cost(self, start, lanes):
        """Rotanın toplam uçuş süresi (s) — kapasite L_t ile karşılaştırılır [G §V]; [T23 107-119] (K12).

        = depo -> ilk giriş + geçişler (çıkış -> sonraki giriş) + her şeridin kendisi + son çıkış -> depo.
        lanes: [(giriş, çıkış), ...] yol sırasıyla.
        """
        if not lanes:
            return 0.0
        cost = self._travel(start, lanes[0][0])
        for (_, e), (s, _) in zip(lanes, lanes[1:]):
            cost += self._travel(e, s)
        for s, e in lanes:
            cost += self._travel(s, e)
        cost += self._travel(start, lanes[-1][1])    # T23 bu yönde soruyor (depo -> son çıkış) [T23 117]
        return cost

    def within_capacity(self, start, lanes, capacity_s):
        """Demete ekleme döngüsünün koşulu: maliyet <= kapasite [T23 253] (eklemeden ÖNCE kontrol, K14c)."""
        return self.path_cost(start, lanes) <= capacity_s

    # ---------- puan ----------
    def path_reward(self, start, lanes):
        """Mevcut yolun puanı S_i^{p_i} = Σ λ^{τ_j} c̄  [G Eq. 6]; [T23 159-167].

        τ_j = depodan j'nin girişine kadar birikmiş geçiş süresi (şerit süreleri hariç, (a)).
        Depoya dönüş terimi yok (d).
        """
        if not lanes:
            return 0.0
        tau = self._travel(start, lanes[0][0])
        s_p = self.discounted(tau)
        for (_, e), (s, _) in zip(lanes, lanes[1:]):
            tau += self._travel(e, s)
            s_p += self.discounted(tau)
        return s_p

    def entry_choice(self, point, lane):
        """point'ten şeridin hangi ucuna girilmeli: (süre, ters_mi)  [G §IV-A]; [T23 169-179].

        Ters, yalnızca çıkış ucu KESİNLİKLE daha yakınsa (e).
        """
        to_start, to_end = self._travel(point, lane[0]), self._travel(point, lane[1])
        return (to_end, True) if to_start > to_end else (to_start, False)

    def insertion_options(self, start, lanes, lane, n):
        """corrected: `lane` n. sıraya iki yönüyle eklenince [(S, False), (S_ters, True)]  [G Eq. 6, 8].

        Verilen yön önce gelir. S, yolun tamamı seçilen yönle hesaplanmış puanıdır (depo terimi yok).
        """
        out = []
        for rev in (False, True):
            temp = list(lanes)
            temp.insert(n, (lane[1], lane[0]) if rev else lane)
            out.append((self.path_reward(start, temp), rev))
        return out

    def reward_with_task(self, start, lanes, lane, n):
        """Görev `lane`, yolun n. sırasına eklenince puan ve yön: (S, ters_mi)  [G Eq. 8]; [T23 181-219].

        Marjinal puan (A1.3) = bu değer − path_reward(start, lanes)  [G Eq. 1, 8]; [T23 227-246].
        corrected: iki yönün büyüğü; ters yalnızca KESİNLİKLE büyükse.
        """
        if self.mode == "corrected":
            (s_fwd, _), (s_rev, _) = self.insertion_options(start, lanes, lane, n)
            return (s_rev, True) if s_rev > s_fwd else (s_fwd, False)
        temp = list(lanes)
        temp.insert(n, lane)
        is_reversed = False
        tau = self._travel(start, temp[0][0])        # n = 0: yön seçilmez (b)
        s_p = self.discounted(tau)
        for k in range(len(temp) - 1):
            if k == n - 1:                               # eklenen görevin girişi: iki uçtan yakın olan (b)
                leg, is_reversed = self.entry_choice(temp[k][1], temp[k + 1])
            else:                                        # eklenen görevden sonraki ayak çevrilmemiş çıkıştan (c)
                leg = self._travel(temp[k][1], temp[k + 1][0])
            tau += leg
            s_p += self.discounted(tau)
        tau += self._travel(temp[-1][1], start)      # depoya dönüş terimi (d), çevrilmemiş çıkıştan (c)
        s_p += self.discounted(tau)
        return s_p, is_reversed
