"""Hızlı CBBA teklif hesabı — SONUCU DEĞİŞTİRMEDEN (D9, karar 1; plan: docs/cbba_plan.md "D9").

swarm_core'a dokunulmaz. `FastCbbaAgent`, `swarm_core.cbba.CbbaAgent`'ın alt sınıfıdır ve yalnızca
`bids()`'i yeniden yazar:

1. Yaklaşık değer (artımlı, O(1)): mevcut yolun önek geçiş süreleri τ_k, önek puan toplamı ve sonek puan
   toplamı bir kez hesaplanır. Bir görev n. sıraya konunca sonraki görevlerin τ'su Δ kadar kayar, sonek puanı
   λ^Δ ile çarpılır. Rota süresi de (kapasite kontrolü) farklarla bulunur.
2. Kesin karar: her görev için en iyiye ε kadar yakın olabilecek bütün ekleme yerleri (ve kapasite sınırına
   ε kadar yakın olanlar) ORİJİNAL fonksiyonlarla (Scorer.insertion_options / reward_with_task,
   CbbaAgent._fits) yeniden hesaplanır ve orijinal döngü kuralı (`c[j] <= c_ijn`, ters yalnızca kesinlikle
   büyükse) yalnızca bu adaylar üzerinde, artan n sırasıyla uygulanır.
   Aday dışı kalan bir yerin kesin değeri en iyiden en az ε − (yaklaşım hatası) küçüktür; bu yüzden ne en iyi
   olabilir ne de eşitlik bozabilir. Sonuç: teklifler (c, yer, yön) eski koddakiyle BİT BİT aynı.
   ε (EPS_REL, EPS_COST_S) bizim seçimimiz; yaklaşım hatası ~1e-13 göreli (çift duyarlık toplama farkı).

Doğrulama: tests/test_fast_cbba.py — D7 bilinen sonuçları ve D9 haritalarında iki modda atama, yön, tur ve
rota süreleri eski run_cbba ile `==`; rastgele eklemelerde yaklaşık değer kesin değere 1e-9 içinde.
"""

import math

from swarm_core import network
from swarm_core.allocation import Allocation
from swarm_core.cbba import CbbaAgent
from swarm_core.scoring import Scorer

EPS_REL = 1e-9          # puan için aday payı (göreli; bizim seçimimiz, yaklaşım hatasının ~10⁴ katı)
EPS_COST_S = 1e-6       # kapasite sınırına bu kadar yakın eklemeler kesin hesaplanır (bizim seçimimiz)


class FastCbbaAgent(CbbaAgent):
    """CbbaAgent ile aynı davranış; teklifler artımlı hesap + kesin yeniden hesapla."""

    def _prefix(self, lanes):
        T, start = self.scorer._travel, self.start
        disc = self.scorer.discounted
        L = len(lanes)
        g = [0.0] * L                       # g[k]: k. göreve giriş ayağı
        tau = [0.0] * L
        acc = 0.0
        for k, (s, _) in enumerate(lanes):
            g[k] = T(start, s) if k == 0 else T(lanes[k - 1][1], s)
            acc += g[k]
            tau[k] = acc
        pre = [0.0] * (L + 1)               # pre[k] = Σ_{i<k} λ^τ_i c̄
        for k in range(L):
            pre[k + 1] = pre[k] + disc(tau[k])
        suf = [0.0] * (L + 1)               # suf[k] = Σ_{i≥k} λ^τ_i c̄
        for k in range(L - 1, -1, -1):
            suf[k] = suf[k + 1] + disc(tau[k])
        cost = 0.0
        if L:
            cost = sum(g) + sum(T(s, e) for s, e in lanes) + T(start, lanes[-1][1])
        return g, tau, pre, suf, cost

    # ---------- yaklaşık değerler ----------
    def _approx_corrected(self, lanes, pf, lane, n):
        """[(S, ters, rota süresi)] iki yön için (corrected; Scorer.insertion_options ile aynı tanım)."""
        T, start, lam = self.scorer._travel, self.start, self.scorer.lam
        disc = self.scorer.discounted
        g, tau, pre, suf, cost = pf
        L = len(lanes)
        p = start if n == 0 else lanes[n - 1][1]
        tp = 0.0 if n == 0 else tau[n - 1]
        out = []
        for rev in (False, True):
            s, e = (lane[1], lane[0]) if rev else lane
            ent = T(p, s)
            S = pre[n] + disc(tp + ent)
            if n < L:
                nxt = T(e, lanes[n][0])
                delta = ent + nxt - g[n]
                S += lam ** delta * suf[n]
                c = cost + ent + nxt - g[n] + T(s, e)
            else:
                c = (cost - T(start, lanes[-1][1]) if L else 0.0) + ent + T(s, e) + T(start, e)
            out.append((S, rev, c))
        return out

    def _approx_paper(self, lanes, pf, lane, n):
        """S (paper_compat; Scorer.reward_with_task ile aynı tanım, (b)–(d) dahil)."""
        T, start, lam = self.scorer._travel, self.start, self.scorer.lam
        disc = self.scorer.discounted
        g, tau, pre, suf, _ = pf
        L = len(lanes)
        a, b = lane
        if n == 0:
            t_new = T(start, a)
        else:
            t_new = tau[n - 1] + self.scorer.entry_choice(lanes[n - 1][1], lane)[0]
        S = pre[n] + disc(t_new)
        if n < L:
            delta = t_new - (0.0 if n == 0 else tau[n - 1]) + T(b, lanes[n][0]) - g[n]
            S += lam ** delta * suf[n]
            t_end, last = tau[L - 1] + delta, lanes[L - 1][1]
        else:
            t_end, last = t_new, b
        return S + disc(t_end + T(last, start))

    # ---------- kesin (orijinal) değer ----------
    def _exact_value(self, lanes, j, n):
        """Orijinal bids() döngüsünün tek bir n için ürettiği (s_pj, rev) ya da None (sığmıyor)."""
        if self.paper:
            return self.scorer.reward_with_task(self.start, lanes, self.lane(j), n)
        fits = [(s, r) for s, r in self.scorer.insertion_options(self.start, lanes, self.lane(j), n)
                if self._fits(lanes, j, n, r)]
        if not fits:
            return None
        s_pj, rev = fits[0]
        if len(fits) == 2 and fits[1][0] > s_pj:
            s_pj, rev = fits[1]
        return s_pj, rev

    # ---------- teklifler ----------
    def bids(self):
        lanes = self.path_lanes()
        s_p = self.scorer.path_reward(self.start, lanes)              # orijinaldeki gibi, kesin
        pf = self._prefix(lanes)
        L = len(self.path)
        eps = EPS_REL * max(1.0, abs(s_p))
        best_pos = [0] * self.n_tasks
        c = [0.0] * self.n_tasks
        reverse = [False] * self.n_tasks
        for j in range(self.n_tasks):
            if j in self.bundle or self.removal_list[j] > self.omega:
                continue
            lane = self.lane(j)
            lo, hi = [], []                  # n başına: kesin sığan alt değer, sığabilecek üst değer
            for n in range(L + 1):
                if self.paper:
                    v = self._approx_paper(lanes, pf, lane, n) - s_p
                    lo.append(v)
                    hi.append(v)
                    continue
                sure, maybe = [], []
                for S, _, cst in self._approx_corrected(lanes, pf, lane, n):
                    if cst <= self.capacity - EPS_COST_S:
                        sure.append(S)
                        maybe.append(S)
                    elif cst <= self.capacity + EPS_COST_S:
                        maybe.append(S)
                lo.append(max(sure) - s_p if sure else -math.inf)
                hi.append(max(maybe) - s_p if maybe else -math.inf)
            m = max([0.0] + lo)
            cand = [n for n in range(L + 1) if hi[n] >= m - eps]
            for n in cand:                                  # orijinal kural, yalnızca adaylarda
                r = self._exact_value(lanes, j, n)
                if r is None:
                    continue
                c_ijn = r[0] - s_p
                if c[j] <= c_ijn:
                    c[j], best_pos[j], reverse[j] = c_ijn, n, r[1]
        return best_pos, c, reverse


def run_cbba_fast(tasks, starts, capacity_s, env, mode="paper_compat", graph=None,
                  max_rounds=network.MAX_ROUNDS, on_round=None, agent_cls=FastCbbaAgent):
    """swarm_core.allocation.run_cbba ile aynı arayüz ve aynı sonuç; ajanlar FastCbbaAgent."""
    lanes = [(tuple(map(float, t.waypoints[0])), tuple(map(float, t.waypoints[-1]))) for t in tasks]
    ids = [t.task_id for t in tasks]
    scorer = Scorer(env, mode)
    agents = [agent_cls(i, s, lanes, capacity_s, scorer, len(starts), mode=mode) for i, s in enumerate(starts)]
    iterations = network.run(agents, graph, max_rounds, on_round)
    return Allocation(
        assignment={a.id + 1: [ids[j] for j in a.path] for a in agents},
        reversed={a.id + 1: a.path_reversed() for a in agents},
        start={a.id + 1: a.start for a in agents},
        route_costs={a.id + 1: a.path_cost() for a in agents},
        iterations=iterations,
        mode=mode,
    )
