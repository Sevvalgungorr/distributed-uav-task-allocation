"""Merkezi Genetik Algoritma (GA): çok İHA'lı yörünge görevi dağıtımı (D9 karşılaştırma yöntemi).

Plan: docs/cbba_plan.md "D9". BİZİM GENİŞLETMEMİZ (Grøntved vd. 2023'te GA yok).

Kaynak (künye Crossref'ten doğrulandı; TAM METİN HENÜZ OKUNMADI, kullanıcı PDF arıyor):
  [CR06] Carter & Ragsdale (2006), EJOR 175(1):246–257, DOI 10.1016/j.ejor.2005.04.027 — iki parçalı kromozom.
  [Y13]  Yuan, Skinner, Huang, Liu (2013), EJOR 228(1):72–82, DOI 10.1016/j.ejor.2013.01.043 — TCX çaprazlaması.

Kodlama [CR06]: 1. parça bütün görevlerin permütasyonu; 2. parça İHA başına görev sayısı (toplamı = görev sayısı).
İHA i, 1. parçadaki kendi dilimini sırayla uçar.

Aşağıdakilerin HEPSİ "bizim seçimimiz / doğrulanmalı" ([CR06]/[Y13] tam metni gelince güncellenecek):
  - 2. parçada 0 görevli İHA'ya izin var ([CR06]'da her satıcı en az bir şehir alıyor olabilir — doğrulanmalı).
  - Çözme: şeride yakın uçtan girilir (ters yalnızca çıkış ucu kesinlikle daha yakınsa; CBBA'nın
    Scorer.entry_choice kuralı [G §IV-A]). Rota süresi (depoya dönüş dahil) kapasiteyi aşacak görev atlanır
    ve atanmamış sayılır. Yön için ayrı gen yok.
  - Uygunluk: Σ_İHA Σ_görev λ^τ c̄ [G Eq. 6], τ = depodan girişe kadar birikmiş geçiş süresi (CBBA corrected
    puanıyla aynı tanım; Scorer.path_reward). Atanmamış görev 0 puan.
  - Seçim: turnuva (boyut TOURNAMENT_K). Çaprazlama: 1. parçaya sıralı çaprazlama (OX; Davis 1985 —
    künye doğrulanmalı), 2. parçaya gen başına ebeveyn seçimi + toplamı düzeltme. Mutasyon: 1. parçada
    ters çevirme (iki nokta arası) ya da yer değiştirme; 2. parçada bir İHA'dan diğerine bir görev aktarma.
    Seçkincilik: en iyi ELITE birey aynen geçer. Başlangıç nüfusu rastgele (CBBA çözümüyle tohumlanmaz).
  - Parametreler: POP, TOURNAMENT_K, P_CROSS, P_MUT, ELITE (aşağıda).
Durma: yalnızca CPU süresi bütçesi (time.process_time). Aynı koşuda birden çok "kontrol anı" (ör. 1× ve 5×)
kaydedilir; GA bütçeden bağımsız çalıştığı için bu, ayrı koşularla aynı sonucu verir (aynı tohum, aynı makine
hızı varsayımıyla — süre tabanlı durma makine yüküne bağlıdır; nesil ve değerlendirme sayısı da kaydedilir).
"""

import random
import time
from dataclasses import dataclass, field

POP = 100              # bizim seçimimiz / doğrulanmalı
TOURNAMENT_K = 3       # bizim seçimimiz / doğrulanmalı
P_CROSS = 0.9          # bizim seçimimiz / doğrulanmalı
P_MUT = 0.2            # bizim seçimimiz / doğrulanmalı (çocuk başına)
ELITE = 2              # bizim seçimimiz / doğrulanmalı


@dataclass
class Solution:
    fitness: float
    paths: list                       # İHA başına [(görev indeksi, ters mi), ...] uçuş sırasıyla
    costs: list                       # İHA başına rota süresi (s), depoya dönüş dahil
    unassigned: int
    chromosome: tuple = field(repr=False, default=None)


class Problem:
    """lanes: [(giriş, çıkış), ...] veri setindeki yönde; scorer: swarm_core.scoring.Scorer (yol süreleri)."""

    def __init__(self, lanes, start, n_uav, capacity_s, scorer):
        self.lanes = [((float(a[0]), float(a[1])), (float(b[0]), float(b[1]))) for a, b in lanes]
        self.start = (float(start[0]), float(start[1]))
        self.n_uav, self.capacity, self.scorer = n_uav, float(capacity_s), scorer
        self.n = len(self.lanes)

    def decode(self, perm, counts):
        T, disc, start, cap = self.scorer._travel, self.scorer.discounted, self.start, self.capacity
        fit, paths, costs, skipped, k = 0.0, [], [], 0, 0
        for cnt in counts:
            here, tau, cost, path = start, 0.0, 0.0, []
            for j in perm[k:k + cnt]:
                a, b = self.lanes[j]
                to_a, to_b = T(here, a), T(here, b)
                (leg, s, e, rev) = (to_b, b, a, True) if to_a > to_b else (to_a, a, b, False)
                new = cost + leg + T(s, e)
                if new + T(start, e) > cap:                 # kapasite: depoya dönüş dahil rota süresi
                    skipped += 1
                    continue
                tau += leg
                fit += disc(tau)
                cost, here = new, e
                path.append((j, rev))
            k += cnt
            paths.append(path)
            costs.append(cost + T(start, here) if path else 0.0)
        return Solution(fit, paths, costs, skipped, (tuple(perm), tuple(counts)))


# ---------- işleçler ----------
def random_counts(rng, n, m):
    cuts = sorted(rng.randint(0, n) for _ in range(m - 1))
    return [b - a for a, b in zip([0] + cuts, cuts + [n])]


def order_crossover(rng, p1, p2):
    """OX: p1'den bir dilim aynen, kalanlar p2'deki sırayla."""
    n = len(p1)
    i, j = sorted(rng.sample(range(n + 1), 2))
    mid = p1[i:j]
    used = set(mid)
    rest = [g for g in p2 if g not in used]
    return rest[:i] + mid + rest[i:]


def counts_crossover(rng, c1, c2, n):
    child = [rng.choice(pair) for pair in zip(c1, c2)]
    return repair_counts(rng, child, n)


def repair_counts(rng, counts, n):
    counts = list(counts)
    diff = n - sum(counts)
    while diff != 0:
        i = rng.randrange(len(counts))
        if diff > 0:
            counts[i] += 1
            diff -= 1
        elif counts[i] > 0:
            counts[i] -= 1
            diff += 1
    return counts


def mutate(rng, perm, counts):
    perm, counts = list(perm), list(counts)
    if len(perm) >= 2:
        i, j = sorted(rng.sample(range(len(perm)), 2))
        if rng.random() < 0.5:
            perm[i:j + 1] = reversed(perm[i:j + 1])            # ters çevirme
        else:
            perm[i], perm[j] = perm[j], perm[i]                # yer değiştirme
    if len(counts) >= 2 and rng.random() < 0.5:
        a, b = rng.sample(range(len(counts)), 2)
        if counts[a] > 0:
            counts[a] -= 1
            counts[b] += 1
    return perm, counts


def tournament(rng, pop, k=TOURNAMENT_K):
    return max(rng.sample(pop, k), key=lambda s: s.fitness)


# ---------- ana döngü ----------
def run_ga(problem, seed, checkpoints_s, pop_size=POP, clock=time.process_time, max_generations=None):
    """checkpoints_s: artan CPU süreleri (s). Döner: {kontrol anı: kayıt} — her kayıt o ana kadarki en iyi
    çözüm, nesil ve değerlendirme sayısı. Süre, ilk nüfusun değerlendirilmesini de kapsar."""
    rng = random.Random(seed)
    t0 = clock()
    checkpoints = sorted(checkpoints_s)
    out, evals, gen = {}, 0, 0
    pop = []
    for _ in range(pop_size):
        perm = list(range(problem.n))
        rng.shuffle(perm)
        pop.append(problem.decode(perm, random_counts(rng, problem.n, problem.n_uav)))
        evals += 1
    best = max(pop, key=lambda s: s.fitness)

    def record(upto):
        while checkpoints and upto >= checkpoints[0]:
            out[checkpoints.pop(0)] = {"best": best, "generations": gen, "evaluations": evals,
                                       "cpu_s": clock() - t0}

    record(clock() - t0)
    while checkpoints and (max_generations is None or gen < max_generations):
        pop.sort(key=lambda s: s.fitness, reverse=True)
        nxt = pop[:ELITE]
        while len(nxt) < pop_size:
            a, b = tournament(rng, pop), tournament(rng, pop)
            pa, ca = a.chromosome
            if rng.random() < P_CROSS:
                pb, cb = b.chromosome
                perm, counts = order_crossover(rng, list(pa), list(pb)), counts_crossover(rng, ca, cb, problem.n)
            else:
                perm, counts = list(pa), list(ca)
            if rng.random() < P_MUT:
                perm, counts = mutate(rng, perm, counts)
            nxt.append(problem.decode(perm, counts))
            evals += 1
        pop = nxt
        gen += 1
        cand = max(pop, key=lambda s: s.fitness)
        if cand.fitness > best.fitness:
            best = cand
        record(clock() - t0)
    for c in checkpoints:                                   # max_generations ile erken biterse (testler)
        out[c] = {"best": best, "generations": gen, "evaluations": evals, "cpu_s": clock() - t0}
    return out
