"""Merkezi Genetik Algoritma (GA): çok İHA'lı yörünge görevi dağıtımı (D9 karşılaştırma yöntemi).

Plan: docs/cbba_plan.md "D9". BİZİM GENİŞLETMEMİZ (Grøntved vd. 2023'te GA yok).

Yapı kaynakları (künye Crossref'ten doğrulandı; TAM METİN HENÜZ OKUNMADI, kullanıcı PDF arıyor):
  [CR06] Carter & Ragsdale (2006), EJOR 175(1):246–257, DOI 10.1016/j.ejor.2005.04.027 — iki parçalı kromozom.
  [Y13]  Yuan, Skinner, Huang, Liu (2013), EJOR 228(1):72–82, DOI 10.1016/j.ejor.2013.01.043 — TCX çaprazlaması.
Parametre kaynağı (açık erişim, tam metin okundu 15 Aralık 2026; sayfa = arXiv v3 PDF sayfası):
  [MK23] Mahmoudinazlou, S., Kwon, C. (2023). A Hybrid Genetic Algorithm for the min-max Multiple Traveling
         Salesman Problem. arXiv:2307.07120v3, DOI 10.48550/arXiv.2307.07120 (yayın yeri belirtilmemiş).
  - s. 18 (Bölüm 4 girişi): "µ = 10, λ = 20, ktournament = 2, ..., Premove = 0.1"
  - s. 8–9 (Bölüm 3, Algoritma 1): nüfus µ ile µ+λ arasında; her yinelemede turnuvayla iki ebeveyn, bir
    çaprazlama, bir çocuk (satır 4–8); nüfus µ+λ olunca uygunluğa göre ilk µ birey kalır (satır 9–11).
  - Çaprazlama her ebeveyn çiftine uygulanıyor (Algoritma 1 satır 5) -> çaprazlama oranı 1,0 (kaynakta ayrı bir
    oran yok; bu okuma bizim yorumumuz).
  - s. 14 (Bölüm 3.4): kesişme giderme Premove = 0,1 olasılıkla uygulanıyor ve "can be considered a mutation"
    -> mutasyon olasılığı 0,1. İşlecin kendisi farklı (aşağıda, bizim seçimimiz).

Kodlama [CR06]: 1. parça bütün görevlerin permütasyonu; 2. parça İHA başına görev sayısı (toplamı = görev sayısı).
İHA i, 1. parçadaki kendi dilimini sırayla uçar.

[MK23]'ten FARKLAR — "bizim seçimimiz" (gerekçeleriyle):
  - Kodlama iki parçalı [CR06]; [MK23] tek tur + Split kullanıyor (s. 8). Plan [CR06] yapısını seçti.
  - [MK23]'ün yerel aramaları (s. 14–16: kesişme giderme, 1-shift/1-swap, 2-opt, Reinsert/Exchange/Or-opt),
    çeşitlilik terimli uygunluk (nelite) ve çeşitlendirme (ItDIV = 1000) YOK: D9 yalın bir metasezgiselle
    karşılaştırıyor; yerel arama eklemek ayrı bir yöntem olur. Bu, GA'mızı [MK23]'ün HGA'sından zayıf kılar;
    sonuç "yerel aramasız GA" için geçerlidir.
  - Başlangıç nüfusu rastgele; [MK23] sezgisellerle (Concorde, ekleme) tohumluyor (s. 12–13). Plan kararı: bağımsız.
  - Durma: CPU süresi bütçesi (plan); [MK23] 2500 nesil iyileşmeme (s. 19).
  - λ/µ oranı duyarlılık taramasında 2 tutulur (µ 5/10/20 -> λ 10/20/40).
Aşağıdakiler de "bizim seçimimiz / doğrulanmalı" ([CR06]/[Y13] tam metni gelince güncellenecek):
  - 2. parçada 0 görevli İHA'ya izin var ([CR06]'da her satıcı en az bir şehir alıyor olabilir — doğrulanmalı).
  - Çözme: şeride yakın uçtan girilir (ters yalnızca çıkış ucu kesinlikle daha yakınsa; CBBA'nın
    Scorer.entry_choice kuralı [G §IV-A]). Rota süresi (depoya dönüş dahil) kapasiteyi aşacak görev atlanır
    ve atanmamış sayılır. Yön için ayrı gen yok.
  - Uygunluk: Σ_İHA Σ_görev λ^τ c̄ [G Eq. 6], τ = depodan girişe kadar birikmiş geçiş süresi (CBBA corrected
    puanıyla aynı tanım; Scorer.path_reward). Atanmamış görev 0 puan.
  - Çaprazlama: 1. parçaya sıralı çaprazlama (OX; Davis 1985 — künye doğrulanmalı; [MK23] s. 23–25'te OX'i
    karşılaştırma işleci olarak kullanıyor), 2. parçaya gen başına ebeveyn seçimi + toplamı düzeltme.
    Mutasyon: 1. parçada ters çevirme (iki nokta arası) ya da yer değiştirme; 2. parçada bir İHA'dan diğerine
    bir görev aktarma. Yalnızca 1 çocuk üretilir ([MK23] Algoritma 1 gibi).
  - LEGACY: ilk sürümdeki nesil tabanlı döngü (POP 100, turnuva 3, çaprazlama 0,9, mutasyon 0,2, seçkin 2; hepsi
    kaynaksız) `scheme="generational"` ile duruyor; D9 kullanmıyor.
Durma: yalnızca CPU süresi bütçesi (time.process_time). Aynı koşuda birden çok "kontrol anı" (ör. 1× ve 5×)
kaydedilir; GA bütçeden bağımsız çalıştığı için bu, ayrı koşularla aynı sonucu verir (aynı tohum, aynı makine
hızı varsayımıyla — süre tabanlı durma makine yüküne bağlıdır; nesil ve değerlendirme sayısı da kaydedilir).
"""

import random
import time
from dataclasses import dataclass, field

MU = 10                # [MK23] s. 18
LAMBDA = 20            # [MK23] s. 18 (nüfus µ..µ+λ, s. 8)
TOURNAMENT_K = 2       # [MK23] s. 18
P_CROSS = 1.0          # [MK23] Algoritma 1 satır 5, s. 9 (her çifte çaprazlama; oran olarak okumamız)
P_MUT = 0.1            # [MK23] s. 14, 18 (Premove "can be considered a mutation"; işleç bizim)
# LEGACY (ilk sürüm, kaynaksız; scheme="generational")
POP = 100
LEGACY_TOURNAMENT_K = 3
LEGACY_P_CROSS = 0.9
LEGACY_P_MUT = 0.2
ELITE = 2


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
def run_ga(problem, seed, checkpoints_s, mu=MU, lam=LAMBDA, k=TOURNAMENT_K, p_cross=P_CROSS, p_mut=P_MUT,
           clock=time.process_time, max_iterations=None, scheme="mu_lambda", pop_size=POP, max_generations=None):
    """[MK23] düzeni (Algoritma 1, s. 9): µ rastgele birey; her yinelemede turnuvayla (k) iki ebeveyn, p_cross
    olasılıkla çaprazlama (yoksa 1. ebeveynin kopyası), p_mut olasılıkla mutasyon, 1 çocuk; nüfus µ+λ'ya
    ulaşınca en iyi µ kalır. checkpoints_s: artan CPU süreleri (s). Döner: {kontrol anı: kayıt}; kayıtta o ana
    kadarki en iyi çözüm, nesil (= ayıklama sayısı) ve değerlendirme sayısı. İlk nüfus süreye dahildir."""
    if scheme == "generational":                            # LEGACY
        return run_ga_generational(problem, seed, checkpoints_s, pop_size, clock, max_generations)
    rng = random.Random(seed)
    t0 = clock()
    checkpoints = sorted(checkpoints_s)
    out, evals, gen, it = {}, 0, 0, 0
    pop = []
    for _ in range(mu):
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
    while checkpoints and (max_iterations is None or it < max_iterations):
        a, b = tournament(rng, pop, k), tournament(rng, pop, k)
        pa, ca = a.chromosome
        if rng.random() < p_cross:
            pb, cb = b.chromosome
            perm, counts = order_crossover(rng, list(pa), list(pb)), counts_crossover(rng, ca, cb, problem.n)
        else:
            perm, counts = list(pa), list(ca)
        if rng.random() < p_mut:
            perm, counts = mutate(rng, perm, counts)
        child = problem.decode(perm, counts)
        evals += 1
        it += 1
        pop.append(child)
        if child.fitness > best.fitness:
            best = child
        if len(pop) >= mu + lam:                            # ayıklama [MK23] Algoritma 1 satır 9–11
            pop.sort(key=lambda s: s.fitness, reverse=True)
            del pop[mu:]
            gen += 1
        record(clock() - t0)
    for c in checkpoints:                                   # max_iterations ile erken biterse (testler)
        out[c] = {"best": best, "generations": gen, "evaluations": evals, "cpu_s": clock() - t0}
    return out


def run_ga_generational(problem, seed, checkpoints_s, pop_size=POP, clock=time.process_time, max_generations=None):
    """LEGACY: ilk sürümün nesil tabanlı döngüsü (kaynaksız parametreler). D9 kullanmıyor."""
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
            a, b = tournament(rng, pop, LEGACY_TOURNAMENT_K), tournament(rng, pop, LEGACY_TOURNAMENT_K)
            pa, ca = a.chromosome
            if rng.random() < LEGACY_P_CROSS:
                pb, cb = b.chromosome
                perm, counts = order_crossover(rng, list(pa), list(pb)), counts_crossover(rng, ca, cb, problem.n)
            else:
                perm, counts = list(pa), list(ca)
            if rng.random() < LEGACY_P_MUT:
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
