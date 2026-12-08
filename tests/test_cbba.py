"""CBBA ajanı testleri (swarm_core/cbba.py).

Bölüm 1: teklif ve demet oluşturma (A1.3), paper_compat ve corrected.
Bölüm 2: uzlaşma kuralları, Choi 2009 Tablo I'in 17 satırı (A1.4) ve demet kesme.

Elle hesaplanan örnek (test_scoring.py ile aynı alan ve formüller; λ = 0,95, Eq. 7, D = (0, 0)):
    A = (20, 0) -> (20, 20)          C = (0, 20) -> (15,5, 20)
    τ(20) = 9,6667   τ(4,5) = 4,2426   τ(15,5) = 15,5/3 + 3 = 8,1667   τ(20,5) = 9,8333
    τ(25,3032) = 11,4344 (C.çıkış -> D)   τ(28,2843) = 12,4281 (A.çıkış -> D)

1. tur (yol boş, görev yalnızca n = 0'a eklenebilir, yön seçilmez):
    c_A = 0,95^9,6667 + 0,95^(9,6667 + 12,4281)  = 0,60906 + 0,32196 = 0,93103
    c_C = 0,95^9,6667 + 0,95^(9,6667 + 11,4344)  = 0,60906 + 0,33880 = 0,94786   -> C kazanır
2. tur (yol [C], S = 0,95^9,6667 = 0,60906):
    A, n = 0 ([A, C]):  τ: 9,6667 ; +τ(A.çıkış (20,20) -> C.giriş (0,20)) = 19,3333 ;
                        dönüş C.çıkış -> D: 30,7677       S = 1,18637
    A, n = 1 ([C, A]):  C.çıkış (15,5, 20)'den A'nın yakın ucu ÇIKIŞ (4,5 m) -> ters seçilir;
                        τ = 9,6667 + 4,2426 = 13,9093 ; dönüş A'nın ÇEVRİLMEMİŞ çıkışı (20,20)'den:
                        13,9093 + 12,4281 = 26,3374     S = 0,60906 + 0,48995 + 0,25900 = 1,35801
    -> n = 1 seçilir, marjinal puan c_A = 1,35801 − 0,60906 = 0,74895, ters = True.
    K18: bu A'nın İLK reverse() çağrısı -> giriş/çıkış DEĞİŞMEZ (gözlemlenen T23 davranışı).

Kapasite (K14c, eklemeden önce kontrol):
    maliyet([C])    = τ(D -> C.giriş) 9,6667 + şerit C 8,1667 + dönüş 11,4344              = 29,2677 s
    maliyet([C, A]) = 9,6667 + τ(C.çıkış -> A.giriş 20,5 m) 9,8333 + 8,1667 + 9,6667 + 12,4281 = 49,7614 s
    kapasite 29 s:  0 <= 29 -> C eklenir; 29,2677 > 29 -> durur            => [C]
    kapasite 30 s:  29,2677 <= 30 -> A da eklenir; sonuç 49,7614 s > 30     => [C, A] (kapasite aşıldı)
"""

import pytest

from swarm_core.cbba import LEAVE, NONE, RESET, UPDATE, CbbaAgent
from swarm_core.environment import Environment
from swarm_core.params import OMEGA
from swarm_core.scoring import Scorer

D = (0.0, 0.0)
A = ((20.0, 0.0), (20.0, 20.0))
C = ((0.0, 20.0), (15.5, 20.0))


SQUARE = [(-10.0, -10.0), (40.0, -10.0), (40.0, 40.0), (-10.0, 40.0)]
_SCORERS = {}


def scorer_for(mode):
    if mode not in _SCORERS:
        _SCORERS[mode] = Scorer(Environment(SQUARE, []), mode)
    return _SCORERS[mode]


@pytest.fixture(scope="module")
def scorer():
    return scorer_for("paper_compat")


def agent(scorer, lanes=(A, C), capacity=1e9, agent_id=0, n_agents=1, mode="paper_compat"):
    """Ajan ve Scorer aynı modda olmalı; corrected istenirse corrected Scorer kullanılır."""
    return CbbaAgent(agent_id, D, list(lanes), capacity, scorer_for(mode), n_agents, mode=mode)


# ---------- başlangıç durumu ----------
def test_initial_state_follows_t23(scorer):
    a = agent(scorer, agent_id=1, n_agents=2)
    assert a.y == [0.0, 0.0]
    assert a.z == [1, 1]                       # T23: kendi kimliği (−1 değil) [T23 45]
    assert a.bundle == [] and a.path == []
    assert a.timestamps == {0: 0, 1: 0}


# ---------- teklifler ----------
def test_first_round_bids(scorer):
    best_pos, c, rev = agent(scorer).bids()
    assert c[0] == pytest.approx(0.93103, abs=1e-5)        # c_A
    assert c[1] == pytest.approx(0.94786, abs=1e-5)        # c_C
    assert best_pos == [0, 0] and rev == [False, False]


def test_bundle_order_direction_and_bids(scorer):
    a = agent(scorer)
    a.build_bundle()
    assert a.bundle == [1, 0]                  # önce C, sonra A (eklenme sırası)
    assert a.path == [1, 0]                    # uçuş sırası: C, A
    assert a.y[1] == pytest.approx(0.94786, abs=1e-5)
    assert a.y[0] == pytest.approx(0.74895, abs=1e-5)
    assert a.z == [0, 0]
    # K18: A için reverse() bir kez çağrıldı, ama giriş/çıkış değişmedi
    assert a.reverse_calls == [1, 0]
    assert a.lane(0) == A
    assert a.path_reversed() == [False, False]


def test_bids_are_nonnegative_and_zero_for_bundled(scorer):
    a = agent(scorer)
    a.build_bundle()
    _, c, _ = a.bids()
    assert c == [0.0, 0.0]                      # ikisi de demette
    lanes = [((float(x), 0.0), (float(x), 10.0)) for x in range(0, 40, 4)]
    b = agent(scorer, lanes)
    b.build_bundle()
    assert all(v >= 0 for v in b.y)


# ---------- K18 sayacı ----------
def test_reverse_counter_reproduces_observed_t23_behaviour(scorer):
    """docs/evidence/t23_task_reverse.txt: 1. çağrı uçları değiştirmez, 2. çağrı değiştirir."""
    a = agent(scorer)
    assert a.lane(0) == A
    a._reverse(0)
    assert a.lane(0) == A                       # reverse #1
    a._reverse(0)
    assert a.lane(0) == (A[1], A[0])            # reverse #2
    a._reverse(0)
    assert a.lane(0) == A                       # reverse #3


# ---------- kapasite (K14c) ----------
def test_capacity_checked_before_adding(scorer):
    a = agent(scorer, capacity=29.0)
    a.build_bundle()
    assert a.path == [1]
    assert a.path_cost() == pytest.approx(29.2677, abs=1e-4)

    b = agent(scorer, capacity=30.0)
    b.build_bundle()
    assert b.path == [1, 0]
    assert b.path_cost() == pytest.approx(49.7614, abs=1e-4)    # T23 davranışı: kapasite aşılabilir


def test_zero_capacity_still_adds_one_task(scorer):
    """Boş yolun maliyeti 0 <= 0 olduğu için ilk görev her zaman eklenir (T23 253)."""
    a = agent(scorer, capacity=0.0)
    a.build_bundle()
    assert a.path == [1]


# ---------- başkasının teklifi ve ω ----------
def test_task_not_added_when_known_bid_is_higher(scorer):
    a = agent(scorer)
    a.y[1], a.z[1] = 10.0, 5                    # C için başkasının bilinen teklifi daha yüksek
    a.build_bundle()
    assert 1 not in a.bundle and a.path == [0]


def test_omega_threshold_is_strict(scorer):
    a = agent(scorer)
    a.removal_list[1] = OMEGA                   # = ω: hâlâ teklif verilir
    assert a.bids()[1][1] > 0
    a.removal_list[1] = OMEGA + 1               # > ω: teklif yok [T23 238]
    assert a.bids()[1][1] == 0.0
    a.build_bundle()
    assert a.path == [0]


def test_equal_bids_pick_smallest_task_index(scorer):
    """Simetrik iki şerit: eşit teklif -> küçük indeks önce eklenir (numpy.argmax, T23 261)."""
    left = ((-5.0, 10.0), (-5.0, 20.0))
    right = ((5.0, 10.0), (5.0, 20.0))
    a = agent(scorer, (right, left), capacity=0.0)   # yalnızca bir görev eklensin
    _, c, _ = a.bids()
    assert c[0] == pytest.approx(c[1])
    a.build_bundle()
    assert a.bundle == [0]


# ---------- corrected mod: demet oluşturma ----------
def test_unknown_mode_rejected(scorer):
    with pytest.raises(ValueError):
        CbbaAgent(0, D, [A], 1e9, scorer, 1, mode="baska")


def test_agent_and_scorer_mode_must_match(scorer):
    with pytest.raises(ValueError):
        CbbaAgent(0, D, [A], 1e9, scorer, 1, mode="corrected")


def test_corrected_initial_winners_are_none(scorer):
    """(a) corrected: z başlangıçta ∅ (Choi); paper_compat kendi kimliği (T23 45)."""
    assert agent(scorer, mode="corrected", agent_id=1, n_agents=2).z == [NONE, NONE]


def test_corrected_capacity_checked_after_adding(scorer):
    """(b) corrected: eklendikten SONRAKİ rota süresi kapasiteyi aşıyorsa görev o yere/yöne eklenmez.

    Kapasite 30 s:
      1. tur:  [C] maliyeti 29,2677 <= 30  -> uygun (C ters: 11,4344 + 8,1667 + 9,6667 = 29,2678, aynı)
               [A] maliyeti τ(D->A.giriş) 9,6667 + şerit 9,6667 + A.çıkış->D τ(28,2843) 12,4281
                   = 31,7615 > 30 (A ters de 12,4281 + 9,6667 + 9,6667 = 31,7615) -> uygun değil
               (puanlar eşit, c_A = c_C = 0,95^9,6667 = 0,60906; ama A sığmadığı için c_A = 0) => C
      2. tur:  A, n = 0 ([A, C]): 9,6667 + 9,6667 + τ(A.çıkış->C.giriş, 20 m) 9,6667
                                  + şerit C 8,1667 + C.çıkış->D 11,4344        = 48,6011 > 30
               A, n = 0 ters:     12,4281 + 9,6667 + τ(28,2843) 12,4281 + 8,1667 + 11,4344 = 54,1240 > 30
               A, n = 1 ters ([C, A']): 9,6667 + τ(C.çıkış->A.çıkış, 4,5 m) 4,2426
                                  + 8,1667 + 9,6667 + A.giriş (20,0)->D τ(20) 9,6667 = 41,4094 > 30
               A, n = 1:          9,6667 + 8,1667 + τ(20,5) 9,8333 + 9,6667 + 12,4281 = 49,7614 > 30
               => A eklenmez; sonuç [C], 29,2677 s (paper_compat'ta [C, A], 49,7614 s)
    Kapasite 29 s: [C] 29,2677 > 29 ve [A] 31,7615 > 29 -> hiçbir görev eklenmez.
    """
    b = agent(scorer, capacity=30.0, mode="corrected")
    b.build_bundle()
    assert b.path == [1]
    assert b.path_cost() == pytest.approx(29.2677, abs=1e-4)
    assert b.path_cost() <= 30.0

    a = agent(scorer, capacity=29.0, mode="corrected")
    a.build_bundle()
    assert a.path == [] and a.bundle == []


def test_corrected_zero_capacity_adds_nothing(scorer):
    a = agent(scorer, capacity=0.0, mode="corrected")
    a.build_bundle()
    assert a.path == []


def test_corrected_reverse_really_flips(scorer):
    """(f) corrected: ilk 'ters' kararı uçları GERÇEKTEN değiştirir (paper_compat'ta değiştirmez).

    corrected puanla (depo terimi yok, G Eq. 6): 1. tur c_A = c_C = 0,95^9,6667 = 0,60906 -> eşit,
    küçük indeks A. 2. tur, yol [A]: C, n = 1: A.çıkış (20,20)'den C'nin yakın ucu çıkış (4,5 m) ->
    ters; c_C = 0,95^(9,6667 + 4,2426) = 0,48995 (n = 0: 0,95^19,5 = 0,36763). Yol [A, C'].
    """
    a = agent(scorer, mode="corrected")
    a.build_bundle()
    assert a.path == [0, 1] and a.reverse_calls == [0, 1]
    assert a.lane(1) == (C[1], C[0])
    assert a.path_reversed() == [False, True]
    assert a.y[0] == pytest.approx(0.60906, abs=1e-5) and a.y[1] == pytest.approx(0.48995, abs=1e-5)


def test_corrected_uses_previous_reversal_and_chooses_entry(scorer):
    """A1.4'teki 0,851 teklifinin düzeltilmiş hesabı.

    Durum: İHA, A'yı önceki turda gerçekten ters çevirmiş (giriş (20,20), çıkış (20,0)); yol boş.
    paper_compat (A1.4'te corrected'ın da kullandığı hesap): n = 0'da yön seçilmez, giriş (20,20):
        0,95^τ(28,2843) + depo terimi 0,95^(12,4281 + τ(20)) = 0,52863 + 0,32196 = 0,85059
    corrected: İHA'nın kayıtlı yönü (giriş (20,20)) ve tersi (giriş (20,0)) ikisi de denenir:
        kayıtlı yön: 0,95^12,4281 = 0,52863
        ters:        0,95^9,6667  = 0,60906   -> ters seçilir (yani veri setindeki yöne dönülür)
        depo terimi yok (G Eq. 6)            => c_A = 0,60906
    Eklenince A ikinci kez çevrilir: kayıtlı yön veri setindeki yöne döner, uçulacak yön "ters değil".
    """
    a = agent(scorer, mode="corrected")
    a._reverse(0)
    assert a.lane(0) == (A[1], A[0])
    best_pos, c, rev = a.bids()
    assert c[0] == pytest.approx(0.60906, abs=1e-5) and rev[0] is True and best_pos[0] == 0
    a.y[1] = 10.0                                # C başkasında: yalnızca A eklensin
    a.build_bundle()
    assert a.path == [0] and a.lane(0) == A and a.path_reversed() == [False]
    p = agent(scorer)                            # aynı durum, paper_compat
    p.reverse_calls[0] = 2                       # K18: ancak 2. çağrıdan sonra uçlar çevrik
    assert p.bids()[1][0] == pytest.approx(0.85059, abs=1e-5)


# ======================================================================
# Bölüm 2 — uzlaşma: Choi 2009 Tablo I (PDF s. 7, dergi s. 917)
# Alıcı i = 1, gönderen k = 2, üçüncü İHA'lar m = 0, n = 3. Görev j = 0.
# Zaman damgaları başlangıçta hepsi 5; "yeni" = gönderenin damgası 6.
# ======================================================================
I, K, M, N = 1, 2, 0, 3


def receiver(scorer, z_ij, y_ij, mode="paper_compat", agent_id=I, s_i=None):
    a = CbbaAgent(agent_id, D, [A], 1e9, scorer_for(mode), 4, mode=mode)
    a.z[0], a.y[0] = z_ij, y_ij
    a.timestamps = {0: 5, 1: 5, 2: 5, 3: 5, **(s_i or {})}
    return a


def stamps(**newer):
    s = {0: 5, 1: 5, 2: 5, 3: 5}
    s.update({int(k[1:]): v for k, v in newer.items()})
    return s


BOTH = ("paper_compat", "corrected")
# (satır, z_kj, z_ij, y_kj, y_ij, s_k, beklenen eylem)  — iki modda aynı olanlar
ROWS = [
    (1, K, I, 0.6, 0.5, stamps(), UPDATE),        # y_kj > y_ij
    (1, K, I, 0.4, 0.5, stamps(), LEAVE),
    (1, K, I, 0.5, 0.5, stamps(), LEAVE),         # eşit, k = 2 > i = 1 -> leave (E1)
    (2, K, K, 0.1, 0.9, stamps(), UPDATE),
    (3, K, M, 0.4, 0.5, stamps(s0=6), UPDATE),    # s_km > s_im
    (3, K, M, 0.6, 0.5, stamps(), UPDATE),        # y_kj > y_ij
    (3, K, M, 0.4, 0.5, stamps(), LEAVE),
    (4, K, NONE, 0.3, 0.0, stamps(), UPDATE),
    (5, I, I, 0.9, 0.5, stamps(), LEAVE),
    (6, I, K, 0.5, 0.5, stamps(), RESET),
    (7, I, M, 0.5, 0.5, stamps(s0=6), RESET),     # s_km > s_im
    (7, I, M, 0.5, 0.5, stamps(), LEAVE),
    (8, I, NONE, 0.5, 0.0, stamps(), LEAVE),
    (9, M, I, 0.6, 0.5, stamps(s0=6), UPDATE),    # s_km > s_im ve y_kj > y_ij
    (9, M, I, 0.4, 0.5, stamps(s0=6), LEAVE),
    (9, M, I, 0.5, 0.5, stamps(s0=6), UPDATE),    # eşit, m = 0 < i = 1 (E1)
    (10, M, K, 0.1, 0.5, stamps(s0=6), UPDATE),
    (10, M, K, 0.1, 0.5, stamps(), RESET),        # else -> reset
    (11, M, M, 0.1, 0.5, stamps(s0=6), UPDATE),
    (11, M, M, 0.1, 0.5, stamps(), LEAVE),
    (12, M, N, 0.1, 0.5, stamps(s0=6, s3=6), UPDATE),   # s_km > s_im ve s_kn > s_in
    (12, M, N, 0.6, 0.5, stamps(s0=6), UPDATE),          # s_km > s_im ve y_kj > y_ij
    (12, M, N, 0.5, 0.5, stamps(s0=6), UPDATE),          # eşit, m = 0 < n = 3 (E1)
    (12, M, N, 0.9, 0.5, stamps(), LEAVE),               # hiçbir koşul yok
    (13, M, NONE, 0.2, 0.0, stamps(s0=6), UPDATE),
    (13, M, NONE, 0.2, 0.0, stamps(), LEAVE),
    (14, NONE, I, 0.0, 0.5, stamps(), LEAVE),
    (15, NONE, K, 0.0, 0.5, stamps(), UPDATE),
    (16, NONE, M, 0.0, 0.5, stamps(s0=6), UPDATE),
    (16, NONE, M, 0.0, 0.5, stamps(), LEAVE),
    (17, NONE, NONE, 0.0, 0.0, stamps(), LEAVE),
]


@pytest.mark.parametrize("mode", BOTH)
@pytest.mark.parametrize("row,z_kj,z_ij,y_kj,y_ij,s_k,expected", ROWS)
def test_table_i_rows(scorer, mode, row, z_kj, z_ij, y_kj, y_ij, s_k, expected):
    a = receiver(scorer, z_ij, y_ij, mode)
    assert a.decide(0, K, y_kj, z_kj, s_k) == (row, expected)


def test_table_i_all_17_rows_covered():
    assert sorted({r[0] for r in ROWS}) == list(range(1, 18))


# ---------- paper_compat ile Tablo I'in ayrıldığı yerler ----------
def test_e1_rule1_tie_goes_to_smaller_id(scorer):
    """E1: alıcı i = 2, gönderen k = 1, eşit teklif -> küçük kimlik (1) kazanır, iki modda da."""
    for mode in BOTH:
        a = receiver(scorer, 2, 0.5, mode, agent_id=2)
        assert a.decide(0, 1, 0.5, 1, stamps()) == (1, UPDATE)


def test_e2_rule3_tie_compares_with(scorer):
    """E2: alıcı i = 3, gönderen k = 1, alıcının bildiği kazanan m = 0, eşit teklif.
    paper_compat k < i (1 < 3) -> update;  corrected k < m (1 < 0 değil) -> leave."""
    a = receiver(scorer, 0, 0.5, "paper_compat", agent_id=3)
    assert a.decide(0, 1, 0.5, 1, stamps()) == (3, UPDATE)
    b = receiver(scorer, 0, 0.5, "corrected", agent_id=3)
    assert b.decide(0, 1, 0.5, 1, stamps()) == (3, LEAVE)


def test_e3_rule9_equal_timestamp(scorer):
    """E3: s_km = s_im (5 = 5), y_kj > y_ij. T23 '>=' -> update; Tablo I '>' -> leave."""
    assert receiver(scorer, I, 0.5, "paper_compat").decide(0, K, 0.6, M, stamps()) == (9, UPDATE)
    assert receiver(scorer, I, 0.5, "corrected").decide(0, K, 0.6, M, stamps()) == (9, LEAVE)


def test_e4_rule12_third_condition(scorer):
    """E4: s_kn > s_in (6 > 5) ve s_im > s_km (5 > 4). Tablo I -> reset; T23 -> update."""
    s_k = stamps(s3=6, s0=4)
    assert receiver(scorer, N, 0.5, "paper_compat").decide(0, K, 0.1, M, s_k) == (12, UPDATE)
    assert receiver(scorer, N, 0.5, "corrected").decide(0, K, 0.1, M, s_k) == (12, RESET)


# ---------- update_task: zaman damgası, eylemler, demet kesme ----------
def test_timestamps_updated_before_rules(scorer):
    """Choi Eq. 5; T23 278-287: kendisi ve komşular = yerel saat; diğerleri = komşuların en büyüğü."""
    a = receiver(scorer, NONE, 0.0)
    a.time_step = 3
    a.update_task({K: ([0.0], [NONE], {0: 7, 1: 0, 2: 0, 3: 2})})
    assert a.timestamps == {0: 7, 1: 3, 2: 3, 3: 2}
    assert a.time_step == 4


def test_update_and_reset_actions_applied(scorer):
    a = receiver(scorer, NONE, 0.0)
    a.update_task({K: ([0.3], [K], stamps())})                  # satır 4 -> update
    assert (a.y[0], a.z[0]) == (0.3, K)
    a.update_task({K: ([0.0], [I], stamps())})                  # satır 6 (z_kj = i, z_ij = k) -> reset
    assert (a.y[0], a.z[0]) == (0.0, NONE)


def test_bundle_cut_after_outbid(scorer):
    """Choi Eq. 6: ajan 0'ın demeti [C, A]; k = 1, C'yi (demetin 0. sırası) daha yüksek teklifle alıyor.
    n̄ = 0 -> C güncellenir (z = 1), sonraki A sıfırlanır (y = 0, z = ∅), ikisi de demetten çıkar.
    ω sayacı yalnızca b_n̄ = C için artar (T23 422-423). Görev çıktığı için yakınsama yok."""
    a = agent(scorer, n_agents=2)
    a.build_bundle()
    assert a.bundle == [1, 0]
    y_k = [0.0, 2.0]
    z_k = [NONE, 1]
    converged = a.update_task({1: (y_k, z_k, {0: 0, 1: 0})})
    assert converged is False
    assert a.bundle == [] and a.path == []
    assert (a.y[1], a.z[1]) == (2.0, 1)
    assert (a.y[0], a.z[0]) == (0.0, NONE)
    assert a.removal_list == [0, 1]


def test_converged_when_nothing_lost(scorer):
    a = agent(scorer, n_agents=2)
    a.build_bundle()
    y, z = list(a.y), list(a.z)
    assert a.update_task({1: (y, z, {0: 0, 1: 0})}) is True     # z_kj = i, z_ij = i -> satır 5
    assert a.bundle == [1, 0]


@pytest.mark.parametrize("mode", BOTH)
def test_two_agents_resolve_conflict(scorer, mode):
    """İki İHA, aynı depo, görevler A (0) ve C (1). Elle izlenen turlar:

    Tur 1 (demet): ikisi de aynı hesabı yapar -> demet [C, A], y_C = 0,94786, y_A = 0,74895.
      Uzlaşma: her görevde satır 1, teklifler EŞİT (E1) -> küçük kimlik kazanır.
        İHA-0: k = 1 > 0 -> leave.     İHA-1: k = 0 < 1 -> update; z = 0.
        İHA-1'de n̄ = 0 -> C, A demetten çıkar; A sıfırlanır; removal_list[C] = 1.
    Tur 2 (demet): İHA-1 boş yoldan: c_A = 0,93103 > y_A = 0 -> A eklenir;
                    c_C (yol [A]) = 0,76249 < y_C = 0,94786 -> eklenmez.
      Uzlaşma: İHA-0, A için satır 1: 0,93103 > 0,74895 -> update; n̄ = 1 -> A çıkar.
               İHA-1, A için satır 1: 0,74895 < 0,93103 -> leave; C için satır 2 -> update.
    Tur 3: kimse görev eklemez (İHA-0'ın A teklifi < 0,93103); iki İHA da yakınsar.
    Sonuç: İHA-0 -> [C], İHA-1 -> [A]; iki İHA'nın y, z listeleri aynı.

    corrected (puan G Eq. 6, 8: iki yön, depo terimi yok):
    Tur 1: c_A = c_C = 0,95^9,6667 = 0,60906 (eşit -> küçük indeks A önce); sonra C, n = 1, ters:
           c_C = 0,95^13,9093 = 0,48995. Demet [A, C'] ikisinde de. Uzlaşma: eşit teklif, İHA-0 kazanır;
           İHA-1'de n̄ = 0 -> A, C çıkar; removal_list[A] = 1.
    Tur 2: İHA-1 boş yoldan: c_A = 0,60906, y_A = 0,60906'dan büyük değil -> eklenmez.
           C (İHA-1'de tur 1'den ters kayıtlı): iki yön denenir, giriş (0,20) seçilir -> c_C = 0,60906 > 0.
           Yol [C]'ye A: en iyisi n = 1 ters, 0,48995 < 0,60906 -> eklenmez.
           Uzlaşma: İHA-0, C için satır 1: 0,60906 > 0,48995 -> update; n̄ = 1 -> C çıkar.
    Tur 3: değişiklik yok. Sonuç: İHA-0 -> [A], İHA-1 -> [C]; y = [0,60906, 0,60906].
    (A1.4'teki 0,85059, A'nın kayıtlı ters yönüyle n = 0'da yön seçilmemesinden geliyordu; artık
    corrected bu durumu üretmiyor; ayrı hesabı test_corrected_uses_previous_reversal_and_chooses_entry.)
    """
    agents = [agent(scorer, agent_id=i, n_agents=2, mode=mode) for i in (0, 1)]
    history = []
    for _ in range(3):
        for a in agents:
            a.build_bundle()
        msgs = {a.id: a.message() for a in agents}
        history.append([a.update_task({k: v for k, v in msgs.items() if k != a.id}) for a in agents])
    assert history == [[True, False], [False, True], [True, True]]
    a0, a1 = agents
    assert a0.y == a1.y
    if mode == "paper_compat":
        assert a0.path == [1] and a1.path == [0]
        assert a0.z == a1.z == [1, 0]
        assert a0.y[0] == pytest.approx(0.93103, abs=1e-5) and a0.y[1] == pytest.approx(0.94786, abs=1e-5)
        assert a1.removal_list == [0, 1] and a0.removal_list == [1, 0]
    else:
        assert a0.path == [0] and a1.path == [1]
        assert a0.z == a1.z == [0, 1]
        assert a0.y == pytest.approx([0.60906, 0.60906], abs=1e-5)
        assert a1.removal_list == [1, 0] and a0.removal_list == [0, 1]


def test_message_timestamps_k19_1(scorer):
    """K19-1: paper_compat zaman damgası sözlüğünü kopyalamadan gönderir (T23 102); corrected kopyalar."""
    p = agent(scorer, n_agents=2)
    assert p.message()[2] is p.timestamps
    c = agent(scorer, n_agents=2, mode="corrected")
    assert c.message()[2] is not c.timestamps and c.message()[2] == c.timestamps
