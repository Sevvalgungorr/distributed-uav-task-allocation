"""CBBA ajanı testleri — bölüm 1: teklif ve demet oluşturma (swarm_core/cbba.py, A1.3, paper_compat).

Bölüm 2 (uzlaşma kuralları, Choi 2009 Tablo I) A1.4'te eklenecek.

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

from swarm_core.cbba import CbbaAgent
from swarm_core.environment import Environment
from swarm_core.params import OMEGA
from swarm_core.scoring import Scorer

D = (0.0, 0.0)
A = ((20.0, 0.0), (20.0, 20.0))
C = ((0.0, 20.0), (15.5, 20.0))


@pytest.fixture(scope="module")
def scorer():
    square = [(-10.0, -10.0), (40.0, -10.0), (40.0, 40.0), (-10.0, 40.0)]
    return Scorer(Environment(square, []))


def agent(scorer, lanes=(A, C), capacity=1e9, agent_id=0, n_agents=1):
    return CbbaAgent(agent_id, D, list(lanes), capacity, scorer, n_agents)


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
