"""CBBA puanlama testleri (swarm_core/scoring.py, A1.2, paper_compat).

Bütün beklenen değerler formüllerden ELLE hesaplanmıştır. Parametreler: λ = 0,95, c̄ = 1,
v_max = 3 m/s, a_max = 1 m/s² (swarm_core/params.py). Hız rampası (G Eq. 7, d_a = 9 m):
    τ(d) = sqrt(4d)        d < 9
    τ(d) = d/3 + 3         d ≥ 9
    τ(20)   = 20/3 + 3                = 9,6667 s
    τ(4,5)  = sqrt(18)                = 4,2426 s
    τ(24,5) = 24,5/3 + 3              = 11,1667 s
    τ(20,5) = 20,5/3 + 3              = 9,8333 s       (20,5 = sqrt(4,5² + 20²))
    τ(25,30)= 25,3032/3 + 3           = 11,4344 s      (25,3032 = sqrt(15,5² + 20²))
    τ(28,28)= 28,2843/3 + 3           = 12,4281 s      (28,2843 = sqrt(20² + 20²))

Engelsiz test alanında en kısa yol düz çizgidir. Depo D = (0, 0). Şeritler (giriş -> çıkış):
    A = (20, 0)    -> (20, 20)
    B = (20, 24,5) -> (0, 24,5)
    C = (0, 20)    -> (15,5, 20)
"""

import math

import pytest

from swarm_core.dataset import load_boundary, load_obstacles, load_tasks
from swarm_core.environment import Environment
from swarm_core.motion import ramp_time
from swarm_core.scoring import Scorer

D = (0.0, 0.0)
A = ((20.0, 0.0), (20.0, 20.0))
B = ((20.0, 24.5), (0.0, 24.5))
C = ((0.0, 20.0), (15.5, 20.0))
LAM = 0.95


@pytest.fixture(scope="module")
def sc():
    square = [(-10.0, -10.0), (40.0, -10.0), (40.0, 40.0), (-10.0, 40.0)]
    return Scorer(Environment(square, []))


# ---------- yol süresi ----------
def test_travel_time_straight_line(sc):
    assert sc.travel_time(D, A[0]) == pytest.approx(9.6667, abs=1e-4)      # τ(20)
    assert sc.travel_time(A[1], B[0]) == pytest.approx(4.2426, abs=1e-4)   # τ(4,5)
    assert sc.travel_time(A[0], A[0]) == 0.0


def test_travel_time_uses_obstacle_avoiding_path():
    """AC10_0000, görev 1 çıkışı -> görev 2 girişi: düz çizgi engele giriyor (K13)."""
    s = "scenarios/AC10_0000.json"
    env = Environment(load_boundary(s), load_obstacles(s))
    tasks = {t.task_id: t.waypoints for t in load_tasks(s)}
    a, b = tasks[1][1], tasks[2][0]
    _, length = env.shortest_path(a, b)
    got = Scorer(env).travel_time(a, b)
    assert got == pytest.approx(ramp_time(length))
    assert got > ramp_time(math.dist(a, b))               # dolaşma süresi uzatıyor


def test_unknown_mode_rejected(sc):
    with pytest.raises(ValueError):
        Scorer(sc.env, mode="baska")


# ---------- puan: S = Σ λ^τ (G Eq. 6, T23 159-167) ----------
def test_path_reward_empty_and_single(sc):
    assert sc.path_reward(D, []) == 0.0
    # [A]: τ_A = τ(D -> A.giriş) = τ(20) = 9,6667;  S = 0,95^9,6667 = 0,60906
    assert sc.path_reward(D, [A]) == pytest.approx(0.60906, abs=1e-5)


def test_path_reward_counts_only_transit_time(sc):
    """[A, B]: τ_A = 9,6667;  τ_B = τ_A + τ(A.çıkış -> B.giriş) = 9,6667 + 4,2426 = 13,9093.
    Şerit A'nın kendi süresi (20 m -> 9,6667 s) τ_B'ye EKLENMEZ (K2, T23 davranışı).
    S = 0,95^9,6667 + 0,95^13,9093 = 0,60906 + 0,48995 = 1,09901
    """
    assert sc.path_reward(D, [A, B]) == pytest.approx(1.09901, abs=1e-5)
    assert sc.path_reward(D, [A, B]) == pytest.approx(LAM ** 9.666667 + LAM ** 13.909307, abs=1e-6)


# ---------- kapasite maliyeti (T23 107-119) ----------
def test_path_cost_includes_lanes_and_return(sc):
    """[A, B] = depo -> A.giriş τ(20)       9,6667
              + A.çıkış -> B.giriş τ(4,5)    4,2426
              + şerit A τ(20)               9,6667
              + şerit B τ(20)               9,6667
              + depo <-> B.çıkış τ(24,5)   11,1667
              = 44,4093 s
    """
    assert sc.path_cost(D, []) == 0.0
    assert sc.path_cost(D, [A, B]) == pytest.approx(44.4093, abs=1e-4)
    assert sc.within_capacity(D, [A, B], 44.41)
    assert not sc.within_capacity(D, [A, B], 44.40)
    assert sc.within_capacity(D, [A, B], 44.409307353785955)   # eşitlik dahil (<=, T23 253)


# ---------- şerit yönü (G Eq. 8, T23 169-219) ----------
def test_entry_choice_picks_nearer_end(sc):
    # A.çıkış (20,20) -> C.giriş (0,20): 20 m;  -> C.çıkış (15,5, 20): 4,5 m  => ters, süre τ(4,5)
    t, rev = sc.entry_choice(A[1], C)
    assert rev is True and t == pytest.approx(4.2426, abs=1e-4)
    # D'den A: giriş 20 m, çıkış 28,28 m => ters değil
    assert sc.entry_choice(D, A)[1] is False


def test_entry_choice_tie_keeps_direction(sc):
    # (10, 0)'dan (0,0)-(20,0) şeridinin iki ucu da 10 m: ters seçilmez (kesin büyüklük, T23 176)
    assert sc.entry_choice((10.0, 0.0), ((0.0, 0.0), (20.0, 0.0)))[1] is False


def test_reward_with_task_at_end_reverses_and_returns_from_unflipped_end(sc):
    """[A] yoluna C, n = 1'e eklenir:
        terim 1: τ = τ(D -> A.giriş) = 9,6667                              0,95^9,6667  = 0,60906
        terim 2: C'nin yakın ucu çıkış (4,5 m) -> ters; τ = 9,6667 + 4,2426 = 13,9093   0,48995
        depo terimi (K14b): dönüş C'nin ÇEVRİLMEMİŞ çıkışından (15,5, 20) -> D, 25,3032 m
                 τ = 13,9093 + 11,4344 = 25,3437                              0,95^25,3437 = 0,27254
        S = 1,37155
    (Ters seçilen yönle dönülseydi C.giriş (0,20) -> D = 20 m olurdu; T23 bunu yapmıyor.)
    """
    s, rev = sc.reward_with_task(D, [A], C, 1)
    assert rev is True
    assert s == pytest.approx(1.37155, abs=1e-5)
    # marjinal puan = S - S_mevcut = 1,37155 - 0,60906 = 0,76249  (G Eq. 1, 8; A1.3'te kullanılır)
    assert s - sc.path_reward(D, [A]) == pytest.approx(0.76249, abs=1e-5)


def test_reward_with_task_at_start_no_direction(sc):
    """[A] yoluna C, n = 0'a eklenir: yön seçilmez (K14a).
        terim 1: τ = τ(D -> C.giriş (0,20)) = τ(20) = 9,6667                       0,60906
        terim 2: C.çıkış (15,5, 20) -> A.giriş (20, 0) = 20,5 m;  τ = 9,6667 + 9,8333 = 19,5   0,36763
        depo   : A.çıkış (20,20) -> D = 28,2843 m;  τ = 19,5 + 12,4281 = 31,9281            0,19460
        S = 1,17129
    """
    s, rev = sc.reward_with_task(D, [A], C, 0)
    assert rev is False
    assert s == pytest.approx(1.17129, abs=1e-5)


def test_reward_with_task_on_empty_path(sc):
    # boş yol + A: terim 0,95^τ(20); depo: A.çıkış (20,20) -> D, τ = 9,6667 + 12,4281 = 22,0948
    s, rev = sc.reward_with_task(D, [], A, 0)
    assert rev is False
    assert s == pytest.approx(LAM ** 9.666667 + LAM ** 22.094757, abs=1e-6)


def test_zero_length_task(sc):
    """Sıfır uzunlukta şerit (h1'deki 9. görev gibi, K11): şerit süresi 0, hata yok."""
    z = ((7.0, 0.0), (7.0, 0.0))
    assert sc.path_cost(D, [z]) == pytest.approx(2 * math.sqrt(4 * 7))     # gidiş + dönüş, τ(7) = sqrt(28)
    _, rev = sc.reward_with_task(D, [A], z, 1)
    assert rev is False                                                      # iki uç aynı: ters yok


def test_h1_zero_length_task_from_dataset():
    s = "scenarios/h1.json"
    env = Environment(load_boundary(s), load_obstacles(s))
    zero = [t for t in load_tasks(s) if t.waypoints[0] == t.waypoints[1]]
    assert len(zero) == 1
    sc = Scorer(env)
    lane = tuple(map(tuple, zero[0].waypoints))
    assert sc.path_cost((0.0, 0.0), [lane]) > 0
    assert sc.reward_with_task((0.0, 0.0), [], lane, 0)[0] > 0


# ---------- corrected: G Eq. 6, 8 (iki yön, n = 0 dahil; depo terimi yok) ----------
@pytest.fixture(scope="module")
def cc(sc):
    return Scorer(sc.env, mode="corrected")


def test_corrected_chooses_direction_at_start(sc, cc):
    """Boş yol, A kayıtlı olarak ters (giriş (20,20), çıkış (20,0)), n = 0:
    paper_compat yön seçmez: 0,95^τ(28,2843) + depo 0,95^(12,4281 + 9,6667) = 0,52863 + 0,32196 = 0,85059
    corrected:  kayıtlı yön 0,95^12,4281 = 0,52863;  ters (giriş (20,0)) 0,95^9,6667 = 0,60906 -> ters
    """
    a_rev = (A[1], A[0])
    s, rev = sc.reward_with_task(D, [], a_rev, 0)
    assert rev is False and s == pytest.approx(0.85059, abs=1e-5)
    s, rev = cc.reward_with_task(D, [], a_rev, 0)
    assert rev is True and s == pytest.approx(0.60906, abs=1e-5)


def test_corrected_next_leg_from_chosen_exit_and_no_depot_term(cc):
    """[A] yoluna C, n = 1: ters seçilir (giriş (15,5, 20), 4,5 m);
    S = 0,95^9,6667 + 0,95^(9,6667 + 4,2426) = 0,60906 + 0,48995 = 1,09901 (depo terimi yok;
    paper_compat'ta 1,37155)."""
    s, rev = cc.reward_with_task(D, [A], C, 1)
    assert rev is True and s == pytest.approx(1.09901, abs=1e-5)


def test_corrected_middle_insertion_uses_chosen_exit(cc):
    """[A, B] yoluna C, n = 1 (A ile B arasına). Seçilen yönün ÇIKIŞI sonraki ayağı belirler:
        C ileri: A.çıkış (20,20) -> C.giriş (0,20) 20 m τ 9,6667;  C.çıkış (15,5, 20) -> B.giriş (20, 24,5)
                 sqrt(4,5² + 4,5²) = 6,3640 m < 9 -> τ = sqrt(4·6,3640) = 5,0454
                 τ: 9,6667 | 19,3333 | 24,3787   S = 0,60906 + 0,37096 + 0,28637 = 1,26639
        C ters:  A.çıkış -> (15,5, 20) 4,5 m τ 4,2426;  C'nin çıkışı (0,20) -> B.giriş (20, 24,5)
                 sqrt(20² + 4,5²) = 20,5 m τ 9,8333
                 τ: 9,6667 | 13,9093 | 23,7426   S = 0,60906 + 0,48995 + 0,29587 = 1,39488
        -> ters (1,39488 > 1,26639)
    """
    opts = cc.insertion_options(D, [A, B], C, 1)
    assert opts[0][0] == pytest.approx(1.26639, abs=1e-5) and opts[0][1] is False
    assert opts[1][0] == pytest.approx(1.39488, abs=1e-5) and opts[1][1] is True
    s, rev = cc.reward_with_task(D, [A, B], C, 1)
    assert rev is True and s == pytest.approx(1.39488, abs=1e-5)


def test_corrected_tie_keeps_given_direction(cc):
    # (10,0)-(0,10) şeridinin iki ucu da depoya 10 m: puanlar eşit -> verilen yön kalır
    s, rev = cc.reward_with_task(D, [], ((10.0, 0.0), (0.0, 10.0)), 0)
    assert rev is False
