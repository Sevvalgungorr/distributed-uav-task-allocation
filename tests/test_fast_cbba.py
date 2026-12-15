"""D9 karar 1: hızlı CBBA puanlayıcısı eski run_cbba ile BİT BİT aynı sonuç vermeli (iki mod).

Hızlı testler AC10_0000 alt kümelerinde. Tam boy doğrulama (D7 bilinen sonuçları ve D9 haritaları) koşu
yöneticisinde (experiments/d9_runner: verify_* ve ref_* koşuları) yapılır ve raporda yazılır.
"""

import math
import random

import pytest

from baselines.fast_cbba import FastCbbaAgent, run_cbba_fast
from experiments import d7_uav_count as d7
from swarm_core.allocation import run_cbba
from swarm_core.scoring import Scorer


@pytest.fixture(scope="module")
def env():
    return d7.Environment(d7.load_boundary(d7.SCENARIO), d7.load_obstacles(d7.SCENARIO))


@pytest.fixture(scope="module")
def tasks():
    return d7.load_tasks(d7.SCENARIO)


def _same(a, b):
    return (a.assignment, a.reversed, a.iterations, a.route_costs) == (b.assignment, b.reversed, b.iterations, b.route_costs)


@pytest.mark.parametrize("mode", ["corrected", "paper_compat"])
@pytest.mark.parametrize("n, cap, k, start", [(1, math.inf, 25, (0.0, 0.0)), (2, math.inf, 30, (0.0, 0.0)),
                                              (3, 300.0, 35, (50.0, 50.0)), (2, 400.0, 40, (80.0, 20.0))])
def test_fast_cbba_bit_identical(env, tasks, mode, n, cap, k, start):
    sub = tasks[:k]
    if n == 1 and mode == "paper_compat":
        # Bilinen (önceden var olan) davranış: eski run_cbba da 1 İHA'lı paper_compat'ta yakınsamıyor
        # (15 Aralık 2026'da görüldü; D9'da 1 İHA yok). İki sürüm de aynı şekilde hata vermeli.
        for fn in (run_cbba, run_cbba_fast):
            with pytest.raises(RuntimeError):
                fn(sub, [start] * n, cap, env, mode, max_rounds=30)
        return
    a = run_cbba(sub, [start] * n, cap, env, mode)
    b = run_cbba_fast(sub, [start] * n, cap, env, mode)
    assert _same(a, b)


@pytest.mark.parametrize("mode", ["corrected", "paper_compat"])
def test_incremental_values_match_exact(env, tasks, mode):
    """Rastgele yollar ve eklemelerde artımlı (yaklaşık) değer kesin değere 1e-9 içinde."""
    rng = random.Random(7)
    lanes = [(tuple(map(float, t.waypoints[0])), tuple(map(float, t.waypoints[-1]))) for t in tasks]
    sc = Scorer(env, mode)
    ag = FastCbbaAgent(0, (10.0, 5.0), lanes, 1e9, sc, 1, mode=mode)
    for _ in range(40):
        ag.path = rng.sample(range(len(lanes)), rng.randint(0, 12))
        pl = ag.path_lanes()
        pf = ag._prefix(pl)
        assert pf[4] == pytest.approx(sc.path_cost(ag.start, pl), abs=1e-9)
        j = rng.choice([x for x in range(len(lanes)) if x not in ag.path])
        for n in range(len(pl) + 1):
            if mode == "paper_compat":
                exact = sc.reward_with_task(ag.start, pl, ag.lane(j), n)[0]
                assert ag._approx_paper(pl, pf, ag.lane(j), n) == pytest.approx(exact, abs=1e-9)
                continue
            opts = sc.insertion_options(ag.start, pl, ag.lane(j), n)
            for (S, rev, cst), (S2, rev2) in zip(ag._approx_corrected(pl, pf, ag.lane(j), n), opts):
                a, b = ag.lane(j)
                temp = list(pl)
                temp.insert(n, (b, a) if rev else (a, b))
                assert rev == rev2 and S == pytest.approx(S2, abs=1e-9)
                assert cst == pytest.approx(sc.path_cost(ag.start, temp), abs=1e-9)


def test_fast_is_faster(env, tasks):
    import time
    sub = tasks[:45]
    t = time.process_time(); run_cbba(sub, [(0.0, 0.0)] * 2, 1500.0, env, "corrected"); slow = time.process_time() - t
    t = time.process_time(); run_cbba_fast(sub, [(0.0, 0.0)] * 2, 1500.0, env, "corrected"); fast = time.process_time() - t
    assert fast < slow / 3
