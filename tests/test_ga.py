"""D9 GA (baselines/ga.py): kodlama, işleçler, çözme ve bütçe kontrol anları."""

import math
import random

import pytest

from baselines import ga
from experiments import d7_uav_count as d7
from experiments.d9_benchmark import evaluate
from swarm_core.scoring import Scorer


@pytest.fixture(scope="module")
def problem():
    env = d7.Environment(d7.load_boundary(d7.SCENARIO), d7.load_obstacles(d7.SCENARIO))
    tasks = d7.load_tasks(d7.SCENARIO)[:30]
    lanes = [(tuple(t.waypoints[0]), tuple(t.waypoints[-1])) for t in tasks]
    return ga.Problem(lanes, (0.0, 0.0), 3, 400.0, Scorer(env, "corrected"))


def test_operators_keep_permutation_and_counts():
    rng = random.Random(1)
    for _ in range(200):
        n, m = rng.randint(2, 40), rng.randint(1, 5)
        p1, p2 = rng.sample(range(n), n), rng.sample(range(n), n)
        c1, c2 = ga.random_counts(rng, n, m), ga.random_counts(rng, n, m)
        assert sum(c1) == n and len(c1) == m and min(c1) >= 0
        child = ga.order_crossover(rng, p1, p2)
        assert sorted(child) == list(range(n))
        cc = ga.counts_crossover(rng, c1, c2, n)
        assert sum(cc) == n and min(cc) >= 0
        pm, cm = ga.mutate(rng, child, cc)
        assert sorted(pm) == list(range(n)) and sum(cm) == n and min(cm) >= 0


def test_decode_respects_capacity_and_matches_common_evaluator(problem):
    rng = random.Random(3)
    for _ in range(30):
        perm = rng.sample(range(problem.n), problem.n)
        sol = problem.decode(perm, ga.random_counts(rng, problem.n, problem.n_uav))
        ev = evaluate(problem.scorer, problem.start, problem.lanes, sol.paths)
        assert sol.fitness == pytest.approx(ev["reward"], rel=1e-12)
        assert all(c <= problem.capacity + 1e-9 for c in ev["costs"])
        assert [c == pytest.approx(e) for c, e in zip(sol.costs, ev["costs"])]
        seen = [j for p in sol.paths for j, _ in p]
        assert len(seen) == len(set(seen)) and len(seen) + sol.unassigned == problem.n   # çakışma yok


def test_entry_rule_is_nearest_end(problem):
    sol = problem.decode(list(range(problem.n)), [problem.n, 0, 0])
    T, here = problem.scorer._travel, problem.start
    for j, rev in sol.paths[0]:
        a, b = problem.lanes[j]
        assert rev == (T(here, a) > T(here, b))
        here = a if rev else b


def test_checkpoints_monotone_and_deterministic(problem):
    """Yineleme sınırıyla (süreden bağımsız) aynı tohum aynı sonucu verir; sonraki kontrol anı daha kötü değildir."""
    def clock_factory():
        tick = iter(range(10 ** 9))
        return lambda: next(tick) * 1e-3                                # sahte, deterministik saat
    r1 = ga.run_ga(problem, 5, [1e8, 2e8], clock=clock_factory(), max_iterations=300)
    r2 = ga.run_ga(problem, 5, [1e8, 2e8], clock=clock_factory(), max_iterations=300)
    assert r1[1e8]["best"].fitness == r2[1e8]["best"].fitness
    r = ga.run_ga(problem, 5, [0.5, 3.0], clock=clock_factory())
    assert r[3.0]["best"].fitness >= r[0.5]["best"].fitness
    assert r[3.0]["evaluations"] >= r[0.5]["evaluations"] and not math.isnan(r[3.0]["best"].fitness)


def test_mu_lambda_survivor_selection(problem):
    """[MK23] Algoritma 1: nüfus µ+λ'ya ulaşınca en iyi µ kalır; her yinelemede 1 çocuk."""
    def clock():
        return 0.0
    r = ga.run_ga(problem, 3, [1e9], mu=4, lam=6, clock=clock, max_iterations=60)[1e9]
    assert r["evaluations"] == 4 + 60 and r["generations"] == 10           # 60 çocuk / λ = 6 -> 10 ayıklama


def test_parameters_from_source():
    assert (ga.MU, ga.LAMBDA, ga.TOURNAMENT_K, ga.P_CROSS, ga.P_MUT) == (10, 20, 2, 1.0, 0.1)   # [MK23] s. 9, 14, 18


def test_legacy_generational_still_runs(problem):
    tick = iter(range(10 ** 9))
    r = ga.run_ga(problem, 1, [1e8], scheme="generational", pop_size=10, clock=lambda: next(tick) * 1e-3,
                  max_generations=3)
    assert r[1e8]["generations"] == 3
