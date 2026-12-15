"""D8 şerit bölme: bölme geometrisi, tek İHA doğruluk kontrolü, orta nokta çakışması ve bekleme."""

import math

import pytest

from experiments import d7_uav_count as d7
from experiments import d8_report, d8_runner
from experiments import d8_split as d8
from swarm_sim import separation

SCEN = d7.SCENARIO


@pytest.fixture(scope="module")
def base():
    return d7.load_tasks(SCEN)


@pytest.fixture(scope="module")
def env():
    return d7.Environment(d7.load_boundary(SCEN), d7.load_obstacles(SCEN))


def test_constants_from_motion_model():
    assert d8.MIN_SPLIT_M == pytest.approx(18.0)        # 2·v²/a
    assert d8.HOLD_DIST_M == pytest.approx(14.5)        # 10 + v²/(2a)
    assert d8_report.RAMP_EXTRA_S == pytest.approx(3.0)


@pytest.mark.parametrize("th, n_split", [(math.inf, 0), (100.0, 9), (60.0, 17), (30.0, 30)])
def test_split_counts_match_plan(base, th, n_split):
    tasks, halves = d8.split_tasks(base, th)
    assert len(halves) == n_split and len(tasks) == len(base) + n_split
    assert len({t.task_id for t in tasks}) == len(tasks)                  # kimlikler tekil


def test_halves_cover_lane_exactly(base):
    tasks, halves = d8.split_tasks(base, 30.0)
    by_id = {t.task_id: t for t in tasks}
    orig = {t.task_id: t for t in base}
    for tid, (a, b, m) in halves.items():
        ta, tb, to = by_id[a], by_id[b], orig[tid]
        assert ta.waypoints[0] == to.waypoints[0] and tb.waypoints[-1] == to.waypoints[-1]
        assert ta.waypoints[-1] == tb.waypoints[0] == m                     # ortada birleşir, boşluk/örtüşme yok
        la, lb = d8.lane_length(ta), d8.lane_length(tb)
        assert la + lb == pytest.approx(d8.lane_length(to)) and min(la, lb) >= 9.0 - 1e-9
    # yarılar asıl şeridin yerinde, sırayla
    ids = [t.task_id for t in tasks]
    for tid, (a, b, _) in halves.items():
        assert ids.index(b) == ids.index(a) + 1


def test_short_lanes_never_split(base):
    tasks, halves = d8.split_tasks(base, 5.0)          # eşik alt sınırın altında: 18 m kuralı uygulanır
    assert all(d8.lane_length(t) >= 18.0 for t in base if t.task_id in halves)
    assert len(halves) == 62                           # plan: AC10'da 62 şerit 18 m'yi geçiyor


def test_single_uav_split_adds_at_most_ramp_per_lane(base, env):
    """Doğruluk testi (plan): tek İHA'da bölme makespan'ı azaltmaz; artış ≤ 3 s × bölünen (küçük alt küme)."""
    sub = base[:20]
    ref = d7.run_case(sub, env, 1, (0.0, 0.0), math.inf)["makespan_s"]
    for th in (30.0, 18.0):
        tasks, halves = d8.split_tasks(sub, th)
        r = d7.run_case(tasks, env, 1, (0.0, 0.0), math.inf)
        assert len(halves) > 0
        assert -1e-6 <= r["makespan_s"] - ref <= 3.0 * len(halves) + 1e-6


def _line(p, q, n):
    return [(p[0] + (q[0] - p[0]) * k / n, p[1] + (q[1] - p[1]) * k / n) for k in range(n + 1)]


def test_midpoint_conflict_and_wait():
    m = (50.0, 50.0)
    halves = {7: (1007, 2007, m)}
    owner = {1007: 1, 2007: 2}
    dt = 1.0
    # İHA-1 soldan, İHA-2 sağdan 1 m/s ile ortaya gelir; İHA-2 iki saniye geç
    p1 = _line((20, 50), (50, 50), 30) + [m] * 30
    p2 = [(82, 50)] * 2 + _line((82, 50), (50, 50), 32) + [m] * 26
    c, wait = d8.midpoint_conflicts({1: p1, 2: p2}, halves, owner, dt)
    assert len(c) == 1 and c[0]["late_uav"] == 2
    assert wait[2] == pytest.approx(len(p1) * dt - 25.0)        # İHA-1 ortada kaldığı için bölgeden hiç çıkmıyor
    # zamanları örtüşmüyorsa çakışma yok
    p1b = _line((20, 50), (50, 50), 30) + _line((50, 50), (50, 0), 50)
    p2b = [(82, 50)] * 60 + _line((82, 50), (50, 50), 32)
    n = max(len(p1b), len(p2b))
    p1b += [p1b[-1]] * (n - len(p1b))
    assert d8.midpoint_conflicts({1: p1b, 2: p2b}, halves, owner, dt) == ([], {})
    # iki yarı aynı İHA'da: çakışma sayılmaz
    assert d8.midpoint_conflicts({1: p1, 2: p2}, halves, {1007: 1, 2007: 1}, dt) == ([], {})


def test_analyse_on_small_two_uav_run(base, env):
    sub = base[:20]
    tasks, halves = d8.split_tasks(sub, 18.0)
    r = d7.run_case(tasks, env, 2, (0.0, 0.0), math.inf)
    a = d8.analyse(tasks, halves, r, env, separation.DT)
    assert a["n_split"] == len(halves) and a["split_unassigned"] == 0
    assert 0 <= a["split_two_uavs"] <= len(halves)
    assert a["makespan_with_wait_s"] >= r["makespan_s"] - 1e-9
    assert a["wait_total_s"] == pytest.approx(sum(c["wait_s"] for c in a["conflicts"]))


def test_runner_jobs_and_single_job(tmp_path):
    assert len(d8_runner.jobs()) == 9 and {th for _, _, th in d8_runner.jobs()} == {100.0, 60.0, 30.0}
    r = d8_runner.run_job("t", runs_dir=tmp_path, progress=tmp_path / "p.log", max_tasks=12,
                          spec=("t", 2, 18.0))
    assert (tmp_path / "t.json").exists() and r["n_tasks"] == 12 + len(r["halves"])
    assert r["conflicts"] == 0 and r["assigned"] == r["n_tasks"]


def test_single_uav_check_flags_violation():
    rows = [{"n_uav": 1, "threshold_m": 100.0, "delta_s": 27.0, "d8": {"n_split": 9}},
            {"n_uav": 1, "threshold_m": 30.0, "delta_s": 95.0, "d8": {"n_split": 30}},
            {"n_uav": 1, "threshold_m": 60.0, "delta_s": -5.0, "d8": {"n_split": 17}}]
    assert [ok for *_, ok in d8_report.single_uav_check(rows)] == [True, False, False]


@pytest.mark.parametrize("th", [100.0, 60.0, 30.0])
def test_split_itself_costs_exactly_one_ramp_per_lane(th):
    """D7'nin 1 İHA sırası, bölünmüş şeritler yarılarıyla art arda: süre = D7 + 3 s × bölünen (birebir)."""
    import json
    rows = json.loads(d8_report.D7_RESULTS.read_text())["main"]
    inf1 = next(r for r in rows if r["n_uav"] == 1)
    cost, expected, _ = d8_report.split_cost_check(inf1, th)
    assert cost == pytest.approx(expected, abs=1e-6)
