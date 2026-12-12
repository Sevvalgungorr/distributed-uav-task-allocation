"""D7 çalıştırıcısı (experiments/d7_uav_count.py) — hızlı testler.

AC10_0000'ın ilk 12 görevi (TEST AYARI: tam deney dakikalar sürer), 1 ve 2 İHA, 2 rastgele kalkış.
"""

import json
import random

import pytest
from shapely.geometry import Point, Polygon

from experiments import d7_uav_count as d7
from swarm_core.dataset import load_boundary, load_obstacles


@pytest.fixture(scope="module")
def res():
    return d7.run(counts=(1, 2), n_depots=2, max_tasks=12, paper_caps=False, log=lambda s: None)


def test_every_task_exactly_once(res):
    for r in res["main"] + res["sensitivity"]:
        assert r["assigned"] == res["n_tasks"] == 12
        assert r["unassigned"] == 0 and r["conflicts"] == 0
        ids = [t for v in r["assignment"].values() for t in v]
        assert len(ids) == len(set(ids)) == 12


def test_single_uav_takes_all_and_makespan_is_max_route(res):
    one = next(r for r in res["main"] if r["n_uav"] == 1)
    assert one["per_uav"]["1"]["tasks"] == 12
    for r in res["main"]:
        assert r["makespan_s"] == pytest.approx(max(v["cost_s"] for v in r["per_uav"].values()))
        assert r["total_s"] == pytest.approx(sum(v["cost_s"] for v in r["per_uav"].values()))
        assert r["capacity_s"] is None                      # ana koşu: sınırsız


def test_speedup_relative_to_one_uav(res):
    one, two = (next(r for r in res["main"] if r["n_uav"] == n) for n in (1, 2))
    assert one["speedup"] == pytest.approx(1.0)
    assert two["speedup"] == pytest.approx(one["makespan_s"] / two["makespan_s"])
    assert two["efficiency"] == pytest.approx(two["speedup"] / 2)


def test_random_depots_follow_k4_and_are_reproducible():
    sc = d7.SCENARIO
    b, o = load_boundary(sc), load_obstacles(sc)
    a = d7.sample_depots(b, o, random.Random(d7.SEED), 5)
    assert a == d7.sample_depots(b, o, random.Random(d7.SEED), 5)      # sabit tohum -> aynı noktalar
    poly, obst = Polygon(b), [Polygon(x) for x in o]
    for p in a:
        assert poly.contains(Point(p)) and not any(x.contains(Point(p)) for x in obst)


def test_outputs_written(res, tmp_path):
    fig = tmp_path / "fig.png"
    d7.write_outputs(res, tmp_path, fig)
    data = json.loads((tmp_path / "results.json").read_text())
    assert data["seed"] == d7.SEED and len(data["random_depots"]) == 2
    md = (tmp_path / "results.md").read_text()
    assert "sınırsız" in md and "Çakışma" in md
    assert fig.stat().st_size > 10_000


def test_paper_capacities_are_the_verified_values():
    assert d7.PAPER_CAPACITIES == {2: (1200.0, 1500.0), 4: (750.0,)}


# ---------- d7_report (ek ölçütler) ----------
from experiments import d7_report as rep  # noqa: E402


def test_message_stats_full_graph():
    assert rep.message_stats(1, 107, 1) == (0, 8 * 214 + 16, 0)
    msgs, per, total = rep.message_stats(4, 107, 10)
    assert msgs == 10 * 4 * 3 and per == 8 * 2 * 107 + 16 * 4 and total == msgs * per


def test_close_events_ignores_departure_and_counts_reentries():
    d = [0, 3, 6, 9, 12, 15, 8, 7, 12, 11, 9.9, 20]      # ilk ayrılma sayılmaz; 15->8 ve 11->9.9 sayılır
    assert rep.close_events(d) == (2, 3)
    assert rep.close_events([0, 1, 2]) == (0, 0)            # hiç 10 m'yi geçmezse olay yok
    assert rep.close_events([12, 9, 9, 12]) == (1, 2)


def test_proximity_pairs(res):
    for r in res["main"]:
        pr = rep.proximity(d7.SCENARIO, r)
        assert pr["pairs"] == r["n_uav"] * (r["n_uav"] - 1) // 2
        assert pr["events"] >= 0 and pr["below_s"] >= 0


def test_reproducibility_check():
    rows = [{"n_uav": 1, "makespan_s": 1812.64, "rounds": 1}, {"n_uav": 2, "makespan_s": 1075.5, "rounds": 64}]
    out = rep.reproducibility(rows)
    assert out[0][-1] is True and out[1][-1] is False


# ---------- d7_runner ----------
from experiments import d7_runner as runner  # noqa: E402


def test_runner_job_order_and_counts():
    ids = [j[0] for j in runner.jobs()]
    assert ids[:4] == ["ana_n4", "ana_n6", "ana_n1", "ana_n2"]            # kullanıcı sırası
    assert ids[4:7] == ["kap_n2_1200", "kap_n2_1500", "kap_n4_750"]
    sens = ids[7:]
    assert len(sens) == 15 and all(j.startswith("duy_") for j in sens)
    assert [j.split("_n")[1] for j in sens[:5]] == ["4"] * 5                 # ağır olanlar önce
    assert not any("_n8" in j for j in ids)                                  # 8 İHA çıkarıldı
    assert len(ids) == len(set(ids))


def test_runner_jobs_write_files_and_report_builds(tmp_path):
    runs, prog = tmp_path / "runs", tmp_path / "progress.log"
    for jid in ("ana_n1", "ana_n2", "duy_d1_n2", "duy_d1_n1"):
        runner.run_job(jid, runs, prog, max_tasks=12)
        assert (runs / f"{jid}.json").exists()                               # biter bitmez dosyada
    text = prog.read_text()
    assert "ana_n2: tur 1" in text and "ana_n2: BITTI" in text
    meta = tmp_path / "meta.json"
    runner.write_json_atomic(meta, {"scenario": "scenarios/AC10_0000.json", "mode": "corrected", "seed": d7.SEED,
                                    "random_depots": [list(d) for d in runner.random_depots()], "max_parallel": 12})
    out = rep.build(runs, meta, tmp_path / "ev", tmp_path / "m.png", tmp_path / "msg.png")
    assert [r["n_uav"] for r in out["main"]] == [1, 2]
    assert all("messages" in r and "proximity" in r for r in out["main"] + out["sensitivity"])
    assert "gain_s" in out["main"][1]
    md = (tmp_path / "ev" / "results.md").read_text()
    assert "Mesaj" in md and "Yakınlaşma" in md and "kazancı" in md and "Tekrarlanabilirlik" in md
    assert (tmp_path / "msg.png").stat().st_size > 10_000


def test_mem_used_pct_is_a_percentage():
    assert 0.0 <= runner.mem_used_pct() <= 100.0


def test_pending_jobs_lists_only_unfinished_runs():
    from experiments.d7_report import pending_jobs
    job_list = [("ana_n4", 4, "main", None, "main"), ("ana_n6", 6, "main", None, "main"),
                ("kap_n4_750", 4, "main", 750, "paper_capacity")]
    runs = [{"job": "ana_n4"}, {"job": "kap_n4_750"}]
    assert pending_jobs(runs, job_list) == [("ana_n6", 6, "main")]
    assert pending_jobs(runs + [{"job": "ana_n6"}], job_list) == []
