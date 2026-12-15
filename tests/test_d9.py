"""D9 deney kurulumu: harita seçimi, yazarların kalkış dizisinin yeniden oynatılması, ortak değerlendirme."""

import json
from pathlib import Path

import pytest

from experiments import d9_benchmark as b
from experiments import d9_runner

COV = Path.home() / "makaleler" / "CoverageTasks_1208372" / "AC300"


def test_selection_is_seeded_and_recorded():
    m = json.loads(b.MAPS_JSON.read_text())
    names = [f"AC{i}_{k:04d}.json" for i in range(16) for k in range(20)]
    assert b.select_maps(names) == b.select_maps(list(reversed(names)))     # sıradan bağımsız, tohumla belirli
    assert m["select_seed"] == b.SELECT_SEED and len(m["maps"]) == b.N_MAPS == 30
    assert m["coverage_tasks_commit"].startswith("1208372")
    assert all((b.MAPS_DIR / x).exists() for x in m["maps"])
    if COV.exists():
        assert m["maps"] == b.select_maps([p.name for p in COV.glob("*.json")])


@pytest.mark.skipif(not (COV.exists() and b.AUTHORS_DIR.exists()), reason="CoverageTasks / yazar dosyaları yok")
def test_depot_replay_reproduces_recorded_depots():
    m = json.loads(b.MAPS_JSON.read_text())
    d = b.replay_depots(b.AUTHORS_DIR / b.AUTHOR_FILES[2], COV, 2)
    for x in m["maps"]:
        assert list(d[x]) == m["depots"]["2"][x]


@pytest.mark.skipif(not b.AUTHORS_DIR.exists(), reason="yazar dosyaları yok")
def test_paper_compat_matches_authors_on_a_small_map():
    """Kalkış dizisi doğru yeniden oynatıldıysa paper_compat yazarların değerini birebir verir (AC1_0017)."""
    m = json.loads(b.MAPS_JSON.read_text())
    x = "AC1_0017.json"
    r = b.run_cbba_job(x, 2, "paper_compat", m["depots"]["2"][x])
    a = m["authors"]["2"][x]
    assert max(r["own_route_costs"].values()) == pytest.approx(a["maxRouteCost"], abs=1e-6)
    assert r["rounds"] == a["iterations"]


def test_jobs_and_small_ga_job(tmp_path):
    js = d9_runner.jobs()
    assert sum(j[3].startswith("ga_s") for j in js) == 30 * 2 * 10
    assert sum(j[3].startswith("gasw_") for j in js) == len(b.SWEEP) * b.N_SWEEP_MAPS * 2 * 10
    assert all(j[4].endswith("cbba_corrected") for j in js if j[3].startswith("gasw_"))
    assert all(j[4].endswith("cbba_corrected") for j in js if j[3].startswith("ga_s"))
    m = json.loads(b.MAPS_JSON.read_text())
    x = "AC1_0017.json"
    r = b.run_ga_job(x, 2, 1, m["depots"]["2"][x], 0.05, max_iterations=40)
    assert set(r["budgets"]) == {"1", "5"} and r["budgets"]["1"]["conflicts"] == 0
    assert r["budgets"]["1"]["reward"] == pytest.approx(r["budgets"]["1"]["ga_fitness"], rel=1e-12)


def test_sweep_variant_changes_only_its_parameter():
    m = json.loads(b.MAPS_JSON.read_text())
    x = "AC1_0017.json"
    r = b.run_ga_job(x, 2, 1, m["depots"]["2"][x], 0.05, max_iterations=20, variant="pm0.2")
    assert r["params"] == dict(b.GA_BASE, p_mut=0.2) and r["method"] == "ga_pm0.2"
    for v, ch in b.SWEEP.items():
        base = {k: b.GA_BASE[k] for k in ch}
        assert ch != base                                      # her varyant kaynaktaki değerden farklı
