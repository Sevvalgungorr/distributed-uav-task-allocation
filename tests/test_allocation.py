"""CBBA ağ turları ve atama testleri (swarm_core/network.py, allocation.py; A1.5).

Küçük ağ testleri test_cbba.py'deki elle hesaplanmış alanı (A, C şeritleri, depo (0,0)) kullanır.
"""

import os

import pytest

from swarm_core import network
from swarm_core.allocation import SOURCE, run_cbba
from swarm_core.cbba import CbbaAgent
from swarm_core.dataset import load_boundary, load_obstacles, load_tasks
from swarm_core.environment import Environment
from swarm_core.params import CAPACITY_D1_S
from swarm_core.scoring import Scorer
from swarm_sim.mission_events import build_assignment

D = (0.0, 0.0)
A = ((20.0, 0.0), (20.0, 20.0))
C = ((0.0, 20.0), (15.5, 20.0))
SQUARE = [(-10.0, -10.0), (40.0, -10.0), (40.0, 40.0), (-10.0, 40.0)]
MODES = ("paper_compat", "corrected")


def agents(mode, n, lanes=(A, C), capacity=1e9):
    sc = Scorer(Environment(SQUARE, []), mode)
    return [CbbaAgent(i, D, list(lanes), capacity, sc, n, mode=mode) for i in range(n)]


def h1(mode, n_uav=2, capacity=1e9):
    s = "scenarios/h1.json"
    env = Environment(load_boundary(s), load_obstacles(s))
    tasks = load_tasks(s)
    start = tuple(tasks[0].waypoints[0])          # TEST AYARI: h1 alanında kesin içeride olan ortak nokta
    return tasks, run_cbba(tasks, [start] * n_uav, capacity, env, mode)


# ---------- network ----------
@pytest.mark.parametrize("mode", MODES)
def test_two_agent_example_takes_three_rounds(mode):
    """test_cbba.py::test_two_agents_resolve_conflict ile aynı örnek: 3. turda ikisi de yakınsar."""
    ag = agents(mode, 2)
    assert network.run(ag) == 3
    assert sorted(ag[0].path + ag[1].path) == [0, 1]


def test_neighbours_ascending_without_self():
    g = [[1, 1, 0], [1, 1, 1], [0, 1, 1]]
    assert network.neighbours(g, 1) == [0, 2]
    assert network.neighbours(network.full_graph(3), 2) == [0, 1]


def test_max_rounds_raises():
    with pytest.raises(RuntimeError):
        network.run(agents("paper_compat", 2), max_rounds=1)


def test_agent_ids_must_be_ordered():
    ag = agents("paper_compat", 2)
    with pytest.raises(ValueError):
        network.run(list(reversed(ag)))


@pytest.mark.parametrize("mode,expected", [("paper_compat", 1), ("corrected", 0)])
def test_k19_1_timestamp_aliasing_line_graph(mode, expected):
    """K19-1, hat grafı 0 – 1 – 2 (2, 0'ı yalnızca 1 üzerinden duyar).

    Tur 1 (saat 0): herkes 0 olur.  Tur 2 (saat 1): İHA-1 uzlaşırken s_1[0] = 1 yapar.
      paper_compat: İHA-2'nin elindeki s_1, İHA-1'in sözlüğünün KENDİSİ -> güncellenmiş 1'i görür.
      corrected:    İHA-2, mesaj gönderildiği andaki s_1[0] = 0'ı görür [Choi Eq. 5].
    """
    ag = agents(mode, 3)
    g = [[1, 1, 0], [1, 1, 1], [0, 1, 1]]
    network.run_round(ag, g)
    network.run_round(ag, g)
    assert ag[2].timestamps[0] == expected


def test_k19_2_paper_uses_last_agents_inbox():
    """K19-2: son İHA (2) komşusuz -> paper_compat'ta KİMSE uzlaşmaz (T23 Experiment.py:135)."""
    g = [[1, 1, 0], [1, 1, 0], [0, 0, 1]]
    ag = agents("paper_compat", 3)
    assert network.run_round(ag, g) == []
    assert [a.time_step for a in ag] == [0, 0, 0]
    co = agents("corrected", 3)
    assert len(network.run_round(co, g)) == 3
    assert [a.time_step for a in co] == [1, 1, 1]


def test_k19_2_paper_crashes_like_t23_when_other_agent_isolated():
    """Son İHA'nın komşusu var, İHA-0'ın yok: T23'te self.Y = None ile çöküyor -> açık hata."""
    g = [[1, 0, 0], [0, 1, 1], [0, 1, 1]]
    with pytest.raises(RuntimeError):
        network.run_round(agents("paper_compat", 3), g)
    assert len(network.run_round(agents("corrected", 3), g)) == 3


# ---------- allocation (h1) ----------
@pytest.mark.parametrize("mode", MODES)
def test_h1_conflict_free_and_complete(mode):
    tasks, al = h1(mode)
    flat = [t for ts in al.assignment.values() for t in ts]
    assert len(flat) == len(set(flat))                         # çakışmasız
    assert sorted(flat) == sorted(t.task_id for t in tasks)    # kapasite büyük: hepsi atanmış
    assert al.mode == mode and al.source == SOURCE
    for uav, ts in al.assignment.items():
        assert len(al.reversed[uav]) == len(ts)


@pytest.mark.parametrize("mode", MODES)
def test_h1_deterministic(mode):
    assert h1(mode)[1] == h1(mode)[1]


@pytest.mark.parametrize("mode", MODES)
def test_h1_round_bound(mode):
    """G §III / Choi: yakınsama sınırı max{N_t, L_t·N_u}·D. Tam bağlı ağda D = 1. Kapasite saniye
    olduğu için L_t (İHA başına azami görev) en fazla N_t alınır -> sınır N_t·N_u = 13·2 = 26.
    (Sınır DMG puan için kanıtlı; paper_compat'ın puanı için kanıt yok, burada yalnızca gözlem.)"""
    tasks, al = h1(mode)
    assert al.iterations <= len(tasks) * 2


def test_h1_corrected_capacity_never_exceeded():
    """corrected (b): her rota kapasite içinde. Kapasite 25 s TEST AYARI (h1 birimsiz, K11)."""
    _, al = h1("corrected", capacity=25.0)
    assert all(c <= 25.0 for c in al.route_costs.values())
    _, pc = h1("paper_compat", capacity=25.0)
    assert max(pc.route_costs.values()) > 25.0                 # T23 davranışı: aşılabiliyor


def test_allocation_builds_cbba_assignment_message():
    _, al = h1("paper_compat")
    msg = build_assignment(scenario="scenarios/h1.json", now=0.0, **al.message_kwargs())
    assert msg["source"] == "cbba"
    assert msg["assignment"] == {str(k): v for k, v in al.assignment.items()}
    assert set(msg["reversed"]) == set(msg["start"]) == {"1", "2"}


# ---------- AC10_0000, 2 İHA × 1200 s [G §V-A, s. 6] — YAVAŞ, yalnızca RUN_SLOW=1 ile ----------
@pytest.mark.skipif(os.environ.get("RUN_SLOW") != "1", reason="yavas (paper ~3 dk, corrected ~8 dk); RUN_SLOW=1")
@pytest.mark.parametrize("mode", MODES)
def test_ac10_two_uavs_1200s(mode):
    """8 Aralık 2026 ölçümü: paper_compat 46 tur, 192 s, rotalar 955,7 / 968,0 s;
    corrected 44 tur, ~8 dk, rotalar 788,8 / 1068,6 s; ikisinde de 107 görev, çakışma yok.
    Başlangıç (0,0) ve (0,3): fly_multi ile aynı TEST AYARI (makalede ortak rastgele nokta)."""
    s = "scenarios/AC10_0000.json"
    env = Environment(load_boundary(s), load_obstacles(s))
    tasks = load_tasks(s)
    al = run_cbba(tasks, [(0.0, 0.0), (0.0, 3.0)], CAPACITY_D1_S, env, mode)
    flat = [t for ts in al.assignment.values() for t in ts]
    assert len(flat) == len(set(flat))
    if mode == "corrected":
        assert all(c <= CAPACITY_D1_S for c in al.route_costs.values())
