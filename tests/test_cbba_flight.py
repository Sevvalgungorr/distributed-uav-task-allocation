"""CBBA atamasını uçuşa bağlama (A6.1): fly_multi --cbba, fake_mission --two --cbba, mesafe kontrolü.

PX4/Gazebo gerekmez: uçuştan önceki adımlar (atama, yön, mesafe kontrolü, mesaj) test edilir.
Senaryo AC10_0000, görevler A0.4.2'deki 8 görev (test ayarı), başlangıçlar (0,0) ve (0,3).
"""

import asyncio

import pytest

from swarm_core.dataset import load_tasks
from swarm_sim import cbba_assign, fly_multi, separation
from swarm_sim.mission_events import build_assignment
from swarm_viz import fake_mission
from swarm_viz import route as rt

SCENARIO = "scenarios/AC10_0000.json"
EIGHT = [1, 2, 3, 4, 25, 44, 43, 41]
STARTS = {1: (0.0, 0.0), 2: (0.0, 3.0)}


@pytest.fixture(scope="module", params=cbba_assign.MODES)
def alloc(request):
    return cbba_assign.plan_cbba(SCENARIO, EIGHT, [STARTS[1], STARTS[2]], request.param)


def test_cbba_splits_exactly_the_given_tasks(alloc):
    flat = alloc.assignment[1] + alloc.assignment[2]
    assert sorted(flat) == sorted(EIGHT) and len(set(flat)) == 8
    assert alloc.source == "cbba"
    assert all(c <= 1200.0 for c in alloc.route_costs.values())


def test_cbba_result_8_tasks_observed(alloc):
    """8 Aralık 2026 gözlemi: CBBA, kuzeybatı görevlerini (0,0)'daki İHA-1'e, 1–4'ü (0,3)'teki
    İHA-2'ye veriyor (elle atamanın tersi). Puan, İHA'ların birbirine göre konumunu bilmez."""
    assert sorted(alloc.assignment[1]) == [25, 41, 43, 44]
    assert sorted(alloc.assignment[2]) == [1, 2, 3, 4]


def test_cbba_8_tasks_fail_separation_check(alloc):
    """Bu atamada İHA-1 (0,0)'dan kuzeye uçarken İHA-2'nin kalkış noktası (0,3) üzerinden geçiyor:
    rotalar kesişiyor, en kısa mesafe ~2,7 m (1,7. s), 5. s'den sonra ~8,1 m < 10 m -> güvensiz."""
    rep = cbba_assign.safety_report(SCENARIO, alloc.assignment, STARTS, alloc.reversed)
    assert rep["ok"] is False and rep["crosses"] is True
    assert rep["min_m"] == pytest.approx(2.72, abs=0.05)
    assert rep["min_after_grace_m"] < separation.MIN_SEPARATION_M


def test_manual_default_passes_separation_check():
    rep = cbba_assign.safety_report(SCENARIO, fly_multi.DEFAULT_ASSIGNMENT, STARTS)
    assert rep["ok"] is True and rep["crosses"] is False
    assert rep["min_after_grace_m"] == pytest.approx(10.3, abs=0.1)     # test_fly_multi ile aynı hesap


def test_oriented_swaps_waypoints():
    t = {x.task_id: x for x in load_tasks(SCENARIO)}[1]
    r = cbba_assign.oriented(t, True)
    assert r.waypoints == [t.waypoints[1], t.waypoints[0]] and r.task_id == 1
    assert cbba_assign.oriented(t, False) is t
    assert t.waypoints != r.waypoints                                   # asıl görev değişmedi


def test_unknown_task_rejected():
    with pytest.raises(ValueError):
        cbba_assign.plan_cbba(SCENARIO, [1, 999], [STARTS[1], STARTS[2]], "corrected")


# ---------- fly_multi ----------
def test_fly_multi_args():
    a = fly_multi.parse_args([SCENARIO, "--cbba", "corrected"])
    assert a.cbba == "corrected" and a.tasks == EIGHT and a.capacity == 1200.0 and not a.allow_close
    a = fly_multi.parse_args([SCENARIO, "--cbba", "paper_compat", "--tasks", "1", "2", "--allow-close"])
    assert a.tasks == [1, 2] and a.allow_close
    for bad in ([SCENARIO], [SCENARIO, "--uav1", "1"], [SCENARIO, "--cbba", "corrected", "--uav1", "1"]):
        with pytest.raises(SystemExit):
            fly_multi.parse_args(bad)


def test_fly_multi_refuses_unsafe_before_connecting(monkeypatch, alloc, capsys):
    """Güvensiz atamada main, MAVSDK'ya hiç dokunmadan döner."""
    def boom(*a, **k):
        raise AssertionError("baglanti denenmemeliydi")

    monkeypatch.setattr(fly_multi, "Mavsdk", boom)
    lists = [alloc.assignment[1], alloc.assignment[2]]
    revs = [alloc.reversed[1], alloc.reversed[2]]
    asyncio.run(fly_multi.main(SCENARIO, lists, "cbba", revs))
    assert "ucus baslatilmadi" in capsys.readouterr().out


# ---------- fake_mission / görselleştirme ----------
def test_fake_two_cbba_sends_source_and_reversed(alloc):
    log = []

    class Rec:
        def send_assignment(self, a, src, scen, reversed_flags=None, start=None):
            log.append(build_assignment(a, src, scen, reversed_flags, now=0.0, start=start))

        def send_event(self, uav, ev, task=None):
            pass

    fake_mission.run_two(SCENARIO, alloc.assignment, STARTS, sender=Rec(), sleep=lambda s: None,
                         source="cbba", reversed_flags=alloc.reversed)
    msg = log[0]
    assert msg["source"] == "cbba"
    assert msg["reversed"] == {str(u): f for u, f in alloc.reversed.items()}
    reqs = rt.MissionView().handle(msg)
    assert [r[:2] for r in reqs] == [("clear", None), ("route", 1), ("route", 2)]
