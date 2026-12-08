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
    assert a.cbba == "corrected" and a.tasks == EIGHT and a.capacity == 1200.0 and not a.no_avoid
    a = fly_multi.parse_args([SCENARIO, "--cbba", "paper_compat", "--tasks", "1", "2", "--no-avoid"])
    assert a.tasks == [1, 2] and a.no_avoid
    for bad in ([SCENARIO], [SCENARIO, "--uav1", "1"], [SCENARIO, "--cbba", "corrected", "--uav1", "1"]):
        with pytest.raises(SystemExit):
            fly_multi.parse_args(bad)


# ---------- farklı irtifa + 3B mesafe (simülasyon güvenlik ayarı, params.py) ----------
def test_sim_safety_params_are_ours():
    from swarm_core import params
    assert params.SIM_ALT_STEP_M == 5.0 and params.SIM_MIN_SEPARATION_M == 10.0
    assert separation.MIN_SEPARATION_M == params.SIM_MIN_SEPARATION_M


def test_3d_distance_adds_altitude_difference():
    """Yatay 3 m (iki başlangıç), dz = 4 m -> 3B mesafe 5 m (3-4-5 üçgeni)."""
    d = separation.separation_over_time([(0.0, 0.0)], [(0.0, 3.0)], dz=4.0)
    assert d == [pytest.approx(5.0)]


# 5. s sonrası en kısa 3B mesafe (m): corrected / paper_compat (görev sırası biraz farklı)
AFTER = {0.0: (8.11, 8.15), 5.0: (9.53, 9.56), 6.0: (10.09, 10.12)}


@pytest.mark.parametrize("dz,ok", [(0.0, False), (5.0, False), (6.0, True)])
def test_cbba_8_tasks_with_altitude_step(alloc, dz, ok):
    """corrected: 5. s sonrası en kısa YATAY mesafe 8,11 m (aynı an). 3B = sqrt(8,11² + dz²):
        dz = 5 -> sqrt(65,77 + 25) = 9,53 m < 10 -> güvensiz
        dz = 6 -> sqrt(65,77 + 36) = 10,09 m >= 10 -> güvenli (eşiğin hemen üstü)
    Eşik 10 m için gereken en küçük dz = sqrt(100 − 65,77) = 5,85 m.
    paper_compat: yatay 8,15 m -> 9,56 / 10,12 m; sonuç aynı (5 m güvensiz, 6 m güvenli).
    Yatay kesişme (İHA-2'nin kalkış noktası (0,3)) her durumda raporlanır."""
    rep = cbba_assign.safety_report(SCENARIO, alloc.assignment, STARTS, alloc.reversed, dz=dz)
    assert rep["ok"] is ok and rep["crosses"] is True
    after = AFTER[dz][0 if alloc.mode == "corrected" else 1]
    assert rep["min_after_grace_m"] == pytest.approx(after, abs=0.01)


def test_manual_default_safe_with_altitude_step():
    rep = cbba_assign.safety_report(SCENARIO, fly_multi.DEFAULT_ASSIGNMENT, STARTS, dz=5.0)
    assert rep["ok"] is True and rep["min_after_grace_m"] == pytest.approx((10.3 ** 2 + 25) ** 0.5, abs=0.1)


def test_alt_step_args_and_offsets():
    assert fly_multi.parse_args([SCENARIO, "--cbba", "corrected"]).alt_step == 5.0
    assert fly_multi.parse_args([SCENARIO, "--cbba", "corrected", "--alt-step", "6"]).alt_step == 6.0
    with pytest.raises(SystemExit):
        fly_multi.parse_args([SCENARIO, "--cbba", "corrected", "--alt-step", "-1"])
    assert fly_multi.alt_offsets(5.0) == [0.0, 5.0]


def test_climb_in_place_holds_position_and_waits_for_altitude():
    """İHA (n=1, e=2) noktasında 2,5 m'de; hedef down = −7,5 (7,5 m). Yatay konum değişmeden yükselir."""
    from types import SimpleNamespace as NS
    downs = iter([-2.5, -5.0, -7.45, -7.48])
    sent = []

    class Tel:
        async def position_velocity_ned(self):
            d = next(downs, -7.5)
            return NS(position=NS(north_m=1.0, east_m=2.0, down_m=d), velocity=NS(down_m_s=0.0 if d < -7.4 else -1.0))

    class Off:
        async def set_position_ned(self, sp):
            sent.append((sp.north_m, sp.east_m, sp.down_m))

    asyncio.run(fly_multi.climb_in_place(Tel(), Off(), -7.5, 0.0))
    assert sent and all(x == (1.0, 2.0, -7.5) for x in sent)


def test_fly_multi_warns_but_does_not_block(monkeypatch, alloc, capsys, tmp_path):
    """A6.2: güvensiz plan artık uçuşu engellemez; uyarı yazılır ve bağlantıya geçilir (ORCA açık).

    Uyarıyı eski 3 m kalkış aralığı tetikler (A6.3'ten beri varsayılan 11 m ile bu 8 görev güvenli).
    """
    monkeypatch.setattr(fly_multi, "SPAWN_SPACING_M", fly_multi.LEGACY_SPAWN_SPACING_M)
    class Reached(Exception):
        pass

    def fake_mavsdk(*a, **k):
        raise Reached

    monkeypatch.setattr(fly_multi, "Mavsdk", fake_mavsdk)
    lists = [alloc.assignment[1], alloc.assignment[2]]
    revs = [alloc.reversed[1], alloc.reversed[2]]
    with pytest.raises(Reached):                                         # bağlantı aşamasına ulaştı
        asyncio.run(fly_multi.main(SCENARIO, lists, "cbba", revs, log_root=tmp_path))
    out = capsys.readouterr().out
    assert "UYARI" in out and "ORCA carpisma onleme devrede" in out and "irtifa farki 5.0 m" in out
    assert "ucus baslatilmadi" not in out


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
