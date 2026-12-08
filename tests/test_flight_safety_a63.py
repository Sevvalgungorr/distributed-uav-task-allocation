"""A6.3: engel güvenlik payı (konfigürasyon uzayı), kalkış aralığı, aşamalı mesafe kontrolü, uçuş kaydı,
iz yüksekliği, uçuş raporu.

Kalkış aralığı: A6.3'te 11 m denendi, aynı gün geri alındı (3 m, bizim seçimimiz). 11 m testleri geçmiş
kayıt olarak duruyor (A6_3_START_SPACING_M).

PX4/Gazebo gerekmez. Senaryo AC10_0000, A0.4.2'deki 8 görev (test ayarı).
"""

import asyncio
import json
import math

import numpy as np
import pytest
from shapely.geometry import LineString, Polygon

from swarm_core.dataset import load_boundary, load_obstacles
from swarm_core.environment import Environment, inflated_obstacles
from swarm_core.params import (A6_3_START_SPACING_M, OBSTACLE_INFLATE_M, SIM_START_SPACING_M, TRACK_ERROR_M,
                               UAV_RADIUS_M)
from swarm_sim import avoidance, cbba_assign, fly_multi, separation
from swarm_sim.flight_log import FlightLog, Px4Clock, orca_intervals, read_events
from swarm_sim.mission_events import build_assignment
from swarm_viz import route as rt
from swarm_viz import viz_config as cfg

SCENARIO = "scenarios/AC10_0000.json"
EIGHT = [1, 2, 3, 4, 25, 44, 43, 41]
NEW_STARTS = {1: (0.0, 0.0), 2: (0.0, A6_3_START_SPACING_M)}   # A6.3 denemesi (geri alındı)
STARTS = {1: (0.0, 0.0), 2: (0.0, 3.0)}                          # geçerli kalkış noktaları


# ---------- parametreler ----------
def test_inflation_value_is_radius_plus_tracking_error():
    """0,386 (x500 model dosyası) + 0,53 (8 Aralık ölçümü) = 0,916 -> 0,92 m."""
    assert UAV_RADIUS_M == pytest.approx(math.hypot(0.174, 0.174) + 0.2792307692307692 / 2, abs=1e-3)
    assert OBSTACLE_INFLATE_M == pytest.approx(math.ceil((UAV_RADIUS_M + TRACK_ERROR_M) * 100) / 100)


def test_start_spacing_is_3_m_and_wider_than_the_airframe():
    """Kullanıcı kararı (9 Aralık 2026): (0,0) ve (0,3). Kalkışta dikey yükselme; x500 çapı 0,77 m."""
    assert SIM_START_SPACING_M == 3.0 and fly_multi.start_points(SCENARIO, 2) == [STARTS[1], STARTS[2]]
    assert SIM_START_SPACING_M - 2 * UAV_RADIUS_M == pytest.approx(2.23, abs=0.01)


# ---------- ortam ----------
@pytest.fixture(scope="module")
def envs():
    b, o = load_boundary(SCENARIO), load_obstacles(SCENARIO)
    return Environment(b, o), Environment(b, o, obstacle_inflate_m=OBSTACLE_INFLATE_M), [Polygon(x) for x in o]


def test_default_environment_unchanged(envs):
    """paper_compat / elle: %95 küçültme (T23) aynen kalır."""
    e95, _, real = envs
    assert e95.obstacle_inflate_m is None and len(e95.obstacles) == len(real)
    # içbükey engelde küçültülmüş kenar dışarı taşabilir (environment.snap_out); alan tam 0,95² katıdır
    assert all(e95.obstacles[i].area == pytest.approx(0.95 ** 2 * real[i].area) for i in range(len(real)))


def test_inflated_obstacles_contain_real_ones_with_margin(envs):
    """Her gerçek engel, büyütülmüş bir engelin en az 0,92 m içinde; değen engeller birleşir (10 -> 8)."""
    _, eg, real = envs
    assert len(eg.obstacles) == 8
    for poly in real:
        grown = next(g for g in eg.obstacles if g.contains(poly))
        assert grown.exterior.distance(poly) >= OBSTACLE_INFLATE_M - 1e-6


def test_inflated_transits_never_enter_real_obstacles(envs):
    """Kalkıştan bütün şerit uçlarına giden yollar gerçek engelin içine girmez (kenar hariç)."""
    _, eg, real = envs
    inner = [p.buffer(-0.01) for p in real]
    from swarm_core.dataset import load_tasks
    for task in load_tasks(SCENARIO):
        for end in task.waypoints:
            path, _ = eg.shortest_path((0.0, 0.0), tuple(end))
            assert not any(LineString(path).intersects(i) for i in inner), task.task_id


def test_inflated_obstacles_stay_inside_boundary():
    b = Polygon(load_boundary(SCENARIO))
    for g in inflated_obstacles(load_obstacles(SCENARIO), 5.0, b):     # büyük payla bile sınırda kırpılır
        assert b.contains(g)


# ---------- CBBA yeni kalkış noktalarıyla ----------
@pytest.fixture(scope="module")
def alloc_new():
    return cbba_assign.plan_cbba(SCENARIO, EIGHT, [NEW_STARTS[1], NEW_STARTS[2]], "corrected")


def test_cbba_assignment_changes_with_new_starts(alloc_new):
    """A6.3 denemesi (geri alındı): (0,11)'deki İHA-2 kuzeybatı şeritlerini alıyordu, 1–4 İHA-1'e geçiyordu."""
    assert alloc_new.assignment == {1: [1, 3, 4, 2], 2: [25, 44, 43, 41]}
    assert alloc_new.reversed == {1: [True, False, False, True], 2: [False, False, False, False]}


def test_new_starts_make_the_8_task_plan_safe(alloc_new):
    rep = cbba_assign.safety_report(SCENARIO, alloc_new.assignment, NEW_STARTS, alloc_new.reversed, dz=5.0,
                                    inflate_m=OBSTACLE_INFLATE_M)
    assert rep["ok"] and not rep["crosses"]
    assert rep["min_m"] == pytest.approx(12.08, abs=0.05)


def test_inflation_lengthens_routes_a_little(alloc_new):
    rep = cbba_assign.inflation_report(SCENARIO, alloc_new.assignment, NEW_STARTS, alloc_new.reversed)
    for base, grown in rep.values():
        assert base < grown < base * 1.06                              # 9 Aralık: +%4,3 ve +%2,5
    assert rep[1][1] - rep[1][0] == pytest.approx(7.4, abs=0.1)
    assert rep[2][1] - rep[2][0] == pytest.approx(7.5, abs=0.1)


def test_flight_inflation_only_in_corrected():
    assert cbba_assign.flight_inflate_m("corrected") == OBSTACLE_INFLATE_M
    assert cbba_assign.flight_inflate_m("paper_compat") is None
    assert cbba_assign.flight_inflate_m(None) is None


# ---------- mesaj ve Gazebo çizimi ----------
def test_assignment_message_carries_inflation_and_view_uses_it(alloc_new):
    msg = build_assignment(alloc_new.assignment, "cbba", SCENARIO, alloc_new.reversed, start=NEW_STARTS,
                           obstacle_inflate_m=OBSTACLE_INFLATE_M)
    assert msg["obstacle_inflate_m"] == OBSTACLE_INFLATE_M
    assert "obstacle_inflate_m" not in build_assignment({1: [1]}, "manual", SCENARIO)
    with pytest.raises(ValueError):
        build_assignment({1: [1]}, "manual", SCENARIO, obstacle_inflate_m=-1.0)
    view = rt.MissionView()
    reqs = view.handle(msg)
    assert view.scenario.env.obstacle_inflate_m == OBSTACLE_INFLATE_M and view.warnings == []
    assert [r[:2] for r in reqs] == [("clear", None), ("route", 1), ("route", 2)]


def test_trail_and_route_drawn_at_the_same_ground_height():
    """Bakış açısı kayması olmasın: iz ve rota İHA irtifasında değil, zeminde ve aynı yükseklikte."""
    assert cfg.ROUTE_Z_M == cfg.TRAIL_Z_M < 0.5
    assert rt.MissionView().route_z == pytest.approx(cfg.TRAIL_Z_M + cfg.ROUTE_ABOVE_TRAIL_M)


# ---------- uçuş kaydı ----------
def test_px4_clock_extrapolates_and_ignores_zero():
    c = Px4Clock()
    assert c.now_s() is None
    c.update(0)
    assert c.now_s() is None
    c.update(100_000_000, mono=50.0)
    assert c.now_s(mono=50.5) == pytest.approx(100.5)


def test_flight_log_writes_csv_and_intervals(tmp_path):
    log = FlightLog(root=tmp_path, stamp="t")
    log.write_run({"a": 1})
    c = Px4Clock()
    c.update(10_000_000, mono=0.0)
    log.event(1, "armed", c, mono=0.0)
    log.event(1, "orca_start", c, (1.0, 2.0), 2.5, mono=5.0)
    log.event(1, "orca_end", c, (3.0, 4.0), 2.5, mono=7.0)
    log.event(1, "orca_start", c, mono=9.0)
    log.event(1, "mission_end", c, mono=12.0)                         # açık aralığı kapatır
    with pytest.raises(ValueError):
        log.event(1, "bilinmeyen")
    assert json.loads((tmp_path / "flight_t" / "run.json").read_text()) == {"a": 1}
    ev = read_events(log.csv_path)
    assert [e["event"] for e in ev] == ["armed", "orca_start", "orca_end", "orca_start", "mission_end"]
    assert orca_intervals(ev) == {1: [(pytest.approx(15.0), pytest.approx(17.0)),
                                      (pytest.approx(19.0), pytest.approx(22.0))]}


def test_orca_intervals_fall_back_to_arm_time(tmp_path):
    """PX4 saati okunamadıysa: ULog arm anı + (mono - armed mono)."""
    log = FlightLog(root=tmp_path, stamp="t")
    log.event(2, "armed", None, mono=100.0)
    log.event(2, "orca_start", None, mono=103.0)
    log.event(2, "orca_end", None, mono=104.5)
    ev = read_events(log.csv_path)
    assert orca_intervals(ev, {2: 475.6}) == {2: [(pytest.approx(478.6), pytest.approx(480.1))]}
    with pytest.raises(ValueError):
        orca_intervals(ev)


def test_avoiding_offboard_reports_changes():
    """ORCA başlayınca ve bitince on_change çağrılır (fly_multi bunu CSV'ye yazar)."""
    from types import SimpleNamespace as NS

    class Tel:
        def __init__(self):
            self.pv = None

        async def position_velocity_ned(self):
            return self.pv

    class Off:
        async def set_velocity_ned(self, sp):
            pass

    tel, board, seen = Tel(), avoidance.Board(), []
    frame = NS(to_dataset=lambda n, e: (e, n))
    off = avoidance.AvoidingOffboard(Off(), tel, frame, 1, board, 0.1,
                                     lambda n, e, d, y: NS(north_m_s=n, east_m_s=e, down_m_s=d, yaw_deg=y), "")
    off.on_change = lambda active, p, alt: seen.append(active)
    board.update(2, (0.0, 20.0), (0.0, -3.0), 2.5)                      # karşıdan gelen komşu
    tel.pv = NS(position=NS(north_m=0.0, east_m=0.0, down_m=-2.5), velocity=NS(north_m_s=3.0, east_m_s=0.0))
    asyncio.run(off.set_velocity_ned(NS(north_m_s=3.0, east_m_s=0.0, down_m_s=0.0, yaw_deg=0.0)))
    board.update(2, (0.0, 200.0), (0.0, 0.0), 2.5)                     # komşu uzakta
    asyncio.run(off.set_velocity_ned(NS(north_m_s=3.0, east_m_s=0.0, down_m_s=0.0, yaw_deg=0.0)))
    assert seen == [True, False] and off.activations == 1


# ---------- (0,0)/(0,3) ile CBBA ve aşamalı kontrol ----------
@pytest.fixture(scope="module")
def alloc():
    return cbba_assign.plan_cbba(SCENARIO, EIGHT, [STARTS[1], STARTS[2]], "corrected")


def test_cbba_with_3m_starts_is_the_earlier_assignment(alloc):
    assert alloc.assignment == {1: [25, 44, 43, 41], 2: [1, 2, 4, 3]}
    assert alloc.reversed == {1: [False] * 4, 2: [True, True, False, False]}


def test_phase_check_cbba_routes_cross_at_uav2_start(alloc):
    """Tek kesişme noktası İHA-2'nin kalkış noktası (0,3): İHA-2 0. s'de ayrılır, İHA-1 2,4. s'de 5 m
    altından geçer. Mesafe başlangıçtaki 5,83 m'den 5,68 m'ye iner -> görev aşamasında yakınlaşma."""
    rep = cbba_assign.phase_report(SCENARIO, alloc.assignment, STARTS, alloc.reversed, dz=5.0,
                                   inflate_m=OBSTACLE_INFLATE_M)
    assert rep["takeoff_gap_m"] == pytest.approx(3.0)
    assert rep["d0_m"] == pytest.approx(math.hypot(3.0, 5.0))
    assert [(round(x, 2), round(y, 2)) for x, y, _, _ in rep["crossings"]] == [(0.0, 3.0)]
    _, _, t1, t2 = rep["crossings"][0]
    assert t1 == pytest.approx(2.4, abs=0.1) and t2 == pytest.approx(0.0)
    assert rep["ok"] is False and rep["min_before_clear_m"] == pytest.approx(5.68, abs=0.02)
    assert rep["clear_t_s"] == pytest.approx(5.2, abs=0.2) and rep["min_after_clear_m"] >= 10.0


def test_phase_check_manual_assignment_is_safe():
    rep = cbba_assign.phase_report(SCENARIO, fly_multi.DEFAULT_ASSIGNMENT, STARTS, dz=5.0)
    assert rep["ok"] and not rep["crosses"] and rep["min_before_clear_m"] == pytest.approx(rep["d0_m"])


def test_phase_check_rules_on_toy_routes():
    """Kalkış aralığı yakınlaşma sayılmaz; 10 m'yi geçtikten sonra geri yaklaşmak sayılır."""
    apart = separation.check_phases([(0, 0), (0, -50)], [(0, 3), (0, 50)], dz=5.0)
    assert apart["ok"] and apart["d0_m"] < 10.0
    back = separation.check_phases([(0, 0), (0, -30), (0, 0)], [(0, 3), (0, 3.5)], dz=5.0)
    assert not back["ok"] and back["approach_t_s"] > back["clear_t_s"]


def test_flight_report_phase_verdict():
    from tools.flight_report import phase_verdict
    ok = phase_verdict(np.array([5.8, 5.8, 7.0, 11.0, 30.0, 12.0]), 1.0)
    assert ok["ok"] and ok["clear_t"] == 3.0 and ok["min_after"] == 11.0
    bad = phase_verdict(np.array([5.8, 5.0, 11.0]), 1.0)
    assert not bad["ok"] and bad["bad_t"] == 1.0
    late = phase_verdict(np.array([5.8, 11.0, 9.0]), 1.0)
    assert not late["ok"] and late["below_after_s"] == 1.0


def test_fly_multi_corrected_reports_inflation_and_writes_run(monkeypatch, alloc, capsys, tmp_path):
    class Reached(Exception):
        pass

    def fake_mavsdk(*a, **k):
        raise Reached

    monkeypatch.setattr(fly_multi, "Mavsdk", fake_mavsdk)
    lists = [alloc.assignment[1], alloc.assignment[2]]
    revs = [alloc.reversed[1], alloc.reversed[2]]
    with pytest.raises(Reached):
        asyncio.run(fly_multi.main(SCENARIO, lists, "cbba", revs, mode="corrected", log_root=tmp_path))
    out = capsys.readouterr().out
    assert "Engel guvenlik payi 0.92 m" in out
    assert "Kalkis asamasi (bilgi, esik uygulanmaz): yatay aralik 3.00 m" in out
    assert "Gorev asamasi: GUVENSIZ" in out and "kesisme noktasi (0.00, 3.00)" in out and "UYARI" in out
    run = json.loads(next(tmp_path.glob("flight_*/run.json")).read_text())
    assert run["obstacle_inflate_m"] == OBSTACLE_INFLATE_M and run["start"]["2"] == [0.0, 3.0]
    assert run["assignment"] == {"1": [25, 44, 43, 41], "2": [1, 2, 4, 3]}


# ---------- uçuş raporu (sentetik kayıtla) ----------
def _fake_track(route, t_arm, alt, speed=3.0, dt=0.05):
    """Planlanan rotayı sabit hızla tam izleyen sahte kayıt."""
    line = LineString(route)
    n = int(line.length / (speed * dt)) + 1
    xy = np.array([line.interpolate(min(i * speed * dt, line.length)).coords[0] for i in range(n)])
    t = t_arm + 5.0 + np.arange(n) * dt
    t = np.concatenate([[t_arm - 3.0, t_arm - 1.0, t_arm], t, [t[-1] + 2.0]])
    x = np.concatenate([[xy[0, 0]] * 3, xy[:, 0], [xy[-1, 0]]])
    y = np.concatenate([[xy[0, 1]] * 3, xy[:, 1], [xy[-1, 1]]])
    a = np.concatenate([[0.0] * 3, [alt] * n, [0.0]])
    return {"t": t, "x": x, "y": y, "alt": a, "t_arm": t_arm, "t_disarm": t[-1]}


def test_flight_report_on_synthetic_flight(alloc_new, tmp_path):
    from tools import flight_report as fr
    info = {"scenario": SCENARIO, "source": "cbba", "mode": "corrected",
            "assignment": {str(k): v for k, v in alloc_new.assignment.items()},
            "reversed": {str(k): v for k, v in alloc_new.reversed.items()},
            "start": {"1": [0.0, 0.0], "2": [0.0, 11.0]}, "obstacle_inflate_m": OBSTACLE_INFLATE_M}
    routes = cbba_assign.planned_routes(SCENARIO, alloc_new.assignment, NEW_STARTS, alloc_new.reversed,
                                        inflate_m=OBSTACLE_INFLATE_M)
    tracks = {1: _fake_track(routes[1], 100.0, 2.5), 2: _fake_track(routes[2], 100.0, 7.5)}
    log = FlightLog(root=tmp_path, stamp="s")
    c = Px4Clock()
    c.update(100_000_000, mono=0.0)
    for u in (1, 2):
        log.event(u, "mission_start", c, mono=5.0)
    log.event(1, "orca_start", c, mono=10.0)
    log.event(1, "orca_end", c, mono=12.0)
    res = fr.analyse(info, tracks, read_events(log.csv_path))
    assert res["orca"] == {1: [(pytest.approx(110.0), pytest.approx(112.0))]}
    assert res["sep"]["m0"] == pytest.approx(105.0) and res["sep"]["src"] == "mission_start olayi"
    assert res["phases"]["d0"] == pytest.approx(math.hypot(11.0, 5.0), abs=0.1)
    for u in (1, 2):
        r = res["uav"][u]
        assert r["flown"]["len_over_0.10_m"] == 0.0 and r["planned"]["len_over_0.10_m"] == 0.0
        assert r["track"]["max"] < 0.05                                  # rota birebir izlendi
        assert r["flown_len_m"] == pytest.approx(r["planned_len_m"], rel=0.02)
    text = fr.fmt_report(res, info, {1: ("a.ulg", "x"), 2: ("b.ulg", "y")})
    assert "ORCA: 1 kez, toplam 2.0 s" in text and "0.92 m disa buyutme" in text
    assert "Kalkis asamasi (bilgi, esik uygulanmaz)" in text and "Gorev asamasi:" in text
    fr.plot_top(res, tracks, tmp_path / "top.png", "deneme")
    fr.plot_distance(res, tmp_path / "dist.png", "deneme")
    assert (tmp_path / "top.png").stat().st_size > 10_000 and (tmp_path / "dist.png").stat().st_size > 10_000
