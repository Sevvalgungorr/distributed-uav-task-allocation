"""İki İHA'lı elle atama (A0.4.2): görev seçiminin güvenlik gerekçesi, start alanı, ortak görev döngüsü.

Görev seçiminin gerekçesi (docs/cbba_plan.md A0.4.2):
Çarpışmadan kaçınma yoktur; iki İHA aynı irtifada uçar. Güvenlik yalnızca görev seçimine dayanır.
Bu yüzden seçilen atamada (1) rotalar kesişmemeli, (2) başlangıç dışında rotalar birbirinden uzak
olmalı, (3) iki İHA aynı anda yola çıkınca aralarındaki mesafe küçülmemeli. (3) için makaledeki
hız rampası modeli kullanılır: v_max = 3 m/s, a_max = 1 m/s² (Grøntved vd. 2023, CLAUDE.md §13),
her köşede tam duruş. Eşik değerleri (10 m, 25 m, 5 s) TEST AYARIDIR, deney parametresi değildir.
"""

import asyncio
import math

import pytest
from shapely.geometry import LineString

from swarm_core.dataset import load_tasks
from swarm_sim import fly_task
from swarm_sim.fly_multi import DEFAULT_ASSIGNMENT, start_points
from swarm_sim.fly_task import A_MAX, V_MAX, LocalFrame, fly_mission, transit_waypoints
from swarm_sim.mission_events import build_assignment
from swarm_viz import fake_mission
from swarm_viz import route as rt

SCENARIO = "scenarios/AC10_0000.json"
SOUTH = [83, 82, 81, 80]          # reddedilen seçenek (güney şeritleri)
DT = 0.1


def ramp_positions(points, v=V_MAX, a=A_MAX, dt=DT):
    """Her köşede durarak, hız rampasıyla çoklu çizgi boyunca konumlar (dt aralıklı)."""
    out = []
    for p, q in zip(points, points[1:]):
        d = math.dist(p, q)
        if d < 1e-9:
            continue
        ta = v / a
        if a * ta * ta > d:                          # tam hıza çıkamadan yavaşlamaya başlar
            ta, vpk, tt = math.sqrt(d / a), math.sqrt(d * a), 2 * math.sqrt(d / a)
        else:
            vpk, tt = v, 2 * ta + (d - a * ta * ta) / v
        for k in range(int(tt / dt) + 1):
            s = k * dt
            if s < ta:
                x = 0.5 * a * s * s
            elif s > tt - ta:
                x = d - 0.5 * a * (tt - s) ** 2
            else:
                x = 0.5 * a * ta * ta + vpk * (s - ta)
            out.append((p[0] + (q[0] - p[0]) * x / d, p[1] + (q[1] - p[1]) * x / d))
    return out


def separation_over_time(r1, r2):
    p1, p2 = ramp_positions(r1), ramp_positions(r2)
    n = max(len(p1), len(p2))
    p1 += [p1[-1]] * (n - len(p1))
    p2 += [p2[-1]] * (n - len(p2))
    return [math.dist(a, b) for a, b in zip(p1, p2)]


@pytest.fixture(scope="module")
def scen():
    return rt.Scenario(rt.resolve_scenario(SCENARIO))


def _route(scen, start, ids):
    lanes = [(t, *scen.lanes[t]) for t in ids]
    return rt.route_polyline(start, rt.planned_legs(scen.env, start, lanes))


@pytest.fixture(scope="module")
def routes(scen):
    s1, s2 = start_points(SCENARIO, 2)
    return _route(scen, s1, DEFAULT_ASSIGNMENT[1]), _route(scen, s2, DEFAULT_ASSIGNMENT[2]), s2


# ---------- görev seçimi ----------
def test_start_points_match_spawn():
    assert start_points(SCENARIO, 2) == [(0.0, 0.0), (0.0, 3.0)]


def test_default_assignment_is_disjoint_and_valid():
    ids = {t.task_id for t in load_tasks(SCENARIO)}
    a, b = DEFAULT_ASSIGNMENT[1], DEFAULT_ASSIGNMENT[2]
    assert set(a) <= ids and set(b) <= ids and not set(a) & set(b)


def test_chosen_routes_do_not_cross_and_stay_apart(routes):
    r1, r2, _ = routes
    assert not LineString(r1).intersects(LineString(r2))
    far = LineString(r1[1:]).distance(LineString(r2[1:]))        # başlangıç noktaları hariç
    assert far >= 25.0                                            # hesap: 29,7 m
    assert far == pytest.approx(29.7, abs=0.1)


def test_chosen_routes_separation_over_time(routes):
    r1, r2, _ = routes
    d = separation_over_time(r1, r2)
    assert min(d) == pytest.approx(3.0, abs=1e-6)                 # yerdeki başlangıç aralığı
    assert min(d[int(5 / DT):]) >= 10.0                           # hesap: 10,3 m


def test_south_option_is_rejected_for_a_reason(scen, routes):
    """Güney seçeneği İHA-1'in çaprazını kesiyor ve mesafe ~1 m'ye iniyor (seçilmeme nedeni)."""
    r1, _, s2 = routes
    south = _route(scen, s2, SOUTH)
    assert LineString(r1).intersects(LineString(south))
    assert min(separation_over_time(r1, south)) < 2.0             # hesap: 1,04 m (2,8. saniye)


# ---------- start alanı ----------
def test_build_assignment_start_field():
    msg = build_assignment({1: [1], 2: [25]}, "manual", SCENARIO, start={1: (0, 0), 2: (0, 3)})
    assert msg["start"] == {"1": [0.0, 0.0], "2": [0.0, 3.0]}
    assert "start" not in build_assignment({1: [1]}, "manual", SCENARIO)
    with pytest.raises(ValueError):
        build_assignment({1: [1]}, "manual", SCENARIO, start={1: (0, 0, 0)})


def test_view_uses_start_and_draws_two_routes(scen, routes):
    _, r2, s2 = routes
    view = rt.MissionView()
    reqs = view.handle(build_assignment(DEFAULT_ASSIGNMENT, "manual", SCENARIO,
                                        start=dict(zip(DEFAULT_ASSIGNMENT, start_points(SCENARIO, 2)))))
    assert [r[:2] for r in reqs] == [("clear", None), ("route", 1), ("route", 2)]
    verts2 = reqs[2][2]
    first = min(verts2, key=lambda v: math.dist(v[:2], s2))
    assert math.dist(first[:2], s2) <= 0.2                        # İHA-2 rotası (0, 3)'ten başlıyor
    assert view.warnings == []


def test_two_routes_get_two_colours():
    lm = pytest.importorskip("swarm_viz.live_markers")
    view, drawn = rt.MissionView(), set()
    ms = lm.mission_markers(view.handle(build_assignment(DEFAULT_ASSIGNMENT, "manual", SCENARIO)), drawn)
    assert {m.id for m in ms} == {lm.marker_ids(1)["route"], lm.marker_ids(2)["route"]}
    c = [(m.material.diffuse.r, m.material.diffuse.g, m.material.diffuse.b) for m in ms]
    assert c[0] != c[1]


# ---------- ortak görev döngüsü (fly_task davranışı değişmedi) ----------
def test_fly_mission_targets_and_events(monkeypatch, scen):
    flown, sent = [], []

    async def fake_fly_to(offboard, telemetry, frame, target_ne, down_m, yaw_deg, tag=""):
        flown.append(frame.to_dataset(*target_ne))

    class Events:
        def send_event(self, uav, event, task=None):
            sent.append((uav, event, task))

    monkeypatch.setattr(fly_task, "fly_to", fake_fly_to)
    tasks = {t.task_id: t for t in load_tasks(SCENARIO)}
    selected = [tasks[t] for t in (1, 2)]
    frame = LocalFrame(0.0, 0.0, 0.0, 0.0)
    end = asyncio.run(fly_mission(None, None, frame, scen.env, (0.0, 0.0), selected, -2.5, 0.0, Events(), 1))

    expected, here = [], (0.0, 0.0)
    for t in selected:
        s, e = t.waypoints
        expected += transit_waypoints(scen.env, here, s)[0] + [e]
        here = e
    assert len(flown) == len(expected)
    assert all(math.dist(f, e) < 1e-9 for f, e in zip(flown, expected))
    assert sent == [(1, "task_started", 1), (1, "task_finished", 1), (1, "task_started", 2), (1, "task_finished", 2)]
    assert end == selected[-1].waypoints[1]


# ---------- fake_mission --two ----------
def test_fake_two_schedule_interleaves_and_is_complete():
    sched = fake_mission.schedule_two(SCENARIO, DEFAULT_ASSIGNMENT)
    assert [s[0] for s in sched] == sorted(s[0] for s in sched)
    for uav, tasks in DEFAULT_ASSIGNMENT.items():
        mine = [(e, t) for _, u, e, t in sched if u == uav]
        assert mine == [x for t in tasks for x in (("task_started", t), ("task_finished", t))]
    assert {s[1] for s in sched[:2]} == {1, 2}                    # iki İHA aynı anda başlıyor


def test_fake_two_sends_single_assignment_with_start():
    log = []

    class Rec:
        def send_assignment(self, a, src, scen, start=None):
            log.append(("assignment", a, src, start))

        def send_event(self, uav, ev, task=None):
            log.append((uav, ev, task))

    starts = dict(zip(DEFAULT_ASSIGNMENT, start_points(SCENARIO, 2)))
    fake_mission.run_two(SCENARIO, DEFAULT_ASSIGNMENT, starts, sender=Rec(), sleep=lambda s: None)
    assert log[0] == ("assignment", DEFAULT_ASSIGNMENT, "manual", starts)
    assert sum(1 for x in log if x[0] == "assignment") == 1
    assert log[-2:] == [(1, "landed", None), (2, "landed", None)]
