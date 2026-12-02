"""Planlanan rota, kesik çizgi, şerit durumu (swarm_viz/route.py) ve live_markers çevirisi testleri."""

import json
import math

import pytest

from swarm_core.dataset import load_tasks
from swarm_sim.fly_task import transit_waypoints
from swarm_sim.mission_events import build_assignment, build_event
from swarm_viz import route as rt
from swarm_viz import viz_config as cfg

SCENARIO = "scenarios/AC10_0000.json"


def _area(t):
    (ax, ay, _), (bx, by, _), (cx, cy, _) = t
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def _dist_to_polyline(p, pts):
    best = math.inf
    for a, b in zip(pts, pts[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
        best = min(best, math.dist(p, (a[0] + t * dx, a[1] + t * dy)))
    return best


@pytest.fixture(scope="module")
def scen():
    return rt.Scenario(rt.resolve_scenario(SCENARIO))


# ---------- geometri ----------
def test_legs_match_fly_task_transit(scen):
    lanes = [(t, *scen.lanes[t]) for t in (1, 2, 3, 4)]
    legs = rt.planned_legs(scen.env, scen.start, lanes)
    here = scen.start
    for (task_id, a, b), (lid, via, s, e) in zip(lanes, legs):
        expected, _ = transit_waypoints(scen.env, here, a)       # fly_task'ın uçtuğu köşeler
        assert lid == task_id and via == expected and s == a and e == b
        here = b


def test_reversed_swaps_lane_ends(scen):
    a, b = scen.lanes[2]
    legs = rt.planned_legs(scen.env, scen.start, [(2, a, b)], [True])
    assert legs[0][2:] == (b, a)
    assert legs[0][1][-1] == b                                    # geçiş, ters şeridin başına gider


def test_polyline_starts_at_start_and_passes_lane_ends(scen):
    lanes = [(t, *scen.lanes[t]) for t in (1, 2)]
    pts = rt.route_polyline(scen.start, rt.planned_legs(scen.env, scen.start, lanes))
    assert pts[0] == scen.start
    for _, a, b in lanes:
        assert a in pts and b in pts


def test_dashes_lie_on_path_and_have_expected_total():
    pts = [(0.0, 0.0), (10.0, 0.0), (10.0, 7.3)]
    segs = rt.dashes(pts, 1.0, 0.6)
    total = sum(math.dist(a, b) for a, b in segs)
    assert all(_dist_to_polyline(p, pts) < 1e-9 for s in segs for p in s)
    assert all(math.dist(a, b) <= 1.0 + 1e-9 for a, b in segs)
    assert total == pytest.approx(17.3 * 1.0 / 1.6, abs=1.0)    # yaklaşık dash/(dash+gap) oranı
    assert segs[0][0] == (0.0, 0.0)


def test_dashes_continue_across_corner():
    segs = rt.dashes([(0.0, 0.0), (0.5, 0.0), (0.5, 2.0)], 1.0, 0.6)
    assert segs[0] == ((0.0, 0.0), (0.5, 0.0))                   # köşeye kadar 0,5 m
    assert segs[1][0] == (0.5, 0.0) and segs[1][1] == pytest.approx((0.5, 0.5))   # kalan 0,5 m köşeden sonra


def test_quad_faces_up_and_zero_length_is_square():
    q = rt.quad((0, 0), (3, 4), 0.2, 1.0)
    assert len(q) == 6 and all(v[2] == 1.0 for v in q)
    assert _area(q[:3]) > 0 and _area(q[3:]) > 0
    sq = rt.quad((7, 0), (7, 0), 0.4, 0.0)
    xs, ys = [v[0] for v in sq], [v[1] for v in sq]
    assert max(xs) - min(xs) == pytest.approx(0.4) and max(ys) - min(ys) == pytest.approx(0.4)
    assert _area(sq[:3]) > 0 and _area(sq[3:]) > 0


def test_lighten():
    assert rt.lighten((0.0, 0.5, 1.0), 0.5) == (0.5, 0.75, 1.0)


# ---------- durum ----------
def _bytes(msg):
    return json.dumps(msg).encode("utf-8")


def test_view_assignment_then_events(scen):
    view = rt.MissionView()
    reqs = view.handle_bytes(_bytes(build_assignment({1: [1, 2]}, "manual", SCENARIO)))
    assert reqs[0] == ("clear", None)
    kind, uav, verts = reqs[1]
    assert kind == "route" and uav == 1 and len(verts) % 6 == 0 and verts
    assert all(v[2] == pytest.approx(cfg.ROUTE_Z_M + cfg.ROUTE_ABOVE_TRAIL_M) for v in verts)

    (req,) = view.handle(build_event(1, "task_started", 1))
    assert req[:4] == ("lane", 1, "active", 1) and all(v[2] == cfg.LANE_Z_M for v in req[4])
    (req,) = view.handle(build_event(1, "task_finished", 1))
    assert req[:4] == ("lane", 1, "done", 1)
    assert view.handle(build_event(1, "takeoff")) == []
    assert view.warnings == []


def test_view_route_vertices_on_planned_path(scen):
    view = rt.MissionView()
    _, (_, _, verts) = view.handle(build_assignment({1: [1, 2, 3, 4]}, "manual", SCENARIO))
    lanes = [(t, *scen.lanes[t]) for t in (1, 2, 3, 4)]
    pts = rt.route_polyline(scen.start, rt.planned_legs(scen.env, scen.start, lanes))
    half = cfg.ROUTE_WIDTH_M / 2
    assert all(_dist_to_polyline(v[:2], pts) <= half + 1e-6 for v in verts)


def test_view_warnings_do_not_crash():
    view = rt.MissionView()
    assert view.handle(build_event(1, "task_started", 1)) == []              # atamadan önce olay
    assert view.handle_bytes(b"{bozuk") == []
    assert view.handle(build_assignment({1: [1]}, "manual", "yok/dosya.json")) == []
    view.handle(build_assignment({1: [1]}, "manual", SCENARIO))
    assert view.handle(build_event(1, "task_started", 99999)) == []         # olmayan görev
    reqs = view.handle(build_assignment({1: [99999]}, "manual", SCENARIO))
    assert reqs == [("clear", None)]
    assert len(view.warnings) == 5


def test_zero_length_task_drawn_as_square():
    tasks = load_tasks("scenarios/h1.json")
    zero = next(t for t in tasks if t.waypoints[0] == t.waypoints[1])
    view = rt.MissionView()
    view.handle(build_assignment({1: [zero.task_id]}, "manual", "scenarios/h1.json"))
    (req,) = view.handle(build_event(1, "task_finished", zero.task_id))
    assert len(req[4]) == 6


# ---------- live_markers çevirisi ----------
def test_mission_markers_ids_colors_and_clear():
    lm = pytest.importorskip("swarm_viz.live_markers")
    drawn = set()
    view = rt.MissionView()
    ms = lm.mission_markers(view.handle(build_assignment({2: [1]}, "manual", SCENARIO)), drawn)
    assert [m.id for m in ms] == [lm.marker_ids(2)["route"]]
    assert ms[0].material.diffuse.r == pytest.approx(rt.lighten(lm.uav_color(2), cfg.ROUTE_LIGHTEN)[0])
    ms = lm.mission_markers(view.handle(build_event(2, "task_finished", 1)), drawn)
    assert ms[0].id == lm.LANE_ID_BASE + 1
    assert ms[0].material.diffuse.g == pytest.approx(cfg.LANE_DONE_COLOR[1])
    ms = lm.mission_markers(view.handle(build_assignment({2: [1]}, "manual", SCENARIO)), drawn)
    deleted = {m.id for m in ms if m.action == m.DELETE_MARKER}
    assert deleted == {lm.marker_ids(2)["route"], lm.LANE_ID_BASE + 1}


def test_fake_mission_sends_fly_task_sequence():
    from swarm_viz import fake_mission

    class Rec:
        def __init__(self):
            self.log = []

        def send_assignment(self, a, src, scen):
            self.log.append(("assignment", a, src, scen))

        def send_event(self, uav, ev, task=None):
            self.log.append((ev, task))

    r = Rec()
    fake_mission.run(SCENARIO, [1, 2], 1, 0, sender=r, sleep=lambda s: None)
    assert r.log == [("assignment", {1: [1, 2]}, "manual", SCENARIO), ("takeoff", None),
                     ("task_started", 1), ("task_finished", 1), ("task_started", 2), ("task_finished", 2),
                     ("landed", None)]
