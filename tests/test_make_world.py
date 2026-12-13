import math
from xml.etree import ElementTree as ET

import pytest
from shapely.geometry import Point, Polygon

from swarm_core.dataset import load_obstacles, load_tasks
from swarm_viz import viz_config as cfg
from swarm_viz.make_world import (
    PX4_DEFAULT_WORLD,
    build_gui_config,
    build_world,
    camera_pose,
    inset_obstacle,
)

SCENARIO = "scenarios/AC10_0000.json"
pytestmark = pytest.mark.skipif(not PX4_DEFAULT_WORLD.exists(), reason="PX4 default.sdf yok")


@pytest.fixture(scope="module")
def world():
    tree, info = build_world(SCENARIO)
    return tree.getroot().find("world"), info


def _visuals(world, prefix):
    return [v for v in world.iter("visual") if v.get("name", "").startswith(prefix)]


def test_world_name_and_counts(world):
    w, info = world
    assert w.get("name") == "ac10_0000"
    assert len(_visuals(w, "strip_")) == 107
    assert len({v.get("name").split("_")[1] for v in _visuals(w, "obstacle_")}) == 10
    assert info["skipped"] == []


def test_px4_world_settings_copied(world):
    w, _ = world
    px4 = ET.parse(PX4_DEFAULT_WORLD).getroot().find("world")
    for tag in ("spherical_coordinates", "physics", "magnetic_field"):
        assert ET.tostring(w.find(tag)) == ET.tostring(px4.find(tag))
    assert w.find("model[@name='ground_plane']/link/collision") is not None  # zemin çarpışması korunur


def test_area_has_no_collision(world):
    w, _ = world
    assert w.find("model[@name='coverage_area']").find(".//collision") is None


def test_obstacles_are_translucent_no_fly_zones_above_flight_altitude(world):
    """9 Aralık 2026: engel = yasak bölge; iki İHA'nın irtifasından (2,5 m ve 7,5 m) yüksek, yarı saydam."""
    w, _ = world
    from swarm_core.params import SIM_ALT_STEP_M
    for v in _visuals(w, "obstacle_"):
        h = float(v.find("geometry/polyline/height").text)
        assert h == cfg.OBSTACLE_ZONE_HEIGHT_M and h > 2.5 + SIM_ALT_STEP_M
        assert 0 < float(v.find("transparency").text) < 1 and v.find("cast_shadows").text == "false"
    assert w.find("model[@name='coverage_area']").find(".//collision") is None


def test_low_obstacles_legacy_look_unchanged():
    tree, _ = build_world(SCENARIO, low_obstacles=True)
    w = tree.getroot().find("world")
    for v in _visuals(w, "obstacle_"):
        h = float(v.find("geometry/polyline/height").text)
        assert h == cfg.OBSTACLE_HEIGHT_M and h < 2.5  # 2,5 m: PX4 varsayılan kalkış irtifası
        assert v.find("transparency") is None


def test_obstacles_are_inset_by_half_meter():
    for points in load_obstacles(SCENARIO):
        original = Polygon(points)
        for part in inset_obstacle(points):
            shrunk = Polygon(part)
            assert original.contains(shrunk)
            # küçültülmüş poligonun her köşesi orijinal kenara en az 0,5 m uzak
            for x, y in part:
                assert original.exterior.distance(Point(x, y)) == pytest.approx(cfg.OBSTACLE_INSET_M, abs=1e-6) \
                    or original.exterior.distance(Point(x, y)) > cfg.OBSTACLE_INSET_M


def test_drawn_obstacle_is_inside_both_shapes():
    from shapely.affinity import scale
    from swarm_core.environment import OBSTACLE_SCALE
    for points in load_obstacles(SCENARIO):
        original = Polygon(points)
        inset = original.buffer(-cfg.OBSTACLE_INSET_M, join_style="mitre").buffer(1e-9)
        planner = scale(original, xfact=OBSTACLE_SCALE, yfact=OBSTACLE_SCALE, origin="centroid").buffer(1e-9)
        for part in inset_obstacle(points):
            drawn = Polygon(part)
            assert inset.contains(drawn) and planner.contains(drawn)


def test_planned_paths_never_cross_drawn_obstacles():
    # Engel 5 köşesi (görev 1 -> 2 geçişi) dahil: planlanan yol çizilen bloğun içine girmemeli
    import random
    from shapely.geometry import LineString
    from swarm_core.dataset import load_boundary
    from swarm_core.environment import Environment
    env = Environment(load_boundary(SCENARIO), load_obstacles(SCENARIO))
    drawn = [Polygon(p).buffer(-1e-6) for o in load_obstacles(SCENARIO) for p in inset_obstacle(o)]
    tasks = load_tasks(SCENARIO)
    pairs = [(tasks[0].waypoints[1], tasks[1].waypoints[0])]
    ends = [p for t in tasks for p in t.waypoints]
    rng = random.Random(1352323)  # test ayarı
    pairs += [tuple(rng.sample(ends, 2)) for _ in range(300)]
    for a, b in pairs:
        path, _ = env.shortest_path(a, b)
        line = LineString(path)
        assert all(line.intersection(d).length < 1e-6 for d in drawn), f"{a} -> {b}"


def test_no_strip_enters_inset_obstacle():
    shrunk = [Polygon(p) for o in load_obstacles(SCENARIO) for p in inset_obstacle(o)]
    for task in load_tasks(SCENARIO):
        (x0, y0), (x1, y1) = task.waypoints
        n = max(2, int(math.dist((x0, y0), (x1, y1)) / 0.1))
        for k in range(n + 1):
            pt = Point(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n)
            assert not any(s.contains(pt) for s in shrunk), f"gorev {task.task_id} engele giriyor"


def test_strip_visual_matches_task_geometry(world):
    w, _ = world
    task = load_tasks(SCENARIO)[0]
    (x0, y0), (x1, y1) = task.waypoints
    v = next(v for v in _visuals(w, "strip_") if v.get("name") == f"strip_{task.task_id}")
    px, py, _, _, _, yaw = map(float, v.find("pose").text.split())
    length = float(v.find("geometry/box/size").text.split()[0])
    assert (px, py) == pytest.approx(((x0 + x1) / 2, (y0 + y1) / 2), abs=1e-3)
    assert length == pytest.approx(math.dist((x0, y0), (x1, y1)), abs=1e-3)
    assert yaw == pytest.approx(math.atan2(y1 - y0, x1 - x0), abs=1e-3)


def test_camera_looks_at_area_center():
    x, y, z, _, pitch, yaw = map(float, camera_pose([(0, 0), (100, 0), (100, 100), (0, 100)]).split())
    assert z > 0 and pitch > 0
    assert math.atan2(50 - y, 50 - x) == pytest.approx(yaw, abs=1e-3)


def test_camera_is_closest_pose_that_fits_whole_area():
    from swarm_viz.make_world import _screen_extent
    square = [(0, 0), (100, 0), (100, 100), (0, 100)]
    x, y, z, *_ = map(float, camera_pose(square).split())
    corners = [(px, py, 0.0) for px, py in square]
    for aspect in cfg.CAMERA_ASPECTS:  # bütün köşeler ekranda
        assert _screen_extent((x, y, z), (50, 50, 0), corners, cfg.CAMERA_HFOV_DEG, aspect) <= cfg.CAMERA_FIT_MARGIN
    # 1 m daha yaklaşınca en az bir ekran oranında sığmıyor: gerçekten en yakın nokta
    el, az = math.radians(cfg.CAMERA_ELEVATION_DEG), math.radians(cfg.CAMERA_AZIMUTH_DEG)
    d = math.hypot(x - 50, y - 50) - 1.0
    closer = (50 - d * math.cos(az), 50 - d * math.sin(az), d * math.tan(el))
    assert any(_screen_extent(closer, (50, 50, 0), corners, cfg.CAMERA_HFOV_DEG, a) > cfg.CAMERA_FIT_MARGIN
               for a in cfg.CAMERA_ASPECTS)


def test_gui_config_only_camera_changes():
    gui = build_gui_config(SCENARIO)
    assert gui.count("<camera_pose>") == 1 and "MarkerManager" in gui  # adım 3 için işaretçi eklentisi açık
    assert f"<horizontal_fov>{cfg.CAMERA_HFOV_DEG:g}</horizontal_fov>" in gui


def test_altitude_line_from_trail_to_uav():
    """İrtifa çizgisi: zemindeki izden (TRAIL_Z_M) İHA'ya; yerdeyken silinir."""
    gm = pytest.importorskip("swarm_viz.gz_markers")
    Marker = gm.Marker
    from swarm_viz import live_markers as lm
    m = lm.altitude_line(2, 10.0, 20.0, 7.5)
    assert m.id == lm.marker_ids(2)["alt"] and m.type == Marker.CYLINDER
    assert m.pose.position.z - m.scale.z / 2 == pytest.approx(cfg.TRAIL_Z_M)
    assert m.pose.position.z + m.scale.z / 2 == pytest.approx(7.5)
    assert m.material.diffuse.a == pytest.approx(cfg.ALT_LINE_ALPHA)
    assert lm.altitude_line(2, 10.0, 20.0, 0.1).action == Marker.DELETE_MARKER
    assert len(set(lm.marker_ids(1).values())) == len(lm.marker_ids(1))


def test_obstacle_zone_height_follows_uav_count():
    """A8.4: yükseklik İHA sayısına göre; 2 İHA'da eski 12 m, 3 İHA'da 17 m (İHA-3 12,5 m'nin 4,5 m üstü)."""
    from swarm_core.params import SIM_ALT_STEP_M
    assert cfg.obstacle_zone_height(2) == cfg.OBSTACLE_ZONE_HEIGHT_M == 12.0
    assert cfg.obstacle_zone_height(3) == 17.0
    for n in (1, 2, 3, 5):
        top = cfg.PX4_TAKEOFF_ALT_M + (n - 1) * SIM_ALT_STEP_M
        assert cfg.obstacle_zone_height(n) > top
    w3, _ = build_world(SCENARIO, n_uavs=3)
    hs = {float(v.find("geometry/polyline/height").text) for v in _visuals(w3, "obstacle_")}
    assert hs == {17.0}
