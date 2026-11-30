import math

import pytest

from swarm_viz import viz_config as cfg
from swarm_viz.geo import GeoFrame, read_world_origin
from swarm_viz.trail import Trail, ribbon

LAT0, LON0 = 47.397971057728974, 8.546163739800146  # PX4 default.sdf


# ---------- geo ----------
def test_origin_maps_to_zero_and_roundtrip():
    f = GeoFrame(LAT0, LON0)
    assert f.to_world(LAT0, LON0) == (0.0, 0.0)
    lat, lon = f.to_geo(73.2, -41.5)
    assert f.to_world(lat, lon) == pytest.approx((73.2, -41.5), abs=1e-6)


def test_scale_matches_spherical_approximation():
    # Küre yaklaşımı (R = 6371 km) ile %0,5'ten az fark: 1e-3 derece kuzey ≈ 111 m
    f = GeoFrame(LAT0, LON0)
    x, y = f.to_world(LAT0 + 1e-3, LON0 + 1e-3)
    r = 6371000.0
    assert y == pytest.approx(math.radians(1e-3) * r, rel=5e-3)
    assert x == pytest.approx(math.radians(1e-3) * r * math.cos(math.radians(LAT0)), rel=5e-3)


def test_read_world_origin(tmp_path):
    sdf = tmp_path / "w.sdf"
    sdf.write_text("<sdf><world name='w'><spherical_coordinates><latitude_deg>47.5</latitude_deg>"
                   "<longitude_deg> 8.25</longitude_deg></spherical_coordinates></world></sdf>")
    assert read_world_origin(sdf) == (47.5, 8.25)


# ---------- trail ----------
def test_trail_spacing():
    t = Trail(spacing=0.5, chunk_points=10)
    assert t.add(0, 0, 2.5)
    assert not t.add(0.3, 0, 2.5)          # 0,3 m: eklenmez
    assert t.add(0.6, 0, 2.5)              # 0,6 m: eklenir
    assert len(t.points) == 2


def test_trail_chunks_overlap_by_one_point():
    t = Trail(spacing=0.0, chunk_points=4)
    for i in range(10):
        t.add(float(i), 0.0, 2.5)
    assert t.chunk_count() == 3            # 10 nokta, parça başına 4, birer örtüşme: 0-3, 3-6, 6-9
    assert [p[0] for p in t.chunk(0)] == [0, 1, 2, 3]
    assert [p[0] for p in t.chunk(1)] == [3, 4, 5, 6]
    assert [p[0] for p in t.chunk(2)] == [6, 7, 8, 9]


def test_ribbon_width_and_upward_facing():
    pts = [(0.0, 0.0, 2.5), (1.0, 0.0, 2.5), (2.0, 0.0, 2.5)]
    v = ribbon(pts, width=0.4)
    assert len(v) == 6
    assert v[0] == pytest.approx((0.0, 0.2, 2.5)) and v[1] == pytest.approx((0.0, -0.2, 2.5))
    # ilk üçgen (sol0, sağ0, sol1) yukarıdan bakınca saat yönünün tersi -> normal yukarı
    (ax, ay, _), (bx, by, _), (cx, cy, _) = v[0], v[1], v[2]
    assert (bx - ax) * (cy - ay) - (by - ay) * (cx - ax) > 0


def test_ribbon_needs_two_points():
    assert ribbon([(0, 0, 0)]) == []


# ---------- işaretçi mesajları (Gazebo'ya göndermeden) ----------
gm = pytest.importorskip("swarm_viz.gz_markers")


def test_uav_markers_sphere_above_uav_and_stem_to_ground():
    from swarm_viz.live_markers import marker_ids, uav_color, uav_markers
    sphere, stem = uav_markers(2, 10.0, 20.0, 2.5)
    assert sphere.type == gm.Marker.SPHERE and sphere.ns == cfg.MARKER_NAMESPACE
    assert sphere.id == marker_ids(2)["sphere"] and stem.id == marker_ids(2)["stem"]
    assert sphere.pose.position.z == pytest.approx(2.5 + cfg.MARKER_HEIGHT_ABOVE_M)
    assert sphere.scale.x == pytest.approx(cfg.MARKER_SPHERE_DIAMETER_M)
    top = 2.5 + cfg.MARKER_HEIGHT_ABOVE_M - cfg.MARKER_SPHERE_DIAMETER_M / 2
    assert stem.pose.position.z == pytest.approx(top / 2) and stem.scale.z == pytest.approx(top)
    rgb = uav_color(2)
    assert (sphere.material.diffuse.r, sphere.material.diffuse.g, sphere.material.diffuse.b) == pytest.approx(rgb)


def test_colors_and_ids_are_distinct_per_uav():
    from swarm_viz.live_markers import marker_ids, uav_color
    assert uav_color(1) != uav_color(2)
    assert uav_color(6) in cfg.UAV_COLORS.values()          # 5'ten sonrası döngü
    ids1, ids2 = set(marker_ids(1).values()), set(marker_ids(2).values())
    assert not ids1 & ids2


def test_trail_marker_uses_last_chunk():
    from swarm_viz.live_markers import marker_ids, trail_marker
    t = Trail(spacing=0.0, chunk_points=4)
    assert trail_marker(1, t) is None
    for i in range(5):
        t.add(float(i), 0.0, 2.5)
    m = trail_marker(1, t)
    assert m.type == gm.Marker.TRIANGLE_STRIP
    assert m.id == marker_ids(1)["trail"] + 1                 # 5 nokta -> 2. parça (3, 4)
    assert len(m.point) == 2 * len(t.chunk(1))


def test_delete_all_is_limited_to_namespace():
    m = gm.delete_all()
    assert m.action == gm.Marker.DELETE_ALL and m.ns == cfg.MARKER_NAMESPACE
