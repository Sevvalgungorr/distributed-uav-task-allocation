"""Büyütülmüş İHA modeli (uav_model) ve tarama izi dairesi/oku (footprint) testleri."""

import math
from xml.etree import ElementTree as ET

import pytest

from swarm_viz import footprint as fp
from swarm_viz import uav_model as um
from swarm_viz import viz_config as cfg

PHYSICS_TAGS = ("inertial", "collision", "joint", "sensor", "plugin")


def _canon(e):
    """Boşluklardan bağımsız karşılaştırma için XML ağacının özeti."""
    return (e.tag, tuple(sorted(e.attrib.items())), (e.text or "").strip(), tuple(_canon(c) for c in e))


def _physics(root):
    parts = [_canon(e) for e in root.iter() if e.tag in PHYSICS_TAGS]
    poses = [(link.get("name"), _canon(link.find("pose")) if link.find("pose") is not None else None)
             for link in root.iter("link")]
    return parts, poses


@pytest.fixture(scope="module")
def built(tmp_path_factory):
    if not (um.PX4_MODELS / "x500_base" / "model.sdf").exists():
        pytest.skip("PX4 x500 modeli bulunamadi")
    out = tmp_path_factory.mktemp("models")
    top = um.make_model(4.0, out_dir=out)
    return out, top


# ---------- uav_model ----------
def test_physics_identical_to_px4(built):
    out, top = built
    orig_base = ET.parse(um.PX4_MODELS / "x500_base" / "model.sdf").getroot()
    new_base = ET.parse(out / um.BASE_NAME / "model.sdf").getroot()
    assert _physics(new_base) == _physics(orig_base)
    orig_top = ET.parse(um.PX4_MODELS / "x500" / "model.sdf").getroot()
    new_top = ET.parse(top).getroot()
    assert _physics(new_top) == _physics(orig_top)          # motor eklentileri aynı


def test_top_includes_our_base_copy(built):
    out, top = built
    uri = ET.parse(top).getroot().find("model/include/uri").text
    assert uri == (out / um.BASE_NAME / "model.sdf").as_uri()


def test_visuals_scaled_and_rotor_visuals_moved_to_base(built):
    out, _ = built
    model = ET.parse(out / um.BASE_NAME / "model.sdf").getroot().find("model")
    links = {link.get("name"): link for link in model.findall("link")}
    for name, link in links.items():
        if name != "base_link":
            assert link.findall("visual") == []             # dönen bağlantıda görsel kalmadı
    visuals = {v.get("name"): v for v in links["base_link"].findall("visual")}
    assert len(visuals) == 8 + 8      # gövde: çerçeve + 4 motor tabanı + 3 kart; + 4 pervane + 4 motor çanı
    assert visuals["base_link_visual"].find("geometry/mesh/scale").text == "4 4 4"
    # Motor tabanı (0.174, 0.174) -> 4 kat uzakta
    x, y = [float(v) for v in visuals["5010_motor_base_0"].find("pose").text.split()[:2]]
    assert (x, y) == pytest.approx((0.696, 0.696))


def test_scaled_feet_stay_on_ground(built):
    out, _ = built
    base = ET.parse(out / um.BASE_NAME / "model.sdf").getroot().find("model/link[@name='base_link']")
    pivot = (0.0, 0.0, um.foot_z(base))
    v = ET.fromstring("<visual><pose>0 0 0.1 0 0 0</pose><geometry><mesh><scale>1 1 1</scale></mesh></geometry></visual>")
    um.scale_visual(v, pivot, 4.0)
    z = float(v.find("pose").text.split()[2])
    assert z - pivot[2] == pytest.approx(4 * (0.1 - pivot[2]))   # taban noktası sabit kalır


def test_visual_scale_is_marked_as_setting():
    assert cfg.UAV_VISUAL_SCALE == 4.0


# ---------- footprint ----------
def _ccw(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 0


def test_disc_radius_and_closed():
    pts = fp.disc(10, 20, 0.05, 1.5, 24)
    assert pts[0] == (10, 20, 0.05)
    assert pts[1] == pytest.approx(pts[-1])
    for x, y, z in pts[1:]:
        assert math.hypot(x - 10, y - 20) == pytest.approx(1.5)
    assert _ccw(pts[0], pts[1], pts[2])


def test_ring_inner_outer_radius():
    pts = fp.ring(0, 0, 0, 1.5, 0.06, 32)
    assert len(pts) == 2 * 33
    for k in range(0, len(pts), 2):
        assert math.hypot(*pts[k][:2]) == pytest.approx(1.44)
        assert math.hypot(*pts[k + 1][:2]) == pytest.approx(1.5)
    assert _ccw(pts[0], pts[1], pts[2])


def test_footprint_diameter_is_dataset_sweep_width():
    assert cfg.FOOTPRINT_DIAMETER_M == 3.0


def test_heading_hidden_when_slow():
    assert fp.heading(0.1, 0.1, 0.3) is None
    assert fp.heading(0.0, 2.0, 0.3) == pytest.approx(math.pi / 2)   # kuzeye


def test_arrow_points_in_heading_outside_circle():
    right, tip, left = fp.arrow(5, 5, 0.05, math.pi / 2, 1.65, 0.6, 0.4)
    assert tip[:2] == pytest.approx((5, 5 + 1.65 + 0.6))
    assert right[:2] == pytest.approx((5.2, 6.65)) and left[:2] == pytest.approx((4.8, 6.65))
    assert _ccw(right, tip, left)


def test_footprint_markers_follow_uav_and_toggle_arrow():
    from swarm_viz import gz_markers as gm
    from swarm_viz.live_markers import footprint_markers, marker_ids

    ids = marker_ids(1)
    moving = footprint_markers(1, 30.0, 40.0, 2.0, 0.0)
    by_id = {m.id: m for m in moving}
    assert set(by_id) == {ids["fill"], ids["rim"], ids["arrow"]}
    assert by_id[ids["fill"]].material.diffuse.a == pytest.approx(cfg.FOOTPRINT_FILL_ALPHA)
    assert by_id[ids["arrow"]].action == gm.Marker.ADD_MODIFY
    still = {m.id: m for m in footprint_markers(1, 30.0, 40.0, 0.0, 0.0)}
    assert still[ids["arrow"]].action == gm.Marker.DELETE_MARKER
