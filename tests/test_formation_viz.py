"""A8.2c: --formation uçuşunun Gazebo çizimi (uçuşsuz): arayüz mesajları, zemin yazısı, MissionView, fake_mission."""

import json
from types import SimpleNamespace

import pytest

from swarm_sim import mission_events as me
from swarm_viz import label
from swarm_viz import route as rt
from swarm_viz import viz_config as cfg

SCENARIO = "scenarios/AC10_0000.json"
TASKS = [1, 2, 3, 4, 25, 44, 43, 41]


class Recorder(me.MissionEventSender):
    """Ağa göndermeden mesajları biriktirir."""

    def __init__(self):
        super().__init__()
        self.msgs = []

    def _send(self, message):
        self.msgs.append(json.loads(json.dumps(message)))    # JSON'dan geçsin (gerçek arayüz gibi)


# ---------- arayüz ----------
def test_formation_messages():
    m = me.build_formation_path(1, [(0, 0), (10, 5)], now=1.0)
    assert m == {"type": "formation", "time": 1.0, "event": "path", "leader": 1, "path": [[0.0, 0.0], [10.0, 5.0]]}
    m = me.build_formation_mode(1, "sira", (3, 4), now=2.0)
    assert m["event"] == "mode" and m["mode"] == "sira" and m["position"] == [3.0, 4.0]
    with pytest.raises(ValueError):
        me.build_formation_mode(1, "V", (0, 0))
    with pytest.raises(ValueError):
        me.build_formation_path(1, [(0, 0)])


# ---------- zemin yazısı ----------
def test_label_strokes_within_box():
    segs = label.segments("TEK SIRA", (10.0, 20.0), 3.0)
    assert len(segs) == sum(len(label.STROKES[c]) for c in "TEKSIRA")
    w = label.width("TEK SIRA", 3.0)
    for a, b in segs:
        for x, y in (a, b):
            assert 10.0 - 1e-9 <= x <= 10.0 + w + 1e-9 and 20.0 - 1e-9 <= y <= 23.0 + 1e-9
    for text in cfg.FORMATION_LABEL_TEXT.values():                 # bütün etiket harfleri tanımlı
        assert all(c == " " or c in label.STROKES for c in text)
    assert len(label.text_triangles("YAN", (0, 0), 2.0, 0.3, 0.1)) == 6 * (3 + 5 + 3)   # Y 3, A 5, N 3 parça


# ---------- MissionView ----------
def test_mission_view_formation_requests():
    v = rt.MissionView()
    reqs = v.handle(me.build_formation_path(1, [(0, 0), (20, 0), (20, 20)]))
    assert [r[0] for r in reqs] == ["formation_path"] and reqs[0][1] == 1 and reqs[0][2]
    r1 = v.handle(me.build_formation_mode(1, "yan", (0, 0)))
    r2 = v.handle(me.build_formation_mode(1, "yan", (5, 0)))         # aynı şekil: yeni etiket yok
    r3 = v.handle(me.build_formation_mode(1, "sira", (10, 0)))
    assert [r[0] for r in r1] == ["formation_mode"] and r2 == []
    assert r3[0][1] == "sira" and r3[0][4] == 1                      # ikinci etiket
    assert v.handle({"type": "formation", "event": "mode", "leader": 1, "mode": "X"}) == []
    assert v.warnings


def test_formation_markers_have_own_ids():
    lm = pytest.importorskip("swarm_viz.live_markers")
    v, drawn = rt.MissionView(), set()
    reqs = v.handle(me.build_formation_path(1, [(0, 0), (20, 0)]))
    reqs += v.handle(me.build_formation_mode(1, "sira", (10, 0)))
    markers = lm.mission_markers(reqs, drawn)
    ids = {lm.marker_ids(1)["formation"], lm.LABEL_ID_BASE}
    assert drawn == ids and len(markers) == 2
    assert lm.marker_ids(1)["formation"] not in {v_ for k, v_ in lm.marker_ids(1).items() if k != "formation"}
    lm.mission_markers([("clear", None)], drawn)                     # yeni atama formasyon çizimini de siler
    assert drawn == set()


# ---------- fake_mission --formation (uçuşsuz uçtan uca) ----------
def test_fake_mission_formation_end_to_end():
    from swarm_viz import fake_mission as fk
    rec = Recorder()
    a = SimpleNamespace(scenario=SCENARIO, tasks=TASKS, cbba="corrected")
    sim = fk.cli_formation(a, sleep=lambda s: None, sender=rec)
    kinds = [(m["type"], m.get("event")) for m in rec.msgs]
    assert kinds[0] == ("assignment", None)
    i_path = kinds.index(("formation", "path"))
    i_task = kinds.index(("event", "task_started"))
    assert kinds.index(("event", "takeoff")) < i_path < i_task       # kalkış -> formasyon -> görevler
    modes = [m["mode"] for m in rec.msgs if m.get("event") == "mode"]
    assert modes == ["yan", "sira"]                                  # AC10: dar geçitte tek sıra
    # (2) rotalar dağılma noktalarından: atamadaki start = formasyonlu CBBA'nın başlangıcı, kalkış değil
    start = rec.msgs[0]["start"]
    assert start["1"] == pytest.approx([26.12795, 64.7871]) and start["2"] != [0.0, 3.0]
    assert rec.msgs[0]["assignment"] == {"1": [44, 25, 43, 41], "2": [1, 2, 3, 4]}
    v = rt.MissionView()
    for m in rec.msgs:
        v.handle(m)
    assert v.warnings == [] and v.label_count == 2
    assert sim["leader_path"][-1] == pytest.approx((26.12795, 64.7871))


def test_fake_mission_formation_requires_two_cbba(monkeypatch):
    from swarm_viz import fake_mission as fk
    monkeypatch.setattr("sys.argv", ["fake_mission", "--formation"])
    with pytest.raises(SystemExit):
        fk.cli()
