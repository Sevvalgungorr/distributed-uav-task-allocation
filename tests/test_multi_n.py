"""A8.3: fly_multi / fake_mission N İHA'ya genelleştirildi; 2 İHA davranışı değişmedi (uçuşsuz)."""

import asyncio
import json

import pytest

from swarm_sim import cbba_assign, fly_multi
from swarm_viz import viz_config as cfg

SCENARIO = "scenarios/AC10_0000.json"
EIGHT = [1, 2, 3, 4, 25, 44, 43, 41]


# ---------- komut satırı ----------
def test_args_n_uavs():
    a = fly_multi.parse_args([SCENARIO, "--uav", "1", "2", "--uav", "25", "44", "--uav", "70"])
    assert a.lists == [[1, 2], [25, 44], [70]] and a.n == 3
    a = fly_multi.parse_args([SCENARIO, "--cbba", "corrected", "--n", "3"])
    assert a.n == 3 and a.tasks == EIGHT
    for bad in ([SCENARIO, "--uav", "1"], [SCENARIO, "--cbba", "corrected", "--n", "1"],
                [SCENARIO, "--uav", "1", "--uav", "2", "--n", "3"],
                [SCENARIO, "--uav", "1", "--uav1", "2", "--uav2", "3"],
                [SCENARIO, "--cbba", "corrected", "--uav", "1", "--uav", "2"]):
        with pytest.raises(SystemExit):
            fly_multi.parse_args(bad)


def test_two_uav_args_unchanged():
    old = fly_multi.parse_args([SCENARIO, "--uav1", "1", "2", "3", "4", "--uav2", "25", "44", "43", "41"])
    new = fly_multi.parse_args([SCENARIO, "--uav", "1", "2", "3", "4", "--uav", "25", "44", "43", "41"])
    assert old.lists == new.lists == [[1, 2, 3, 4], [25, 44, 43, 41]] and old.n == new.n == 2
    assert fly_multi.parse_args([SCENARIO, "--cbba", "corrected"]).n == 2


def test_alt_offsets_and_starts():
    assert fly_multi.alt_offsets(5.0) == [0.0, 5.0]                       # 2 İHA: eskisiyle aynı
    assert fly_multi.alt_offsets(5.0, 3) == [0.0, 5.0, 10.0]
    assert fly_multi.start_points(SCENARIO, 3) == [(0.0, 0.0), (0.0, 3.0), (0.0, 6.0)]   # uav_model --count 3


# ---------- mesafe kontrolü ----------
@pytest.mark.parametrize("inflate", [None, 0.92])
def test_pairwise_check_equals_old_for_two(inflate):
    al = cbba_assign.plan_cbba(SCENARIO, EIGHT, fly_multi.start_points(SCENARIO, 2), "corrected")
    starts = dict(zip((1, 2), fly_multi.start_points(SCENARIO, 2)))
    old = cbba_assign.describe_phases(cbba_assign.phase_report(SCENARIO, al.assignment, starts, al.reversed,
                                                               dz=5.0, inflate_m=inflate))
    reps = cbba_assign.phase_reports(SCENARIO, al.assignment, starts, al.reversed, offsets={1: 0.0, 2: 5.0},
                                     inflate_m=inflate)
    assert list(reps) == [(1, 2)] and cbba_assign.describe_phase_reports(reps) == old


def test_pairwise_check_three_uavs():
    starts = dict(zip((1, 2, 3), fly_multi.start_points(SCENARIO, 3)))
    al = cbba_assign.plan_cbba(SCENARIO, EIGHT, list(starts.values()), "corrected")
    reps = cbba_assign.phase_reports(SCENARIO, al.assignment, starts, al.reversed,
                                     offsets={1: 0.0, 2: 5.0, 3: 10.0})
    assert sorted(reps) == [(1, 2), (1, 3), (2, 3)]
    assert reps[(1, 3)]["dz_m"] == 10.0 and reps[(2, 3)]["dz_m"] == 5.0
    text = cbba_assign.describe_phase_reports(reps)
    assert "[IHA-1 / IHA-3]" in text and "[IHA-2 / IHA-3]" in text


def test_describe_phases_when_already_clear():
    """Hata düzeltmesi (A8.3): --formation'da görev başında mesafe zaten 10 m'nin üstünde -> çökmemeli."""
    rep = {"takeoff_gap_m": 15.0, "clear_t_s": 0.0, "min_before_clear_m": None, "min_after_clear_m": 15.7,
           "ok": True, "approach_t_s": None, "dz_m": 5.0, "d0_m": 15.8, "crosses": False, "crossings": []}
    assert "baslangicta 10 m'nin ustunde; en kisa 15.70 m" in cbba_assign.describe_phases(rep)


# ---------- fly_multi.main (bağlantıya kadar) ----------
class Reached(Exception):
    pass


def _run_main(monkeypatch, tmp_path, lists, revs=None, source="manual", **kw):
    def fake_mavsdk(*a, **k):
        raise Reached

    monkeypatch.setattr(fly_multi, "Mavsdk", fake_mavsdk)
    with pytest.raises(Reached):
        asyncio.run(fly_multi.main(SCENARIO, lists, source, revs, log_root=tmp_path, **kw))
    return json.loads(next(tmp_path.glob("flight_*/run.json")).read_text())


def test_main_three_uavs_reaches_connection(monkeypatch, tmp_path, capsys):
    lists, revs, fplan = fly_multi.cbba_task_lists(SCENARIO, EIGHT, "corrected", 1200.0, formation=True, n=3)
    run = _run_main(monkeypatch, tmp_path, lists, revs, "cbba", mode="corrected", formation=True,
                    formation_plan=fplan)
    out = capsys.readouterr().out
    assert run["start"] == {"1": [0.0, 0.0], "2": [0.0, 3.0], "3": [0.0, 6.0]}
    assert run["alt_offset_m"] == {"1": 0.0, "2": 5.0, "3": 10.0}
    assert set(run["assignment"]) == {"1", "2", "3"} and sorted(sum(run["assignment"].values(), [])) == sorted(EIGHT)
    assert len(fplan["starts"]) == 3 and "[IHA-2 / IHA-3]" in out and "[IHA3] baslangic (0.0, 6.0)" in out


def test_main_duplicate_task_any_pair(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(fly_multi, "Mavsdk", lambda *a, **k: pytest.fail("baglantiya gecilmemeli"))
    asyncio.run(fly_multi.main(SCENARIO, [[1], [2], [1]], log_root=tmp_path))
    assert "ayni gorev iki IHA'ya atanmis: [1]" in capsys.readouterr().out


def test_main_two_uavs_output_unchanged(monkeypatch, tmp_path, capsys):
    """2 İHA: --uav1/--uav2 ile verilen atamanın çıktısı ve run.json'u eski biçimde (iki çift anahtar, tek çift)."""
    run = _run_main(monkeypatch, tmp_path, [[1, 2, 3, 4], [25, 44, 43, 41]])
    out = capsys.readouterr().out
    assert run["start"] == {"1": [0.0, 0.0], "2": [0.0, 3.0]} and run["alt_offset_m"] == {"1": 0.0, "2": 5.0}
    assert "[IHA-1 / IHA-2]" not in out and out.count("Kalkis asamasi") == 1


# ---------- renkler ve fake_mission ----------
def test_third_uav_color_distinct_from_done_lane():
    c3 = cfg.UAV_COLORS[3]
    assert c3 not in (cfg.UAV_COLORS[1], cfg.UAV_COLORS[2])
    assert sum(abs(a - b) for a, b in zip(c3, cfg.LANE_DONE_COLOR)) > 0.8        # yeşille karışmaz


def test_fake_mission_three_uavs_formation():
    from types import SimpleNamespace

    from tests.test_formation_viz import Recorder
    from swarm_viz import fake_mission as fk
    from swarm_viz import route as rt
    rec = Recorder()
    a = SimpleNamespace(scenario=SCENARIO, tasks=EIGHT, cbba="corrected", n=3)
    sim = fk.cli_formation(a, sleep=lambda s: None, sender=rec)
    assign = rec.msgs[0]
    assert set(assign["assignment"]) == set(assign["start"]) == {"1", "2", "3"}
    assert sum(1 for m in rec.msgs if m.get("event") == "takeoff") == 3
    assert [m["mode"] for m in rec.msgs if m.get("event") == "mode"] == ["yan", "sira"]
    v = rt.MissionView()
    routes = [r for m in rec.msgs for r in v.handle(m) if r[0] == "route"]
    assert sorted(r[1] for r in routes) == [1, 2, 3] and v.warnings == []
    assert sim["max_obstacle_depth"] == 0.0 and sim["arrived"]


def test_fake_mission_n_requires_cbba(monkeypatch):
    from swarm_viz import fake_mission as fk
    monkeypatch.setattr("sys.argv", ["fake_mission", "--n", "3"])
    with pytest.raises(SystemExit):
        fk.cli()
