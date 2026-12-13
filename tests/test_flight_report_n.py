"""A8.5: tools.flight_report N İHA ve formasyon aşaması (sentetik kayıtla, PX4 olmadan)."""

import math

import numpy as np
import pytest
from shapely.geometry import LineString

from swarm_sim import cbba_assign
from swarm_sim.flight_log import FlightLog, Px4Clock, read_events
from swarm_sim.fly_multi import cbba_task_lists, start_points
from tools import flight_report as fr

SCENARIO = "scenarios/AC10_0000.json"
EIGHT = [1, 2, 3, 4, 25, 44, 43, 41]
T_ARM, T_FORM, T_ASM, T_SWITCH = 100.0, 102.0, 105.0, 120.0
SPEED, DT = 3.0, 0.05


def _walk(points, t_start, speed=SPEED, dt=DT):
    line = LineString(points)
    n = max(2, int(line.length / (speed * dt)) + 1)
    xy = np.array([line.interpolate(min(i * speed * dt, line.length)).coords[0] for i in range(n)])
    return t_start + np.arange(n) * dt, xy


def synthetic_formation_flight(tmp_path):
    """3 İHA: kalkış -> düz gidiş dağılma noktasına (formasyon) -> CBBA rotası. Olaylar fly_multi gibi yazılır."""
    lists, revs, fplan = cbba_task_lists(SCENARIO, EIGHT, "corrected", 1200.0, formation=True, n=3)
    depots = start_points(SCENARIO, 3)
    info = {"scenario": SCENARIO, "source": "cbba", "mode": "corrected",
            "assignment": {str(u): l for u, l in zip((1, 2, 3), lists)},
            "reversed": {str(u): r for u, r in zip((1, 2, 3), revs)},
            "start": {str(u): list(d) for u, d in zip((1, 2, 3), depots)},
            "alt_offset_m": {"1": 0.0, "2": 5.0, "3": 10.0}, "obstacle_inflate_m": 0.92,
            "formation": True, "formation_plan": {"entry": list(fplan["entry"]),
                                                  "starts": [list(p) for p in fplan["starts"]]}}
    disp = {u: tuple(p) for u, p in zip((1, 2, 3), fplan["starts"])}
    routes = cbba_assign.planned_routes(SCENARIO, {u: l for u, l in zip((1, 2, 3), lists)}, disp,
                                        {u: r for u, r in zip((1, 2, 3), revs)}, inflate_m=0.92)
    # formasyon gidişi: herkes engelden kaçan yolla (fly_task.transit_waypoints, 0,92 m pay) dağılma noktasına,
    # aynı sürede (en uzun yol / v)
    from swarm_sim.fly_task import transit_waypoints
    env = cbba_assign.flight_environment(SCENARIO, 0.92)
    legs = {u: [tuple(depots[u - 1])] + transit_waypoints(env, tuple(depots[u - 1]), disp[u])[0] for u in (1, 2, 3)}
    T = max(LineString(legs[u]).length for u in (1, 2, 3)) / SPEED
    tracks, t_mission = {}, T_ASM + T
    for u in (1, 2, 3):
        alt = 2.5 + 5.0 * (u - 1)
        n_f = int(T / DT) + 1
        tf = T_ASM + np.arange(n_f) * DT
        line = LineString(legs[u])
        xy_f = np.array([line.interpolate(k, normalized=True).coords[0] for k in np.linspace(0.0, 1.0, n_f)])
        tm, xy_m = _walk(routes[u], t_mission + DT)
        t = np.concatenate([[T_ARM - 3.0, T_ARM - 1.0, T_ARM], [T_FORM], tf, tm, [tm[-1] + 2.0]])
        xy = np.vstack([[depots[u - 1]] * 4, xy_f, xy_m, [xy_m[-1]]])
        a = np.concatenate([[0.0] * 3, [alt] * (1 + n_f + len(tm)), [0.0]])
        tracks[u] = {"t": t, "x": xy[:, 0], "y": xy[:, 1], "alt": a, "t_arm": T_ARM, "t_disarm": t[-1],
                     "t_mission_end": tm[-1]}
    log = FlightLog(root=tmp_path, stamp="s3")
    c = Px4Clock()
    c.update(int(T_ARM * 1e6), mono=0.0)
    mono = lambda t: t - T_ARM                                       # noqa: E731
    for u in (1, 2, 3):
        log.event(u, "armed", c, mono=0.0)
        log.event(u, "formation_start", c, depots[u - 1], mono=mono(T_FORM))
    log.event(1, "formation_mode", c, depots[0], mono=mono(T_FORM + 0.5), value="yan")
    log.event(1, "formation_assembled", c, depots[0], mono=mono(T_ASM))
    log.event(1, "formation_mode", c, (20.0, 30.0), mono=mono(T_SWITCH), value="sira")
    for u in (2, 3):                       # hata: kurulumda < 1, değişimde 20 m'ye sıçrar, ~10 s'de iner
        for k in range(int(T) + 1):
            t = T_ASM + k
            e = 0.4 if t < T_SWITCH else max(0.3, 20.0 * math.exp(-(t - T_SWITCH) / 3.0))
            log.event(u, "formation_err", c, mono=mono(t), value=float(e + 0.1 * (u - 2)))
    for u in (1, 2, 3):
        log.event(u, "formation_end", c, disp[u], mono=mono(t_mission))
        log.event(u, "mission_start", c, mono=mono(t_mission))
        log.event(u, "mission_end", c, mono=mono(tracks[u]["t_mission_end"]))
    return info, tracks, read_events(log.csv_path)


@pytest.fixture(scope="module")
def flight(tmp_path_factory):
    info, tracks, events = synthetic_formation_flight(tmp_path_factory.mktemp("f3"))
    return info, tracks, events, fr.analyse(info, tracks, events)


def test_three_uavs_pairs_and_per_uav(flight):
    info, tracks, events, res = flight
    assert sorted(res["pairs"]) == [(1, 2), (1, 3), (2, 3)]
    assert set(res["uav"]) == {1, 2, 3}
    for u in (1, 2, 3):
        r = res["uav"][u]
        assert r["flown"]["len_over_0.25_m"] == 0.0
        assert r["track"]["max"] < 0.05            # yalnızca görev aşaması: rota dağılma noktasından, birebir izlendi
    assert res["route_starts"][2] == tuple(info["formation_plan"]["starts"][1])
    assert res["sep"] is res["pairs"][(1, 2)]["sep"]                        # 2 İHA anahtarı korunur


def test_formation_section(flight):
    info, tracks, events, res = flight
    f = res["formation"]
    assert f["leader"] == 1 and f["t_assembled"] == pytest.approx(T_ASM)
    assert [m for _, m, _ in f["modes"]] == ["yan", "sira"]
    for u in (2, 3):
        r = f["followers"][u]
        assert r["max"] == pytest.approx(20.0 + 0.1 * (u - 2))             # değişim anındaki sıçrama
        assert r["steady_max"] < 1.0                                       # değişim dışı < 1 m
    assert set(f["pair_min"]) == {(1, 2), (1, 3), (2, 3)}
    text = fr.fmt_report(res, info, {u: (f"{u}.ulg", "x") for u in tracks})
    assert "Formasyon asamasi (lider IHA-1)" in text and "tek sira (20.0, 30.0)" in text
    assert "IHA-2 / IHA-3 arasi mesafe" in text and "Iki IHA arasi mesafe" not in text
    assert "kurulum 2.0-5.0. s (3.0 s)" in text


def test_three_uav_figures(flight, tmp_path):
    info, tracks, events, res = flight
    for fn, name in ((lambda p: fr.plot_top(res, tracks, p, "t"), "top"),
                     (lambda p: fr.plot_distance(res, p, "t"), "dist"),
                     (lambda p: fr.plot_formation(res, p, "t"), "form")):
        fn(tmp_path / f"{name}.png")
        assert (tmp_path / f"{name}.png").stat().st_size > 10_000
    assert fr.uav_color(3) == "#d6458f" and fr.uav_color(9) == fr.UAV_FALLBACK_COLOR


def test_old_logs_without_formation_or_value_column(tmp_path):
    """Eski kayıt (value sütunu yok) okunur; formasyon olayı yoksa formasyon bölümü yok."""
    p = tmp_path / "orca_events.csv"
    p.write_text("uav,event,px4_time_s,mono_s,wall_time,x,y,alt\n1,armed,100.000,0.000,w,,,\n")
    ev = read_events(p)
    assert ev[0]["value"] is None
    assert fr.formation_analysis(ev, {"pairs": {}}, {1: 100.0}) is None


def test_ulogs_argument_count(tmp_path):
    import json
    (tmp_path / "run.json").write_text(json.dumps({"scenario": SCENARIO, "start": {"1": [0, 0], "2": [0, 3],
                                                                                  "3": [0, 6]}}))
    with pytest.raises(SystemExit):
        fr.main([str(tmp_path), "--ulogs", "a.ulg", "b.ulg"])
    with pytest.raises(SystemExit):
        fr.main([str(tmp_path), "--ulogs", "a.ulg", "b.ulg", "c.ulg", "--ulog1", "a.ulg"])


def test_penetration_detects_straight_transit():
    """Ölçüm boş değil: engelden kaçmayan düz gidiş (kalkış -> dağılma noktası) engel girişi olarak yakalanır."""
    from shapely.geometry import Polygon

    from swarm_core.dataset import load_obstacles
    obst = [Polygon(o) for o in load_obstacles(SCENARIO)]
    x, y = fr.densify([(0.0, 0.0), (38.62, 59.69)])
    assert fr.penetration(x, y, obst)["len_over_0.25_m"] > 5.0
