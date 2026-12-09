"""ORCA statik engel kısıtı (A6.4, swarm_sim/avoidance.py) — uçuşsuz testler.

Kaynak: van den Berg vd. 2011 §5.4 (engel kısıtı hiç gevşetilmez, payın tamamı İHA'da, v_opt = 0).
Kararlar (kullanıcı, 9 Aralık 2026): kısıt yalnızca ORCA bir komşu yüzünden devredeyken eklenir;
τ_engel = v_max / a_max = 3 s; engel = gerçek poligon + İHA yarıçapı (UAV_RADIUS_M).

Benzetim modeli test_avoidance.py ile aynı (TEST AYARI): nokta İHA, dt = 0,1 s, tercih edilen hız hedefe
doğru (en fazla v_max, sqrt(2·a·d) ile yavaşlar), gerçek hız komutu en fazla a_max ivmeyle izler.
Engel girişi yalnızca ORCA DEVREDEYKEN ölçülür: ORCA bitince testteki "hedefe düz git" komutu engeli
bilmez (gerçek uçuşta bunu geçiş yolu planlayıcısı yapar; docs/cbba_plan.md "A6.4 kararları").
"""

import math
import random

import pytest

from swarm_core.params import A_MAX_MS2, AVOID_OBST_TIME_HORIZON_S, UAV_RADIUS_M, V_MAX_MS
from swarm_sim import avoidance as av

DT = 0.1


def box(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def signed_depth(p, poly):
    """> 0: merkezin engel içindeki derinliği; < 0: engele uzaklık (eksi)."""
    ring = av._ring(poly)
    d = min(math.dist(p, av._closest_on_segment(p, a, b)) for a, b in zip(ring, ring[1:] + ring[:1]))
    return d if av._inside(p, ring) else -d


def simulate(starts, goals, obstacles, use_obstacles=True, frozen=(False, False), t_max=80.0):
    """Döner: (ORCA devredeyken İHA-0'ın en derin engel girişi, en kısa yatay mesafe, son konumlar)."""
    p = [list(x) for x in starts]
    v = [[0.0, 0.0], [0.0, 0.0]]
    worst, d_min = -math.inf, math.inf
    for _ in range(int(t_max / DT)):
        cmds, act = [], []
        for i in (0, 1):
            if frozen[i]:
                cmds.append((0.0, 0.0))
                act.append(False)
                continue
            d = math.dist(p[i], goals[i])
            sp = min(V_MAX_MS, math.sqrt(2 * A_MAX_MS2 * d)) if d > 0.3 else 0.0
            pref = ((goals[i][0] - p[i][0]) / d * sp, (goals[i][1] - p[i][1]) / d * sp) if d > 1e-9 else (0.0, 0.0)
            j = 1 - i
            nv, a = av.avoid(tuple(p[i]), tuple(v[i]), 2.5, [(tuple(p[j]), tuple(v[j]), 2.5, not frozen[j])],
                             pref, DT, obstacles=obstacles if use_obstacles else ())
            cmds.append(nv)
            act.append(a)
        for i in (0, 1):
            dv = (cmds[i][0] - v[i][0], cmds[i][1] - v[i][1])
            n, lim = math.hypot(*dv), A_MAX_MS2 * DT
            if n > lim:
                dv = (dv[0] / n * lim, dv[1] / n * lim)
            v[i] = [v[i][0] + dv[0], v[i][1] + dv[1]]
            p[i] = [p[i][0] + v[i][0] * DT, p[i][1] + v[i][1] * DT]
        if act[0]:
            worst = max(worst, max(signed_depth(p[0], o) for o in obstacles))
        d_min = min(d_min, math.dist(p[0], p[1]))
    return worst, d_min, p


def test_obstacle_horizon_is_derived_from_motion_model():
    assert AVOID_OBST_TIME_HORIZON_S == pytest.approx(V_MAX_MS / A_MAX_MS2) == pytest.approx(3.0)


# (a) Engel yokken (ya da hepsi menzil dışındayken) davranış A6.2 ile birebir aynı
def test_no_obstacles_same_as_a62():
    rng = random.Random(4)
    far = [box(500, 500, 520, 520)]                     # d − r >= τ_engel · v_max: hiçbir kısıt üretmez
    for _ in range(300):
        p = (rng.uniform(-20, 20), rng.uniform(-20, 20))
        v = (rng.uniform(-3, 3), rng.uniform(-3, 3))
        nb = [((rng.uniform(-20, 20), rng.uniform(-20, 20)), (rng.uniform(-3, 3), rng.uniform(-3, 3)),
               rng.uniform(0, 8), rng.random() < 0.5)]
        pref = (rng.uniform(-3, 3), rng.uniform(-3, 3))
        base = av.avoid(p, v, 2.5, nb, pref, DT)
        assert av.avoid(p, v, 2.5, nb, pref, DT, obstacles=()) == base
        assert av.avoid(p, v, 2.5, nb, pref, DT, obstacles=far) == base
    assert av.obstacle_lines((0.0, 0.0), far) == []


def test_obstacle_ignored_when_orca_inactive():
    """Karar 1: komşu tehdit yoksa engel kısıtı eklenmez (şerit uçuşu engel kenarında kalabilir)."""
    wall = [box(0.0, -10.0, 10.0, 0.0)]                 # İHA tam kenarda, tercih edilen hız engele doğru
    nb = [((100.0, 100.0), (0.0, 0.0), 2.5, True)]
    out, active = av.avoid((5.0, 0.0), (0.0, 0.0), 2.5, nb, (0.0, -1.0), DT, obstacles=wall)
    assert not active and out == (0.0, -1.0)


# (b) İki İHA kafa kafaya; ORCA İHA-0'ı sağa (−y) iter, orada bir engel var
@pytest.mark.parametrize("wall_top", [-1.0, -2.0, -3.0])
def test_pushed_towards_obstacle_does_not_enter(wall_top):
    wall = [box(15.0, -30.0, 45.0, wall_top)]
    starts, goals = [(0.0, 0.0), (60.0, 0.0)], [(60.0, 0.0), (0.0, 0.0)]
    worst_off, d_off, _ = simulate(starts, goals, wall, use_obstacles=False)
    worst_on, d_on, _ = simulate(starts, goals, wall, use_obstacles=True)
    assert worst_off > 1.0                               # kısıt olmadan ORCA engelin içine itiyor
    assert worst_on < -(UAV_RADIUS_M - 0.05)             # kısıtla merkez engelden >= ~r uzakta kalıyor
    assert d_on >= 10.0                                  # İHA'lar arası güvenlik de korunuyor


# (c) Tercih edilen hız engele doğru; ORCA, engelin arkasındaki Hold'daki komşu yüzünden devrede
def test_stops_before_obstacle_edge():
    wall = [box(20.0, -10.0, 40.0, 10.0)]
    starts, goals = [(0.0, 0.0), (45.0, 0.0)], [(45.0, 0.0), (45.0, 0.0)]
    worst_off, _, _ = simulate(starts, goals, wall, use_obstacles=False, frozen=(False, True))
    worst_on, _, p = simulate(starts, goals, wall, use_obstacles=True, frozen=(False, True))
    assert worst_off > 1.0
    assert worst_on <= -(UAV_RADIUS_M - 0.01)            # kenardan r kadar önce duruyor
    assert p[0][0] == pytest.approx(20.0 - UAV_RADIUS_M, abs=0.05)


def test_constraint_never_forbids_stopping_and_never_pushes_out():
    """v = 0 her engel kısıtını sağlar (§5.4, v_opt = 0); kenara yapışıkken (d <= r) sınır 0."""
    wall = [box(0.0, -10.0, 10.0, 0.0)]
    for p in [(5.0, 0.0), (5.0, 0.2), (5.0, 3.0), (-0.3, 0.3), (12.0, -5.0)]:
        for point, d in av.obstacle_lines(p, wall):
            assert av._det(d, av._sub(point, (0.0, 0.0))) <= 1e-12
    # üst kenardan 0,2 m < r: o kenarın sınırı 0 (yaklaşamaz), aşağı hız yasak, yukarı (dışarı) serbest
    lines = av.obstacle_lines((5.0, 0.2), wall)
    top = [ln for ln in lines if math.hypot(*ln[0]) < 1e-12]
    assert top
    point, d = top[0]
    assert av._det(d, av._sub(point, (0.0, -0.5))) > 0.0     # aşağı: ihlal
    assert av._det(d, av._sub(point, (0.0, 0.5))) <= 0.0     # yukarı: izinli


def test_inside_obstacle_is_skipped():
    """Merkez engelin içindeyse (ölçülen takip hatası) o engel kısıt üretmez: kilitlenme olmasın."""
    assert av.obstacle_lines((5.0, -0.3), [box(0.0, -10.0, 10.0, 0.0)]) == []
