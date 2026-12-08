"""Gerçek zamanlı çarpışma önleme (swarm_sim/avoidance.py, ORCA) — uçuşsuz testler (A6.2).

Benzetim modeli (test ayarı): iki nokta İHA, dt = 0,1 s (uçuş döngüsü 10 Hz). Her adımda:
  tercih edilen hız = hedefe doğru, en fazla v_max = 3 m/s, hedefe yaklaşırken sqrt(2·a·d) ile yavaşlar
  (fly_task.fly_to ile aynı kural); ORCA bunu düzeltir; gerçek hız komutu en fazla a_max = 1 m/s²
  ivmeyle izler (Grøntved vd. 2023 hız rampası; PX4'ün takip gecikmesini kabaca temsil eder).
Eşik: params.SIM_MIN_SEPARATION_M = 10 m (bizim seçimimiz). ORCA bileşik yarıçapı 2·5,5 = 11 m.
"""

import asyncio
import math
from collections import deque
from types import SimpleNamespace as NS

import pytest

from swarm_core.params import (A_MAX_MS2, AVOID_RADIUS_M, SIM_MIN_SEPARATION_M, V_MAX_MS)
from swarm_sim import avoidance as av

DT = 0.1


def simulate(starts, goals, alts=(2.5, 2.5), on=True, delay_steps=0, cooperative=(True, True),
             frozen=(False, False), t_max=120.0):
    """Döner: (en kısa 3B mesafe, hedeflere kalan mesafeler, kaçınma etkin adım sayıları)."""
    p = [list(x) for x in starts]
    v = [[0.0, 0.0], [0.0, 0.0]]
    hist = deque(maxlen=delay_steps + 1)
    d_min, active = math.inf, [0, 0]
    for _ in range(int(t_max / DT)):
        hist.append(([tuple(x) for x in p], [tuple(x) for x in v]))
        old_p, old_v = hist[0]                       # komşu bilgisi delay_steps adım eski (telemetri gecikmesi)
        cmds = []
        for i in (0, 1):
            if frozen[i]:
                cmds.append((0.0, 0.0))
                continue
            d = math.dist(p[i], goals[i])
            sp = min(V_MAX_MS, math.sqrt(2 * A_MAX_MS2 * d)) if d > 0.3 else 0.0
            pref = ((goals[i][0] - p[i][0]) / d * sp, (goals[i][1] - p[i][1]) / d * sp) if d > 1e-9 else (0.0, 0.0)
            j = 1 - i
            if on:
                nv, a = av.avoid(tuple(p[i]), tuple(v[i]), alts[i], [(old_p[j], old_v[j], alts[j], cooperative[j])],
                                 pref, DT)
                active[i] += a
            else:
                nv = pref
            cmds.append(nv)
        for i in (0, 1):
            dv = (cmds[i][0] - v[i][0], cmds[i][1] - v[i][1])
            n, lim = math.hypot(*dv), A_MAX_MS2 * DT
            if n > lim:
                dv = (dv[0] / n * lim, dv[1] / n * lim)
            v[i] = [v[i][0] + dv[0], v[i][1] + dv[1]]
            p[i] = [p[i][0] + v[i][0] * DT, p[i][1] + v[i][1] * DT]
        d_min = min(d_min, math.hypot(math.dist(p[0], p[1]), alts[0] - alts[1]))
    return d_min, [math.dist(p[i], goals[i]) for i in (0, 1)], active


HEAD_ON = ([(0.0, 0.0), (60.0, 0.0)], [(60.0, 0.0), (0.0, 0.0)])


def test_head_on_same_altitude_without_avoidance_collides():
    """Kontrol: kaçınma olmadan iki İHA aynı noktadan geçer (en kısa mesafe ~0)."""
    d_min, _, _ = simulate(*HEAD_ON, on=False)
    assert d_min < 1.0


def test_head_on_same_altitude_with_orca_stays_above_threshold():
    """ASIL TEST: aynı irtifa (2,5 m), kafa kafaya 60 m. ORCA ile en kısa mesafe eşiğin (10 m) üstünde,
    iki İHA da hedefine ulaşıyor (kilitlenme yok), kaçınma gerçekten devreye girdi."""
    d_min, left, active = simulate(*HEAD_ON)
    assert d_min >= SIM_MIN_SEPARATION_M
    assert d_min == pytest.approx(2 * AVOID_RADIUS_M, abs=0.05)       # ORCA sınırında: 11,0 m
    assert all(x < 0.5 for x in left)
    assert all(a > 0 for a in active)


def test_perpendicular_crossing():
    d_min, left, _ = simulate([(-30.0, 0.0), (0.0, -30.0)], [(30.0, 0.0), (0.0, 30.0)])
    assert d_min >= SIM_MIN_SEPARATION_M and all(x < 0.5 for x in left)
    assert simulate([(-30.0, 0.0), (0.0, -30.0)], [(30.0, 0.0), (0.0, 30.0)], on=False)[0] < 1.0


@pytest.mark.parametrize("delay_steps", [2, 5])
def test_telemetry_delay(delay_steps):
    """Komşu bilgisi 0,2 / 0,5 s gecikmeli gelse de eşik korunuyor (1 m pay)."""
    for scen in (HEAD_ON, ([(-30.0, 0.0), (0.0, -30.0)], [(30.0, 0.0), (0.0, 30.0)])):
        assert simulate(*scen, delay_steps=delay_steps)[0] >= SIM_MIN_SEPARATION_M


def test_non_cooperative_hovering_neighbour():
    """Görevini bitirip Hold'da bekleyen İHA (kaçınmıyor) yolun ortasında: diğeri tam sorumluluk alır."""
    starts, goals = [(0.0, 0.0), (30.0, 0.0)], [(60.0, 0.0), (30.0, 0.0)]
    d_min, left, _ = simulate(starts, goals, cooperative=(True, False), frozen=(False, True))
    assert d_min >= SIM_MIN_SEPARATION_M and left[0] < 0.5


def test_altitude_layer_reduces_or_removes_interaction():
    """İrtifa ayrımı ek katman: dz = 5 m -> yatay bileşik yarıçap sqrt(11² − 5²) = 9,80 m;
    dz >= 11 m -> komşu yok sayılır."""
    assert av.horizontal_radius(11.0, 5.0) == pytest.approx(math.sqrt(96), abs=1e-9)
    assert av.horizontal_radius(11.0, 11.0) is None
    d_min, left, _ = simulate(*HEAD_ON, alts=(2.5, 7.5))
    assert d_min >= SIM_MIN_SEPARATION_M and all(x < 0.5 for x in left)
    assert simulate(*HEAD_ON, alts=(2.5, 14.0))[2] == [0, 0]         # kaçınma hiç gerekmedi


def test_no_threat_keeps_preferred_velocity():
    """Komşu uzakta ve uzaklaşıyor: hız aynen kalır, İHA rotasında."""
    v, active = av.avoid((0.0, 0.0), (3.0, 0.0), 2.5, [((-50.0, 0.0), (-3.0, 0.0), 2.5)], (3.0, 0.0), DT)
    assert v == (3.0, 0.0) and active is False


def test_avoiding_offboard_layer():
    """Katman: hız komutunu ORCA'dan geçirir (NED <-> veri seti), konum komutunu aynen geçirir."""
    sent = []

    class Off:
        async def set_velocity_ned(self, sp):
            sent.append(("vel", sp))

        async def set_position_ned(self, sp):
            sent.append(("pos", sp))

    class Tel:
        async def position_velocity_ned(self):
            return NS(position=NS(north_m=0.0, east_m=0.0, down_m=-2.5), velocity=NS(north_m_s=0.0, east_m_s=3.0))

    class Frame:
        def to_dataset(self, n, e):
            return (e, n)

    Vel = lambda n, e, d, y: NS(north_m_s=n, east_m_s=e, down_m_s=d, yaw_deg=y)
    board = av.Board()
    board.update(2, (20.0, 0.0), (-3.0, 0.0), 2.5)                     # karşıdan geliyor
    board.set_cooperative(2, True)
    off = av.AvoidingOffboard(Off(), Tel(), Frame(), 1, board, DT, Vel)
    asyncio.run(off.set_velocity_ned(Vel(0.0, 3.0, 0.0, 90.0)))
    kind, sp = sent[-1]
    assert kind == "vel" and off.active and off.activations == 1
    assert (sp.north_m_s, sp.east_m_s) != (0.0, 3.0) and sp.down_m_s == 0.0 and sp.yaw_deg == 90.0
    asyncio.run(off.set_position_ned("P"))
    assert sent[-1] == ("pos", "P")
    off.enabled = False
    asyncio.run(off.set_velocity_ned(Vel(0.0, 3.0, 0.0, 90.0)))
    assert (sent[-1][1].north_m_s, sent[-1][1].east_m_s) == (0.0, 3.0)


def test_board_cooperative_flag():
    b = av.Board()
    b.update(1, (0, 0), (0, 0), 2.5)
    b.update(2, (1, 1), (0, 0), 7.5)
    assert b.others(1) == [((1, 1), (0, 0), 7.5, False)]               # bilinmiyorsa kaçınmıyor say
    b.set_cooperative(2, True)
    assert b.others(1)[0][3] is True
