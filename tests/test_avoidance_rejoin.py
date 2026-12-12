"""ORCA'dan sonra rotaya dönüş (A6.5, swarm_sim/avoidance.py + fly_task.fly_to): uçuşsuz testler.

Sorun (A6.4 testinde görüldü): ORCA bitince İHA bulunduğu yerden sıradaki noktaya düz gidiyordu; bu düz gidiş
engellere bakmıyordu ve kafa kafaya testinde engelin köşesini kesiyordu. Çözüm: ORCA bitince düz gidiş kontrol
edilir; engele çarpıyorsa geçiş yolu planlayıcısı (engeller 0,92 m büyütülmüş, A6.3) ile engelden kaçan yol izlenir.

Benzetim modeli test_avoidance_obstacles.py ile aynı (TEST AYARI): nokta İHA, dt = 0,1 s, ivme en fazla a_max.
Burada engel girişi UÇUŞUN TAMAMINDA ölçülür (A6.4 testleri yalnızca ORCA devredeyken ölçüyordu).
"""

import asyncio
import math
from types import SimpleNamespace

import pytest

from swarm_core.environment import Environment
from swarm_core.params import A_MAX_MS2, OBSTACLE_INFLATE_M, UAV_RADIUS_M, V_MAX_MS
from swarm_sim import avoidance as av
from swarm_sim import fly_task

DT = 0.1
AREA = [(-20.0, -40.0), (80.0, -40.0), (80.0, 20.0), (-20.0, 20.0)]   # test ayarı: deney alanı


def box(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def depth(p, poly):
    """> 0: merkezin engel içindeki derinliği; < 0: engele uzaklık (eksi)."""
    ring = av._ring(poly)
    d = min(math.dist(p, av._closest_on_segment(p, a, b)) for a, b in zip(ring, ring[1:] + ring[:1]))
    return d if av._inside(p, ring) else -d


def env_for(obstacles):
    return Environment(AREA, obstacles, obstacle_inflate_m=OBSTACLE_INFLATE_M)


# ---------- 1) saf benzetim: kafa kafaya iki İHA, İHA-0 engele doğru itilir (A6.4 testi (b)) ----------
def head_on(wall, rejoin, t_max=80.0):
    """Döner: (uçuşun tamamında İHA-0'ın en derin engel girişi, son konumlar, dönüş yolu kullanıldı mı)."""
    starts, goals = [(0.0, 0.0), (60.0, 0.0)], [(60.0, 0.0), (0.0, 0.0)]
    env = env_for(wall) if rejoin else None
    p, v = [list(x) for x in starts], [[0.0, 0.0], [0.0, 0.0]]
    via, was_active, used, worst = [[], []], [False, False], False, -math.inf
    for _ in range(int(t_max / DT)):
        cmds = []
        for i in (0, 1):
            if via[i] and math.dist(p[i], via[i][0]) < 0.3:
                via[i].pop(0)
            g = via[i][0] if via[i] else goals[i]
            d = math.dist(p[i], g)
            sp = min(V_MAX_MS, math.sqrt(2 * A_MAX_MS2 * d)) if d > 0.3 else 0.0
            pref = ((g[0] - p[i][0]) / d * sp, (g[1] - p[i][1]) / d * sp) if d > 1e-9 else (0.0, 0.0)
            j = 1 - i
            nv, active = av.avoid(tuple(p[i]), tuple(v[i]), 2.5, [(tuple(p[j]), tuple(v[j]), 2.5, True)],
                                  pref, DT, obstacles=wall)
            if was_active[i] and not active and rejoin:          # ORCA az önce bitti
                via[i] = av.rejoin_waypoints(tuple(p[i]), goals[i], wall, env)
                used = used or bool(via[i])
            was_active[i] = active
            cmds.append(nv)
        for i in (0, 1):
            dv = (cmds[i][0] - v[i][0], cmds[i][1] - v[i][1])
            n, lim = math.hypot(*dv), A_MAX_MS2 * DT
            if n > lim:
                dv = (dv[0] / n * lim, dv[1] / n * lim)
            v[i] = [v[i][0] + dv[0], v[i][1] + dv[1]]
            p[i] = [p[i][0] + v[i][0] * DT, p[i][1] + v[i][1] * DT]
        worst = max(worst, max(depth(p[0], o) for o in wall))
    return worst, p, used


@pytest.mark.parametrize("wall_top", [-1.0, -2.0])
def test_corner_cut_after_orca_is_fixed(wall_top):
    wall = [box(15.0, -30.0, 45.0, wall_top)]
    worst_old, _, _ = head_on(wall, rejoin=False)
    worst_new, p, used = head_on(wall, rejoin=True)
    assert worst_old > 0.4                                # eski: düz dönüş engelin içine giriyor (köşe kesme)
    assert used                                           # dönüş yolu gerçekten devreye girdi
    assert worst_new <= -(UAV_RADIUS_M - 0.05)            # yeni: merkez engelden en az ~r uzakta
    assert math.dist(p[0], (60.0, 0.0)) < 0.5             # hedefe yine varıyor
    assert math.dist(p[1], (0.0, 0.0)) < 0.5


def test_safe_straight_return_is_unchanged():
    """Engel uzaksa ORCA sonrası dönüş eskisi gibi düz: aynı yörünge, aynı sonuç."""
    wall = [box(15.0, -30.0, 45.0, -6.0)]
    old = head_on(wall, rejoin=False)
    new = head_on(wall, rejoin=True)
    assert not new[2]
    assert new[0] == old[0] and new[1] == old[1]


def test_rejoin_waypoints_unit():
    wall = [box(10.0, -10.0, 20.0, 0.0)]
    env = env_for(wall)
    assert av.rejoin_waypoints((0.0, 5.0), (30.0, 5.0), wall, env) == []        # düz yol açık
    assert av.rejoin_waypoints((5.0, -1.0), (25.0, 1.0), wall, None) == []      # ortam yok: eski davranış
    assert av.rejoin_waypoints((5.0, -1.0), (25.0, 1.0), [], env) == []         # engel yok
    via = av.rejoin_waypoints((5.0, -1.0), (25.0, 1.0), wall, env)
    assert via                                                                   # köşeden dolaşır
    path = [(5.0, -1.0)] + via + [(25.0, 1.0)]
    assert all(av.straight_is_clear(a, b, wall) for a, b in zip(path, path[1:]))


# ---------- 2) fly_to üzerinde: sahte PX4 (nokta İHA) ----------
class FakeDrone:
    """Sahte telemetri + offboard. Hız komutu a_max ile izlenir; konum komutunda hedefe yavaşça yaklaşır."""

    def __init__(self, x, y):
        self.p, self.v = [y, x], [0.0, 0.0]                 # NED: north = y, east = x
        self.mode, self.cmd = "vel", (0.0, 0.0)
        self.commands, self.track = [], []

    async def position_velocity_ned(self):
        return SimpleNamespace(position=SimpleNamespace(north_m=self.p[0], east_m=self.p[1], down_m=-2.5),
                               velocity=SimpleNamespace(north_m_s=self.v[0], east_m_s=self.v[1], down_m_s=0.0))

    async def set_velocity_ned(self, sp):
        self.mode, self.cmd = "vel", (sp.north_m_s, sp.east_m_s)
        self.commands.append(("vel", round(sp.north_m_s, 9), round(sp.east_m_s, 9)))

    async def set_position_ned(self, sp):
        self.mode, self.cmd = "pos", (sp.north_m, sp.east_m)
        self.commands.append(("pos", round(sp.north_m, 9), round(sp.east_m, 9)))

    def step(self, dt):
        if self.mode == "vel":
            want = self.cmd
        else:
            want = ((self.cmd[0] - self.p[0]) * 1.0, (self.cmd[1] - self.p[1]) * 1.0)
        dv = (want[0] - self.v[0], want[1] - self.v[1])
        n, lim = math.hypot(*dv), A_MAX_MS2 * dt
        if n > lim:
            dv = (dv[0] / n * lim, dv[1] / n * lim)
        self.v = [self.v[0] + dv[0], self.v[1] + dv[1]]
        self.p = [self.p[0] + self.v[0] * dt, self.p[1] + self.v[1] * dt]
        self.track.append((self.p[1], self.p[0]))            # veri seti (x, y)


def run_fly_to(monkeypatch, drone, offboard, goal):
    async def fake_sleep(dt):
        drone.step(dt)

    monkeypatch.setattr(fly_task.asyncio, "sleep", fake_sleep)
    monkeypatch.setattr("builtins.print", lambda *a, **k: None)
    frame = fly_task.LocalFrame(0.0, 0.0, 0.0, 0.0)
    coro = fly_task.fly_to(offboard, drone, frame, frame.to_ned(*goal), -2.5, 0.0)
    asyncio.new_event_loop().run_until_complete(coro)
    return frame


def avoiding(drone, wall, env, enabled=True):
    frame = fly_task.LocalFrame(0.0, 0.0, 0.0, 0.0)
    return av.AvoidingOffboard(drone, drone, frame, 1, av.Board(), DT, fly_task.VelocityNedYaw,
                               enabled=enabled, obstacles=wall, env=env)


def test_without_orca_flight_is_unchanged(monkeypatch):
    """ORCA hiç devreye girmezse (komşu yok / katman kapalı) fly_to'nun komutları birebir aynı."""
    wall = [box(10.0, -10.0, 20.0, 0.0)]
    start, goal = (5.0, 3.0), (30.0, 3.0)
    base = FakeDrone(*start)
    run_fly_to(monkeypatch, base, base, goal)                                    # çıplak offboard
    for enabled in (True, False):
        d = FakeDrone(*start)
        off = avoiding(d, wall, env_for(wall), enabled=enabled)
        run_fly_to(monkeypatch, d, off, goal)
        assert d.commands == base.commands
        assert not off.needs_rejoin and off.activations == 0


def test_fly_to_follows_rejoin_path(monkeypatch):
    """ORCA az önce bitmiş gibi bayrak kurulu; düz yol engelin köşesini kesiyor -> fly_to köşeden dolaşır."""
    wall = [box(10.0, -10.0, 20.0, 0.0)]
    start, goal = (5.0, -1.0), (25.0, 1.0)
    assert not av.straight_is_clear(start, goal, wall)

    old = FakeDrone(*start)                                                      # eski davranış: ortam yok
    off_old = avoiding(old, wall, None)
    off_old.needs_rejoin = True
    run_fly_to(monkeypatch, old, off_old, goal)
    assert max(depth(q, wall[0]) for q in old.track) > 0.4

    new = FakeDrone(*start)
    off_new = avoiding(new, wall, env_for(wall))
    off_new.needs_rejoin = True
    run_fly_to(monkeypatch, new, off_new, goal)
    assert not off_new.needs_rejoin
    assert max(depth(q, wall[0]) for q in new.track) <= -(UAV_RADIUS_M - 0.05)
    assert math.dist(new.track[-1], goal) < fly_task.ARRIVAL_TOLERANCE_M
