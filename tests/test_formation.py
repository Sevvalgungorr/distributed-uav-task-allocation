"""Formasyon (A8.2, swarm_sim/formation.py + formation_flight.py): uçuşsuz testler.

Benzetim modeli (TEST AYARI): nokta İHA, dt = 0,1 s, ivme en fazla a_max, irtifa katmanları 2,5 m + 5 m·i (A6.1),
mesaj gecikmesi 1 adım. Kalkış (0, 3i) (params.SIM_START_SPACING_M).
"""

import asyncio
import contextvars
import math
from types import SimpleNamespace

import pytest

from swarm_core.dataset import load_boundary, load_obstacles
from swarm_core.environment import Environment
from swarm_core.params import (
    A_MAX_MS2,
    FORMATION_OFFSET_M,
    FORMATION_READY_ERROR_M,
    LEADER_HEARTBEAT_TIMEOUT_S,
    OBSTACLE_INFLATE_M,
    SIM_MIN_SEPARATION_M,
)
from swarm_sim import avoidance, fly_task, formation_flight
from swarm_sim import formation as fm

SCENARIO = "scenarios/AC10_0000.json"
OPEN_ENTRY = (60.0, 80.0)                      # test ayarı: engelsiz alanda giriş noktası
AC10_ENTRY = (26.12795, 64.7871)               # 8 görevlik CBBA örneğinin girişi: görev 25 başı + görev 1 (ters) başı
# (A8.2'de tabloda (30.76, 67.5) kullanılmıştı: görev 1 yerine görev 2 alınmış, hatalı hesap; A8.2b'de düzeltildi.)


def starts(n):
    return [(0.0, 3.0 * i) for i in range(n)]


# ---------- geometri ve kurallar ----------
def test_slots_side_by_side_and_v():
    assert fm.slots(1) == [(0.0, -FORMATION_OFFSET_M)]                     # 2 İHA: yan yana (sağ)
    for n in (2, 3, 4, 5):
        s = fm.slots(n)
        assert math.hypot(*s[0]) == pytest.approx(FORMATION_OFFSET_M)       # ilk sıra 15 m
        pts = [(0.0, 0.0)] + s
        d_min = min(math.dist(a, b) for i, a in enumerate(pts) for b in pts[i + 1:])
        assert d_min >= FORMATION_OFFSET_M - 1e-9                           # formasyonda ayrılma kuralı sıfır


def test_layer2_is_zero_in_perfect_formation():
    psi, vl = 0.7, (1.5, 2.0)
    slot_of = fm.assign_slots(0, {0, 1, 2})
    pos = fm.desired_positions(0, {0: ((10.0, 10.0), vl, 2.5)}, psi, slot_of)
    states = {u: (pos[u], vl, 2.5 + 5 * u) for u in (0, 1, 2)}
    for u in (1, 2):
        v, err = fm.follower_velocity(u, 0, states, psi, slot_of)
        assert err == pytest.approx(0.0, abs=1e-9)
        assert v == pytest.approx(vl)                                       # yalnızca liderin hızı


def test_reynolds_rules_single_neighbour():
    desired = {0: (0.0, 0.0), 1: (0.0, -15.0)}
    # ayrılma: komşu 5 m (ofsetten yakın) -> uzaklaş
    st = {0: ((0.0, 0.0), (0.0, 0.0), 2.5), 1: ((0.0, -5.0), (0.0, 0.0), 7.5)}
    sep, ali, coh = fm.reynolds(1, st, desired)
    assert sep[1] < 0 and abs(sep[0]) < 1e-9
    # hizalanma: komşu kuzeye gidiyor -> kuzey bileşeni
    st = {0: ((0.0, 0.0), (0.0, 2.0), 2.5), 1: ((0.0, -15.0), (0.0, 0.0), 7.5)}
    sep, ali, coh = fm.reynolds(1, st, desired)
    assert sep == (0.0, 0.0) and ali == pytest.approx((0.0, 2.0))
    # bir arada kalma: formasyondaki yerinden 5 m uzak -> o yöne (asıl Reynolds gibi ortalamaya değil)
    st = {0: ((0.0, 0.0), (0.0, 0.0), 2.5), 1: ((0.0, -20.0), (0.0, 0.0), 7.5)}
    sep, ali, coh = fm.reynolds(1, st, desired)
    assert coh[1] > 0 and coh[1] == pytest.approx(0.5 * 5.0)
    # komşuluk yarıçapı (30 m) dışında hiçbir kural yok
    st = {0: ((0.0, 0.0), (0.0, 2.0), 2.5), 1: ((0.0, -40.0), (0.0, 0.0), 7.5)}
    assert fm.reynolds(1, st, desired) == ((0.0, 0.0), (0.0, 0.0), (0.0, 0.0))


def test_slot_assignment_keeps_side_after_leader_change():
    """Lider düşünce takipçi yeni liderin önünden karşıya geçmesin: ayna şablonu da denenir."""
    psi = math.pi / 2                                       # kuzeye
    pos = {1: (0.0, 0.0), 2: (-10.0, 0.0)}                  # 2, yeni liderin (1) solunda
    d = fm.assign_slots(1, {1, 2}, pos, psi)[2]
    assert fm.slot_position(pos[1], psi, d)[0] < 0          # yine solda


# ---------- uçuşsuz benzetim: açık alan ----------
@pytest.mark.parametrize("n", [2, 3, 4])
def test_open_field_formation(n):
    m = fm.simulate(starts(n), OPEN_ENTRY)
    assert m["arrived"] and m["leaders"] == [(1.1, 0)]                      # İHA-1 lider (küçük numara)
    assert m["max_err"] < FORMATION_READY_ERROR_M + 0.05                   # gidiş boyunca hata ~< 1 m
    assert m["final_err"] < 0.5
    assert m["min_dist_3d_transit"] >= SIM_MIN_SEPARATION_M + 4.0          # formasyonda ~15 m
    assert m["min_dist_3d"] >= 5.8                                         # kalkış aralığından yakına gelinmez


def test_orca_interaction_open_field():
    """Gidişte formasyon ofseti (15 m) ORCA'nın yatay mesafesinin (dz = 5 m'de ~9,8 m) dışında: ORCA nadiren
    devrede. Kurulumda (kalkış aralığı 3 m) devrede."""
    m = fm.simulate(starts(3), OPEN_ENTRY)
    assert sum(m["orca_steps"].values()) > 0
    assert sum(m["orca_steps_transit"].values()) <= 0.02 * m["steps_transit"] * 3


def test_orca_wins_over_unsafe_formation(monkeypatch):
    """Formasyon ORCA mesafesinin içinde bir yer isterse (ofset 6 m) ORCA baskın: mesafe korunur, kurulum bitmez."""
    orig = fm.slots
    monkeypatch.setattr(fm, "slots", lambda n, offset=6.0: orig(n, 6.0))
    m = fm.simulate(starts(2), OPEN_ENTRY, t_max=60.0)
    assert not m["arrived"] and "kurulum" not in m["phase_t"]             # formasyon kurulamadı
    assert m["min_dist_3d"] >= 5.8                                         # kalkış aralığından yakına gelinmedi
    assert sum(m["orca_steps"].values()) > 0.5 * 600                       # ORCA sürekli devrede


def test_leader_drop_new_leader_and_reform():
    m = fm.simulate(starts(3), OPEN_ENTRY, kill_leader_at=10.0)
    (t0, l0), (t1, l1) = m["leaders"]
    assert (l0, l1) == (0, 1)
    kill_t = m["phase_t"]["kurulum"] + 10.0
    assert LEADER_HEARTBEAT_TIMEOUT_S - 1.0 <= t1 - kill_t <= LEADER_HEARTBEAT_TIMEOUT_S + 1.5
    assert m["arrived"] and m["final_leader"] == 1 and m["final_err"] < 2.0
    assert m["min_dist_3d_transit"] >= SIM_MIN_SEPARATION_M


# ---------- AC10 (engelli): güvenlik korunuyor, formasyon engel yanında bozulabiliyor ----------
@pytest.fixture(scope="module")
def ac10():
    obst = load_obstacles(SCENARIO)
    return Environment(load_boundary(SCENARIO), obst, obstacle_inflate_m=OBSTACLE_INFLATE_M), obst


@pytest.mark.parametrize("n", [2, 3])
def test_ac10_safety_with_obstacles(ac10, n):
    env, obst = ac10
    m = fm.simulate(starts(n), AC10_ENTRY, env=env, obstacles=obst)      # 8 görevlik CBBA örneğinin girişi
    assert m["arrived"]
    assert m["max_obstacle_depth"] == 0.0                                 # hiçbir İHA engelin içine girmedi
    assert m["min_dist_3d_transit"] >= SIM_MIN_SEPARATION_M


def test_leader_path_from_outside_area(ac10):
    env, _ = ac10
    path = fm.leader_path(env, (0.0, -0.66), (30.76, 67.5))               # kalkışta ORCA alanın dışına itmişti
    assert env.boundary.contains(__import__("shapely.geometry", fromlist=["Point"]).Point(path[0]))
    assert path[-1] == (30.76, 67.5)


# ---------- uçuş tarafı: formation_flight sahte PX4 ile uçtan uca ----------
_current = contextvars.ContextVar("drone")


class FakeDrone:
    """Sahte telemetri + offboard (yerel NED, kalkış noktası orijin)."""

    def __init__(self, sid, start, down):
        self.sid, self.start = sid, start
        self.n = self.e = 0.0
        self.d = down
        self.vn = self.ve = 0.0
        self.mode, self.cmd = "vel", (0.0, 0.0)

    async def position_velocity_ned(self):
        return SimpleNamespace(position=SimpleNamespace(north_m=self.n, east_m=self.e, down_m=self.d),
                               velocity=SimpleNamespace(north_m_s=self.vn, east_m_s=self.ve, down_m_s=0.0))

    async def set_velocity_ned(self, sp):
        self.mode, self.cmd = "vel", (sp.north_m_s, sp.east_m_s)

    async def set_position_ned(self, sp):
        self.mode, self.cmd = "pos", (sp.north_m, sp.east_m)

    def step(self, dt):
        want = self.cmd if self.mode == "vel" else (self.cmd[0] - self.n, self.cmd[1] - self.e)
        dn, de = want[0] - self.vn, want[1] - self.ve
        k, lim = math.hypot(dn, de), A_MAX_MS2 * dt
        if k > lim:
            dn, de = dn / k * lim, de / k * lim
        self.vn, self.ve = self.vn + dn, self.ve + de
        self.n, self.e = self.n + self.vn * dt, self.e + self.ve * dt

    def dataset(self):
        return (self.e + self.start[0], self.n + self.start[1])


@pytest.mark.parametrize("n", [2, 3])                                 # A8.3: 3 İHA'da V şekli
def test_formation_flight_end_to_end_fake_px4(monkeypatch, n):
    real_sleep = asyncio.sleep
    board = avoidance.Board()
    sids = tuple(range(1, n + 1))
    drones = {sid: FakeDrone(sid, s, -2.5 - 5.0 * k) for k, (sid, s) in enumerate(zip(sids, starts(n)))}
    clock = {"t": 0.0}
    track = {"min3d": math.inf, "max_err": 0.0}

    async def fake_sleep(dt):
        dr = _current.get(None)
        if dr is None:                                     # seçim döngüsü: saati ilerletir
            clock["t"] += dt
        else:
            dr.step(dt)
            board.update(dr.sid, dr.dataset(), (dr.ve, dr.vn), -dr.d)
            for i in sids:
                for j in sids:
                    if i < j:
                        a, b = drones[i], drones[j]
                        d3 = math.sqrt(math.dist(a.dataset(), b.dataset()) ** 2 + (a.d - b.d) ** 2)
                        track["min3d"] = min(track["min3d"], d3)
        await real_sleep(0)

    monkeypatch.setattr(asyncio, "sleep", fake_sleep)
    monkeypatch.setattr(formation_flight.Shared, "now", lambda self: clock["t"])
    monkeypatch.setattr("builtins.print", lambda *a, **k: None)
    for sid, dr in drones.items():
        board.update(sid, dr.dataset(), (0.0, 0.0), -dr.d)
    events = SimpleNamespace(sent=[])                                  # A8.2c: görselleştirme mesajları
    events.send_formation_path = lambda leader, path: events.sent.append(("path", leader, list(path)))
    events.send_formation_mode = lambda leader, mode, pos: events.sent.append(("mode", leader, mode))
    uavs = [SimpleNamespace(prefix=f"[IHA{sid}] ", expected_system_id=sid, telemetry=drones[sid]) for sid in sids]
    plans = {sid: {"offboard": drones[sid], "frame": fly_task.LocalFrame(0.0, 0.0, *drones[sid].start),
                   "board": board, "avoid": True, "obstacles": (), "down_m": drones[sid].d, "yaw_deg": 0.0}
             for sid in sids}

    async def run():
        sh = formation_flight.Shared(uavs, board, OPEN_ENTRY, None, (), events=events)
        election = asyncio.create_task(formation_flight.election_loop(sh))
        leader = await formation_flight.wait_for_leader(sh)

        async def leg(u):
            _current.set(drones[u.expected_system_id])
            await formation_flight.formation_leg(u, plans[u.expected_system_id], sh)

        await asyncio.gather(*(leg(u) for u in uavs))
        sh.stop.set()
        await election
        return leader, sh

    leader, sh = asyncio.new_event_loop().run_until_complete(run())
    assert leader == 1
    assert sh.arrived.is_set() and sh.assembled.is_set()
    assert math.dist(plans[1]["start"], OPEN_ENTRY) < fly_task.ARRIVAL_TOLERANCE_M + 0.1   # lider girişte
    for sid in sids[1:]:
        assert sh.errors[sid] < 1.0                                                        # takipçiler yerinde
        assert math.dist(plans[sid]["start"], OPEN_ENTRY) == pytest.approx(FORMATION_OFFSET_M, abs=1.0)
    if n == 3:                                     # V: iki takipçi liderin iki yanında, birbirinden ~21 m
        assert math.dist(plans[2]["start"], plans[3]["start"]) == pytest.approx(
            2 * FORMATION_OFFSET_M * math.sin(math.pi / 4), abs=1.5)
    assert track["min3d"] >= 5.8
    assert events.sent[0][0] == "path" and events.sent[0][1] == 1                          # lider yolu gönderildi
    assert events.sent[0][2][-1] == pytest.approx(OPEN_ENTRY)
    assert [e for e in events.sent if e[0] == "mode"] == [("mode", 1, "yan")]             # açık alan: yalnız yan


# ---------- A8.2b: dar geçitte tek sıra, açıkta yan yana ----------
def _box(x0, x1, y0, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


GAP = [_box(60, 80, 6, 30), _box(60, 80, -30, -6)]   # test ayarı: 12 m'lik geçit (< 15 m ofset), x = 60..80


def test_corridor_detects_narrow_gap():
    c = fm.Corridor(GAP)
    d = fm.slots(1)
    assert c.side_ok((0.0, 0.0), [(170.0, 0.0)], d, 20.0, 0.0)                 # geçit 60 m ötede: açık
    assert not c.side_ok((45.0, 0.0), [(170.0, 0.0)], d, fm.LOOKAHEAD_M, 0.0)  # geçit 15 m önde: sığmaz
    assert fm.Corridor([]).side_ok((0.0, 0.0), [(1.0, 0.0)], d, 50.0, 0.0)


def test_trail_point_behind_leader_follows_corner():
    tr = fm.Trail()
    for q in [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]:
        tr.add(q)
    q, tan = tr.back((10.0, 10.0), FORMATION_OFFSET_M, 0.0)
    assert q == pytest.approx((5.0, 0.0)) and tan == pytest.approx((1.0, 0.0))  # köşeyi dönerek 15 m geride


def test_transition_hysteresis_rule():
    c, d = fm.Corridor(GAP), fm.slots(1)
    path = [(170.0, 0.0)]
    assert fm.next_mode(fm.YAN, c, (40.0, 0.0), path, d, 0.0) == fm.SIRA       # geçit ~20 m önde -> sıra
    assert fm.next_mode(fm.SIRA, c, (90.0, 0.0), path, d, 0.0) == fm.YAN       # geçit geride, önü açık -> yan
    assert fm.next_mode(fm.SIRA, c, (20.0, 0.0), path, d, 0.0) == fm.SIRA      # 40 m önde geçit: dönmez (histerezis)
    assert fm.next_mode(fm.YAN, c, (20.0, 0.0), path, d, 0.0) == fm.YAN        # ...ama yan da kalır


@pytest.mark.parametrize("n", [2, 3])
def test_gap_switches_to_column_and_back(n):
    m = fm.simulate([(0.0, -3.0 * i) for i in range(n)], (170.0, 0.0), obstacles=GAP)
    assert m["arrived"]
    assert [md for _, md in m["modes"]] == [fm.YAN, fm.SIRA, fm.YAN]
    assert [md for md, _ in m["transitions"]] == [fm.SIRA, fm.YAN]
    assert max(m["steady_err_by_mode"].values()) < FORMATION_READY_ERROR_M + 0.1   # geçişler dışında hata ~1 m
    assert m["final_err"] < 0.5 and m["max_obstacle_depth"] == 0.0
    assert m["min_dist_3d_transit"] >= SIM_MIN_SEPARATION_M


def test_open_field_never_switches():
    m = fm.simulate(starts(3), OPEN_ENTRY)
    assert [md for _, md in m["modes"]] == [fm.YAN] and m["transitions"] == []


@pytest.mark.parametrize("n", [2, 3])
def test_ac10_column_reaches_entry_in_formation(ac10, n):
    """AC10: geçit girişe kadar sürer -> tek sırada varılır; varışta hata < 1,5 m (A8.2'de 22,9 / 10,9 m idi)."""
    env, obst = ac10
    m = fm.simulate(starts(n), AC10_ENTRY, env=env, obstacles=obst)
    assert m["arrived"] and m["modes"][-1][1] == fm.SIRA
    assert m["final_err"] < 1.5
    assert m["max_obstacle_depth"] == 0.0 and m["min_dist_3d_transit"] >= SIM_MIN_SEPARATION_M


def test_dispersal_points_match_simulation(ac10):
    env, obst = ac10
    disp, mode = fm.dispersal_points(env, obst, starts(2), AC10_ENTRY)
    m = fm.simulate(starts(2), AC10_ENTRY, env=env, obstacles=obst)
    assert mode == fm.SIRA and disp[0] == AC10_ENTRY
    for i in range(2):
        assert math.dist(disp[i], m["final_pos"][i]) < 1.5                  # CBBA'nın varsaydığı ≈ benzetim
    disp_open, mode_open = fm.dispersal_points(None, (), starts(2), OPEN_ENTRY)
    assert mode_open == fm.YAN and math.dist(disp_open[0], disp_open[1]) == pytest.approx(FORMATION_OFFSET_M)


def test_formation_aware_cbba_only_changes_starts():
    """A8.2b madde 2: CBBA'nın iç kodu aynı; formasyonlu atama = dağılma noktalarından düz CBBA çağrısı."""
    from swarm_sim import cbba_assign as ca
    from swarm_sim.fly_multi import start_points
    ids = [1, 2, 3, 4, 25, 44, 43, 41]
    base, al, entry, disp, mode = ca.plan_cbba_formation(SCENARIO, ids, start_points(SCENARIO, 2), "corrected")
    assert entry == pytest.approx(AC10_ENTRY)
    assert base.assignment == {1: [25, 44, 43, 41], 2: [1, 2, 4, 3]}        # kalkıştan (eski)
    direct = ca.plan_cbba(SCENARIO, ids, disp, "corrected")
    assert al.assignment == direct.assignment and al.reversed == direct.reversed
    assert al.start == {1: tuple(disp[0]), 2: tuple(disp[1])}
    assert al.assignment == {1: [44, 25, 43, 41], 2: [1, 2, 3, 4]}          # atama değişti (belgelenen sonuç)
