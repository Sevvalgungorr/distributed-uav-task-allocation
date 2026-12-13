"""Formasyon uçuşu (A8.2): lider–takipçi + Reynolds kuralları, son katman ORCA.

Plan ve onaylı kararlar: docs/cbba_plan.md "A8" (8 Aralık 2026) ve "A8.2".
Kaynaklar (künyeler doğrulandı, tam metinler okunmadı -> ayrıntılar doğrulanmalı):
  Desai, Ostrowski, Kumar (2001), IEEE T-RA 17(6) 905–908, DOI 10.1109/70.976023 — lider–takipçi kavramı:
      takipçinin yeri lidere göre sabit bir ofsetle tanımlanır. Makale tekerlekli robotlar için; çok rotorlu
      İHA hız komutuyla her yöne gidebildiği için denetleyici basit bir orantısal izlemeye iner (bizim uyarlamamız).
  Reynolds (1987), SIGGRAPH '87, DOI 10.1145/37402.37406 — ayrılma, hizalanma, bir arada kalma.
  van den Berg vd. (2011) — ORCA (A6.2), her zaman son katman.

Takipçi i için her kontrol adımında (10 Hz):
  1. Katman 1: p_hedef = p_lider + R(ψ_lider)·d_i;  v_1 = v_lider + k_p·(p_hedef − p_i).
     ψ_lider = liderin izlediği rota ayağının yönü (lider bildirir). Plan "hareket yönü" diyordu; hızdan alınan
     yön kurulumda ORCA itmesiyle dönüp formasyonu çeviriyordu (benzetimde 30 m hata), bu yüzden değişti.
  2. Katman 2 (Reynolds, komşuluk yarıçapı içindeki İHA'lar):
       ayrılma    = Σ birim(p_i − p_j) · max(0, 1 − |p_i − p_j| / ofset) · v_max   (yalnızca ofsetten yakınsa)
       hizalanma  = ort(v_j) − v_i
       bir arada  = k_p · ort[(p_j − p_i) − (p*_j − p*_i)]   (p*: formasyondaki yerler)
     v_2 = w_s·ayrılma + w_a·hizalanma + w_c·bir_arada.
  3. v_tercih = v_1 + v_2 (v_max ile sınırlı) -> ORCA -> PX4.
  Bizim uyarlamamız (Reynolds'tan fark): ayrılma yalnızca ofsetten yakınken, bir arada kalma formasyondaki
  yerlere göre ölçülür. Böylece formasyon tam kurulduğunda katman 2 sıfırdır ve şekli bozmaz; yalnızca şekil
  bozulunca (ORCA itmesi, lider değişimi) toparlar. Asıl Reynolds'ta bir arada kalma komşuların ortalamasına
  çeker ve 15 m'lik ofseti sürekli daraltırdı.

Formasyon şekli (plan): 2 İHA yan yana (takipçi liderin sağında), 3+ İHA V (sağ, sol, sağ, ...).
Lider katman 1–2'yi uygulamaz; kendi rotasını (engelden kaçan geçiş yolu) uçar.

Bu modül MAVSDK import etmez. Uçuş: swarm_sim/fly_multi.py --formation. Uçuşsuz benzetim: simulate().
"""

import math

from swarm_core import comms, network
from swarm_core.leader import BullyNode
from swarm_core.params import (
    A_MAX_MS2,
    FORMATION_KP,
    FORMATION_OFFSET_M,
    FORMATION_READY_ERROR_M,
    REYNOLDS_NEIGHBOUR_RADIUS_M,
    REYNOLDS_W_ALI,
    REYNOLDS_W_COH,
    REYNOLDS_W_SEP,
    SIM_ALT_STEP_M,
    V_MAX_MS,
)
from swarm_sim import avoidance as av

DETOUR_PERIOD_STEPS = 10     # Test ayarı: takipçinin dolaşma yolu 10 adımda (1 s) bir yeniden hesaplanır
MIN_HEADING_SPEED_MS = 0.5   # Test ayarı (LEGACY heading() için)


# ---------- geometri ----------
def slots(n_followers, offset=FORMATION_OFFSET_M):
    """Gövde ekseninde ofsetler [(ileri, sol), ...]. 1 takipçi: yan yana (sağ); 2+: V (sağ, sol, sağ, ...)."""
    if n_followers == 1:
        return [(0.0, -offset)]
    out = []
    for k in range(n_followers):
        rank, side = k // 2 + 1, (-1.0 if k % 2 == 0 else 1.0)
        out.append((-rank * offset * math.cos(math.pi / 4), side * rank * offset * math.sin(math.pi / 4)))
    return out


def slot_position(p_leader, psi, d):
    fx, fy = math.cos(psi), math.sin(psi)
    return (p_leader[0] + d[0] * fx - d[1] * fy, p_leader[1] + d[0] * fy + d[1] * fx)


def heading(v, last, min_speed=MIN_HEADING_SPEED_MS):
    """LEGACY (ilk deneme): yön liderin hızından. Kurulumda ORCA lideri itince formasyon dönüyordu (A8.2 notu)."""
    return math.atan2(v[1], v[0]) if math.hypot(*v) >= min_speed else last


def leg_heading(p_leader, path, last, min_dist=1.0):
    """ψ_lider = liderin izlediği rota ayağının yönü (lider bildirir). Bize yakın köşede son yön korunur."""
    if path and math.dist(p_leader, path[0]) >= min_dist:
        return math.atan2(path[0][1] - p_leader[1], path[0][0] - p_leader[0])
    return last


def assign_slots(leader, alive, positions=None, psi=None):
    """Takipçilere yer: {uid: ofset}. Lider ya da canlı İHA kümesi değişince çağrılır (boşluk kapanır).

    positions/psi verilmezse kimlik sırasıyla. Verilirse (bizim seçimimiz): şekil ve sağ–sol aynası denenir,
    her yere en yakın boştaki takipçi atanır (kimlik sırasıyla), toplam yol en kısa olan seçilir. Neden: lider
    düşünce takipçinin yeni liderin önünden karşı tarafa geçmesi gerekmesin (benzetimde varışa yetişemiyordu).
    """
    followers = sorted(u for u in alive if u != leader)
    if not followers:
        return {}
    base = slots(len(followers))
    if positions is None or psi is None:
        return dict(zip(followers, base))
    best = None
    for template in (base, [(dx, -dy) for dx, dy in base]):
        free, out, total = list(followers), {}, 0.0
        for d in template:
            target = slot_position(positions[leader], psi, d)
            u = min(free, key=lambda f: (math.dist(positions[f], target), f))
            free.remove(u)
            out[u] = d
            total += math.dist(positions[u], target)
        if best is None or total < best[0] - 1e-9:
            best = (total, out)
    return best[1]


def desired_positions(leader, states, psi, slot_of):
    out = {leader: states[leader][0]}
    for u, d in slot_of.items():
        out[u] = slot_position(states[leader][0], psi, d)
    return out


def entry_point(first_task_starts):
    """Alana giriş noktası = her İHA'nın ilk görevinin giriş noktalarının ortalaması (plan A8, bizim seçimimiz)."""
    xs, ys = zip(*first_task_starts)
    return (sum(xs) / len(xs), sum(ys) / len(ys))


AREA_MARGIN_M = 0.5   # Test ayarı: alan dışından plan yapılırken içeride hedeflenen pay


def leader_path(env, frm, entry):
    """Liderin girişe engelden kaçan yolu (köşeler, giriş dahil). env None: düz.

    Lider alanın dışındaysa (ör. kalkıştaki ORCA itmesi, 9 Aralık gözlemi) önce alanın içindeki en yakın
    noktaya gidilir; planlayıcı alan dışından yol bulamıyor.
    """
    if env is None:
        return [tuple(entry)]
    from shapely.geometry import Point
    from shapely.ops import nearest_points

    from swarm_sim.fly_task import transit_waypoints
    head = []
    if not env.boundary.contains(Point(frm)):
        q = nearest_points(env.boundary.buffer(-AREA_MARGIN_M), Point(frm))[0]
        frm = (q.x, q.y)
        head = [frm]
    return head + transit_waypoints(env, tuple(frm), tuple(entry))[0]


def _clip(v, v_max):
    n = math.hypot(*v)
    return v if n <= v_max else (v[0] / n * v_max, v[1] / n * v_max)


# ---------- katmanlar ----------
def layer1(p_i, p_slot, v_leader, kp=FORMATION_KP):
    return (v_leader[0] + kp * (p_slot[0] - p_i[0]), v_leader[1] + kp * (p_slot[1] - p_i[1]))


def reynolds(me, states, desired, radius=REYNOLDS_NEIGHBOUR_RADIUS_M, d_sep=FORMATION_OFFSET_M,
             v_max=V_MAX_MS, kp=FORMATION_KP):
    """Döner: (ayrılma, hizalanma, bir_arada) — her biri m/s. states: {uid: (p, v, alt)}."""
    p_i, v_i, _ = states[me]
    nb = [u for u, (p, _, _) in states.items() if u != me and math.dist(p, p_i) <= radius]
    if not nb:
        return (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)
    sep = [0.0, 0.0]
    for u in nb:
        dx, dy = p_i[0] - states[u][0][0], p_i[1] - states[u][0][1]
        d = math.hypot(dx, dy)
        if 1e-9 < d < d_sep:
            k = (1.0 - d / d_sep) * v_max / d
            sep[0] += dx * k
            sep[1] += dy * k
    ali = (sum(states[u][1][0] for u in nb) / len(nb) - v_i[0], sum(states[u][1][1] for u in nb) / len(nb) - v_i[1])
    coh = [0.0, 0.0]
    for u in nb:
        for a in (0, 1):
            coh[a] += kp * ((states[u][0][a] - p_i[a]) - (desired[u][a] - desired[me][a])) / len(nb)
    return tuple(sep), ali, tuple(coh)


def obstacle_guard(p, v_pref, obstacles, v_max=V_MAX_MS):
    """Takipçinin tercih ettiği hızı engel kısıtıyla sınırlar (A6.4'teki yarım düzlemler, HER ZAMAN açık).

    Neden: lider engelden kaçan yolu uçar, ama takipçinin formasyondaki yeri (15 m yanda) bir engelin içine
    düşebilir. A6.4 kısıtı yalnızca ORCA devredeyken ekleniyordu; formasyonda takipçinin planlanmış bir yolu
    olmadığı için kısıt sürekli açık. Sonuç: takipçi engel kenarında bekler, içine girmez (etrafından dolaşmaz).
    """
    if not obstacles:
        return v_pref
    lines = av.obstacle_lines(p, obstacles, v_max=v_max)
    if not lines or all(av._det(d, av._sub(pt, v_pref)) <= 0.0 for pt, d in lines):
        return v_pref
    return av.new_velocity(lines, v_pref, v_max, num_obst=len(lines))


def obstacle_depth(p, obstacles):
    """Merkez bir engelin içindeyse derinlik (m), değilse 0."""
    worst = 0.0
    for o in obstacles:
        ring = av._ring(o)
        if av._inside(p, ring):
            worst = max(worst, min(math.dist(p, av._closest_on_segment(p, a, b))
                                   for a, b in zip(ring, ring[1:] + ring[:1])))
    return worst


def detour_target(p, slot, obstacles, env):
    """Takipçiden yerine düz yol engele çarpıyorsa engelden kaçan yolun ilk köşesi, değilse None (A6.5 yöntemi)."""
    if env is None or not obstacles:
        return None
    via = av.rejoin_waypoints(tuple(p), tuple(slot), obstacles, env)
    return via[0] if via else None


def follower_velocity(me, leader, states, psi, slot_of, v_max=V_MAX_MS, detour=None):
    """Takipçinin tercih edilen yatay hızı (ORCA'dan ÖNCE). Döner: (v_tercih, formasyon hatası m).

    detour: engelin etrafından dolaşmak için ara köşe (detour_target). Verilirse katman 1 o köşeye tam hızla
    yönelir (lider hızı eklenmez); formasyon hatası yine gerçek yere göre ölçülür.
    """
    desired = desired_positions(leader, states, psi, slot_of)
    p_i = states[me][0]
    if detour is not None:
        d = math.dist(p_i, detour)
        v1 = (0.0, 0.0) if d < 1e-9 else ((detour[0] - p_i[0]) / d * v_max, (detour[1] - p_i[1]) / d * v_max)
    else:
        v1 = layer1(p_i, desired[me], states[leader][1])
    sep, ali, coh = reynolds(me, states, desired)
    v2 = tuple(REYNOLDS_W_SEP * s + REYNOLDS_W_ALI * a + REYNOLDS_W_COH * c for s, a, c in zip(sep, ali, coh))
    return _clip((v1[0] + v2[0], v1[1] + v2[1]), v_max), math.dist(p_i, desired[me])


# ---------- uçuşsuz benzetim (nokta İHA) ----------
def _ramp(p, goal, v_cmd, dt, v_max=V_MAX_MS, a_max=A_MAX_MS2):
    """fly_to'nun hız rampası: hızlanma a_max, tavan v_max, yavaşlama sqrt(2·a·d). Döner: (v_tercih, v_cmd)."""
    d = math.dist(p, goal)
    if d < 1e-9:
        return (0.0, 0.0), 0.0
    v_cmd = min(v_cmd + a_max * dt, v_max, math.sqrt(2 * a_max * d))
    return ((goal[0] - p[0]) / d * v_cmd, (goal[1] - p[1]) / d * v_cmd), v_cmd


def simulate(starts, entry, env=None, obstacles=(), alt_step=SIM_ALT_STEP_M, base_alt=2.5, dt=0.1, t_max=300.0,
             avoid=True, kill_leader_at=None):
    """Kalkış sonrası: lider seçimi -> kurulum (lider bekler) -> alana formasyonla gidiş. Lider girişe varınca biter.

    starts: kalkış noktaları (veri seti); İHA i irtifası base_alt + i·alt_step (A6.1 katmanları).
    env: geçiş yolu ortamı (None: lider girişe düz gider). kill_leader_at: gidişin kaçıncı saniyesinde lider düşer.
    Döner: ölçüler sözlüğü (bkz. docs/cbba_plan.md A8.2).
    """
    n = len(starts)
    bus = comms.Bus(network.full_graph(n))
    nodes = [BullyNode(i, comms.Transport(bus, i)) for i in range(n)]
    for nd in nodes:
        nd.start(0.0)
    p = {i: list(starts[i]) for i in range(n)}
    v = {i: [0.0, 0.0] for i in range(n)}
    alt = {i: base_alt + i * alt_step for i in range(n)}
    alive = set(range(n))
    phase, t, leader, path, v_cmd, psi = "secim", 0.0, None, [], 0.0, None
    m = {"phase_t": {}, "leaders": [], "max_err": 0.0, "final_err": None, "err_series": [],
         "min_dist_3d": math.inf, "min_dist_3d_transit": math.inf, "orca_steps": {i: 0 for i in range(n)},
         "orca_steps_transit": {i: 0 for i in range(n)}, "steps_transit": 0, "killed": None,
         "reassembled_after_s": None, "arrived": False, "max_obstacle_depth": 0.0}
    transit_t0 = kill_t = None
    step, detours, slot_key, slot_of = 0, {}, None, {}

    def plan_path(frm):
        return leader_path(env, frm, entry)

    while t < t_max:
        for i in range(n):
            nodes[i].step(t)
        bus.tick()
        views = {i: nodes[i].leader for i in alive}
        agreed = len(set(views.values())) == 1 and None not in views.values()
        new_leader = next(iter(views.values())) if agreed else None
        if new_leader is not None and new_leader != leader:
            m["leaders"].append((round(t, 1), new_leader))
            leader, v_cmd = new_leader, 0.0
            if phase != "secim":
                path = plan_path(p[leader])
        if phase == "secim" and agreed:
            m["phase_t"]["secim"] = round(t, 1)
            phase, path = "kurulum", plan_path(p[leader])
            psi = math.atan2(path[0][1] - p[leader][1], path[0][0] - p[leader][0])

        states = {i: (tuple(p[i]), tuple(v[i]), alt[i]) for i in alive}
        prefs, errs = {}, []
        lead_ok = leader is not None and leader in alive and agreed
        if lead_ok and phase != "secim":
            psi = leg_heading(p[leader], path, psi)
            key = (leader, frozenset(alive))
            if key != slot_key:                                    # yerler yalnızca küme değişince dağıtılır
                slot_key = key
                slot_of = assign_slots(leader, alive, {i: tuple(p[i]) for i in alive}, psi)
            desired = desired_positions(leader, states, psi, slot_of)
            if step % DETOUR_PERIOD_STEPS == 0:                    # dolaşma noktası saniyede bir yeniden
                detours = {u: detour_target(p[u], desired[u], obstacles, env) for u in slot_of}
            for u in slot_of:
                pref, e = follower_velocity(u, leader, states, psi, slot_of, detour=detours.get(u))
                prefs[u] = obstacle_guard(tuple(p[u]), pref, obstacles)
                errs.append(e)
            if phase == "kurulum":
                prefs[leader] = (0.0, 0.0)
                if not errs or max(errs) < FORMATION_READY_ERROR_M:
                    m["phase_t"]["kurulum"] = round(t, 1)
                    phase, transit_t0 = "gidis", t
            else:
                if path and math.dist(p[leader], path[0]) < 0.3 and math.hypot(*v[leader]) < 0.2:
                    path.pop(0)
                    v_cmd = 0.0
                if not path:
                    m["phase_t"]["gidis"] = round(t, 1)
                    m["arrived"] = True
                    m["final_err"] = max(errs) if errs else 0.0
                    break
                prefs[leader], v_cmd = _ramp(p[leader], path[0], v_cmd, dt)
        for i in alive:
            prefs.setdefault(i, (0.0, 0.0))                        # lider bilinmiyor: olduğu yerde bekle

        if phase == "gidis":
            m["steps_transit"] += 1
            if errs:
                m["err_series"].append((round(t, 1), max(errs)))
                settled_after_kill = kill_t is None or m["reassembled_after_s"] is not None
                if settled_after_kill:
                    m["max_err"] = max(m["max_err"], max(errs))
                elif max(errs) < FORMATION_READY_ERROR_M and leader != m["killed"]:
                    m["reassembled_after_s"] = round(t - kill_t, 1)

        cmds = {}
        for i in alive:
            if avoid:
                nb = [(tuple(p[j]), tuple(v[j]), alt[j], True) for j in alive if j != i]
                cmds[i], active = av.avoid(tuple(p[i]), tuple(v[i]), alt[i], nb, prefs[i], dt, obstacles=obstacles)
            else:
                cmds[i], active = prefs[i], False
            if active:
                m["orca_steps"][i] += 1
                if phase == "gidis":
                    m["orca_steps_transit"][i] += 1
        for i in alive:
            dv = (cmds[i][0] - v[i][0], cmds[i][1] - v[i][1])
            nn, lim = math.hypot(*dv), A_MAX_MS2 * dt
            if nn > lim:
                dv = (dv[0] / nn * lim, dv[1] / nn * lim)
            v[i] = [v[i][0] + dv[0], v[i][1] + dv[1]]
            p[i] = [p[i][0] + v[i][0] * dt, p[i][1] + v[i][1] * dt]
        for i in alive:
            m["max_obstacle_depth"] = max(m["max_obstacle_depth"], obstacle_depth(tuple(p[i]), obstacles))
        al = sorted(alive)
        for a in range(len(al)):
            for b in range(a + 1, len(al)):
                i, j = al[a], al[b]
                d3 = math.sqrt((p[i][0] - p[j][0]) ** 2 + (p[i][1] - p[j][1]) ** 2 + (alt[i] - alt[j]) ** 2)
                m["min_dist_3d"] = min(m["min_dist_3d"], d3)
                if phase == "gidis":
                    m["min_dist_3d_transit"] = min(m["min_dist_3d_transit"], d3)
        t = round(t + dt, 9)
        step += 1
        if kill_leader_at is not None and transit_t0 is not None and kill_t is None and t - transit_t0 >= kill_leader_at:
            m["killed"], kill_t = leader, t
            nodes[leader].stop()
            bus.set_down(leader)
            alive.discard(leader)
    m["t_end"] = round(t, 1)
    m["final_pos"] = {i: tuple(p[i]) for i in alive}
    m["final_leader"] = leader
    return m


def describe(m):
    L = [f"  asamalar (s): {m['phase_t']}  liderler (zaman, kimlik): {m['leaders']}",
         f"  formasyon hatasi: gidiste en cok {m['max_err']:.2f} m, varista {m['final_err'] if m['final_err'] is None else round(m['final_err'], 2)} m",
         f"  en yakin 3B mesafe: butun ucus {m['min_dist_3d']:.2f} m, gidis {m['min_dist_3d_transit']:.2f} m",
         f"  engel icine en derin giris: {m['max_obstacle_depth']:.2f} m",
         f"  ORCA devrede (adim): butun ucus {m['orca_steps']}, gidis {m['orca_steps_transit']} / {m['steps_transit']}"]
    if m["killed"] is not None:
        L.append(f"  lider {m['killed']} dustu; formasyon {m['reassembled_after_s']} s sonra yeniden kuruldu")
    return "\n".join(L)


if __name__ == "__main__":                                    # örnek: python -m swarm_sim.formation
    import argparse

    from swarm_core.dataset import load_boundary, load_obstacles
    from swarm_core.environment import Environment
    from swarm_core.params import OBSTACLE_INFLATE_M, SIM_START_SPACING_M

    ap = argparse.ArgumentParser(description="Formasyon uçuşsuz benzetimi (nokta İHA)")
    ap.add_argument("scenario")
    ap.add_argument("--n", type=int, default=2)
    ap.add_argument("--entry", type=float, nargs=2, required=True, help="alana giriş noktası (x y)")
    ap.add_argument("--kill-leader-at", type=float)
    a = ap.parse_args()
    obst = load_obstacles(a.scenario)
    env = Environment(load_boundary(a.scenario), obst, obstacle_inflate_m=OBSTACLE_INFLATE_M)
    starts = [(0.0, i * SIM_START_SPACING_M) for i in range(a.n)]
    print(describe(simulate(starts, tuple(a.entry), env=env, obstacles=obst, kill_leader_at=a.kill_leader_at)))
