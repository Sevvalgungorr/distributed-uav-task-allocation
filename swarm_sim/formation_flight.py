"""Formasyon uçuşu, Gazebo/PX4 tarafı (A8.2): fly_multi --formation bu modülü kullanır.

Senaryo (plan A8, F0–F2; toplanma ve dönüş şimdilik yok):
  F0  kalkış + irtifa katmanları (fly_multi 4 ve 4b) -> 5a lider seçimi (swarm_core/leader.py, Bully)
  F1  5b kurulum: lider bekler, takipçiler formasyondaki yerlerine geçer (hata < FORMATION_READY_ERROR_M);
      5c gidiş: lider engelden kaçan geçiş yoluyla alanın giriş noktasına uçar, takipçiler formasyonda izler
  F2  lider girişe varınca formasyon bırakılır; her İHA CBBA görevlerine bulunduğu yerden başlar (fly_mission)

Hesap swarm_sim/formation.py'deki fonksiyonlarla (uçuşsuz benzetimle aynı). Her hız komutu ORCA'dan geçer
(avoidance.AvoidingOffboard, son katman). İHA'lar arası bilgi (konum, hız) avoidance.Board'dan; lider seçimi
mesajları swarm_core.comms üzerinden (A9'a kadar tek betik içinde).
"""

import asyncio
import math
import time

from mavsdk.asyncio.plugins.offboard import VelocityNedYaw

from swarm_core import comms, network
from swarm_core.leader import BullyNode
from swarm_core.params import FORMATION_READY_ERROR_M
from swarm_sim import avoidance
from swarm_sim import formation as fm
from swarm_sim.fly_task import ALT_GAIN, ALT_SPEED_M_S, SETPOINT_RATE_HZ, fly_to
from swarm_sim.takeoff_land import StepFailed

ELECTION_WAIT_S = 30.0       # Test ayarı: lider seçimi bu sürede bitmezse uçuş durur
ASSEMBLY_WAIT_S = 90.0       # Test ayarı: kurulum bu sürede bitmezse uçuş durur
DT = 1.0 / SETPOINT_RATE_HZ


class Shared:
    """İki İHA'nın formasyon görevlerinin ortak durumu (tek betik; A9'da mesajlarla taşınacak)."""

    def __init__(self, uavs, board, entry, env, obstacles):
        self.ids = [u.expected_system_id for u in uavs]          # Sistem ID 1, 2, ...
        self.bus = comms.Bus(network.full_graph(len(uavs)))
        self.nodes = {sid: BullyNode(k, comms.Transport(self.bus, k)) for k, sid in enumerate(self.ids)}
        self.board, self.entry, self.env, self.obstacles = board, entry, env, obstacles
        self.path, self.psi = [], None
        self.assembled, self.arrived, self.stop = asyncio.Event(), asyncio.Event(), asyncio.Event()
        self.slot_key, self.slot_of, self.errors = None, {}, {}

    def now(self):
        return time.monotonic()

    def leader_sid(self):
        views = {n.leader for n in self.nodes.values() if n.alive}
        if len(views) != 1 or None in views:
            return None
        return self.ids[views.pop()]


async def election_loop(sh):
    """Lider seçimi düğümlerini 10 Hz yürütür (kalp atışları uçuş boyunca sürer)."""
    t0 = sh.now()
    for n in sh.nodes.values():
        n.start(0.0)
    while not sh.stop.is_set():
        t = sh.now() - t0
        for n in sh.nodes.values():
            n.step(t)
        sh.bus.tick()
        await asyncio.sleep(DT)


async def wait_for_leader(sh):
    t0 = sh.now()
    while sh.leader_sid() is None:
        if sh.now() - t0 > ELECTION_WAIT_S:
            raise StepFailed(f"lider secimi {ELECTION_WAIT_S:.0f} s icinde bitmedi")
        await asyncio.sleep(DT)
    sid = sh.leader_sid()
    print(f"  Lider: IHA{sid} (Bully, oncelik = kucuk IHA numarasi; pil modeli yok)")
    return sid


def _states(sh):
    return {sid: sh.board.state[sid] for sid in sh.ids if sid in sh.board.state}


async def _hold_alt_send(offboard, telemetry, v_xy, down_m, yaw_deg):
    p = (await telemetry.position_velocity_ned()).position
    vz = max(-ALT_SPEED_M_S, min(ALT_SPEED_M_S, ALT_GAIN * (down_m - p.down_m)))
    await offboard.set_velocity_ned(VelocityNedYaw(v_xy[1], v_xy[0], vz, yaw_deg))   # (x=doğu, y=kuzey) -> NED


async def leader_leg(uav, plan, sh, offboard):
    tag, sid = uav.prefix, uav.expected_system_id
    here = sh.board.state[sid][0]
    sh.path = fm.leader_path(sh.env, here, sh.entry)
    sh.psi = math.atan2(sh.path[0][1] - here[1], sh.path[0][0] - here[0])
    print(f"  {tag}Lider: kurulum icin bekliyor; giris noktasi ({sh.entry[0]:.1f}, {sh.entry[1]:.1f}), "
          f"yol {len(sh.path)} kose")
    t0 = sh.now()
    while not sh.assembled.is_set():                       # 5b: kurulum (lider yerinde, ORCA açık)
        if sh.now() - t0 > ASSEMBLY_WAIT_S:
            raise StepFailed(f"formasyon {ASSEMBLY_WAIT_S:.0f} s icinde kurulamadi")
        await _hold_alt_send(offboard, uav.telemetry, (0.0, 0.0), plan["down_m"], plan["yaw_deg"])
        await asyncio.sleep(DT)
    print(f"  {tag}Formasyon kuruldu ({sh.now() - t0:.1f} s); alana gidis basliyor")
    frame = plan["frame"]
    while sh.path:                                         # 5c: gidiş (fly_to, ORCA katmanından)
        wx, wy = sh.path[0]
        await fly_to(offboard, uav.telemetry, frame, frame.to_ned(wx, wy), plan["down_m"], plan["yaw_deg"], tag)
        sh.path.pop(0)
    sh.arrived.set()
    print(f"  {tag}Lider giris noktasina vardi; formasyon birakiliyor")


async def follower_leg(uav, plan, sh, offboard, leader):
    tag, sid = uav.prefix, uav.expected_system_id
    step, detour, worst = 0, None, 0.0
    while not sh.arrived.is_set():
        st = _states(sh)
        if leader not in st or sid not in st or sh.psi is None:
            await _hold_alt_send(offboard, uav.telemetry, (0.0, 0.0), plan["down_m"], plan["yaw_deg"])
            await asyncio.sleep(DT)
            continue
        sh.psi = fm.leg_heading(st[leader][0], sh.path, sh.psi)
        key = (leader, frozenset(st))
        if key != sh.slot_key:
            sh.slot_key = key
            sh.slot_of = fm.assign_slots(leader, set(st), {k: s[0] for k, s in st.items()}, sh.psi)
            print(f"  {tag}Formasyondaki yer (lidere gore ileri, sol): {sh.slot_of.get(sid)}")
        desired = fm.desired_positions(leader, st, sh.psi, sh.slot_of)
        if step % fm.DETOUR_PERIOD_STEPS == 0:
            detour = fm.detour_target(st[sid][0], desired[sid], sh.obstacles, sh.env)
        pref, err = fm.follower_velocity(sid, leader, st, sh.psi, sh.slot_of, detour=detour)
        pref = fm.obstacle_guard(st[sid][0], pref, sh.obstacles)
        sh.errors[sid] = err
        if not sh.assembled.is_set() and all(e < FORMATION_READY_ERROR_M for e in sh.errors.values()) \
                and len(sh.errors) == len(sh.slot_of):
            sh.assembled.set()
        if sh.assembled.is_set():
            worst = max(worst, err)
        if step % (5 * SETPOINT_RATE_HZ) == 0:
            print(f"  {tag}formasyon hatasi {err:.2f} m" + (" (dolasma)" if detour else ""))
        await _hold_alt_send(offboard, uav.telemetry, pref, plan["down_m"], plan["yaw_deg"])
        step += 1
        await asyncio.sleep(DT)
    print(f"  {tag}Formasyon bitti; gidiste en buyuk hata {worst:.2f} m")


async def formation_leg(uav, plan, sh):
    """Bir İHA'nın 5b–5c aşaması. Bittiğinde plan['start'] = bulunduğu yer (CBBA görevleri oradan başlar)."""
    sid = uav.expected_system_id
    offboard = avoidance.AvoidingOffboard(plan["offboard"], uav.telemetry, plan["frame"], sid, plan["board"], DT,
                                          VelocityNedYaw, uav.prefix, enabled=plan["avoid"],
                                          obstacles=plan.get("obstacles", ()), env=sh.env)
    plan["board"].set_cooperative(sid, plan["avoid"])
    leader = sh.leader_sid()
    if leader == sid:
        await leader_leg(uav, plan, sh, offboard)
    else:
        await follower_leg(uav, plan, sh, offboard, leader)
    if offboard.activations:
        print(f"  {uav.prefix}Formasyonda ORCA {offboard.activations} kez devreye girdi.")
    plan["start"] = plan["board"].state[sid][0]
