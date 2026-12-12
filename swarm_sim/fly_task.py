"""CoverageTasks senaryosundaki görevleri tek İHA ile sırayla uçar (PX4 SITL + MAVSDK 4.x).

Kullanım:
    python -m swarm_sim.fly_task scenarios/AC10_0000.json --tasks 1 2 3 4

Her görev için: görevin başlangıç noktasına git, çizgi boyunca bitiş noktasına uç,
sonra sıradaki göreve geç. En sonda bulunduğu yere in.
Çizgiler veri setindeki yönde (ilk nokta -> ikinci nokta) uçulur; yön seçimi CBBA'nın işi olacak.

Koordinat dönüşümü:
- Veri setindeki alanın sol alt köşesi (min x, min y) = İHA'nın kalktığı nokta.
- Veri seti x ekseni -> PX4 yerel doğu (east), y ekseni -> PX4 yerel kuzey (north).
- Veri seti koordinatları metre kabul edilir (1 birim = 1 m).

Geçiş ayakları (bir önceki noktadan görevin başlangıcına) engellerden kaçınan en kısa yolu
izler (swarm_core/environment.py, docs/cbba_plan.md K13). Yolun her köşesinde İHA durur ve
sonraki köşeye yeni bir hız rampasıyla başlar. Not: yazarların maliyet modeli geçişi tek bir
rampa sayar (köşelerde durmaz); bu fark yalnızca gösterim uçuşunu yavaşlatır, CBBA maliyetini
etkilemez. Şerit uçuşu (başlangıç -> bitiş) değişmedi: tek düz çizgi.

UYARI: Veri setindeki engeller Gazebo'da yalnızca görseldir (çarpışma yok, swarm_viz/make_world.py).
Engelden kaçınma yol planlamasıyla yapılır; çarpışma algılama yoktur.

Görselleştirme: Görev ataması (source="manual") ve görev olayları yerel UDP'ye gönderilir
(swarm_sim/mission_events.py, docs/cbba_plan.md A0.0.5). Dinleyen yoksa uçuş etkilenmez.
"""

import argparse
import asyncio
import math

from mavsdk.asyncio import ComponentType, Configuration, Mavsdk
from mavsdk.asyncio.plugins.action import ActionAsync
from mavsdk.asyncio.plugins.offboard import (
    OffboardAsync,
    OffboardError,
    PositionNedYaw,
    VelocityNedYaw,
)
from mavsdk.asyncio.plugins.telemetry import TelemetryAsync

from swarm_core.dataset import load_boundary, load_obstacles, load_tasks
from swarm_core.environment import Environment
from swarm_core.params import A_MAX_MS2, V_MAX_MS
from swarm_sim.mission_events import MissionEventSender
from swarm_sim.takeoff_land import (
    CONNECTION_URL,
    STEP_TIMEOUT_S,
    StepFailed,
    leave_offboard_on_ground,
    run_step,
    safe_stop,
    wait_for_altitude,
    wait_for_disarm,
    wait_for_health,
)

V_MAX = V_MAX_MS            # m/s,  Grøntved vd. 2023 — tek kaynak: swarm_core/params.py
A_MAX = A_MAX_MS2           # m/s², Grøntved vd. 2023 — tek kaynak: swarm_core/params.py
# TEST AYARLARI (CLAUDE.md bölüm 14, kural 2): Aşağıdaki değerlerin akademik kaynağı yoktur.
# Uçuşu simülasyonda kararlı yapmak için seçilmiştir; deney parametresi olarak kullanılmaz.
SETPOINT_RATE_HZ = 10       # Test ayarı. (PX4 offboard için en az 2 Hz gerekir; 10 Hz seçimdir.)
ARRIVAL_TOLERANCE_M = 0.3   # Test ayarı: hedefe varmış sayılma mesafesi
STOP_SPEED_M_S = 0.2        # Test ayarı: bu hızın altında "durdu" kabul edilir
CAPTURE_RADIUS_M = 0.5      # Test ayarı: bu mesafeden sonra PX4 konum tutmaya geçilir
ALT_GAIN = 1.0              # Test ayarı: irtifa tutma kazancı (1/s)
ALT_SPEED_M_S = 0.5         # Test ayarı: irtifa düzeltme hız sınırı


class LocalFrame:
    """Veri seti (x, y) <-> PX4 yerel NED (north, east) dönüşümü."""

    def __init__(self, origin_north, origin_east, min_x, min_y):
        self.origin_north = origin_north
        self.origin_east = origin_east
        self.min_x = min_x
        self.min_y = min_y

    def to_ned(self, x, y):
        return (self.origin_north + (y - self.min_y), self.origin_east + (x - self.min_x))

    def to_dataset(self, north, east):
        return (east - self.origin_east + self.min_x, north - self.origin_north + self.min_y)


def transit_waypoints(env, here, goal, min_step=ARRIVAL_TOLERANCE_M):
    """here -> goal engelden kaçınan yolun uçulacak köşeleri (here hariç, goal dahil) ve uzunluğu.

    Bir öncekine min_step'ten yakın ara köşeler atlanır (ör. engel içinden taşınan uçların
    birkaç cm'lik bağlantısı); hedef nokta hiçbir zaman atlanmaz.
    """
    path, length = env.shortest_path(here, goal)
    points, last = [], path[0]
    for p in path[1:-1]:
        if math.dist(p, last) >= min_step:
            points.append(p)
            last = p
    points.append(path[-1])
    return points, length


async def print_position(telemetry, frame, label):
    pv = await telemetry.position_velocity_ned()
    p, v = pv.position, pv.velocity
    x, y = frame.to_dataset(p.north_m, p.east_m)
    speed = math.hypot(v.north_m_s, v.east_m_s)
    print(
        f"  [{label}] veri seti (x, y): ({x:5.2f}, {y:5.2f}) m | "
        f"irtifa: {-p.down_m:4.2f} m | yatay hiz: {speed:4.2f} m/s"
    )
    return speed


async def fly_to(offboard, telemetry, frame, target_ne, down_m, yaw_deg, tag=""):
    """İHA'yı target_ne noktasına götürür ve orada tam olarak durdurur.

    tag: çoklu İHA çıktısında satır öneki, örn. "[IHA1] " (tek İHA'da boş, çıktı aynı).

    Yatay hız komutu, makaledeki hız rampası modeline göre sınırlanır:
    - hızlanma en fazla A_MAX (m/s²),
    - hız en fazla V_MAX (m/s),
    - yavaşlama: v <= sqrt(2 * A_MAX * kalan_mesafe), böylece hedefe yavaşlayarak gelir.
    Hedefe CAPTURE_RADIUS_M kadar yaklaşınca konum komutuna geçilir ve İHA tam durur.
    """
    dt = 1.0 / SETPOINT_RATE_HZ
    v_cmd = 0.0
    tick = 0
    max_speed = 0.0
    while True:
        pv = await telemetry.position_velocity_ned()
        p, v = pv.position, pv.velocity
        dn, de = target_ne[0] - p.north_m, target_ne[1] - p.east_m
        dist = math.hypot(dn, de)
        speed = math.hypot(v.north_m_s, v.east_m_s)
        max_speed = max(max_speed, speed)

        if tick % SETPOINT_RATE_HZ == 0:
            await print_position(telemetry, frame, f"{tag}{tick * dt:4.1f} s")

        if dist < ARRIVAL_TOLERANCE_M and speed < STOP_SPEED_M_S:
            await offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, yaw_deg))
            await print_position(telemetry, frame, f"{tag}varis")
            print(f"  {tag}Hedefte durdu. Olculen en yuksek yatay hiz: {max_speed:.2f} m/s")
            return

        if getattr(offboard, "needs_rejoin", False) and dist >= CAPTURE_RADIUS_M:
            # A6.5: ORCA az önce bitti (yalnızca avoidance.AvoidingOffboard bu bayrağı kurar; ORCA'sız uçuşta
            # hiç kurulmaz). Düz gidiş engele çarpıyorsa engelden kaçan yolun köşelerinden geçilir.
            here = frame.to_dataset(p.north_m, p.east_m)
            goal = frame.to_dataset(*target_ne)
            via = offboard.rejoin_waypoints(here, goal)
            for wx, wy in via:
                await fly_to(offboard, telemetry, frame, frame.to_ned(wx, wy), down_m, yaw_deg, tag)
            if via:
                v_cmd = 0.0                              # köşede durdu; rampa baştan
                continue

        if dist < CAPTURE_RADIUS_M:
            # Son yaklaşma: PX4'ün konum denetleyicisi noktayı kendisi tutar.
            await offboard.set_position_ned(PositionNedYaw(target_ne[0], target_ne[1], down_m, yaw_deg))
        else:
            v_cmd = min(v_cmd + A_MAX * dt, V_MAX, math.sqrt(2 * A_MAX * dist))
            un, ue = dn / dist, de / dist
            vz = max(-ALT_SPEED_M_S, min(ALT_SPEED_M_S, ALT_GAIN * (down_m - p.down_m)))
            await offboard.set_velocity_ned(VelocityNedYaw(un * v_cmd, ue * v_cmd, vz, yaw_deg))

        tick += 1
        await asyncio.sleep(dt)


async def fly_mission(offboard, telemetry, frame, env, start, tasks, down_m, yaw_deg, events, system_id,
                      tag="", step_no="5"):
    """Görevleri sırayla uçar (offboard açıkken): her görev için engelden kaçınan geçiş + tarama çizgisi.

    fly_task (tek İHA) ve fly_multi (iki İHA) aynı döngüyü kullanır (docs/cbba_plan.md A0.4.2).
    start: kalkış noktası (veri seti); sonra her şeridin bitiş noktasından devam edilir.
    tag: çoklu İHA çıktısında satır öneki; tek İHA'da boş (çıktı değişmez).
    Son konumu (son şeridin bitişi) döndürür.
    """
    here = tuple(start)
    for n, task in enumerate(tasks, start=1):
        (sx, sy), (ex, ey) = task.waypoints
        prefix = f"{step_no}.{n} Gorev {task.task_id} ({n}/{len(tasks)})"
        via, length = transit_waypoints(env, here, (sx, sy))
        print(
            f"\n  {tag}{prefix}: gecis yolu {len(via)} ayak, {length:.2f} m "
            f"(duz cizgi {math.dist(here, (sx, sy)):.2f} m)"
        )
        for k, (wx, wy) in enumerate(via, start=1):
            await run_step(
                f"{prefix}: gecis {k}/{len(via)} -> ({wx:.2f}, {wy:.2f})",
                fly_to(offboard, telemetry, frame, frame.to_ned(wx, wy), down_m, yaw_deg, tag),
                tag,
            )
        events.send_event(system_id, "task_started", task.task_id)
        await run_step(
            f"{prefix}: tarama cizgisi -> ({ex:.2f}, {ey:.2f})",
            fly_to(offboard, telemetry, frame, frame.to_ned(ex, ey), down_m, yaw_deg, tag),
            tag,
        )
        events.send_event(system_id, "task_finished", task.task_id)
        print(f"  {tag}Gorev {task.task_id} tamamlandi.")
        here = (ex, ey)
    return here


def parse_args():
    parser = argparse.ArgumentParser(description="CoverageTasks gorevlerini tek IHA ile sirayla ucar.")
    parser.add_argument("scenario", help="Senaryo dosyasi, ornek: scenarios/AC10_0000.json")
    parser.add_argument(
        "--tasks", type=int, nargs="+", required=True,
        help="Sirayla uculacak gorev numaralari (veri setindeki sira, 1'den baslar)",
    )
    return parser.parse_args()


async def main(scenario_path, task_ids):
    boundary = load_boundary(scenario_path)
    obstacles = load_obstacles(scenario_path)
    all_tasks = {task.task_id: task for task in load_tasks(scenario_path)}
    unknown = [t for t in task_ids if t not in all_tasks]
    if unknown:
        print(f"HATA: senaryoda olmayan gorev numaralari: {unknown} (1-{len(all_tasks)} arasi olmali)")
        return
    selected = [all_tasks[t] for t in task_ids]
    min_x = min(x for x, _ in boundary)
    min_y = min(y for _, y in boundary)

    env = Environment(boundary, obstacles)
    print(f"Senaryo: {scenario_path}, {len(all_tasks)} gorev, {len(obstacles)} engel")
    if obstacles:
        print(
            "Not: gecisler engellerden kacinan en kisa yolu izler (K13). "
            "Engeller Gazebo'da yalnizca gorsel; carpisma algilama yok."
        )
    for task in selected:
        (sx, sy), (ex, ey) = task.waypoints
        print(
            f"  Gorev {task.task_id}: ({sx:.2f}, {sy:.2f}) -> ({ex:.2f}, {ey:.2f}), "
            f"uzunluk {math.hypot(ex - sx, ey - sy):.2f} m"
        )

    config = Configuration.create_with_component_type(ComponentType.GROUND_STATION)
    async with Mavsdk(config) as mavsdk:
        print("\n=== 1. Baglanti ===")
        await mavsdk.add_any_connection(CONNECTION_URL)
        drone = await mavsdk.first_autopilot(timeout_s=STEP_TIMEOUT_S)
        if drone is None:
            print(f"Zaman asimi: {STEP_TIMEOUT_S:.0f} saniye icinde baglanti kurulamadi.")
            return
        system_id = await drone.get_system_id()
        print(f"IHA baglantisi basarili! Sistem ID: {system_id}")

        # Görselleştirme arayüzü: elle verilen atama, veri setindeki yönde (reversed yok)
        events = MissionEventSender()
        events.send_assignment({system_id: list(task_ids)}, "manual", scenario_path)
        print(
            f"  Gorev olaylari {events.address[0]}:{events.address[1]} adresine gonderiliyor "
            "(dinleyen olmasa da ucus etkilenmez)."
        )

        action = ActionAsync(drone)
        telemetry = TelemetryAsync(drone)
        offboard = OffboardAsync(drone)

        try:
            await run_step("2a. Ucus modu kontrolu", leave_offboard_on_ground(action, telemetry))
            await run_step("2b. Saglik kontrolleri", wait_for_health(telemetry))

            # Kalkış noktası = veri setinin sol alt köşesi
            origin = (await telemetry.position_velocity_ned()).position
            frame = LocalFrame(origin.north_m, origin.east_m, min_x, min_y)
            yaw_deg = (await telemetry.heading()).heading_deg
            print(
                f"  Kalkis noktasi (PX4 yerel NED): kuzey {origin.north_m:.2f} m, "
                f"dogu {origin.east_m:.2f} m -> veri seti ({min_x}, {min_y})"
            )

            takeoff_alt = await run_step("3a. PX4 varsayilan kalkis irtifasi", action.get_takeoff_altitude())
            print(f"  PX4 kalkis irtifasi: {takeoff_alt:.2f} m")
            down_m = origin.down_m - takeoff_alt

            await run_step("3b. Arm", action.arm())
            print("  Arm edildi.")
            await run_step("3c. Kalkis komutu", action.takeoff())
            await run_step("3d. Kalkis irtifasina yukselme", wait_for_altitude(telemetry, takeoff_alt))
            events.send_event(system_id, "takeoff")
            await print_position(telemetry, frame, "havada")

            await offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, yaw_deg))
            await run_step("4. Offboard baslat", offboard.start())
            print("  Offboard modu aktif.")

            # kalkış noktası (veri seti) = alanın sol alt köşesi
            await fly_mission(offboard, telemetry, frame, env, (min_x, min_y), selected,
                              down_m, yaw_deg, events, system_id)

            await run_step("6a. Offboard durdur", offboard.stop())
            await run_step("6b. Inis komutu", action.land())
            print("  Iniliyor...")
            await run_step("6c. Inis ve disarm", wait_for_disarm(telemetry))
            events.send_event(system_id, "landed")

            print(f"\n{len(selected)} gorevlik ucus basariyla tamamlandi.")

        except (StepFailed, OffboardError) as e:
            print(f"\nHATA: {e}")
            await safe_stop(action, telemetry)
        finally:
            events.close()


if __name__ == "__main__":
    args = parse_args()
    asyncio.run(main(args.scenario, args.tasks))
