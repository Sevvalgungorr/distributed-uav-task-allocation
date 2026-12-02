"""İki İHA ile elle atanmış CoverageTasks görevlerini aynı anda uçar (PX4 SITL + MAVSDK 4.x).

Plan: docs/cbba_plan.md, A0.4.2. Bu CBBA DEĞİLDİR: görevleri kullanıcı seçer (source="manual").
CBBA geldiğinde aynı atama mesajı source="cbba" ile gönderilecek; uçuş ve çizim kodu aynı kalır.

Kullanım (iki PX4 de "Ready for takeoff" dedikten sonra):
    python -m swarm_sim.fly_multi ~/suruiha/scenarios/AC10_0000.json --uav1 1 2 3 4 --uav2 25 44 43 41

Ön koşul (CLAUDE.md §15): Gazebo'da x500_vis_0 (0,0) ve x500_vis_1 (0,3); PX4 -i 0 ve -i 1.
    -i 0 -> MAVSDK portu 14540, Sistem ID 1;  -i 1 -> 14541, Sistem ID 2  (multi_takeoff_land.py)

Aşamalar: bağlantı -> hazırlık -> arm -> kalkış (ikisi birlikte) -> görevler (ikisi AYNI ANDA,
birbirini beklemeden; biten İHA offboard'dan çıkar ve PX4'ün Hold modunda bekler) -> iniş (birlikte).
Bir İHA'da hata olursa diğerinin işi iptal edilir ve iki İHA için de güvenli durdurma çalışır.

Her görevin uçuşu tek İHA ile aynı koddur: fly_task.fly_mission (geçiş + tarama, hız rampası).

SINIRLILIK: Çarpışmadan kaçınma YOKTUR. İki İHA aynı irtifada uçar; güvenlik yalnızca görev
seçimine dayanır (rotalar kesişmemeli). Varsayılan atamanın gerekçesi ve en kısa mesafe hesabı:
docs/cbba_plan.md A0.4.2, tests/test_fly_multi.py.
"""

import argparse
import asyncio
import math
from contextlib import AsyncExitStack

from mavsdk.asyncio import ComponentType, Configuration, Mavsdk
from mavsdk.asyncio.plugins.offboard import OffboardAsync, OffboardError, VelocityNedYaw

from swarm_core.dataset import load_boundary, load_obstacles, load_tasks
from swarm_core.environment import Environment
from swarm_sim.fly_task import LocalFrame, fly_mission
from swarm_sim.mission_events import MissionEventSender
from swarm_sim.multi_takeoff_land import UavLink, arm, connect, land, prepare, run_phase, takeoff
from swarm_sim.takeoff_land import StepFailed, run_step, safe_stop
from swarm_viz.geo import GeoFrame, read_world_origin
from swarm_viz.make_world import WORLDS_DIR, world_name_for

# TEST AYARLARI (CLAUDE.md bölüm 14, kural 2): akademik kaynağı yoktur, deney parametresi değildir.
SPAWN_SPACING_M = 3.0      # İHA'lar arası y mesafesi; uav_model.py --spacing ve multi_takeoff_land.py ile aynı
START_CHECK_M = 1.0        # GPS'ten ölçülen başlangıç, beklenenden bu kadar uzaksa uyarı (uçuş durmaz)
# A0.4.2 elle atama (test ayarı): İHA-1 = Deneme A görevleri; İHA-2 = kuzeybatıdaki komşu şeritler.
# Güney (83, 82, 81, 80) seçilmedi: İHA-1'in çaprazını kesiyor, mesafe ~1 m'ye iniyor.
# Gerekçe ve hesap: docs/cbba_plan.md A0.4.2; tests/test_fly_multi.py bunu doğrular.
DEFAULT_ASSIGNMENT = {1: [1, 2, 3, 4], 2: [25, 44, 43, 41]}


def start_points(scenario_path, count, spacing=SPAWN_SPACING_M):
    """Her İHA'nın kalkış noktası (veri seti): alanın sol alt köşesi + i * spacing kuzeye."""
    boundary = load_boundary(scenario_path)
    min_x, min_y = min(x for x, _ in boundary), min(y for _, y in boundary)
    return [(min_x, min_y + i * spacing) for i in range(count)]


async def check_start(uav, geo, expected):
    """GPS konumunu beklenen kalkış noktasıyla karşılaştırır; yalnızca uyarır."""
    pos = await uav.telemetry.position()
    measured = geo.to_world(pos.latitude_deg, pos.longitude_deg)
    d = math.dist(measured, expected)
    note = "" if d <= START_CHECK_M else f"  UYARI: beklenenden {d:.2f} m uzak (sinir {START_CHECK_M} m)"
    print(f"  {uav.prefix}Baslangic: beklenen {expected}, GPS ({measured[0]:.2f}, {measured[1]:.2f}){note}")


async def mission(uav, plan, env, events):
    """Bir İHA'nın görevleri: offboard başlat -> fly_mission -> offboard durdur (PX4 Hold'da bekler)."""
    tag = uav.prefix
    offboard = OffboardAsync(uav.drone)
    origin = plan["ground"]                       # arm öncesi yerdeki konum (fly_task ile aynı)
    frame = LocalFrame(origin.north_m, origin.east_m, *plan["start"])
    yaw_deg = plan["yaw_deg"]
    down_m = origin.down_m - uav.takeoff_alt      # fly_task ile aynı: PX4 kalkış irtifası
    await offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, yaw_deg))
    await run_step("Offboard baslat", offboard.start(), tag)
    await fly_mission(offboard, uav.telemetry, frame, env, plan["start"], plan["tasks"],
                      down_m, yaw_deg, events, uav.expected_system_id, tag, step_no="5")
    await run_step("Offboard durdur (Hold'da bekle)", offboard.stop(), tag)
    print(f"  {tag}Butun gorevler tamamlandi; digeri bitene kadar havada bekliyor.")


def parse_args():
    p = argparse.ArgumentParser(description="Iki IHA ile elle atanmis gorevleri ayni anda ucar.")
    p.add_argument("scenario", help="Senaryo dosyasi, ornek: ~/suruiha/scenarios/AC10_0000.json")
    p.add_argument("--uav1", type=int, nargs="+", required=True, help="IHA-1 (Sistem ID 1) gorevleri, sirayla")
    p.add_argument("--uav2", type=int, nargs="+", required=True, help="IHA-2 (Sistem ID 2) gorevleri, sirayla")
    return p.parse_args()


async def main(scenario_path, task_lists):
    all_tasks = {t.task_id: t for t in load_tasks(scenario_path)}
    for i, ids in enumerate(task_lists, start=1):
        unknown = [t for t in ids if t not in all_tasks]
        if unknown:
            print(f"HATA: IHA-{i} icin senaryoda olmayan gorevler: {unknown}")
            return
    shared = set(task_lists[0]) & set(task_lists[1])
    if shared:
        print(f"HATA: ayni gorev iki IHA'ya atanmis: {sorted(shared)}")
        return

    env = Environment(load_boundary(scenario_path), load_obstacles(scenario_path))
    geo = GeoFrame(*read_world_origin(WORLDS_DIR / f"{world_name_for(scenario_path)}.sdf"))
    starts = start_points(scenario_path, 2)
    uavs = [UavLink("IHA1", 0), UavLink("IHA2", 1)]
    plans = {u.name: {"start": s, "tasks": [all_tasks[t] for t in ids]}
             for u, s, ids in zip(uavs, starts, task_lists)}
    print(f"Senaryo: {scenario_path}, {len(all_tasks)} gorev")
    for u in uavs:
        print(f"  {u.prefix}baslangic {plans[u.name]['start']}, gorevler {[t.task_id for t in plans[u.name]['tasks']]}")
    print("SINIRLILIK: carpismadan kacinma yok; guvenlik gorev seciminde (rotalar kesismemeli).")

    async with AsyncExitStack() as stack:
        mavsdks = []
        for _ in uavs:
            config = Configuration.create_with_component_type(ComponentType.GROUND_STATION)
            mavsdks.append(await stack.enter_async_context(Mavsdk(config)))
        try:
            print("########## 1. Baglanti ##########")
            await asyncio.gather(*(connect(u, m) for u, m in zip(uavs, mavsdks)))
        except StepFailed as e:
            print(f"\nHATA: {e}\nBaglanti asamasinda hata; hicbir IHA arm edilmedi.")
            return

        # Görselleştirme arayüzü (A0.0.5): iki İHA'nın ataması TEK mesajda, başlangıç noktalarıyla
        events = MissionEventSender()
        events.send_assignment({u.expected_system_id: ids for u, ids in zip(uavs, task_lists)}, "manual",
                               scenario_path, start={u.expected_system_id: s for u, s in zip(uavs, starts)})
        try:
            await run_phase("2. Hazirlik (ucus modu, saglik, kalkis irtifasi)", uavs, prepare)
            for u, s in zip(uavs, starts):
                await check_start(u, geo, s)
                plans[u.name]["ground"] = (await u.telemetry.position_velocity_ned()).position
                plans[u.name]["yaw_deg"] = (await u.telemetry.heading()).heading_deg
            await run_phase("3. Arm (iki IHA birlikte)", uavs, arm)
            await run_phase("4. Kalkis (iki IHA birlikte)", uavs, takeoff)
            for u in uavs:
                events.send_event(u.expected_system_id, "takeoff")
            await run_phase("5. Gorevler (iki IHA ayni anda)", uavs,
                            lambda u: mission(u, plans[u.name], env, events))
            await run_phase("6. Inis ve disarm", uavs, land)
            for u in uavs:
                events.send_event(u.expected_system_id, "landed")
            print("\nIki IHA ile gorev ucusu basariyla tamamlandi.")
        except (StepFailed, OffboardError) as e:
            print(f"\nHATA: {e}")
            await asyncio.gather(*(safe_stop(u.action, u.telemetry, u.prefix) for u in uavs))
        finally:
            events.close()


if __name__ == "__main__":
    args = parse_args()
    asyncio.run(main(args.scenario, [args.uav1, args.uav2]))
