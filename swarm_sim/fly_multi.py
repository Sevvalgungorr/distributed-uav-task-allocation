"""N İHA (en az 2; A8.3'ten önce yalnızca 2) ile CoverageTasks görevlerini aynı anda uçar (PX4 SITL + MAVSDK 4.x).

Plan: docs/cbba_plan.md, A0.4.2 (elle atama) ve A6.1 (CBBA ataması).
  Elle:  görevleri kullanıcı seçer (source="manual").
  CBBA:  --cbba MODE ile verilen görev alt kümesini run_cbba iki İHA arasında paylaştırır
         (source="cbba", şerit yönleri dahil). Uçuş ve çizim kodu aynı.

Kullanım (iki PX4 de "Ready for takeoff" dedikten sonra):
    python -m swarm_sim.fly_multi ~/suruiha/scenarios/AC10_0000.json --uav1 1 2 3 4 --uav2 25 44 43 41
    python -m swarm_sim.fly_multi ~/suruiha/scenarios/AC10_0000.json --cbba corrected --tasks 1 2 3 4 25 44 43 41
  N İHA (A8.3): elle her İHA için bir --uav, CBBA'da --n:
    python -m swarm_sim.fly_multi ~/suruiha/scenarios/AC10_0000.json --uav 1 2 3 4 --uav 25 44 43 41 --uav <gorevler>
    python -m swarm_sim.fly_multi ~/suruiha/scenarios/AC10_0000.json --cbba corrected --n 3 --tasks ... --formation
  İHA i (1'den): PX4 -i (i-1), MAVSDK portu 14540+(i-1), Sistem ID i, kalkış (0, 3(i-1)), ek irtifa (i-1)·alt_step.

Çarpışma önleme (A6.2): görev uçuşu sırasında her İHA'nın hız komutu ORCA katmanından geçer
(swarm_sim/avoidance.py, van den Berg vd. 2011). İHA'lar birbirinin konum ve hızını MAVLink
telemetrisinden okur; yaklaşınca hız ayarlanır, tehlike geçince rotaya dönülür. --no-avoid kapatır.
Uçuştan önceki 3B mesafe kontrolü (swarm_sim/separation.py) uçuşu ENGELLEMEZ, yalnızca uyarır.

İrtifa: İHA-1 PX4 kalkış irtifasında, İHA-2 bunun --alt-step metre üstünde uçar (varsayılan
params.SIM_ALT_STEP_M; bizim seçimimiz, simülasyon güvenlik ayarı). Kalkıştan sonra "4b. Irtifa ayari"
aşamasında İHA-2 bulunduğu yerde yükselir; iki İHA da kendi irtifasına varmadan görevler başlamaz.

Ön koşul (CLAUDE.md §15): Gazebo'da x500_vis_0 (0,0) ve x500_vis_1 (0,3); PX4 -i 0 ve -i 1.
    Kalkış aralığı params.SIM_START_SPACING_M = 3 m (bizim seçimimiz). Uçuş öncesi kontrol aşamalara
    ayrılır (separation.check_phases): kalkışta yatay aralık yalnızca bilgi, 10 m eşik görev aşamasında.

Engel güvenlik payı (A6.3): --cbba corrected ile uçuştaki geçiş yolları engeller
params.OBSTACLE_INFLATE_M (0,92 m) dışa büyütülerek hesaplanır (Lozano-Pérez 1983). paper_compat ve
elle atama eski davranışta (%95 küçültme). Uçuştan önce rotanın ne kadar uzadığı yazdırılır.

Uçuş kaydı (A6.3): logs/flight_<zaman>/run.json (ayarlar) ve orca_events.csv (ORCA başlangıç/bitiş,
PX4 saatiyle). Uçuş sonrası rapor ve şekiller: python -m tools.flight_report logs/flight_<zaman>
    -i 0 -> MAVSDK portu 14540, Sistem ID 1;  -i 1 -> 14541, Sistem ID 2  (multi_takeoff_land.py)

Aşamalar: bağlantı -> hazırlık -> arm -> kalkış (ikisi birlikte) -> görevler (ikisi AYNI ANDA,
birbirini beklemeden; biten İHA offboard'dan çıkar ve PX4'ün Hold modunda bekler) -> iniş (birlikte).
Bir İHA'da hata olursa diğerinin işi iptal edilir ve iki İHA için de güvenli durdurma çalışır.

Her görevin uçuşu tek İHA ile aynı koddur: fly_task.fly_mission (geçiş + tarama, hız rampası).

LEGACY NOT (A6.2'ye kadar geçerliydi): "Çarpışmadan kaçınma YOKTUR; güvenlik yalnızca görev seçimine
dayanır." Varsayılan elle atamanın gerekçesi ve en kısa mesafe hesabı (eski 3 m kalkış aralığıyla):
docs/cbba_plan.md A0.4.2, tests/test_fly_multi.py.
"""

import argparse
import asyncio
import math
from contextlib import AsyncExitStack

from mavsdk.asyncio import ComponentType, Configuration, Mavsdk
from mavsdk.asyncio.plugins.offboard import OffboardAsync, OffboardError, PositionNedYaw, VelocityNedYaw

from swarm_core.dataset import load_boundary, load_obstacles, load_tasks
from swarm_core.environment import Environment
from swarm_core.params import CAPACITY_D1_S, SIM_ALT_STEP_M, SIM_START_SPACING_M
from swarm_sim import avoidance, cbba_assign, formation_flight
from swarm_sim.formation import entry_point
from swarm_sim.flight_log import FlightLog, Px4Clock
from swarm_sim.fly_task import SETPOINT_RATE_HZ, LocalFrame, fly_mission
from swarm_sim.mission_events import MissionEventSender
from swarm_sim.multi_takeoff_land import UavLink, arm, connect, land, prepare, run_phase, takeoff
from swarm_sim.takeoff_land import StepFailed, run_step, safe_stop
from swarm_viz.geo import GeoFrame, read_world_origin
from swarm_viz.make_world import WORLDS_DIR, world_name_for

# TEST AYARLARI (CLAUDE.md bölüm 14, kural 2): akademik kaynağı yoktur, deney parametresi değildir.
# İHA'lar arası y mesafesi: params.SIM_START_SPACING_M (3 m, bizim seçimimiz; A6.3'teki 11 m geri alındı).
# LEGACY_SPAWN_SPACING_M: A0.4.2 analizlerinin dayandığı değer (yine 3 m; testler bu adla çağırır).
LEGACY_SPAWN_SPACING_M = 3.0
SPAWN_SPACING_M = SIM_START_SPACING_M   # uav_model.py --spacing varsayılanı ile aynı olmalı
START_CHECK_M = 1.0        # GPS'ten ölçülen başlangıç, beklenenden bu kadar uzaksa uyarı (uçuş durmaz)
# A0.4.2 elle atama (test ayarı): İHA-1 = Deneme A görevleri; İHA-2 = kuzeybatıdaki komşu şeritler.
# Güney (83, 82, 81, 80) seçilmedi: İHA-1'in çaprazını kesiyor, mesafe ~1 m'ye iniyor.
# Gerekçe ve hesap: docs/cbba_plan.md A0.4.2; tests/test_fly_multi.py bunu doğrular.
DEFAULT_ASSIGNMENT = {1: [1, 2, 3, 4], 2: [25, 44, 43, 41]}
TRACK_PERIOD_S = 0.1       # Board'u güncelleme aralığı (test ayarı; uçuş döngüsü 10 Hz ile aynı)
ALT_TOLERANCE_M = 0.3      # İrtifa ayarında hedef irtifaya varmış sayılma farkı (test ayarı)
ALT_STOP_SPEED_M_S = 0.2   # İrtifa ayarında dikey hız bunun altına inince durmuş sayılır (test ayarı)


def alt_offsets(alt_step_m, n=2):
    """İHA başına ek irtifa (m): İHA-i için (i-1)·alt_step_m (A6.1 katmanları; A8.3'te N İHA'ya genişletildi).

    2 İHA'da [0, alt_step]: eskisiyle aynı. 3 İHA'da [0, 5, 10] (varsayılan): komşu katmanlar arası 5 m korunur
    (bizim seçimimiz; formation.simulate'teki base_alt + i·alt_step ile aynı düzen).
    """
    return [i * float(alt_step_m) for i in range(n)]


def count_word(n):
    """Çıktı metni: 2 İHA'da eski metin ("iki") aynen kalsın."""
    return "iki" if n == 2 else str(n)


def start_points(scenario_path, count, spacing=None):
    """Her İHA'nın kalkış noktası (veri seti): alanın sol alt köşesi + i * spacing kuzeye.

    spacing verilmezse SPAWN_SPACING_M (çağrı anında okunur; eski analizler LEGACY_SPAWN_SPACING_M verir).
    """
    spacing = SPAWN_SPACING_M if spacing is None else spacing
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


async def climb_in_place(telemetry, offboard, down_m, yaw_deg):
    """Bulunduğu yatay konumda down_m irtifasına çıkar (PX4 konum denetleyicisi) ve durunca döner."""
    here = (await telemetry.position_velocity_ned()).position
    await offboard.set_position_ned(PositionNedYaw(here.north_m, here.east_m, down_m, yaw_deg))
    while True:
        pv = await telemetry.position_velocity_ned()
        if abs(pv.position.down_m - down_m) < ALT_TOLERANCE_M and abs(pv.velocity.down_m_s) < ALT_STOP_SPEED_M_S:
            print(f"  irtifa {-pv.position.down_m:.2f} m (hedef {-down_m:.2f} m)")
            return
        await offboard.set_position_ned(PositionNedYaw(here.north_m, here.east_m, down_m, yaw_deg))
        await asyncio.sleep(0.1)


async def start_and_climb(uav, plan):
    """Offboard'u başlatır ve İHA'yı kendi uçuş irtifasına çıkarır (aşama 4b)."""
    tag = uav.prefix
    offboard = OffboardAsync(uav.drone)
    origin = plan["ground"]                       # arm öncesi yerdeki konum (fly_task ile aynı)
    # not: plan["frame"] uçuş kaydında da kullanılır (ORCA olayının konumu)
    plan["frame"] = LocalFrame(origin.north_m, origin.east_m, *plan["start"])
    # fly_task ile aynı: PX4 kalkış irtifası; İHA-2 için + alt_offset (simülasyon güvenlik ayarı)
    plan["down_m"] = origin.down_m - uav.takeoff_alt - plan["alt_offset"]
    plan["offboard"] = offboard
    await offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, plan["yaw_deg"]))
    await run_step("Offboard baslat", offboard.start(), tag)
    await run_step(f"Ucus irtifasina cik (kalkis + {plan['alt_offset']:.1f} m)",
                   climb_in_place(uav.telemetry, offboard, plan["down_m"], plan["yaw_deg"]), tag)


async def mission(uav, plan, env, events):
    """Bir İHA'nın görevleri: fly_mission -> offboard durdur (PX4 Hold'da bekler). Offboard 4b'de başladı."""
    tag = uav.prefix
    frame = plan["frame"]
    board = plan["board"]
    # Çarpışma önleme katmanı (A6.2): fly_to'nun hız komutları ORCA'dan geçer; diğer çağrılar aynen.
    offboard = avoidance.AvoidingOffboard(plan["offboard"], uav.telemetry, frame, uav.expected_system_id,
                                          board, 1.0 / SETPOINT_RATE_HZ, VelocityNedYaw, tag,
                                          enabled=plan["avoid"], obstacles=plan.get("obstacles", ()),
                                          env=env)        # A6.5: ORCA sonrası dönüş aynı geçiş ortamıyla
    board.set_cooperative(uav.expected_system_id, plan["avoid"])
    log, clock, uid = plan.get("log"), plan.get("clock"), uav.expected_system_id
    if log is not None:
        offboard.on_change = lambda active, p, alt: log.event(uid, "orca_start" if active else "orca_end",
                                                              clock, p, alt)
    yaw_deg = plan["yaw_deg"]
    down_m = plan["down_m"]
    try:
        await fly_mission(offboard, uav.telemetry, frame, env, plan["start"], plan["tasks"],
                      down_m, yaw_deg, events, uav.expected_system_id, tag, step_no="5")
    finally:
        board.set_cooperative(uav.expected_system_id, False)   # artık kaçınmıyor: diğeri tam sorumlu
        if log is not None:
            log.event(uid, "mission_end", clock)                # açık kalmış ORCA aralığını kapatır
    if offboard.activations:
        print(f"  {tag}Carpisma onleme bu ucusta {offboard.activations} kez devreye girdi.")
    await run_step("Offboard durdur (Hold'da bekle)", plan["offboard"].stop(), tag)
    print(f"  {tag}Butun gorevler tamamlandi; digeri bitene kadar havada bekliyor.")


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="N IHA ile gorevleri ayni anda ucar (elle ya da CBBA atamasi).")
    p.add_argument("scenario", help="Senaryo dosyasi, ornek: ~/suruiha/scenarios/AC10_0000.json")
    p.add_argument("--uav1", type=int, nargs="+", help="Elle: IHA-1 (Sistem ID 1) gorevleri, sirayla (2 IHA)")
    p.add_argument("--uav2", type=int, nargs="+", help="Elle: IHA-2 (Sistem ID 2) gorevleri, sirayla (2 IHA)")
    p.add_argument("--uav", type=int, nargs="+", action="append",
                   help="Elle, N IHA (A8.3): her IHA icin bir --uav, sirayla IHA-1, IHA-2, ... (en az 2)")
    p.add_argument("--n", type=int, default=2, help="CBBA ile: IHA sayisi (varsayilan 2; en az 2)")
    p.add_argument("--cbba", choices=cbba_assign.MODES, help="CBBA ile ata (paper_compat ya da corrected)")
    p.add_argument("--tasks", type=int, nargs="+", help="CBBA'nin paylastiracagi gorevler "
                   "(varsayilan: A0.4.2'deki 8 gorev, test ayari)")
    p.add_argument("--capacity", type=float, default=CAPACITY_D1_S,
                   help="CBBA kapasitesi, s (varsayilan 1200: Gronved 2023 s.6, V-A)")
    p.add_argument("--alt-step", type=float, default=SIM_ALT_STEP_M,
                   help="IHA-2'nin IHA-1'e gore ek irtifasi, m (varsayilan params.SIM_ALT_STEP_M; "
                        "simulasyon guvenlik ayari)")
    p.add_argument("--formation", action="store_true",
                   help="A8.2: kalkistan sonra lider secimi + alana formasyonla gidis, sonra CBBA gorevleri")
    p.add_argument("--no-avoid", action="store_true",
                   help="ORCA carpisma onlemeyi kapat (yalnizca karsilastirma icin; varsayilan ACIK)")
    a = p.parse_args(argv)
    if a.alt_step < 0:
        p.error("--alt-step negatif olamaz")
    if a.n < 2:
        p.error("--n en az 2 olmali")
    if a.cbba:
        if a.uav1 or a.uav2 or a.uav:
            p.error("--cbba ile --uav1/--uav2/--uav birlikte verilmez")
        a.tasks = a.tasks or [t for ids in DEFAULT_ASSIGNMENT.values() for t in ids]
        a.lists = None
    else:
        if a.n != 2:
            p.error("--n yalnizca --cbba ile; elle atamada IHA sayisi --uav sayisidir")
        if a.uav and (a.uav1 or a.uav2):
            p.error("--uav ile --uav1/--uav2 birlikte verilmez")
        if a.uav:
            if len(a.uav) < 2:
                p.error("elle atamada en az 2 --uav verin")
            a.lists = a.uav
        elif a.uav1 and a.uav2:
            a.lists = [a.uav1, a.uav2]
        else:
            p.error("ya --uav1 ve --uav2 (ya da her IHA icin --uav), ya da --cbba MODE verin")
        a.n = len(a.lists)
    return a


def _print_alloc(al):
    for u in sorted(al.assignment):
        print(f"  IHA-{u}: gorevler {al.assignment[u]}, ters {al.reversed[u]}, "
              f"rota suresi {al.route_costs[u]:.1f} s")


def cbba_task_lists(scenario_path, task_ids, mode, capacity_s, formation=False, n=2):
    """CBBA atamasını hesaplar ve yazdırır -> (görev listeleri, yön listeleri, formasyon bilgisi ya da None).

    formation: başlangıç noktası = dağılma noktaları (A8.2b); kalkıştan atamayla karşılaştırma yazdırılır.
    """
    starts = start_points(scenario_path, n)
    if not formation:
        al = cbba_assign.plan_cbba(scenario_path, task_ids, starts, mode, capacity_s)
        print(f"CBBA ({mode}, kapasite {capacity_s:.0f} s): {al.iterations} turda yakinsadi")
        _print_alloc(al)
        return _lists(al), _revs(al), None
    base, al, entry, disp, fmode = cbba_assign.plan_cbba_formation(scenario_path, task_ids, starts, mode,
                                                                   capacity_s)
    print(f"CBBA ({mode}, kapasite {capacity_s:.0f} s), kalkis noktalarindan (karsilastirma icin):")
    _print_alloc(base)
    print(f"Formasyon: giris noktasi ({entry[0]:.2f}, {entry[1]:.2f}), giriste "
          f"{'yan yana' if fmode == 'yan' else 'tek sira'}; dagilma noktalari "
          + ", ".join(f"IHA-{i} ({x:.2f}, {y:.2f})" for i, (x, y) in enumerate(disp, start=1)))
    print(f"CBBA dagilma noktalarindan (UCULACAK atama): {al.iterations} turda yakinsadi"
          + ("" if al.assignment == base.assignment and al.reversed == base.reversed else "  [ATAMA DEGISTI]"))
    _print_alloc(al)
    return _lists(al), _revs(al), {"entry": entry, "starts": disp}


def _lists(al):
    return [al.assignment[u] for u in sorted(al.assignment)]


def _revs(al):
    return [al.reversed[u] for u in sorted(al.reversed)]


async def main(scenario_path, task_lists, source="manual", reversed_lists=None, avoid=True,
               alt_step_m=SIM_ALT_STEP_M, mode=None, log_root=None, formation=False, formation_plan=None):
    """mode: CBBA modu (yalnızca source="cbba"); corrected ise uçuşta engel güvenlik payı (A6.3).

    formation_plan: cbba_task_lists(..., formation=True) çıktısı {"entry", "starts"}; verilirse formasyon bu
    girişe uçar ve uçuş öncesi raporlar görev aşamasını dağılma noktalarından hesaplar (A8.2b).
    """
    all_tasks = {t.task_id: t for t in load_tasks(scenario_path)}
    for i, ids in enumerate(task_lists, start=1):
        unknown = [t for t in ids if t not in all_tasks]
        if unknown:
            print(f"HATA: IHA-{i} icin senaryoda olmayan gorevler: {unknown}")
            return
    n = len(task_lists)
    seen, shared = set(), set()
    for ids in task_lists:
        shared |= seen & set(ids)
        seen |= set(ids)
    if shared:
        print(f"HATA: ayni gorev iki IHA'ya atanmis: {sorted(shared)}")
        return
    ids_ = list(range(1, n + 1))                     # İHA numaraları = Sistem ID 1..n

    reversed_lists = reversed_lists or [[False] * len(ids) for ids in task_lists]
    starts = start_points(scenario_path, n)
    assignment = {u: list(t) for u, t in zip(ids_, task_lists)}
    rev_flags = {u: list(r) for u, r in zip(ids_, reversed_lists)}
    offsets = alt_offsets(alt_step_m, n)
    inflate_m = cbba_assign.flight_inflate_m(mode) if source == "cbba" else None
    mission_starts = formation_plan["starts"] if formation and formation_plan else starts   # A8.2b
    if inflate_m is not None:
        print(cbba_assign.describe_inflation(cbba_assign.inflation_report(
            scenario_path, assignment, dict(zip(ids_, mission_starts)), rev_flags, inflate_m),
            inflate_m))
    reports = cbba_assign.phase_reports(scenario_path, assignment, dict(zip(ids_, mission_starts)), rev_flags,
                                        offsets=dict(zip(ids_, offsets)), inflate_m=inflate_m)
    print("Mesafe kontrolu:\n" + cbba_assign.describe_phase_reports(reports))
    if not all(r["ok"] for r in reports.values()):                     # A6.2: artık engellemez, yalnızca uyarır
        print("UYARI: gorev asamasinda planlanan rotalarda IHA'lar birbirine yaklasiyor; "
              + ("ucusta ORCA carpisma onleme devrede olacak." if avoid
                 else "--no-avoid verildi: carpisma onleme KAPALI!"))
    print(f"Carpisma onleme (ORCA): {'ACIK' if avoid else 'KAPALI'}")

    env = Environment(load_boundary(scenario_path), load_obstacles(scenario_path), obstacle_inflate_m=inflate_m)
    log = FlightLog(**({} if log_root is None else {"root": log_root}))
    log.write_run({"scenario": str(scenario_path), "source": source, "mode": mode,
                   "assignment": {str(k): v for k, v in assignment.items()},
                   "reversed": {str(k): v for k, v in rev_flags.items()},
                   "start": {str(u): list(s) for u, s in zip(ids_, starts)},
                   "alt_offset_m": {str(u): o for u, o in zip(ids_, offsets)},
                   "obstacle_inflate_m": inflate_m, "avoid": avoid, "start_spacing_m": SPAWN_SPACING_M,
                   "formation": formation,
                   "formation_plan": formation_plan})
    print(f"Ucus kaydi: {log.dir}  (ORCA olaylari: {log.csv_path.name})")
    geo = GeoFrame(*read_world_origin(WORLDS_DIR / f"{world_name_for(scenario_path)}.sdf"))
    uavs = [UavLink(f"IHA{i + 1}", i) for i in range(n)]
    board = avoidance.Board()
    obstacles = load_obstacles(scenario_path)        # A6.4: ORCA engel kısıtı (gerçek boyut)
    plans = {u.name: {"start": s, "alt_offset": off, "board": board, "avoid": avoid, "log": log,
                      "obstacles": obstacles,
                      "clock": Px4Clock(),
                      "tasks": [cbba_assign.oriented(all_tasks[t], r) for t, r in zip(ids, revs)]}
             for u, s, off, ids, revs in zip(uavs, starts, offsets, task_lists, reversed_lists)}
    print(f"Senaryo: {scenario_path}, {len(all_tasks)} gorev")
    for u in uavs:
        print(f"  {u.prefix}baslangic {plans[u.name]['start']}, gorevler {[t.task_id for t in plans[u.name]['tasks']]} "
              f"(kaynak {source})")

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

        # Görselleştirme arayüzü (A0.0.5): bütün İHA'ların ataması TEK mesajda, başlangıç noktalarıyla
        events = MissionEventSender()
        events.send_assignment({u.expected_system_id: ids for u, ids in zip(uavs, task_lists)}, source,
                               scenario_path,
                               # A8.2c: --formation'da görev rotaları dağılma noktalarından çizilir
                               start={u.expected_system_id: s for u, s in zip(uavs, mission_starts)},
                               reversed_flags={u.expected_system_id: r for u, r in zip(uavs, reversed_lists)},
                               obstacle_inflate_m=inflate_m)
        stop_clocks = asyncio.Event()
        clocks = [asyncio.create_task(plans[u.name]["clock"].run(u.telemetry, stop_clocks)) for u in uavs]
        try:
            await run_phase("2. Hazirlik (ucus modu, saglik, kalkis irtifasi)", uavs, prepare)
            for u, s in zip(uavs, starts):
                await check_start(u, geo, s)
                plans[u.name]["ground"] = (await u.telemetry.position_velocity_ned()).position
                plans[u.name]["yaw_deg"] = (await u.telemetry.heading()).heading_deg
            await run_phase(f"3. Arm ({count_word(n)} IHA birlikte)", uavs, arm)
            for u in uavs:
                log.event(u.expected_system_id, "armed", plans[u.name]["clock"])
            await run_phase(f"4. Kalkis ({count_word(n)} IHA birlikte)", uavs, takeoff)
            for u in uavs:
                events.send_event(u.expected_system_id, "takeoff")
            await run_phase("4b. Irtifa ayari (" + ", ".join("IHA-%d +%.1f m" % (u, o) for u, o in
                                                             zip(ids_[1:], offsets[1:])) + ")", uavs,
                            lambda u: start_and_climb(u, plans[u.name]))
            stop_tracking = asyncio.Event()
            trackers = [asyncio.create_task(avoidance.track(u.expected_system_id, u.telemetry,
                                                            plans[u.name]["frame"], board, TRACK_PERIOD_S,
                                                            stop_tracking)) for u in uavs]
            sh = election = None
            if formation:                                  # A8.2: lider seçimi + formasyonla gidiş
                entry = (formation_plan["entry"] if formation_plan else
                         entry_point([plans[u.name]["tasks"][0].waypoints[0] for u in uavs]))
                sh = formation_flight.Shared(uavs, board, entry, env, obstacles, events=events)
                election = asyncio.create_task(formation_flight.election_loop(sh))
            try:
                if formation:
                    print("\n########## 5a. Lider secimi (Bully) ##########")
                    await formation_flight.wait_for_leader(sh)
                    await run_phase("5b-5c. Formasyon kurulumu ve alana gidis", uavs,
                                    lambda u: formation_flight.formation_leg(u, plans[u.name], sh))
                    for u in uavs:
                        print(f"  {u.prefix}gorevlere buradan baslar: ({plans[u.name]['start'][0]:.1f}, "
                              f"{plans[u.name]['start'][1]:.1f})")
                for u in uavs:
                    log.event(u.expected_system_id, "mission_start", plans[u.name]["clock"])
                await run_phase(f"5. Gorevler ({count_word(n)} IHA ayni anda)", uavs,
                                lambda u: mission(u, plans[u.name], env, events))
            finally:
                if sh is not None:
                    sh.stop.set()
                    await asyncio.gather(election, return_exceptions=True)
                stop_tracking.set()
                await asyncio.gather(*trackers, return_exceptions=True)
            await run_phase("6. Inis ve disarm", uavs, land)
            for u in uavs:
                events.send_event(u.expected_system_id, "landed")
            print(f"\n{count_word(n).capitalize()} IHA ile gorev ucusu basariyla tamamlandi.")
        except (StepFailed, OffboardError) as e:
            print(f"\nHATA: {e}")
            await asyncio.gather(*(safe_stop(u.action, u.telemetry, u.prefix) for u in uavs))
        finally:
            events.close()
            stop_clocks.set()
            for c in clocks:
                c.cancel()
            await asyncio.gather(*clocks, return_exceptions=True)
            print(f"Ucus kaydi: {log.dir}\n  Rapor ve sekiller: python -m tools.flight_report {log.dir}")


if __name__ == "__main__":
    args = parse_args()
    if args.cbba:
        lists, revs, fplan = cbba_task_lists(args.scenario, args.tasks, args.cbba, args.capacity, args.formation,
                                             n=args.n)
        asyncio.run(main(args.scenario, lists, "cbba", revs, not args.no_avoid, args.alt_step, mode=args.cbba,
                         formation=args.formation, formation_plan=fplan))
    else:
        asyncio.run(main(args.scenario, args.lists, avoid=not args.no_avoid,
                         alt_step_m=args.alt_step, formation=args.formation))
