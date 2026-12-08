"""TEST ARACI: Uçuş olmadan sahte görev ataması ve görev olayları gönderir (A0.4.1, A0.4.2 denemesi).

fly_task.py / fly_multi.py'nin gönderdiği mesajların aynısını (swarm_sim/mission_events.py) PX4 ve
İHA olmadan gönderir. Böylece live_markers'ın rota ve şerit çizimi Gazebo'da hızlıca denenir.
İHA'ya komut göndermez; deney verisi üretmez. Bekleme süreleri test ayarıdır.

Kullanım (Gazebo ve live_markers açıkken):
  python -m swarm_viz.fake_mission                         # tek İHA: AC10_0000, görev 1 2 3 4, İHA 1
  python -m swarm_viz.fake_mission --tasks 5 6 --uav 2 --step 2
  python -m swarm_viz.fake_mission --two                   # iki İHA: fly_multi.DEFAULT_ASSIGNMENT
  python -m swarm_viz.fake_mission --two --cbba corrected  # iki İHA: aynı 8 görevi CBBA paylaştırır
  python -m swarm_viz.fake_mission --two --cbba corrected --tasks 1 2 3 4 25 44 43 41
"""

import argparse
import heapq
import math
import sys
import time

from swarm_core.dataset import load_tasks
from swarm_sim.mission_events import MissionEventSender

DEFAULT_SCENARIO = "scenarios/AC10_0000.json"
STEP_S = 3.0          # Test ayarı: tek İHA'da olaylar arası bekleme (s); gerçek uçuş süresini temsil etmez
FAKE_SPEED_MS = 10.0  # Test ayarı (--two): şerit süresi = uzunluk / bu hız; gerçek hız (3 m/s) değil, hızlandırılmış
FAKE_TRANSIT_S = 1.5  # Test ayarı (--two): iki şerit arası bekleme


def run(scenario, tasks, uav, step, sender=None, sleep=time.sleep):
    sender = sender or MissionEventSender()
    print(f"Atama gonderiliyor: IHA {uav} -> gorevler {tasks} ({scenario})")
    sender.send_assignment({uav: tasks}, "manual", scenario)
    sleep(step)
    sender.send_event(uav, "takeoff")
    for t in tasks:
        print(f"  task_started {t}")
        sender.send_event(uav, "task_started", t)
        sleep(step)
        print(f"  task_finished {t}")
        sender.send_event(uav, "task_finished", t)
        sleep(step / 2)
    sender.send_event(uav, "landed")
    print("Bitti. (Cizimler live_markers kapatilinca silinir.)")


def schedule_two(scenario, assignment, speed=FAKE_SPEED_MS, transit=FAKE_TRANSIT_S):
    """İki (ya da daha çok) İHA'nın olaylarını zamana göre iç içe sıralar: [(t, uav, olay, görev), ...]."""
    lanes = {t.task_id: t.waypoints for t in load_tasks(scenario)}
    out = []
    for uav, tasks in assignment.items():
        t = transit
        for task in tasks:
            out.append((t, uav, "task_started", task))
            t += math.dist(*lanes[task]) / speed
            out.append((t, uav, "task_finished", task))
            t += transit
    heapq.heapify(out)
    return [heapq.heappop(out) for _ in range(len(out))]


def run_two(scenario, assignment, starts, sender=None, sleep=time.sleep, source="manual", reversed_flags=None,
            obstacle_inflate_m=None):
    sender = sender or MissionEventSender()
    print(f"Atama gonderiliyor (tek mesaj, kaynak {source}): {assignment}, baslangiclar {starts} ({scenario})")
    extra = {} if obstacle_inflate_m is None else {"obstacle_inflate_m": obstacle_inflate_m}
    if obstacle_inflate_m is not None:
        print(f"  engel guvenlik payi: {obstacle_inflate_m:.2f} m (rota buyutulmus engellerle cizilir)")
    if reversed_flags is None:
        sender.send_assignment(assignment, source, scenario, start=starts, **extra)
    else:
        print(f"  ters: {reversed_flags}")
        sender.send_assignment(assignment, source, scenario, reversed_flags=reversed_flags, start=starts, **extra)
    sleep(STEP_S)
    for uav in assignment:
        sender.send_event(uav, "takeoff")
    now = 0.0
    for t, uav, event, task in schedule_two(scenario, assignment):
        sleep(t - now)
        now = t
        print(f"  {t:5.1f} s  IHA {uav}: {event} {task}")
        sender.send_event(uav, event, task)
    for uav in assignment:
        sender.send_event(uav, "landed")
    print("Bitti. (Cizimler live_markers kapatilinca silinir.)")


def cli():
    p = argparse.ArgumentParser(description="TEST ARACI: sahte gorev atamasi ve olaylari gonderir.")
    p.add_argument("--scenario", default=DEFAULT_SCENARIO)
    p.add_argument("--tasks", type=int, nargs="+", default=[1, 2, 3, 4])
    p.add_argument("--uav", type=int, default=1, help="Sistem ID (renk: 1 mavi, 2 turuncu)")
    p.add_argument("--step", type=float, default=STEP_S, help="olaylar arasi bekleme, s (test ayari)")
    p.add_argument("--two", action="store_true", help="iki IHA: fly_multi.DEFAULT_ASSIGNMENT ve baslangiclari")
    p.add_argument("--alt-step", type=float, default=None,
                   help="--cbba ile: IHA-2 ek irtifasi, m (varsayilan params.SIM_ALT_STEP_M); yalnizca mesafe kontrolu")
    p.add_argument("--cbba", choices=("paper_compat", "corrected"),
                   help="--two ile: atamayi CBBA yapsin (--tasks verilmezse DEFAULT_ASSIGNMENT'taki 8 gorev)")
    a = p.parse_args()
    if a.two and a.cbba:
        from swarm_sim import cbba_assign
        from swarm_sim.fly_multi import DEFAULT_ASSIGNMENT, start_points
        ids = a.tasks if "--tasks" in sys.argv else [t for v in DEFAULT_ASSIGNMENT.values() for t in v]
        starts = dict(zip((1, 2), start_points(a.scenario, 2)))
        al = cbba_assign.plan_cbba(a.scenario, ids, [starts[1], starts[2]], a.cbba)
        print(f"CBBA ({a.cbba}): {al.iterations} tur; rota sureleri "
              f"{ {u: round(c, 1) for u, c in al.route_costs.items()} } s")
        from swarm_core.params import SIM_ALT_STEP_M
        dz = SIM_ALT_STEP_M if a.alt_step is None else a.alt_step
        inflate = cbba_assign.flight_inflate_m(a.cbba)          # A6.3: corrected -> engel güvenlik payı
        if inflate is not None:
            print(cbba_assign.describe_inflation(
                cbba_assign.inflation_report(a.scenario, al.assignment, starts, al.reversed, inflate), inflate))
        print("Mesafe kontrolu:\n" + cbba_assign.describe_phases(
            cbba_assign.phase_report(a.scenario, al.assignment, starts, al.reversed, dz=dz, inflate_m=inflate)))
        run_two(a.scenario, al.assignment, starts, source="cbba", reversed_flags=al.reversed,
                obstacle_inflate_m=inflate)
    elif a.two:
        from swarm_sim.fly_multi import DEFAULT_ASSIGNMENT, start_points
        starts = dict(zip(DEFAULT_ASSIGNMENT, start_points(a.scenario, len(DEFAULT_ASSIGNMENT))))
        run_two(a.scenario, DEFAULT_ASSIGNMENT, starts)
    else:
        run(a.scenario, a.tasks, a.uav, a.step)


if __name__ == "__main__":
    cli()
