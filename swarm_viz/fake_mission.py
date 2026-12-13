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
  python -m swarm_viz.fake_mission --two --cbba corrected --tasks 1 2 3 4 25 44 43 41 --formation
  python -m swarm_viz.fake_mission --n 3 --cbba corrected --tasks 1 2 3 4 25 44 43 41 --formation
      (A8.3: N İHA; --n verilince --two gerekmez. Elle atama yalnızca 2 İHA.)
      (A8.2c: CBBA dağılma noktalarından; formasyon gidişi uçuşsuz benzetimden (formation.simulate) alınır:
       lider yolu ve şekil değişimleri FAKE_FORMATION_SPEEDUP kat hızlı gönderilir, sonra görev olayları)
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
FAKE_FORMATION_SPEEDUP = 4.0   # Test ayarı (--formation): benzetimdeki gidiş süresi bu kadar kısaltılarak oynatılır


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


def formation_replay(sim, sender, sleep=time.sleep, speedup=FAKE_FORMATION_SPEEDUP, leader_sid=1):
    """formation.simulate() çıktısını (lider yolu, şekil değişimleri) arayüz mesajı olarak oynatır."""
    if sim.get("leader_path"):
        print(f"  Formasyon yolu (lider IHA {leader_sid}): "
              + " -> ".join(f"({x:.1f}, {y:.1f})" for x, y in sim["leader_path"]))
        sender.send_formation_path(leader_sid, sim["leader_path"])
    t0 = sim["mode_pos"][0][0] if sim.get("mode_pos") else 0.0
    now = 0.0
    for t, mode, pos in sim.get("mode_pos", []):
        wait = (t - t0) / speedup
        sleep(max(0.0, wait - now))
        now = wait
        print(f"  {t:5.1f} s (benzetim)  Formasyon: {'yan yana' if mode == 'yan' else 'tek sira (dar gecit)'}"
              f" ({pos[0]:.1f}, {pos[1]:.1f})")
        sender.send_formation_mode(leader_sid, mode, pos)
    end = sim["phase_t"].get("gidis")
    if end is not None:
        sleep(max(0.0, (end - t0) / speedup - now))
        print(f"  {end:5.1f} s (benzetim)  Lider giris noktasina vardi; formasyon birakiliyor")


def run_two(scenario, assignment, starts, sender=None, sleep=time.sleep, source="manual", reversed_flags=None,
            obstacle_inflate_m=None, before_tasks=None):
    """before_tasks: kalkıştan sonra, görevlerden önce çağrılır (sender) — --formation gidişi için (A8.2c)."""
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
    if before_tasks is not None:
        before_tasks(sender)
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
    p.add_argument("--uav", type=int, default=1, help="Sistem ID (renk: 1 mavi, 2 turuncu, 3 pembe)")
    p.add_argument("--step", type=float, default=STEP_S, help="olaylar arasi bekleme, s (test ayari)")
    p.add_argument("--two", action="store_true", help="iki IHA: fly_multi.DEFAULT_ASSIGNMENT ve baslangiclari")
    p.add_argument("--alt-step", type=float, default=None,
                   help="--cbba ile: IHA-2 ek irtifasi, m (varsayilan params.SIM_ALT_STEP_M); yalnizca mesafe kontrolu")
    p.add_argument("--cbba", choices=("paper_compat", "corrected"),
                   help="--two ile: atamayi CBBA yapsin (--tasks verilmezse DEFAULT_ASSIGNMENT'taki 8 gorev)")
    p.add_argument("--formation", action="store_true",
                   help="--two --cbba ile: formasyonla gidis (A8.2c); rotalar dagilma noktalarindan")
    p.add_argument("--n", type=int, default=None,
                   help="A8.3: IHA sayisi (en az 2; --two'yu icerir). 2'den fazlasi yalnizca --cbba ile")
    a = p.parse_args()
    if a.n is not None:
        if a.n < 2:
            p.error("--n en az 2 olmali")
        a.two = True
    a.n = a.n or 2
    if a.two and a.n > 2 and not a.cbba:
        p.error("2'den fazla IHA icin --cbba gerekli (elle atama yalnizca 2 IHA: DEFAULT_ASSIGNMENT)")
    if a.formation and not (a.two and a.cbba):
        p.error("--formation yalnizca --two (ya da --n) --cbba ile")
    if a.formation:
        cli_formation(a)
    elif a.two and a.cbba:
        from swarm_sim import cbba_assign
        from swarm_sim.fly_multi import DEFAULT_ASSIGNMENT, start_points
        ids = a.tasks if "--tasks" in sys.argv else [t for v in DEFAULT_ASSIGNMENT.values() for t in v]
        starts = dict(zip(range(1, a.n + 1), start_points(a.scenario, a.n)))
        al = cbba_assign.plan_cbba(a.scenario, ids, [starts[u] for u in sorted(starts)], a.cbba)
        print(f"CBBA ({a.cbba}): {al.iterations} tur; rota sureleri "
              f"{ {u: round(c, 1) for u, c in al.route_costs.items()} } s")
        from swarm_core.params import SIM_ALT_STEP_M
        dz = SIM_ALT_STEP_M if a.alt_step is None else a.alt_step
        inflate = cbba_assign.flight_inflate_m(a.cbba)          # A6.3: corrected -> engel güvenlik payı
        if inflate is not None:
            print(cbba_assign.describe_inflation(
                cbba_assign.inflation_report(a.scenario, al.assignment, starts, al.reversed, inflate), inflate))
        from swarm_sim.fly_multi import alt_offsets
        print("Mesafe kontrolu:\n" + cbba_assign.describe_phase_reports(cbba_assign.phase_reports(
            a.scenario, al.assignment, starts, al.reversed, offsets=dict(zip(sorted(starts), alt_offsets(dz, a.n))),
            inflate_m=inflate)))
        run_two(a.scenario, al.assignment, starts, source="cbba", reversed_flags=al.reversed,
                obstacle_inflate_m=inflate)
    elif a.two:
        from swarm_sim.fly_multi import DEFAULT_ASSIGNMENT, start_points
        starts = dict(zip(DEFAULT_ASSIGNMENT, start_points(a.scenario, len(DEFAULT_ASSIGNMENT))))
        run_two(a.scenario, DEFAULT_ASSIGNMENT, starts)
    else:
        run(a.scenario, a.tasks, a.uav, a.step)


def cli_formation(a, sleep=time.sleep, sender=None):
    """--two --cbba --formation: fly_multi --formation'ın gönderdiği mesajların aynısı (uçuşsuz)."""
    from swarm_core.dataset import load_obstacles
    from swarm_sim import cbba_assign
    from swarm_sim import formation as fm
    from swarm_sim.fly_multi import DEFAULT_ASSIGNMENT, start_points
    ids = a.tasks if "--tasks" in sys.argv else [t for v in DEFAULT_ASSIGNMENT.values() for t in v]
    n = getattr(a, "n", 2) or 2
    depots = start_points(a.scenario, n)
    base, al, entry, disp, fmode = cbba_assign.plan_cbba_formation(a.scenario, ids, depots, a.cbba)
    print(f"CBBA ({a.cbba}) kalkistan: {base.assignment}")
    print(f"CBBA ({a.cbba}) dagilma noktalarindan (cizilen): {al.assignment}; giris ({entry[0]:.2f}, {entry[1]:.2f}),"
          f" dagilma " + ", ".join(f"IHA-{i} ({x:.2f}, {y:.2f})" for i, (x, y) in enumerate(disp, start=1)))
    inflate = cbba_assign.flight_inflate_m(a.cbba)
    env = cbba_assign.flight_environment(a.scenario, inflate)
    sim = fm.simulate(depots, entry, env=env, obstacles=load_obstacles(a.scenario))
    starts = dict(zip(range(1, n + 1), disp))
    run_two(a.scenario, al.assignment, starts, sender=sender, sleep=sleep, source="cbba",
            reversed_flags=al.reversed, obstacle_inflate_m=inflate,
            before_tasks=lambda snd: formation_replay(sim, snd, sleep=sleep))
    return sim


if __name__ == "__main__":
    cli()
