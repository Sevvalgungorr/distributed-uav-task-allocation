"""TEST ARACI: Uçuş olmadan sahte görev ataması ve görev olayları gönderir (A0.4.1 denemesi).

fly_task.py'nin gönderdiği mesajların aynısını (swarm_sim/mission_events.py) PX4 ve İHA
olmadan gönderir. Böylece live_markers'ın rota ve şerit çizimi Gazebo'da hızlıca denenir.
İHA'ya komut göndermez; deney verisi üretmez. Bekleme süresi test ayarıdır.

Kullanım (Gazebo ve live_markers açıkken):
  python -m swarm_viz.fake_mission                         # AC10_0000, görev 1 2 3 4, İHA 1
  python -m swarm_viz.fake_mission --tasks 5 6 --uav 2 --step 2
"""

import argparse
import time

from swarm_sim.mission_events import MissionEventSender

DEFAULT_SCENARIO = "scenarios/AC10_0000.json"
STEP_S = 3.0   # Test ayarı: olaylar arası bekleme (s); gerçek uçuş süresini temsil etmez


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


def cli():
    p = argparse.ArgumentParser(description="TEST ARACI: sahte gorev atamasi ve olaylari gonderir.")
    p.add_argument("--scenario", default=DEFAULT_SCENARIO)
    p.add_argument("--tasks", type=int, nargs="+", default=[1, 2, 3, 4])
    p.add_argument("--uav", type=int, default=1, help="Sistem ID (renk: 1 mavi, 2 turuncu)")
    p.add_argument("--step", type=float, default=STEP_S, help="olaylar arasi bekleme, s (test ayari)")
    a = p.parse_args()
    run(a.scenario, a.tasks, a.uav, a.step)


if __name__ == "__main__":
    cli()
