"""D7 koşu yöneticisi: koşuları paralel, oturumdan bağımsız çalıştırır; her sonuç bitince hemen diske yazılır.

Kullanıcı kararları (9 Aralık 2026):
- İHA sayıları 1, 2, 4, 6. 6 İHA yalnızca ortak kalkış (0,0) ve sınırsız kapasite; 8 İHA çıkarıldı.
- Her koşunun sonucu bitince kendi dosyasına yazılır: experiments/results/d7/runs/<koşu>.json.
  İlerleme kaydı: experiments/results/d7/progress.log.
- Aynı anda en fazla MAX_PARALLEL = 12 koşu; bellek kullanımı MEM_LIMIT_PCT = %80'i geçerse yeni koşu başlatılmaz.
- Sıra: 4 ve 6 İHA ortak kalkış -> 1 ve 2 İHA -> kapasiteli -> rastgele kalkışlar (en ağırlar önce: 4, 2, 1 İHA).
- Kaldığı yerden devam: sonucu olan koşu yeniden çalıştırılmaz.
Koşular birbirinden bağımsızdır; tohum ve kalkış noktaları sabit (K4, tohum 1352323), sonuç sıraya bağlı değil.

Komutlar:
  python -m experiments.d7_runner --run      # yönetici (nohup/setsid ile arka planda başlatılır)
  python -m experiments.d7_runner --status   # durum
  python -m experiments.d7_runner --job ID   # tek koşu (yönetici çağırır)
"""

import argparse
import json
import math
import os
import random
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

from experiments import d7_uav_count as d7

RESULTS_DIR = d7.PROJECT_ROOT / "experiments" / "results" / "d7"
RUNS_DIR = RESULTS_DIR / "runs"
STATE_DIR = RESULTS_DIR / "state"               # pid ve koşu çıktıları (git'e girmez)
PROGRESS = RESULTS_DIR / "progress.log"
META = RESULTS_DIR / "meta.json"

MAX_PARALLEL = 12          # kullanıcı kararı
MEM_LIMIT_PCT = 80.0       # kullanıcı kararı
POLL_S = 5.0               # TEST AYARI: yönetici döngü aralığı
START_GAP_S = 3.0          # TEST AYARI: iki başlatma arası (bellek ölçümü otursun)


# ---------- koşu listesi ----------
def jobs():
    """[(kimlik, İHA sayısı, kalkış türü, kapasite s ya da None, grup)] — çalıştırma sırasıyla."""
    out = [(f"ana_n{n}", n, "main", None, "main") for n in (4, 6, 1, 2)]
    out += [(f"kap_n{n}_{int(c)}", n, "main", c, "paper_capacity")
            for n, caps in sorted(d7.PAPER_CAPACITIES.items()) for c in caps]
    out += [(f"duy_d{k + 1}_n{n}", n, f"random{k}", None, "sensitivity")
            for n in (4, 2, 1) for k in range(d7.N_RANDOM_DEPOTS)]
    return out


def depot_for(kind, depots):
    return d7.MAIN_DEPOT if kind == "main" else tuple(depots[int(kind[len("random"):])])


def random_depots(scenario=d7.SCENARIO):
    return d7.sample_depots(d7.load_boundary(scenario), d7.load_obstacles(scenario),
                            random.Random(d7.SEED), d7.N_RANDOM_DEPOTS)


# ---------- yardımcılar ----------
def mem_used_pct():
    info = {}
    with open("/proc/meminfo") as f:
        for line in f:
            k, v = line.split(":")
            info[k] = int(v.split()[0])
    return 100.0 * (1.0 - info["MemAvailable"] / info["MemTotal"])


def log(msg, path=PROGRESS):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "a") as f:
        f.write(f"{datetime.now():%Y-%m-%d %H:%M:%S} {msg}\n")


def alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except (ProcessLookupError, PermissionError):
        return False


def write_json_atomic(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1))
    os.replace(tmp, path)


# ---------- tek koşu ----------
def run_job(job_id, runs_dir=RUNS_DIR, progress=PROGRESS, max_tasks=None, scenario=d7.SCENARIO):
    spec = {j[0]: j for j in jobs()}[job_id]
    _, n, kind, cap, group = spec
    tasks = d7.load_tasks(scenario)
    if max_tasks:                                            # TEST AYARI: yalnızca testler
        tasks = tasks[:max_tasks]
    env = d7.Environment(d7.load_boundary(scenario), d7.load_obstacles(scenario))
    depot = depot_for(kind, random_depots(scenario))
    t0 = last = time.perf_counter()

    def on_round(t, conv):
        nonlocal last
        now = time.perf_counter()
        log(f"{job_id}: tur {t} ({now - last:.1f} s, toplam {now - t0:.0f} s), yakinsayan {conv}/{n}", progress)
        last = now

    log(f"{job_id}: BASLADI ({n} IHA, kalkis {depot}, kapasite {'sinirsiz' if cap is None else cap})", progress)
    r = d7.run_case(tasks, env, n, depot, math.inf if cap is None else cap, on_round=on_round)
    r.update({"job": job_id, "group": group, "n_tasks": len(tasks), "finished": datetime.now().isoformat(timespec="seconds")})
    write_json_atomic(runs_dir / f"{job_id}.json", r)
    log(f"{job_id}: BITTI makespan {r['makespan_s']:.1f} s, tur {r['rounds']}, cakisma {r['conflicts']}, "
        f"atanan {r['assigned']}/{len(tasks)}, {r['wall_s']:.0f} s", progress)
    return r


# ---------- yönetici ----------
def manager():
    STATE_DIR.mkdir(parents=True, exist_ok=True)
    pidfile = STATE_DIR / "manager.pid"
    if pidfile.exists() and alive(int(pidfile.read_text())):
        print(f"Yonetici zaten calisiyor (pid {pidfile.read_text()})")
        return 1
    pidfile.write_text(str(os.getpid()))
    depots = random_depots()
    write_json_atomic(META, {"scenario": str(d7.SCENARIO.relative_to(d7.PROJECT_ROOT)), "mode": d7.MODE,
                             "seed": d7.SEED, "random_depots": [list(d) for d in depots],
                             "main_depot": list(d7.MAIN_DEPOT), "max_parallel": MAX_PARALLEL,
                             "mem_limit_pct": MEM_LIMIT_PCT, "git_commit": d7.git_commit(),
                             "jobs": [j[0] for j in jobs()]})
    pending = [j[0] for j in jobs() if not (RUNS_DIR / f"{j[0]}.json").exists()]
    log(f"YONETICI basladi (pid {os.getpid()}): {len(pending)} kosu bekliyor, en fazla {MAX_PARALLEL} paralel, "
        f"bellek siniri %{MEM_LIMIT_PCT:.0f}")
    running = {}
    while pending or running:
        for jid, proc in list(running.items()):
            if proc.poll() is not None:
                del running[jid]
                (STATE_DIR / f"{jid}.pid").unlink(missing_ok=True)
                if proc.returncode != 0 or not (RUNS_DIR / f"{jid}.json").exists():
                    log(f"{jid}: HATA (cikis kodu {proc.returncode}); ayrinti: state/{jid}.out")
        if pending and len(running) < MAX_PARALLEL:
            mem = mem_used_pct()
            if mem < MEM_LIMIT_PCT:
                jid = pending.pop(0)
                out = open(STATE_DIR / f"{jid}.out", "w")
                proc = subprocess.Popen([sys.executable, "-m", "experiments.d7_runner", "--job", jid],
                                        cwd=d7.PROJECT_ROOT, stdout=out, stderr=subprocess.STDOUT)
                running[jid] = proc
                (STATE_DIR / f"{jid}.pid").write_text(str(proc.pid))
                log(f"{jid}: baslatildi (pid {proc.pid}, bellek %{mem:.0f}, calisan {len(running)})")
                time.sleep(START_GAP_S)
                continue
            log(f"bellek %{mem:.0f} >= %{MEM_LIMIT_PCT:.0f}: yeni kosu bekletiliyor")
        time.sleep(POLL_S)
    log("YONETICI bitti: butun kosular tamam. Rapor: python -m experiments.d7_report")
    pidfile.unlink(missing_ok=True)
    return 0


# ---------- durum ----------
def status():
    all_jobs = [j[0] for j in jobs()]
    done = {p.stem: json.loads(p.read_text()) for p in RUNS_DIR.glob("*.json")} if RUNS_DIR.exists() else {}
    mpid = STATE_DIR / "manager.pid"
    m_alive = mpid.exists() and alive(int(mpid.read_text()))
    running = [j for j in all_jobs if j not in done and (STATE_DIR / f"{j}.pid").exists()
               and alive(int((STATE_DIR / f"{j}.pid").read_text()))]
    pending = [j for j in all_jobs if j not in done and j not in running]
    print(f"Yonetici: {'CALISIYOR' if m_alive else 'calismiyor'}   bellek %{mem_used_pct():.0f}   "
          f"bitti {len(done)}/{len(all_jobs)}, calisan {len(running)}, bekleyen {len(pending)}")
    for j in all_jobs:
        if j in done:
            r = done[j]
            print(f"  BITTI    {j:14s} makespan {r['makespan_s']:7.1f} s  tur {r['rounds']:4d}  "
                  f"cakisma {r['conflicts']}  {r['wall_s'] / 60:5.1f} dk")
    last = {}
    if PROGRESS.exists():
        for line in PROGRESS.read_text().splitlines():
            parts = line.split(" ", 2)
            if len(parts) == 3 and ":" in parts[2]:
                last[parts[2].split(":", 1)[0]] = line
    for j in running:
        print(f"  CALISIYOR {j:13s} {last.get(j, '').split(' ', 2)[-1] if j in last else ''}")
    if pending:
        print("  BEKLIYOR " + " ".join(pending))
    if not m_alive and pending:
        print("Not: yonetici calismiyor; devam icin yeniden baslatin (bitmis kosular atlanir).")


def main(argv=None):
    p = argparse.ArgumentParser(description="D7 kosu yoneticisi")
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--run", action="store_true")
    g.add_argument("--status", action="store_true")
    g.add_argument("--job")
    a = p.parse_args(argv)
    if a.run:
        return manager()
    if a.status:
        return status()
    run_job(a.job)
    return 0


if __name__ == "__main__":
    sys.exit(main())
