"""D8 koşu yöneticisi (şerit bölme): D7 ile aynı düzen — paralel, oturumdan bağımsız, her sonuç bitince diske.

Koşular (kullanıcı isteği 15 Aralık 2026): AC10_0000, ortak kalkış (0,0), corrected, sınırsız kapasite;
İHA 1 / 2 / 4 × L_bölme 100 / 60 / 30 m. L_bölme = ∞ koşulmaz: D7 ana koşusunun sonucudur (aynı ayarlar).
1 İHA koşuları doğruluk kontrolüdür (bölme makespan'ı azaltmamalı; bölünen şerit başına ≤ ~3 s artış).
Sonuçlar: experiments/results/d8/runs/<koşu>.json, ilerleme: experiments/results/d8/progress.log.

Komutlar:
  setsid nohup python -m experiments.d8_runner --run > /dev/null 2>&1 &   # yönetici
  python -m experiments.d8_runner --status
  python -m experiments.d8_runner --job d8_n2_L60                         # tek koşu (yönetici çağırır)
"""

import argparse
import json
import math
import os
import subprocess
import sys
import time
from datetime import datetime

from experiments import d7_uav_count as d7
from experiments import d8_split as d8
from experiments.d7_runner import alive, mem_used_pct, write_json_atomic

RESULTS_DIR = d7.PROJECT_ROOT / "experiments" / "results" / "d8"
RUNS_DIR = RESULTS_DIR / "runs"
STATE_DIR = RESULTS_DIR / "state"
PROGRESS = RESULTS_DIR / "progress.log"

MAX_PARALLEL = 12          # D7 ile aynı (kullanıcı kararı)
MEM_LIMIT_PCT = 80.0       # D7 ile aynı (kullanıcı kararı)
POLL_S = 5.0               # TEST AYARI
START_GAP_S = 3.0          # TEST AYARI
COUNTS = (4, 2, 1)         # en ağır önce
SPLIT_THRESHOLDS = tuple(t for t in d8.THRESHOLDS_M if not math.isinf(t))


def job_id(n, th):
    return f"d8_n{n}_L{int(th)}"


def jobs():
    return [(job_id(n, th), n, th) for n in COUNTS for th in SPLIT_THRESHOLDS]


def log(msg, path=PROGRESS):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "a") as f:
        f.write(f"{datetime.now():%Y-%m-%d %H:%M:%S} {msg}\n")


def run_job(jid, runs_dir=RUNS_DIR, progress=PROGRESS, max_tasks=None, scenario=d7.SCENARIO, spec=None):
    _, n, th = spec or {j[0]: j for j in jobs()}[jid]
    base = d7.load_tasks(scenario)
    if max_tasks:                                            # TEST AYARI: yalnızca testler
        base = base[:max_tasks]
    tasks, halves = d8.split_tasks(base, th)
    env = d7.Environment(d7.load_boundary(scenario), d7.load_obstacles(scenario))
    t0 = last = time.perf_counter()

    def on_round(t, conv):
        nonlocal last
        now = time.perf_counter()
        log(f"{jid}: tur {t} ({now - last:.1f} s, toplam {now - t0:.0f} s), yakinsayan {conv}/{n}", progress)
        last = now

    log(f"{jid}: BASLADI ({n} IHA, L_bolme {th:.0f} m, {len(halves)} serit bolundu, {len(tasks)} gorev)", progress)
    r = d7.run_case(tasks, env, n, d7.MAIN_DEPOT, math.inf, on_round=on_round)
    r.update({"job": jid, "threshold_m": th, "n_tasks": len(tasks), "n_base_tasks": len(base),
              "halves": {str(k): [a, b, list(m)] for k, (a, b, m) in halves.items()},
              "git_commit": d7.git_commit(), "finished": datetime.now().isoformat(timespec="seconds")})
    write_json_atomic(runs_dir / f"{jid}.json", r)
    log(f"{jid}: BITTI makespan {r['makespan_s']:.1f} s, tur {r['rounds']}, cakisma {r['conflicts']}, "
        f"atanan {r['assigned']}/{len(tasks)}, {r['wall_s']:.0f} s", progress)
    return r


def manager():
    STATE_DIR.mkdir(parents=True, exist_ok=True)
    pidfile = STATE_DIR / "manager.pid"
    if pidfile.exists() and alive(int(pidfile.read_text())):
        print(f"Yonetici zaten calisiyor (pid {pidfile.read_text()})")
        return 1
    pidfile.write_text(str(os.getpid()))
    pending = [j[0] for j in jobs() if not (RUNS_DIR / f"{j[0]}.json").exists()]
    log(f"YONETICI basladi (pid {os.getpid()}): {len(pending)} kosu bekliyor, en fazla {MAX_PARALLEL} paralel")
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
                proc = subprocess.Popen([sys.executable, "-m", "experiments.d8_runner", "--job", jid],
                                        cwd=d7.PROJECT_ROOT, stdout=out, stderr=subprocess.STDOUT)
                running[jid] = proc
                (STATE_DIR / f"{jid}.pid").write_text(str(proc.pid))
                log(f"{jid}: baslatildi (pid {proc.pid}, bellek %{mem:.0f}, calisan {len(running)})")
                time.sleep(START_GAP_S)
                continue
            log(f"bellek %{mem:.0f} >= %{MEM_LIMIT_PCT:.0f}: yeni kosu bekletiliyor")
        time.sleep(POLL_S)
    log("YONETICI bitti: butun kosular tamam. Rapor: python -m experiments.d8_report")
    pidfile.unlink(missing_ok=True)
    return 0


def status():
    done = {p.stem: json.loads(p.read_text()) for p in RUNS_DIR.glob("*.json")} if RUNS_DIR.exists() else {}
    mpid = STATE_DIR / "manager.pid"
    print(f"Yonetici: {'CALISIYOR' if mpid.exists() and alive(int(mpid.read_text())) else 'calismiyor'}   "
          f"bellek %{mem_used_pct():.0f}   bitti {len(done)}/{len(jobs())}")
    last = {}
    if PROGRESS.exists():
        for line in PROGRESS.read_text().splitlines():
            parts = line.split(" ", 2)
            if len(parts) == 3 and ":" in parts[2]:
                last[parts[2].split(":", 1)[0]] = parts[2]
    for jid, _, _ in jobs():
        if jid in done:
            r = done[jid]
            print(f"  BITTI     {jid:12s} makespan {r['makespan_s']:7.1f} s  tur {r['rounds']:4d}  {r['wall_s'] / 60:5.1f} dk")
        else:
            print(f"  -         {jid:12s} {last.get(jid, 'baslamadi')}")


def main(argv=None):
    p = argparse.ArgumentParser(description="D8 (serit bolme) kosu yoneticisi")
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
