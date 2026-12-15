"""D9 koşu yöneticisi: D7/D8 ile aynı düzen (paralel, oturumdan bağımsız, her sonuç bitince diske, kaldığı yerden).

Kullanıcı kararları (15 Aralık 2026): D9 koşuları D8 bittikten sonra başlar (yönetici D8 yöneticisi çalıştığı
sürece bekler). Aynı anda en fazla 12 koşu, bellek %80 sınırı (D7 ile aynı).

Koşular (her harita × İHA sayısı):
  cbba_corrected        hızlı puanlayıcı; CPU süresi GA bütçesinin referansı
  cbba_paper_compat     hızlı puanlayıcı
  ga_s1 … ga_s10        cbba_corrected bitince başlar; bütçe 1× ve 5× (tek koşuda iki kontrol anı)
  ref_corrected, ref_paper_compat   yalnızca ilk N_REF_MAPS haritada: ESKİ (yavaş) puanlayıcı; rapor, hızlı
                        sonuçla birebir aynı olup olmadığını yazar.
Sonuçlar: experiments/results/d9/runs/<koşu>.json; ilerleme: experiments/results/d9/progress.log.

Komutlar:
  setsid nohup python -m experiments.d9_runner --run > /dev/null 2>&1 &
  python -m experiments.d9_runner --status
"""

import argparse
import json
import os
import subprocess
import sys
import time
from datetime import datetime

from experiments import d8_runner
from experiments import d9_benchmark as b
from experiments.d7_runner import alive, mem_used_pct, write_json_atomic

RESULTS_DIR = b.PROJECT_ROOT / "experiments" / "results" / "d9"
RUNS_DIR = RESULTS_DIR / "runs"
STATE_DIR = RESULTS_DIR / "state"
PROGRESS = RESULTS_DIR / "progress.log"
MAX_PARALLEL = 12          # D7 kullanıcı kararı
MEM_LIMIT_PCT = 80.0       # D7 kullanıcı kararı
POLL_S = 5.0               # TEST AYARI
WAIT_D8_S = 60.0           # TEST AYARI


def log(msg, path=PROGRESS):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "a") as f:
        f.write(f"{datetime.now():%Y-%m-%d %H:%M:%S} {msg}\n")


def meta():
    return json.loads(b.MAPS_JSON.read_text())


def jobs(m=None):
    """[(kimlik, harita, İHA, yöntem, bağımlılık)] — başlatma önceliği sırasıyla."""
    m = m or meta()
    maps = m["maps"]
    stem = lambda name: name[:-len(".json")]                          # noqa: E731
    out = [(f"{stem(x)}_n{n}_cbba_corrected", x, n, "cbba_corrected", None) for n in b.CONFIGS for x in maps]
    out += [(f"verify_{mode}_n{n}_{'inf' if cap is None else int(cap)}", None, n, f"verify_{mode}", cap)
            for mode in ("corrected", "paper_compat") for n, cap in b.VERIFY_CASES]
    out += [(f"{stem(x)}_n{n}_ref_{mode}", x, n, f"ref_{mode}", None)
            for x in maps[:b.N_REF_MAPS] for n in b.CONFIGS for mode in ("corrected", "paper_compat")]
    out += [(f"{stem(x)}_n{n}_cbba_paper_compat", x, n, "cbba_paper_compat", None) for n in b.CONFIGS for x in maps]
    out += [(f"{stem(x)}_n{n}_ga_s{s}", x, n, f"ga_s{s}", f"{stem(x)}_n{n}_cbba_corrected")
            for n in b.CONFIGS for x in maps for s in b.GA_SEEDS]
    # duyarlılık taraması (ana koşulardan sonra; ilk N_SWEEP_MAPS harita)
    out += [(f"{stem(x)}_n{n}_gasw_{v}_s{s}", x, n, f"gasw_{v}_s{s}", f"{stem(x)}_n{n}_cbba_corrected")
            for v in b.SWEEP for n in b.CONFIGS for x in maps[:b.N_SWEEP_MAPS] for s in b.GA_SEEDS]
    return out


def run_job(jid, runs_dir=RUNS_DIR, maps_dir=b.MAPS_DIR, m=None):
    m = m or meta()
    spec = {j[0]: j for j in jobs(m)}[jid]
    _, name, n, method, dep = spec
    if method.startswith("verify_"):                     # dep alanı burada kapasite
        r = b.verify_case(method[len("verify_"):], n, dep)
        r.update({"job": jid, "finished": datetime.now().isoformat(timespec="seconds")})
        write_json_atomic(runs_dir / f"{jid}.json", r)
        return r
    depot = m["depots"][str(n)][name]
    if method.startswith("ga_s") or method.startswith("gasw_"):
        ref = json.loads((runs_dir / f"{dep}.json").read_text())
        variant, seed = (None, int(method[4:])) if method.startswith("ga_s") else method[5:].rsplit("_s", 1)
        r = b.run_ga_job(name, n, int(seed), depot, ref["cpu_s"], maps_dir=maps_dir, variant=variant)
    elif method.startswith("ref_"):
        r = b.run_cbba_job(name, n, method[4:], depot, fast=False, maps_dir=maps_dir)
        r["method"] = method
    else:
        r = b.run_cbba_job(name, n, method[5:], depot, fast=True, maps_dir=maps_dir)
    r.update({"job": jid, "depot": depot, "git_commit": _git(), "finished": datetime.now().isoformat(timespec="seconds")})
    write_json_atomic(runs_dir / f"{jid}.json", r)
    return r


def _git():
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=b.PROJECT_ROOT, capture_output=True,
                              text=True, check=True).stdout.strip()
    except Exception:                                    # noqa: BLE001 — kayıt için
        return None


def d8_running():
    pid = d8_runner.STATE_DIR / "manager.pid"
    return pid.exists() and alive(int(pid.read_text()))


def manager():
    STATE_DIR.mkdir(parents=True, exist_ok=True)
    pidfile = STATE_DIR / "manager.pid"
    if pidfile.exists() and alive(int(pidfile.read_text())):
        print(f"Yonetici zaten calisiyor (pid {pidfile.read_text()})")
        return 1
    pidfile.write_text(str(os.getpid()))
    if d8_running():
        log("D8 yoneticisi calisiyor: D9 koşulari D8 bitince baslayacak (kullanici karari)")
        while d8_running():
            time.sleep(WAIT_D8_S)
        log("D8 bitti, D9 basliyor")
    all_jobs = jobs()
    pending = [j for j in all_jobs if not (RUNS_DIR / f"{j[0]}.json").exists()]
    log(f"YONETICI basladi (pid {os.getpid()}): {len(pending)}/{len(all_jobs)} kosu bekliyor, en fazla {MAX_PARALLEL} paralel")
    running = {}
    while pending or running:
        for jid, (proc, t0) in list(running.items()):
            if proc.poll() is not None:
                del running[jid]
                (STATE_DIR / f"{jid}.pid").unlink(missing_ok=True)
                ok = proc.returncode == 0 and (RUNS_DIR / f"{jid}.json").exists()
                log(f"{jid}: {'BITTI' if ok else 'HATA (cikis kodu %s; ayrinti state/%s.out)' % (proc.returncode, jid)}"
                    f" ({time.time() - t0:.0f} s)")
        started = False
        if len(running) < MAX_PARALLEL and mem_used_pct() < MEM_LIMIT_PCT:
            for k, j in enumerate(pending):
                dep = j[4] if j[3].startswith(("ga_s", "gasw_")) else None
                if dep and not (RUNS_DIR / f"{dep}.json").exists():
                    if dep not in running and not any(p[0] == dep for p in pending):
                        log(f"{j[0]}: bagimlilik {dep} yok (hata?); atlandi")
                        pending.pop(k)
                        break
                    continue
                pending.pop(k)
                out = open(STATE_DIR / f"{j[0]}.out", "w")
                proc = subprocess.Popen([sys.executable, "-m", "experiments.d9_runner", "--job", j[0]],
                                        cwd=b.PROJECT_ROOT, stdout=out, stderr=subprocess.STDOUT)
                running[j[0]] = (proc, time.time())
                (STATE_DIR / f"{j[0]}.pid").write_text(str(proc.pid))
                started = True
                break
        if not started:
            time.sleep(POLL_S)
    log("YONETICI bitti: butun kosular tamam. Rapor: python -m experiments.d9_report")
    pidfile.unlink(missing_ok=True)
    return 0


def status():
    all_jobs = jobs()
    done = {p.stem for p in RUNS_DIR.glob("*.json")} if RUNS_DIR.exists() else set()
    mpid = STATE_DIR / "manager.pid"
    running = [j[0] for j in all_jobs if j[0] not in done and (STATE_DIR / f"{j[0]}.pid").exists()
               and alive(int((STATE_DIR / f"{j[0]}.pid").read_text()))]
    by = {}
    for j in all_jobs:
        k = ("ga" if j[3].startswith("ga_s") else "ga_tarama" if j[3].startswith("gasw_") else j[3])
        d = by.setdefault(k, [0, 0])
        d[0] += j[0] in done
        d[1] += 1
    print(f"Yonetici: {'CALISIYOR' if mpid.exists() and alive(int(mpid.read_text())) else 'calismiyor'}"
          f"{' (D8 bekleniyor)' if d8_running() else ''}   bellek %{mem_used_pct():.0f}   "
          f"bitti {len(done)}/{len(all_jobs)}, calisan {len(running)}")
    for k, (a, t) in by.items():
        print(f"  {k:20s} {a}/{t}")


def main(argv=None):
    p = argparse.ArgumentParser(description="D9 kosu yoneticisi")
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
