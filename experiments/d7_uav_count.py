"""D7 — İHA sayısı ve bitiş süresi (makespan), AC10_0000. BİZİM GENİŞLETMEMİZ (makalede yok).

Plan ve kararlar: docs/cbba_plan.md "D7 ve D8" (kullanıcı onayı 9 Aralık 2026).
- CBBA corrected modda (K14), hareket modeli / λ / ω makaledeki gibi [G §V] (params.py).
- Ana koşu: ortak kalkış (0,0), SINIRSIZ kapasite (bizim seçimimiz: bütün alan taranınca bitiş süresi).
- Ek koşu: makale kapasiteleri — 2 İHA 1200 s [G §V-A, PDF s. 6] ve 1500 s, 4 İHA 750 s
  [G Fig. 4–5 alt yazıları, PDF s. 7]. 1 İHA için makalede kapasite yok -> ek koşu yok.
- Duyarlılık: 5 rastgele ortak kalkış noktası, K4 kuralı (sınır kutusunda düzgün dağılım; alan dışı ve
  engel içi reddedilir [T23 CoverageProblem.py:69-74]); tek rastgele dizi random.Random(1352323) (T23 tohumu).
- Makespan = en uzun İHA rota süresi = max route_costs (depodan ilk göreve + geçişler + şeritler + depoya
  dönüş; K12, [T23 Experiment.py:43]). CBBA makespan'ı en aza indirmez; sonuç ölçütüdür (C3).
- "Çakışma" = aynı görevin birden çok İHA'nın yolunda olması (CBBA'nın çakışmasız atama hedefi; 0 olmalı).

Çalıştırma:  python -m experiments.d7_uav_count
Çıktılar:    docs/evidence/d7/results.json, results.md;  docs/figures/d7_makespan.png
"""

import argparse
import json
import math
import random
import subprocess
import sys
import textwrap
import time
from pathlib import Path

from shapely.geometry import Point, Polygon

from swarm_core.allocation import run_cbba
from swarm_core.dataset import load_boundary, load_obstacles, load_tasks
from swarm_core.environment import Environment
from swarm_core.params import CAPACITY_D1_ALT_S, CAPACITY_D1_S, CAPACITY_SCALABILITY_S

PROJECT_ROOT = Path(__file__).resolve().parents[1]
SCENARIO = PROJECT_ROOT / "scenarios" / "AC10_0000.json"
OUT_DIR = PROJECT_ROOT / "docs" / "evidence" / "d7"
FIG_PATH = PROJECT_ROOT / "docs" / "figures" / "d7_makespan.png"

MODE = "corrected"                     # K14
COUNTS = (1, 2, 4)                     # kullanıcı kararı
MAIN_DEPOT = (0.0, 0.0)                # bizim seçimimiz: Gazebo kalkış noktası
SEED = 1352323                         # T23 main.py:126-128 (K4); kayıtlı, sabit
N_RANDOM_DEPOTS = 5                    # kullanıcı kararı (duyarlılık analizi)
PAPER_CAPACITIES = {2: (CAPACITY_D1_S, CAPACITY_D1_ALT_S),      # 1200 s [G §V-A]; 1500 s [G Fig. 4]
                    4: (CAPACITY_SCALABILITY_S[4],)}            # 750 s [G Fig. 4]

UAV_BLUE, INK, INK2, GRID = "#257de0", "#191919", "#666666", "#e6e6e6"   # flight_report ile aynı tonlar


# ---------- kalkış noktaları ----------
def sample_depots(boundary, obstacles, rng, k):
    """K4: sınır kutusunda düzgün dağılım; alan dışı ve (gerçek boyut) engel içi noktalar reddedilir."""
    poly = Polygon(boundary)
    obst = [Polygon(o) for o in obstacles]
    x0, y0, x1, y1 = poly.bounds
    out = []
    while len(out) < k:
        p = (rng.uniform(x0, x1), rng.uniform(y0, y1))
        pt = Point(p)
        if poly.contains(pt) and not any(o.contains(pt) for o in obst):
            out.append(p)
    return out


# ---------- tek koşu ----------
def run_case(tasks, env, n, depot, capacity_s, on_round=None):
    t0 = time.perf_counter()
    alloc = run_cbba(tasks, [tuple(depot)] * n, capacity_s, env, MODE, on_round=on_round)
    wall = time.perf_counter() - t0
    owners = {}
    for uav, ids in alloc.assignment.items():
        for tid in ids:
            owners.setdefault(tid, []).append(uav)
    costs = alloc.route_costs
    return {
        "n_uav": n, "depot": list(depot), "capacity_s": None if math.isinf(capacity_s) else capacity_s,
        "makespan_s": max(costs.values()) if costs else 0.0,
        "total_s": sum(costs.values()),
        "rounds": alloc.iterations,
        "assigned": len(owners),
        "unassigned": len(tasks) - len(owners),
        "conflicts": sum(1 for v in owners.values() if len(v) > 1),
        "per_uav": {str(u): {"tasks": len(alloc.assignment[u]), "cost_s": costs[u]} for u in sorted(costs)},
        "assignment": {str(u): v for u, v in alloc.assignment.items()},
        "reversed": {str(u): v for u, v in alloc.reversed.items()},
        "wall_s": wall,
    }


def add_speedup(rows):
    """T1/TN ve verim T1/(N·TN), aynı kalkış noktası ve kapasitedeki 1 İHA'ya göre."""
    base = {(tuple(r["depot"]), r["capacity_s"]): r["makespan_s"] for r in rows if r["n_uav"] == 1}
    for r in rows:
        t1 = base.get((tuple(r["depot"]), r["capacity_s"]))
        if t1 and r["makespan_s"] > 0:
            r["speedup"] = t1 / r["makespan_s"]
            r["efficiency"] = r["speedup"] / r["n_uav"]
    return rows


# ---------- tablo ----------
def _f(x, d=1):
    return "-" if x is None else f"{x:.{d}f}".replace(".", ",")


def table_md(rows, n_tasks):
    head = ("| İHA | Kapasite | Makespan (s) | Toplam uçuş (s) | Tur | Çakışma | Atanan / " + str(n_tasks)
            + " | İHA başına görev | Hızlanma T₁/T_N | Verim |\n|---|---|---|---|---|---|---|---|---|---|\n")
    lines = []
    for r in rows:
        cap = "sınırsız" if r["capacity_s"] is None else f"{r['capacity_s']:.0f} s"
        per = ", ".join(str(v["tasks"]) for v in r["per_uav"].values())
        lines.append(f"| {r['n_uav']} | {cap} | {_f(r['makespan_s'])} | {_f(r['total_s'])} | {r['rounds']} | "
                     f"{r['conflicts']} | {r['assigned']} | {per} | {_f(r.get('speedup'), 2)} | {_f(r.get('efficiency'), 2)} |")
    return head + "\n".join(lines) + "\n"


def sensitivity_md(rows, counts):
    out = ["| İHA | Makespan en az (s) | ortanca (s) | en çok (s) | Hızlanma ortanca |", "|---|---|---|---|---|"]
    for n in counts:
        ms = sorted(r["makespan_s"] for r in rows if r["n_uav"] == n)
        sp = sorted(r["speedup"] for r in rows if r["n_uav"] == n and "speedup" in r)
        if ms:
            mid = ms[len(ms) // 2]
            out.append(f"| {n} | {_f(ms[0])} | {_f(mid)} | {_f(ms[-1])} | {_f(sp[len(sp) // 2] if sp else None, 2)} |")
    return "\n".join(out) + "\n"


# ---------- grafik ----------
def plot(main_rows, sens_rows, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6.4, 4.2), dpi=150)
    ns = [r["n_uav"] for r in main_rows]
    ms = [r["makespan_s"] for r in main_rows]
    t1 = next((r["makespan_s"] for r in main_rows if r["n_uav"] == 1), None)
    if t1:
        xs = [1 + i * 0.05 for i in range(int((max(ns) - 1) / 0.05) + 1)]
        ax.plot(xs, [t1 / x for x in xs], ls=(0, (4, 3)), lw=1.2, color=INK2, zorder=1)
        ax.annotate("ideal T₁/N", (max(ns), t1 / max(ns)), xytext=(6, -2), textcoords="offset points",
                    color=INK2, fontsize=8, va="center")
    if sens_rows:
        ax.scatter([r["n_uav"] + 0.06 for r in sens_rows], [r["makespan_s"] for r in sens_rows], s=22,
                   color=INK2, alpha=0.55, lw=0, zorder=2, label="5 rastgele kalkış (K4, tohum 1352323)")
    ax.plot(ns, ms, color=UAV_BLUE, lw=2, marker="o", ms=7, mec="white", mew=2, zorder=3,
            label="kalkış (0,0)")
    for n, m in zip(ns, ms):
        ax.annotate(f"{m:.0f} s", (n, m), xytext=(0, 9), textcoords="offset points", ha="center",
                    color=INK, fontsize=8)
    ax.set_xticks(ns)
    ax.set_xlabel("İHA sayısı", color=INK)
    ax.set_ylabel("Makespan: en uzun İHA rota süresi (s)", color=INK)
    ax.set_ylim(0, max(ms + [r["makespan_s"] for r in sens_rows]) * 1.15)
    ax.set_xlim(0.7, max(ns) + 0.6)
    ax.grid(axis="y", color=GRID, lw=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2)
    ax.legend(frameon=False, fontsize=8, loc="upper right")
    ax.set_title(textwrap.fill(title, 62), color=INK, fontsize=10, loc="left")   # uzun başlık sağdan kesilmesin
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, bbox_inches="tight", pad_inches=0.15)                # kenardaki yazılar kesilmesin
    plt.close(fig)


# ---------- ana akış ----------
def git_commit():
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=PROJECT_ROOT, capture_output=True,
                              text=True, check=True).stdout.strip()
    except Exception:                                    # noqa: BLE001 — kayıt için; yoksa boş
        return None


def run(scenario=SCENARIO, counts=COUNTS, n_depots=N_RANDOM_DEPOTS, seed=SEED, max_tasks=None,
        paper_caps=True, log=print):
    """Bütün D7 koşuları. Ek koşu (6, 8 İHA; kullanıcı kararı 9 Aralık 2026): --counts 6 8 --depots 0
    --no-paper-caps --out results_more.json (yalnızca ortak kalkış, sınırsız kapasite)."""
    boundary, obstacles = load_boundary(scenario), load_obstacles(scenario)
    tasks = load_tasks(scenario)
    if max_tasks:                                        # TEST AYARI: yalnızca hızlı testler için
        tasks = tasks[:max_tasks]
    env = Environment(boundary, obstacles)               # yol önbelleği bütün koşularda ortak
    depots = sample_depots(boundary, obstacles, random.Random(seed), n_depots)

    def one(n, depot, cap, group):
        t_start = time.perf_counter()

        def progress(t, conv):                           # her 10 turda bir ilerleme satırı
            if t % 10 == 0:
                log(f"    ... {n} IHA: tur {t}, yakinsayan {conv}/{n}, {time.perf_counter() - t_start:.0f} s")
        r = run_case(tasks, env, n, depot, cap, on_round=progress)
        r["group"] = group
        log(f"  [{group}] {n} IHA, kalkis ({depot[0]:.1f}, {depot[1]:.1f}), kapasite "
            f"{'sinirsiz' if r['capacity_s'] is None else r['capacity_s']}: makespan {r['makespan_s']:.1f} s, "
            f"tur {r['rounds']}, cakisma {r['conflicts']}, atanan {r['assigned']}/{len(tasks)} ({r['wall_s']:.0f} s)")
        return r

    log(f"D7: {scenario.name}, {len(tasks)} gorev, mod {MODE}, IHA {list(counts)}")
    main = [one(n, MAIN_DEPOT, math.inf, "ana") for n in counts]
    extra = [one(n, MAIN_DEPOT, c, "makale_kapasitesi") for n in counts if paper_caps
             for c in PAPER_CAPACITIES.get(n, ())]
    sens = [one(n, d, math.inf, "duyarlilik") for d in depots for n in counts]
    add_speedup(main)                                    # kapasiteli ek koşuda 1 İHA yok -> hızlanma yok
    add_speedup(sens)
    return {"scenario": str(Path(scenario).relative_to(PROJECT_ROOT)) if Path(scenario).is_relative_to(PROJECT_ROOT)
            else str(scenario),
            "n_tasks": len(tasks), "mode": MODE, "counts": list(counts), "main_depot": list(MAIN_DEPOT),
            "seed": seed, "random_depots": [list(d) for d in depots], "git_commit": git_commit(),
            "main": main, "paper_capacity": extra, "sensitivity": sens}


def write_outputs(res, out_dir=OUT_DIR, fig_path=FIG_PATH):
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "results.json").write_text(json.dumps(res, ensure_ascii=False, indent=1))
    n = res["n_tasks"]
    md = [f"# D7 — İHA sayısı ve bitiş süresi ({Path(res['scenario']).name}, {n} görev, mod {res['mode']})", "",
          "Bizim genişletmemiz (makalede yok). Plan: docs/cbba_plan.md \"D7 ve D8\". "
          f"Üreten: `python -m experiments.d7_uav_count` (commit {res['git_commit']}).", "",
          "Makespan = en uzun İHA rota süresi (depoya dönüş dahil, K12). Çakışma = aynı görev birden çok İHA'da.", "",
          "## Ana koşu: kalkış (0,0), sınırsız kapasite", "", table_md(res["main"], n)]
    if res["paper_capacity"]:
        md += ["## Ek koşu: makale kapasiteleri (2 İHA 1200/1500 s, 4 İHA 750 s; [G §V-A], [G Fig. 4–5])", "",
               table_md(res["paper_capacity"], n),
               "Hızlanma, aynı kalkıştaki sınırsız kapasiteli 1 İHA'ya göre değil; kapasiteli koşuda 1 İHA yok.", ""]
    md += [f"## Duyarlılık: {len(res['random_depots'])} rastgele ortak kalkış (K4, tohum {res['seed']}), sınırsız kapasite", "",
           "Kalkış noktaları: " + "; ".join(f"({x:.2f}, {y:.2f})" for x, y in res["random_depots"]), "",
           sensitivity_md(res["sensitivity"], res["counts"]), table_md(res["sensitivity"], n)]
    (out_dir / "results.md").write_text("\n".join(md))
    plot(res["main"], res["sensitivity"], fig_path,
         f"D7: İHA sayısı – makespan ({Path(res['scenario']).stem}, {n} görev, CBBA corrected)")


def main(argv=None):
    p = argparse.ArgumentParser(description="D7: IHA sayisi - makespan deneyi (AC10_0000)")
    p.add_argument("--scenario", type=Path, default=SCENARIO)
    p.add_argument("--counts", type=int, nargs="+", default=list(COUNTS))
    p.add_argument("--depots", type=int, default=N_RANDOM_DEPOTS)
    p.add_argument("--seed", type=int, default=SEED)
    p.add_argument("--no-paper-caps", action="store_true", help="makale kapasiteli ek kosu yapilmaz")
    p.add_argument("--out", default=None,
                   help="yalnizca JSON yaz (ornek: results_more.json); tablo ve sekil d7_report ile uretilir")
    args = p.parse_args(argv)
    res = run(args.scenario.resolve(), tuple(args.counts), args.depots, args.seed,
              paper_caps=not args.no_paper_caps, log=lambda s: print(s, flush=True))
    if args.out:
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        (OUT_DIR / args.out).write_text(json.dumps(res, ensure_ascii=False, indent=1))
        print(f"Sonuclar: {OUT_DIR / args.out}")
        return
    write_outputs(res)
    print(f"Sonuclar: {OUT_DIR / 'results.md'}\nSekil: {FIG_PATH}")


if __name__ == "__main__":
    sys.exit(main())
