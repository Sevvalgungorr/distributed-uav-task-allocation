"""D9 — "Neden CBBA?": CBBA (corrected, paper_compat) ile merkezi GA, AC300'den 30 haritada. BİZİM GENİŞLETMEMİZ.

Plan ve onaylı kararlar: docs/cbba_plan.md "D9" (15 Aralık 2026).

Veri: CoverageTasks (https://github.com/kasperg3/CoverageTasks), commit 1208372ee9f170ffa3e10cc2e08982e6eff30b0f,
MIT lisansı (Copyright (c) 2023 Kasper Grøntved), veri seti DOI 10.5281/zenodo.7763104. Seçilen 30 harita
scenarios/AC300/ altına kopyalanır (lisans notu scenarios/README.md'de).

- Harita seçimi: random.Random(SELECT_SEED).sample(sorted(300 ad), 30). Tohum bizim seçimimiz; liste ve kalkışlar
  docs/evidence/d9/maps.json'a yazılır.
- Kalkış (K4): yazarların kodu (T23 main.py) random.seed(1352323)'ü bir kez çağırır ve haritaları os.listdir
  sırasıyla işler; bu sıra sonuç dosyasındaki satır sırasıdır. Her haritada: sınır 1,01 büyütülür, engeller
  merkezlerine göre 0,95 küçültülür, kalkış sınır kutusunda düzgün dağılımla çekilir (engel içi ve alan dışı
  reddedilir) [T23 CoverageProblem.py:46-51]; sonra her CBBA ajanı renk için 3 random.uniform çağırır
  [T23 CBBA.py:28-33]. Bu dizi, her İHA sayısı için kendi sonuç dosyasının sırasıyla yeniden oynatılır
  (2 İHA: 2robots_1500capacity_AC300.csv, 4 İHA: 4robots_750capacity_AC300.csv; ayrı süreçlerde koşulmuşlar).
- Ortak puan (bütün yöntemler): corrected Scorer ile Σ λ^τ [G Eq. 6], τ = birikmiş geçiş süresi; makespan =
  en uzun rota süresi (depoya dönüş dahil, K12).
"""

import json
import math
import random
import time
from pathlib import Path

from shapely.affinity import scale
from shapely.geometry import Point, shape

from baselines import ga as ga_mod
from baselines.fast_cbba import run_cbba_fast
from experiments.d7_report import message_stats
from swarm_core.allocation import run_cbba
from swarm_core.dataset import load_boundary, load_obstacles, load_tasks
from swarm_core.environment import Environment
from swarm_core.scoring import Scorer

PROJECT_ROOT = Path(__file__).resolve().parents[1]
MAPS_DIR = PROJECT_ROOT / "scenarios" / "AC300"
EVIDENCE = PROJECT_ROOT / "docs" / "evidence" / "d9"
MAPS_JSON = EVIDENCE / "maps.json"
COVERAGE_COMMIT = "1208372ee9f170ffa3e10cc2e08982e6eff30b0f"
AUTHORS_DIR = Path.home() / "makaleler" / "trajallocpy_2023" / "benchmarks" / "AC300"

SELECT_SEED = 20261215          # bizim seçimimiz (kayıtlı)
N_MAPS = 30                     # kullanıcı kararı
T23_SEED = 1352323              # [T23 main.py:126-128] (K4)
CONFIGS = {2: 1500.0, 4: 750.0}  # [G Fig. 4–5]; yazarların sonuç dosyaları da bu ikisi
AUTHOR_FILES = {2: "2robots_1500capacity_AC300.csv", 4: "4robots_750capacity_AC300.csv"}
GA_SEEDS = tuple(range(1, 11))  # kullanıcı kararı: 10 tohum (değerler bizim seçimimiz)
BUDGET_X = (1, 5)               # kullanıcı kararı: CBBA corrected CPU süresinin 1× ve 5×'i
N_REF_MAPS = 5                  # eski (yavaş) puanlayıcıyla birebir kontrol yapılan ilk harita sayısı (plan)
BYTES = 8                       # D7 ölçü tanımı: 8 bayt/değer


# ---------- harita seçimi ve kalkışlar ----------
def select_maps(names, seed=SELECT_SEED, k=N_MAPS):
    return sorted(random.Random(seed).sample(sorted(names), k))


def _geoms(path):
    from shapely.geometry import MultiPolygon
    feats = {f["id"]: f for f in json.loads(Path(path).read_text())["features"]}
    obst = feats.get("obstacles", {}).get("geometry")                      # T23: boş geometri atlanır
    return shape(feats["boundary"]["geometry"]), (shape(obst) if obst else MultiPolygon())


def t23_depot(rng, path, n_agents):
    """Bir haritada T23'ün kalkış noktası; rng durumunu T23 ile aynı ilerletir."""
    boundary, obstacles = _geoms(path)
    boundary = scale(boundary, xfact=1.01, yfact=1.01)                       # [T23 main.py:71]
    if obstacles.is_empty:
        restricted = obstacles
    else:
        from shapely.geometry import MultiPolygon
        restricted = MultiPolygon([scale(p, xfact=0.95, yfact=0.95, origin="centroid") for p in obstacles.geoms])
    minx, miny, maxx, maxy = boundary.bounds
    while True:
        pt = Point(rng.uniform(minx, maxx), rng.uniform(miny, maxy))
        if not restricted.contains(pt) and boundary.contains(pt):
            break
    for _ in range(3 * n_agents):                                           # ajan renkleri [T23 CBBA.py:28-33]
        rng.uniform(0, 1)
    return (pt.x, pt.y)


def replay_depots(csv_path, coverage_dir, n_agents):
    """{harita adı: kalkış} — yazarların sonuç dosyasının satır sırasıyla."""
    import csv
    rng = random.Random(T23_SEED)
    out = {}
    with open(csv_path) as f:
        for row in csv.DictReader(f):
            name = Path(row["dataset_name"]).name
            out[name] = t23_depot(rng, Path(coverage_dir) / name, n_agents)
    return out


def author_rows(n_uav, names, authors_dir=AUTHORS_DIR):
    import csv
    with open(Path(authors_dir) / AUTHOR_FILES[n_uav]) as f:
        rows = {Path(r["dataset_name"]).name: r for r in csv.DictReader(f)}
    return {n: {k: float(rows[n][k]) for k in ("maxRouteCost", "totalRouteCosts", "iterations", "computeTime",
                                               "num_tasks")} for n in names if n in rows}


def prepare(coverage_dir, out=MAPS_JSON, maps_dir=MAPS_DIR, authors_dir=AUTHORS_DIR):
    """Haritaları seç, scenarios/AC300'e kopyala, kalkışları yeniden oynat, maps.json yaz."""
    import shutil
    coverage_dir = Path(coverage_dir)
    names = [p.name for p in coverage_dir.glob("*.json")]
    chosen = select_maps(names)
    maps_dir.mkdir(parents=True, exist_ok=True)
    for n in chosen:
        shutil.copyfile(coverage_dir / n, maps_dir / n)
    depots = {n_uav: replay_depots(Path(authors_dir) / AUTHOR_FILES[n_uav], coverage_dir, n_uav)
              for n_uav in CONFIGS}
    data = {"coverage_tasks_commit": COVERAGE_COMMIT, "license": "MIT (Copyright (c) 2023 Kasper Grøntved)",
            "n_all_maps": len(names), "select_seed": SELECT_SEED, "maps": chosen, "t23_seed": T23_SEED,
            "configs": {str(k): v for k, v in CONFIGS.items()},
            "depots": {str(n_uav): {m: list(d[m]) for m in chosen} for n_uav, d in depots.items()},
            "n_tasks": {m: len(load_tasks(maps_dir / m)) for m in chosen},
            "authors": {str(n_uav): author_rows(n_uav, chosen, authors_dir) for n_uav in CONFIGS}}
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(data, ensure_ascii=False, indent=1))
    return data


# ---------- ortak değerlendirme ----------
def evaluate(scorer, start, lanes, paths):
    """paths: İHA başına [(görev indeksi, ters mi)]. Döner: puan, makespan, toplam süre, İHA başına süre."""
    reward, costs = 0.0, []
    for path in paths:
        seq = [(lanes[j][1], lanes[j][0]) if r else lanes[j] for j, r in path]
        reward += scorer.path_reward(start, seq)
        costs.append(scorer.path_cost(start, seq))
    return {"reward": reward, "makespan_s": max(costs) if costs else 0.0, "total_s": sum(costs), "costs": costs}


def central_bytes(n_uav, n_tasks, assigned):
    """GA'nın merkezde topladığı / dağıttığı veri (bizim ölçü tanımımız, 8 bayt/değer)."""
    up_state = n_uav * 3 * BYTES                 # kalkış x, y, kapasite
    up_tasks = n_tasks * 4 * BYTES               # görevler merkezde bilinmiyorsa: iki uç (x, y)
    down = assigned * 2 * BYTES                  # her İHA'ya kendi yolu: görev başına sıra + yön
    return {"uplink_state_B": up_state, "uplink_tasks_B": up_tasks, "downlink_B": down,
            "messages": 2 * n_uav}


def load_map(name, maps_dir=MAPS_DIR):
    path = Path(maps_dir) / name
    tasks = load_tasks(path)
    env = Environment(load_boundary(path), load_obstacles(path))
    lanes = [(tuple(map(float, t.waypoints[0])), tuple(map(float, t.waypoints[-1]))) for t in tasks]
    return tasks, env, lanes


def run_cbba_job(name, n_uav, mode, depot, fast=True, maps_dir=MAPS_DIR):
    tasks, env, lanes = load_map(name, maps_dir)
    cap = CONFIGS[n_uav]
    fn = run_cbba_fast if fast else run_cbba
    c0, w0 = time.process_time(), time.perf_counter()
    alloc = fn(tasks, [tuple(depot)] * n_uav, cap, env, mode)
    cpu, wall = time.process_time() - c0, time.perf_counter() - w0
    idx = {t.task_id: k for k, t in enumerate(tasks)}
    paths = [[(idx[t], r) for t, r in zip(alloc.assignment[u], alloc.reversed[u])] for u in sorted(alloc.assignment)]
    ev = evaluate(Scorer(env, "corrected"), tuple(depot), lanes, paths)
    owners = {}
    for u, ids in alloc.assignment.items():
        for t in ids:
            owners[t] = owners.get(t, 0) + 1
    msgs, per, total = message_stats(n_uav, len(tasks), alloc.iterations)
    return {"map": name, "n_uav": n_uav, "method": f"cbba_{mode}", "fast": fast, "cpu_s": cpu, "wall_s": wall,
            "rounds": alloc.iterations, "messages": msgs, "bytes_per_message": per, "message_bytes": total,
            "assigned": len(owners), "unassigned": len(tasks) - len(owners),
            "conflicts": sum(1 for v in owners.values() if v > 1), "n_tasks": len(tasks),
            "own_route_costs": {str(u): c for u, c in alloc.route_costs.items()},
            "assignment": {str(u): v for u, v in alloc.assignment.items()},
            "reversed": {str(u): v for u, v in alloc.reversed.items()}, **ev}


GA_BASE = {"mu": ga_mod.MU, "lam": ga_mod.LAMBDA, "k": ga_mod.TOURNAMENT_K, "p_cross": ga_mod.P_CROSS,
           "p_mut": ga_mod.P_MUT}                    # [MK23] (baselines/ga.py); ana karşılaştırmada BU kullanılır
# Duyarlılık taraması (kullanıcı isteği 15 Aralık 2026): bir seferde bir parametre; kaynaktaki değer merkezde.
# Çaprazlama oranı kaynakta 1,0 (üst sınır) -> merkezde olamaz; 0,8 ve 0,9 altta. λ = 2µ oranı korunur.
# Ana karşılaştırmada sonradan "en iyi" değer SEÇİLMEZ (önceden belirlenen GA_BASE kullanılır).
SWEEP = {"mu5": {"mu": 5, "lam": 10}, "mu20": {"mu": 20, "lam": 40},
         "pc0.8": {"p_cross": 0.8}, "pc0.9": {"p_cross": 0.9},
         "pm0.05": {"p_mut": 0.05}, "pm0.2": {"p_mut": 0.2}}
N_SWEEP_MAPS = 5                                       # kullanıcı isteği: önce 5 haritada (ilk 5 = ref haritaları)


def run_ga_job(name, n_uav, seed, depot, budget_s, maps_dir=MAPS_DIR, max_iterations=None, variant=None):
    """budget_s: CBBA corrected'ın CPU süresi; kontrol anları BUDGET_X katları. variant: SWEEP anahtarı ya da None."""
    tasks, env, lanes = load_map(name, maps_dir)
    sc = Scorer(env, "corrected")
    prob = ga_mod.Problem(lanes, depot, n_uav, CONFIGS[n_uav], sc)
    cps = {x: x * budget_s for x in BUDGET_X}
    params = dict(GA_BASE, **(SWEEP[variant] if variant else {}))
    res = ga_mod.run_ga(prob, seed, list(cps.values()), max_iterations=max_iterations, **params)
    out = {"map": name, "n_uav": n_uav, "method": "ga" if not variant else f"ga_{variant}", "variant": variant,
           "seed": seed, "budget_ref_cpu_s": budget_s, "n_tasks": len(tasks), "params": params, "budgets": {}}
    for x, cp in cps.items():
        r = res[cp]
        best = r["best"]
        ev = evaluate(sc, tuple(depot), lanes, best.paths)
        assigned = sum(len(p) for p in best.paths)
        out["budgets"][str(x)] = {"cpu_budget_s": cp, "cpu_s": r["cpu_s"], "generations": r["generations"],
                                  "evaluations": r["evaluations"], "ga_fitness": best.fitness,
                                  "assigned": assigned, "unassigned": len(tasks) - assigned, "conflicts": 0,
                                  "central": central_bytes(n_uav, len(tasks), assigned),
                                  "paths": best.paths, **ev}
    return out


# ---------- hızlı puanlayıcının birebir doğrulaması (karar 1) ----------
D7_RESULTS = PROJECT_ROOT / "docs" / "evidence" / "d7" / "results_all.json"
AC10 = PROJECT_ROOT / "scenarios" / "AC10_0000.json"
VERIFY_CASES = ((1, None), (2, None), (4, None), (2, 1200.0), (2, 1500.0), (4, 750.0))   # D7 ana + ek koşular


def _alloc_dict(a):
    return {"assignment": {str(u): v for u, v in a.assignment.items()},
            "reversed": {str(u): v for u, v in a.reversed.items()},
            "rounds": a.iterations, "route_costs": {str(u): c for u, c in a.route_costs.items()}}


def verify_case(mode, n_uav, cap):
    """AC10_0000, kalkış (0,0). corrected: hızlı sonuç D7'nin kayıtlı sonucuyla; paper_compat: hızlı ve eski
    puanlayıcı aynı koşuda. Karşılaştırma `==` (tolerans yok)."""
    tasks = load_tasks(AC10)
    env = Environment(load_boundary(AC10), load_obstacles(AC10))
    capacity = math.inf if cap is None else cap
    c0 = time.process_time()
    fast = _alloc_dict(run_cbba_fast(tasks, [(0.0, 0.0)] * n_uav, capacity, env, mode))
    fast_cpu = time.process_time() - c0
    if mode == "corrected":
        d7 = json.loads(D7_RESULTS.read_text())
        group = "main" if cap is None else "paper_capacity"
        row = next(r for r in d7[group] if r["n_uav"] == n_uav and r["capacity_s"] == cap
                   and tuple(r["depot"]) == (0.0, 0.0))
        ref = {"assignment": row["assignment"], "reversed": row["reversed"], "rounds": row["rounds"],
               "route_costs": {u: v["cost_s"] for u, v in row["per_uav"].items()}}
        ref_cpu, ref_src = row["wall_s"], "D7 kaydı (duvar saati)"
    else:
        c0 = time.process_time()
        ref = _alloc_dict(run_cbba(tasks, [(0.0, 0.0)] * n_uav, capacity, env, mode))
        ref_cpu, ref_src = time.process_time() - c0, "eski puanlayıcı, aynı koşu (CPU)"
    same = {k: fast[k] == ref[k] for k in ref}
    return {"mode": mode, "n_uav": n_uav, "capacity_s": cap, "identical": all(same.values()), "fields": same,
            "rounds": fast["rounds"], "makespan_s": max(fast["route_costs"].values()),
            "fast_cpu_s": fast_cpu, "ref_time_s": ref_cpu, "ref_source": ref_src}
