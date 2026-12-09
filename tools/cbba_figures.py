"""Sunum şekilleri: CBBA'nın karar süreci (9 Aralık 2026).

1) cbba_rounds_8task.png — 8 görevlik uçuş örneği (corrected, kalkış (0,0) ve (0,3), kapasite 1200 s [G §V-A]):
   her turda her İHA'nın demeti ve teklifleri, uzlaşmadan sonra her İHA'nın bildiği kazanan, çakışmalar
   ve nihai atama. Görevler: fly_multi'deki CBBA uçuşuyla aynı (1 2 3 4 25 44 43 41, CLAUDE.md §15).
2) cbba_ac10_map.png — AC10 tam harita, 2 İHA: görevler kazanan İHA'nın renginde. Atama YENİDEN
   HESAPLANMAZ; D7 sonucundan okunur (docs/evidence/d7/results.json, ana koşu, 2 İHA).

Değerler koddan gelir. Tur adımları swarm_core/network.run_round'un corrected dalıyla aynı sırada,
iki aşamaya bölünerek çalıştırılır (demet oluşturma -> anlık görüntü -> mesaj -> uzlaşma -> anlık görüntü).
Sonuç run_cbba ile karşılaştırılır; farklıysa betik hata verir.
swarm_core'a dokunmaz.

Çalıştırma:  python -m tools.cbba_figures [--only rounds|slide|explain|map]
  slide: cbba_rounds_8task_sunum.png (tur 1, tur 4, son tur + nihai atama; slayt için)
  explain: tur tur metin dökümü (docs/sunum_cbba_turlari.md bunun üstüne yazıldı)
"""

import argparse
import json
import sys
from pathlib import Path

from shapely.geometry import Polygon

from swarm_core import network
from swarm_core.allocation import run_cbba
from swarm_core.cbba import NONE, CbbaAgent
from swarm_core.dataset import load_boundary, load_obstacles, load_tasks
from swarm_core.environment import Environment
from swarm_core.params import CAPACITY_D1_S
from swarm_core.scoring import Scorer

PROJECT_ROOT = Path(__file__).resolve().parents[1]
SCENARIO = PROJECT_ROOT / "scenarios" / "AC10_0000.json"
FIG_DIR = PROJECT_ROOT / "docs" / "figures"
D7_RESULTS = PROJECT_ROOT / "docs" / "evidence" / "d7" / "results.json"

FLIGHT_TASKS = (1, 2, 3, 4, 25, 44, 43, 41)        # CLAUDE.md §15, A6.1 uçuşu
FLIGHT_STARTS = ((0.0, 0.0), (0.0, 3.0))           # params.SIM_START_SPACING_M = 3 (bizim seçimimiz)
MODE = "corrected"

# Renkler: Gazebo / flight_report ile aynı (OKLab ΔE ve CVD benzetimi A6.3'te hesaplandı, her çift ≥ 17)
UAV_COLORS = {0: "#257de0", 1: "#f47230"}
CONFLICT = "#b0181b"
INK, INK2, GRID, EMPTY = "#191919", "#666666", "#e6e6e6", "#f4f4f4"
OBST_FILL, OBST_EDGE = "#d9d9d9", "#8c8c8c"


def _tr(x, d=2):
    return f"{x:.{d}f}".replace(".", ",")


# ---------- 1) tur tur iz ----------
def _recording(agent, out, ids):
    """agent.decide'ı sarar: her (görev, gönderen) için Choi 2009 Tablo I satırı ve eylemi kaydedilir."""
    original = type(agent).decide.__get__(agent)

    def wrapped(j, k, y_kj, z_kj, s_k):
        row, action = original(j, k, y_kj, z_kj, s_k)
        out[ids[j]] = (k, row, action)
        return row, action
    return wrapped


def trace_rounds(scenario=SCENARIO, task_ids=FLIGHT_TASKS, starts=FLIGHT_STARTS, capacity_s=CAPACITY_D1_S):
    """Döner: {"ids", "rounds": [{"bundle", "bids", "after_z", "conflicts", "converged"}], "final"}."""
    tasks = [t for t in load_tasks(scenario) if t.task_id in set(task_ids)]   # veri seti sırası (plan_cbba gibi)
    env = Environment(load_boundary(scenario), load_obstacles(scenario))
    lanes = [(tuple(map(float, t.waypoints[0])), tuple(map(float, t.waypoints[-1]))) for t in tasks]
    ids = [t.task_id for t in tasks]
    scorer = Scorer(env, MODE)
    agents = [CbbaAgent(i, s, lanes, capacity_s, scorer, len(starts), mode=MODE) for i, s in enumerate(starts)]
    graph = network.full_graph(len(agents))
    rounds = []
    for t in range(1, network.MAX_ROUNDS + 1):
        for a in agents:                                          # 1. aşama: demet oluşturma
            a.build_bundle()
        bundle = {a.id: [ids[j] for j in a.bundle] for a in agents}
        bids = {a.id: {ids[j]: a.y[j] for j in a.bundle} for a in agents}
        pool = [a.message() for a in agents]                      # 2. aşama: mesaj + uzlaşma
        inbox = [{k: pool[k] for k in network.neighbours(graph, i)} for i in range(len(agents))]
        rules = {a.id: {} for a in agents}
        for a in agents:                                          # Tablo I satırı: decide() örnek düzeyinde sarılır
            a.decide = _recording(a, rules[a.id], ids)
        conv = [a.update_task(inbox[i]) for i, a in enumerate(agents)]
        for a in agents:
            del a.decide                                          # sınıf yöntemine geri dön
        after_z = {a.id: {ids[j]: (None if a.z[j] == NONE else a.z[j]) for j in range(len(ids))} for a in agents}
        claimed = [tid for tid in ids if sum(tid in b for b in bundle.values()) > 1]
        released = {a.id: [t for t in bundle[a.id] if t not in [ids[j] for j in a.bundle]] for a in agents}
        rounds.append({"bundle": bundle, "bids": bids, "after_z": after_z, "conflicts": claimed,
                       "converged": sum(conv), "rules": rules, "released": released,
                       "bundle_after": {a.id: [ids[j] for j in a.bundle] for a in agents}})
        if sum(conv) == len(agents):
            break
    final = {a.id: [ids[j] for j in a.path] for a in agents}
    ref = run_cbba(tasks, list(starts), capacity_s, env, MODE)    # tutarlılık: aynı sonuç olmalı
    if {u - 1: v for u, v in ref.assignment.items()} != final or ref.iterations != len(rounds):
        raise RuntimeError("tur izi run_cbba ile ayni sonucu vermedi")
    return {"ids": ids, "rounds": rounds, "final": final, "reversed": {u - 1: v for u, v in ref.reversed.items()},
            "costs": {u - 1: c for u, c in ref.route_costs.items()}}


def plot_rounds(tr, path, show=None, fs=1.0, compact=False):
    """show: gösterilecek tur numaraları (None = hepsi). fs: yazı büyütme. compact: slayt sürümü."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    ids, rounds = tr["ids"], tr["rounds"]
    n_agents = len(tr["final"])
    rows = []                                                     # (etiket, tür, veri)
    for k, r in enumerate(rounds, 1):
        if show is not None and k not in show:
            continue
        for a in range(n_agents):
            rows.append((f"Tur {k} · İHA-{a + 1} teklifi", "bid", (k, a)))
        rows.append((f"Tur {k} · uzlaşma sonrası", "win", k))
    rows.append(("Nihai atama (sıra)", "final", None))

    cw, rh, left, top = 1.0 * fs, 0.42 * fs, 3.3 * fs, 1.2 * fs
    width = left + cw * len(ids) + 1.9 * fs
    height = top + rh * len(rows) + 1.0 * fs
    zoom = 1.6 if compact else 1.0                                # slayt: aynı yerleşim, yazı oransal 1,6 kat
    fig = plt.figure(figsize=(width * 0.92 / fs / zoom, height * 0.92 / fs / zoom), dpi=150 * zoom)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, width)
    ax.set_ylim(height, 0)
    ax.axis("off")

    if compact:
        shown = [k for k in range(1, len(rounds) + 1) if show is None or k in show]
        ax.text(0.2, 0.35 * fs, f"CBBA nasıl karar veriyor? 8 görev, 2 İHA — tur {', '.join(map(str, shown))} "
                f"(toplam {len(rounds)} tur)", fontsize=11, color=INK, weight="bold", va="center")
        ax.text(0.2, 0.75 * fs, "Renkli kutu = teklif. Uzlaşma: sol yarı İHA-1'in, sağ yarı İHA-2'nin bildiği "
                "kazanan; boş = bilinmiyor. Kırmızı çerçeve = çakışma.", fontsize=7, color=INK2, va="center")
    else:
        ax.text(0.2, 0.35, "CBBA karar süreci — 8 görevlik uçuş örneği (corrected, kalkış (0,0) ve (0,3), "
                f"kapasite {CAPACITY_D1_S:.0f} s)", fontsize=11, color=INK, weight="bold", va="center")
        ax.text(0.2, 0.75, "Teklif satırı: İHA'nın o turda demetine aldığı görevler ve teklifi (marjinal puan). "
                "Uzlaşma satırı: hücrenin solu İHA-1'in, sağı İHA-2'nin bildiği kazanan; boş = kazanan yok. "
                "Kırmızı çerçeve: iki İHA aynı görevi istedi (çakışma).", fontsize=7, color=INK2, va="center")
    for c, tid in enumerate(ids):
        ax.text(left + cw * (c + 0.5), top - 0.12, f"Görev {tid}", ha="center", va="bottom", fontsize=8, color=INK)
    ax.text(left + cw * len(ids) + 0.95, top - 0.12, "Çakışma", ha="center", va="bottom", fontsize=8, color=INK)

    for i, (label, kind, data) in enumerate(rows):
        y = top + rh * i
        if kind == "bid" and data[1] == 0 and i > 0:
            ax.plot([0.15, width - 0.15], [y - 0.01 * fs, y - 0.01 * fs], color=INK2, lw=0.6)
        ax.text(left - 0.12, y + rh / 2, label, ha="right", va="center", fontsize=7.5,
                color=INK, weight="bold" if kind == "final" else "normal")
        for c, tid in enumerate(ids):
            x = left + cw * c
            if kind == "bid":
                k, a = data
                r = rounds[k - 1]
                if tid in r["bundle"][a]:
                    ax.add_patch(Rectangle((x + 0.04 * fs, y + 0.04 * fs), cw - 0.08 * fs, rh - 0.08 * fs, color=UAV_COLORS[a], lw=0))
                    ax.text(x + cw / 2, y + rh / 2, _tr(r["bids"][a][tid], 3), ha="center", va="center",
                            fontsize=7, color="white", weight="bold")
                else:
                    ax.add_patch(Rectangle((x + 0.04 * fs, y + 0.04 * fs), cw - 0.08 * fs, rh - 0.08 * fs, color=EMPTY, lw=0))
                if a == 0 and tid in r["conflicts"]:
                    ax.add_patch(Rectangle((x + 0.02, y + 0.02), cw - 0.04, rh * n_agents - 0.04, fill=False,
                                           ec=CONFLICT, lw=1.6))
            elif kind == "win":
                r = rounds[data - 1]
                half = (cw - 0.08) / n_agents
                for a in range(n_agents):
                    w = r["after_z"][a][tid]
                    ax.add_patch(Rectangle((x + 0.04 + half * a, y + 0.06), half - 0.02, rh - 0.12,
                                           color=EMPTY if w is None else UAV_COLORS[w], lw=0))
            else:
                owner = next(a for a, p in tr["final"].items() if tid in p)
                pos = tr["final"][owner].index(tid) + 1
                rev = tr["reversed"][owner][pos - 1]
                ax.add_patch(Rectangle((x + 0.04 * fs, y + 0.04 * fs), cw - 0.08 * fs, rh - 0.08 * fs, color=UAV_COLORS[owner], lw=0))
                label = (f"{pos}. sıra" + ("\nters" if rev else "")) if compact else \
                    (f"İHA-{owner + 1} · {pos}." + (" ters" if rev else ""))   # slaytta İHA'yı renk gösterir
                ax.text(x + cw / 2, y + rh / 2, label, ha="center", va="center", fontsize=6 if compact else 6.5,
                        color="white", weight="bold", linespacing=0.9)
        xr = left + cw * len(ids) + 0.95
        if kind == "bid" and data[1] == 0:
            n_c = len(rounds[data[0] - 1]["conflicts"])
            ax.text(xr, y + rh * n_agents / 2, str(n_c), ha="center", va="center", fontsize=8,
                    color=CONFLICT if n_c else INK2, weight="bold" if n_c else "normal")
        elif kind == "win":
            conv = rounds[data - 1]["converged"]
            ax.text(xr, y + rh / 2, f"yakınsayan {conv}/{n_agents}", ha="center", va="center", fontsize=6.5,
                    color=INK2)

    yb = top + rh * len(rows) + 0.45 * fs
    costs = ", ".join(f"İHA-{a + 1}: {_tr(c, 1)} s" for a, c in sorted(tr["costs"].items()))
    foot = (f"{len(rounds)} turda uzlaştı. Rota süreleri: {costs}. 'ters' = şerit tersine uçulur." if compact else
            f"{len(rounds)} turda yakınsadı. Rota süreleri (depoya dönüş dahil): {costs}. "
            "Değerler swarm_core'un çıktısından; 'ters' = şerit veri setinin tersine uçulur.")
    ax.text(0.2, yb, foot, fontsize=7.5, color=INK2, va="center")
    for a in range(n_agents):
        ax.add_patch(Rectangle((width - 3.2 * fs + a * 1.5 * fs, yb - 0.13 * fs), 0.25 * fs, 0.26 * fs,
                               color=UAV_COLORS[a], lw=0))
        ax.text(width - 2.9 * fs + a * 1.5 * fs, yb, f"İHA-{a + 1}", fontsize=7.5, color=INK, va="center")
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, facecolor="white")
    plt.close(fig)


# ---------- 2) AC10 harita ----------
def plot_map(results_path, path, scenario=SCENARIO, n_uav=2):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    res = json.loads(Path(results_path).read_text())
    row = next(r for r in res["main"] if r["n_uav"] == n_uav)
    tasks = {t.task_id: t for t in load_tasks(scenario)}
    fig, ax = plt.subplots(figsize=(7.4, 7.0), dpi=150)
    bx, by = Polygon(load_boundary(scenario)).exterior.xy
    ax.plot(bx, by, color=INK2, lw=1)
    for o in load_obstacles(scenario):
        ax.add_patch(plt.Polygon(o, closed=True, fc=OBST_FILL, ec=OBST_EDGE, lw=0.8, zorder=1))
    for uav, tids in sorted(row["assignment"].items(), key=lambda kv: int(kv[0])):
        a = int(uav) - 1
        for k, tid in enumerate(tids):
            (x0, y0), (x1, y1) = tasks[tid].waypoints[0], tasks[tid].waypoints[-1]
            ax.plot([x0, x1], [y0, y1], color=UAV_COLORS[a], lw=2.2, solid_capstyle="round", zorder=2,
                    label=f"İHA-{a + 1}: {len(tids)} görev, rota {_tr(row['per_uav'][uav]['cost_s'], 0)} s"
                    if k == 0 else None)
    dx, dy = row["depot"]
    ax.plot(dx, dy, marker="o", ms=9, color=INK, mec="white", mew=2, zorder=4, ls="none",
            label=f"ortak kalkış ({_tr(dx, 0)}, {_tr(dy, 0)})")
    ax.set_aspect("equal")
    ax.set_xlabel("x (m, doğu)", color=INK)
    ax.set_ylabel("y (m, kuzey)", color=INK)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.tick_params(colors=INK2)
    ax.legend(frameon=False, fontsize=8, loc="upper left", bbox_to_anchor=(0.0, -0.08), ncol=2)
    ax.set_title(f"AC10 tam harita, {res['n_tasks']} görev, 2 İHA (CBBA {res['mode']}): {row['rounds']} tur, "
                 f"çakışma {row['conflicts']}, makespan {_tr(row['makespan_s'], 0)} s", color=INK, fontsize=10,
                 loc="left")
    fig.text(0.01, 0.01, "Kaynak: docs/evidence/d7/results.json (D7 ana koşu, sınırsız kapasite). "
             "Gri: engeller (gerçek boyut).", fontsize=7, color=INK2)
    fig.tight_layout()
    fig.savefig(path, facecolor="white")
    plt.close(fig)


SLIDE_ROUNDS = (1, 4)       # sunum sürümü: tur 1, tur 4 ve son tur (kullanıcı isteği)


def explain(tr):
    """Her tur için metin dökümü: teklifler, Tablo I satırları, bırakılan görevler (belge bunun üstüne yazılır)."""
    L = []
    for k, r in enumerate(tr["rounds"], 1):
        L.append(f"--- Tur {k} (cakisma {len(r['conflicts'])}: {r['conflicts']}, yakinsayan {r['converged']})")
        for a in sorted(r["bundle"]):
            bids = ", ".join(f"{t}:{r['bids'][a][t]:.3f}" for t in r["bundle"][a])
            L.append(f"  IHA-{a + 1} demet (eklenme sirasi) [{bids}]")
        for a in sorted(r["rules"]):
            by_row = {}
            for t, (snd, row, action) in r["rules"][a].items():
                by_row.setdefault((row, action), []).append(t)
            rows = "; ".join(f"satir {row} {act}: {ts}" for (row, act), ts in sorted(by_row.items()))
            L.append(f"  IHA-{a + 1} uzlasma (Tablo I): {rows}")
            L.append(f"  IHA-{a + 1} birakilan: {r['released'][a]} -> demet {r['bundle_after'][a]}; "
                     f"bildigi kazananlar {{{', '.join(f'{t}: ' + ('-' if w is None else f'IHA-{w + 1}') for t, w in r['after_z'][a].items())}}}")
    L.append(f"Nihai: " + "; ".join(f"IHA-{a + 1} {p}" for a, p in sorted(tr["final"].items())))
    return "\n".join(L)


def main(argv=None):
    p = argparse.ArgumentParser(description="CBBA karar sureci sekilleri")
    p.add_argument("--only", choices=("rounds", "slide", "explain", "map"))
    args = p.parse_args(argv)
    if args.only in (None, "rounds", "slide", "explain"):
        tr = trace_rounds()
        if args.only in (None, "rounds"):
            out = FIG_DIR / "cbba_rounds_8task.png"
            plot_rounds(tr, out)
            print(f"{len(tr['rounds'])} tur, nihai atama {tr['final']} -> {out}")
        if args.only in (None, "slide"):
            out = FIG_DIR / "cbba_rounds_8task_sunum.png"
            plot_rounds(tr, out, show=SLIDE_ROUNDS + (len(tr["rounds"]),), fs=1.0, compact=True)
            print(f"sunum surumu (tur {SLIDE_ROUNDS + (len(tr['rounds']),)}) -> {out}")
        if args.only in (None, "explain"):
            print(explain(tr))
    if args.only in (None, "map"):
        if not D7_RESULTS.exists():
            print(f"{D7_RESULTS} yok: D7 bitince 'python -m tools.cbba_figures --only map' calistirin")
            return 1
        out = FIG_DIR / "cbba_ac10_map.png"
        plot_map(D7_RESULTS, out)
        print(f"-> {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
