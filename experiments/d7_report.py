"""D7 raporu: koşu sonuçlarını (JSON) birleştirir, ek ölçütleri hesaplar, tablo ve şekilleri yazar.

Ek ölçütler (kullanıcı isteği, 9 Aralık 2026) — koşuları YENİDEN ÇALIŞTIRMADAN kayıtlardan hesaplanır:
- Mesaj sayısı = tur × N × (N − 1). Gerekçe: tam bağlı ağ [G §V]; her turda her İHA her komşusuna bir
  mesaj bırakır (swarm_core/network.run_round, [T23 Experiment.py:120-131]).
- Mesaj boyutu: mesaj (y, z, s) [Choi 2009 §IV-B; cbba.CbbaAgent.message]: y ve z görev başına birer değer,
  s İHA başına (kimlik, zaman) çifti. BİZİM ÖLÇÜ TANIMIMIZ: her değer 8 bayt (float64/int64), sıkıştırma ve
  başlık yok -> bir mesaj = 8·2·n_görev + 16·N bayt. Gerçek bir telsiz protokolünün boyutu değildir.
- Hesap süresi: run_case'in ölçtüğü duvar saati süresi (tek çekirdek, Python; makineye bağlı).
- Yakınlaşma: CBBA rotaları hız rampası modeliyle (separation.ramp_positions, her köşede duruş) aynı anda
  ortak kalkıştan başlatılır; görevini bitiren İHA son noktasında bekler (fly_multi gibi; depoya dönüş
  bacağı dahil DEĞİL). Bir İHA çifti için "yakınlaşma" = mesafenin 10 m'den (SIM_MIN_SEPARATION_M) büyükken
  10 m'nin altına inmesi. Ortak kalkıştaki ilk ayrılma (başlangıçta mesafe 0) sayılmaz (check_phases kuralı).
  Yatay mesafe (irtifa farkı yok): Python deneyinde irtifa katmanı yok; en kötü durum.

Çalıştırma:  python -m experiments.d7_report   (experiments/results/d7/runs/*.json -> docs/evidence/d7/results.md + şekiller)
"""

import json
import math
import textwrap
from itertools import combinations
from pathlib import Path

from experiments.d7_uav_count import FIG_PATH, GRID, INK, INK2, OUT_DIR, PROJECT_ROOT, UAV_BLUE, _f
from swarm_core.params import SIM_MIN_SEPARATION_M
from swarm_sim import cbba_assign, separation

MSG_FIG_PATH = PROJECT_ROOT / "docs" / "figures" / "d7_messages.png"
BYTES_PER_VALUE = 8          # bizim ölçü tanımımız (float64/int64)
DT = separation.DT           # 0,1 s, test ayarı (separation ile aynı)


# ---------- mesajlar ----------
def message_stats(n_uav, n_tasks, rounds):
    """Döner: (mesaj sayısı, mesaj başına bayt, toplam bayt)."""
    msgs = rounds * n_uav * (n_uav - 1)
    per = BYTES_PER_VALUE * (2 * n_tasks) + 2 * BYTES_PER_VALUE * n_uav
    return msgs, per, msgs * per


# ---------- yakınlaşma ----------
def close_events(dist, min_m=SIM_MIN_SEPARATION_M):
    """Döner: (yakınlaşma sayısı, ilk ayrılmadan sonra 10 m altında geçen örnek sayısı)."""
    events, below, cleared, prev_far = 0, 0, False, False
    for d in dist:
        far = d >= min_m
        if far:
            cleared = True
        elif cleared:
            below += 1
            if prev_far:
                events += 1
        prev_far = far
    return events, below


def proximity(scenario, row, dt=DT):
    """Bir koşunun bütün İHA çiftleri için yakınlaşma sayısı ve 10 m altı süre (s)."""
    assignment = {int(k): v for k, v in row["assignment"].items() if v}
    reversed_flags = {int(k): v for k, v in row["reversed"].items()}
    starts = {u: tuple(row["depot"]) for u in assignment}
    routes = cbba_assign.planned_routes(scenario, assignment, starts, reversed_flags)
    pos = {u: separation.ramp_positions(r, dt=dt) for u, r in routes.items()}
    n = max((len(p) for p in pos.values()), default=0)
    for p in pos.values():
        p += [p[-1]] * (n - len(p))
    events, below = 0, 0
    for a, b in combinations(sorted(pos), 2):
        e, s = close_events([math.dist(x, y) for x, y in zip(pos[a], pos[b])])
        events, below = events + e, below + s
    return {"events": events, "below_s": below * dt, "pairs": len(pos) * (len(pos) - 1) // 2}


def enrich(res, scenario):
    n_tasks = res["n_tasks"]
    for group in ("main", "paper_capacity", "sensitivity"):
        for r in res.get(group, []):
            r["messages"], r["bytes_per_message"], r["message_bytes"] = message_stats(r["n_uav"], n_tasks, r["rounds"])
            if "proximity" not in r:
                r["proximity"] = proximity(scenario, r)
    return res


# Kesintiden önceki ilk koşunun kayıttaki değerleri (9 Aralık 2026, sonuç dosyası kaybolmuştu): tekrarlanabilirlik
REFERENCE_FIRST_RUN = {1: (1812.6, 1), 2: (1075.5, 65)}   # İHA -> (makespan s, tur)


def load_runs(runs_dir, meta_path):
    """experiments/results/d7/runs/*.json + meta.json -> rapor yapısı (gruplar sıralı)."""
    meta = json.loads(Path(meta_path).read_text())
    runs = [json.loads(p.read_text()) for p in sorted(Path(runs_dir).glob("*.json"))]
    res = dict(meta)
    res["n_tasks"] = runs[0]["n_tasks"] if runs else 0
    res["main"] = sorted([r for r in runs if r["group"] == "main"], key=lambda r: r["n_uav"])
    res["paper_capacity"] = sorted([r for r in runs if r["group"] == "paper_capacity"],
                                   key=lambda r: (r["n_uav"], r["capacity_s"]))
    res["sensitivity"] = sorted([r for r in runs if r["group"] == "sensitivity"],
                                key=lambda r: (r["job"].split("_")[1], r["n_uav"]))
    res["counts"] = [r["n_uav"] for r in res["main"]]
    return res


def pending_jobs(runs, job_list):
    """Sonucu henüz yazılmamış koşular (ara rapor için): [(kimlik, İHA sayısı, grup)]."""
    done = {r["job"] for r in runs}
    return [(j, n, g) for j, n, _, _, g in job_list if j not in done]


def reproducibility(main_rows, ref=REFERENCE_FIRST_RUN):
    out = []
    for r in main_rows:
        if r["n_uav"] in ref:
            ms, rounds = ref[r["n_uav"]]
            ok = round(r["makespan_s"], 1) == ms and r["rounds"] == rounds
            out.append((r["n_uav"], ms, rounds, round(r["makespan_s"], 1), r["rounds"], ok))
    return out


def add_marginal(rows):
    prev = None
    for r in rows:
        if prev is not None:
            r["gain_s"] = prev["makespan_s"] - r["makespan_s"]
            r["gain_pct"] = 100.0 * r["gain_s"] / prev["makespan_s"]
            r["gain_per_added_uav_s"] = r["gain_s"] / (r["n_uav"] - prev["n_uav"])
        prev = r
    return rows


# ---------- tablolar ----------
def _kb(b):
    return _f(b / 1024.0, 1)


def table_full(rows, n_tasks):
    head = ("| İHA | Kapasite | Makespan (s) | Toplam uçuş (s) | Tur | Çakışma | Atanan / " + str(n_tasks)
            + " | Mesaj | Toplam mesaj (KiB) | Hesap süresi (s) | Yakınlaşma (<10 m) | 10 m altı süre (s) "
            "| Hızlanma T₁/T_N | Verim |\n|" + "---|" * 14 + "\n")
    out = []
    for r in rows:
        cap = "sınırsız" if r["capacity_s"] is None else f"{r['capacity_s']:.0f} s"
        pr = r["proximity"]
        out.append(f"| {r['n_uav']} | {cap} | {_f(r['makespan_s'])} | {_f(r['total_s'])} | {r['rounds']} | "
                   f"{r['conflicts']} | {r['assigned']} | {r['messages']} | {_kb(r['message_bytes'])} | "
                   f"{_f(r['wall_s'], 0)} | {pr['events']} | {_f(pr['below_s'])} | {_f(r.get('speedup'), 2)} | "
                   f"{_f(r.get('efficiency'), 2)} |")
    return head + "\n".join(out) + "\n"


def table_marginal(rows):
    out = ["| Geçiş | Makespan kazancı (s) | Kazanç (%) | Eklenen İHA başına kazanç (s) | Mesaj artışı (kat) |",
           "|---|---|---|---|---|"]
    prev = None
    for r in rows:
        if prev is not None and "gain_s" in r:
            ratio = r["messages"] / prev["messages"] if prev["messages"] else None
            out.append(f"| {prev['n_uav']} → {r['n_uav']} | {_f(r['gain_s'])} | {_f(r['gain_pct'])} | "
                       f"{_f(r['gain_per_added_uav_s'])} | {_f(ratio, 1) if ratio else '-'} |")
        prev = r
    return "\n".join(out) + "\n"


# ---------- şekiller ----------
def _style(ax):
    ax.grid(axis="y", color=GRID, lw=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2)


def plot_messages(rows, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rows = [r for r in rows if r["n_uav"] > 1]
    fig, ax = plt.subplots(figsize=(6.4, 4.2), dpi=150)
    ns, ms = [r["n_uav"] for r in rows], [r["messages"] for r in rows]
    ax.plot(ns, ms, color=UAV_BLUE, lw=2, marker="o", ms=7, mec="white", mew=2, zorder=3)
    for k, r in enumerate(rows):
        first = k == 0                                   # ilk nokta eksene yakın: ortala; diğerleri çizginin solunda
        ax.annotate(f"{r['messages']:,} mesaj\n{r['rounds']} tur".replace(",", "."), (r["n_uav"], r["messages"]),
                    xytext=(0, 12) if first else (-8, 10), textcoords="offset points",
                    ha="center" if first else "right", color=INK, fontsize=8)
    ax.set_xticks(ns)
    ax.set_xlabel("İHA sayısı", color=INK)
    ax.set_ylabel("Gönderilen mesaj sayısı (tur × N × (N−1))", color=INK)
    ax.set_ylim(0, max(ms) * 1.25)
    ax.set_xlim(min(ns) - 0.6, max(ns) + 0.6)
    _style(ax)
    ax.set_title(textwrap.fill(title, 62), color=INK, fontsize=10, loc="left")   # uzun başlık sağdan kesilmesin
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, bbox_inches="tight", pad_inches=0.15)                # kenardaki yazılar kesilmesin
    plt.close(fig)


# ---------- ana akış ----------
def build(runs_dir=None, meta_path=None, out_dir=OUT_DIR, fig_path=FIG_PATH, msg_fig_path=MSG_FIG_PATH):
    from experiments import d7_runner, d7_uav_count as d7
    res = load_runs(runs_dir or d7_runner.RUNS_DIR, meta_path or d7_runner.META)
    scenario = PROJECT_ROOT / res["scenario"]
    enrich(res, scenario)
    d7.add_speedup(res["main"])
    d7.add_speedup(res["sensitivity"])
    add_marginal(res["main"])
    res["reproducibility"] = reproducibility(res["main"])
    res["pending"] = pending_jobs(res["main"] + res["paper_capacity"] + res["sensitivity"], d7_runner.jobs())
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "results_all.json").write_text(json.dumps(res, ensure_ascii=False, indent=1))
    n = res["n_tasks"]
    name = Path(res["scenario"]).name
    md = [f"# D7 — İHA sayısı ve bitiş süresi ({name}, {n} görev, mod {res['mode']})", "",
          "Bizim genişletmemiz (makalede yok). Plan: docs/cbba_plan.md \"D7 ve D8\". Koşular: "
          f"`python -m experiments.d7_runner` (commit {res.get('git_commit')}), her koşu "
          "`experiments/results/d7/runs/`; tablo ve şekiller `python -m experiments.d7_report`.", "",
          "- Makespan = en uzun İHA rota süresi (depoya dönüş dahil, K12). Çakışma = aynı görev birden çok İHA'da.",
          "- Mesaj = tur × N × (N−1) (tam bağlı ağ). Boyut: bizim ölçü tanımımız, 8 bayt/değer, mesaj = "
          "8·2·n_görev + 16·N bayt.",
          "- Yakınlaşma: rotalar hız modeliyle, ortak kalkıştan aynı anda; iki İHA 10 m'nin üstündeyken altına "
          "inerse 1 sayılır; ilk ayrılma ve depoya dönüş dahil değil; yatay mesafe (irtifa katmanı yok).",
          f"- Hesap süresi duvar saati, tek çekirdek; koşular paralel çalıştı (en fazla {res.get('max_parallel')}), "
          "makine yükü süreyi etkiler.", ""]
    if res["pending"]:
        md += ["> **ARA RAPOR.** Henüz bitmemiş koşular: "
               + ", ".join(f"`{j}` ({n_} İHA)" for j, n_, _ in res["pending"])
               + ". Bu koşular sürüyor; tablo ve şekiller yalnızca bitmiş koşuları içeriyor, "
               "bitince rapor yeniden üretilecek.", ""]
    md += ["## Ana koşu: ortak kalkış (0,0), sınırsız kapasite", "", table_full(res["main"], n),
          "### İHA eklemenin kazancı", "", table_marginal(res["main"])]
    if res["reproducibility"]:
        md += ["### Tekrarlanabilirlik (ilk koşu kesintide kaybolmuştu)", "",
               "| İHA | İlk koşu: makespan / tur | Yeni koşu: makespan / tur | Aynı mı |", "|---|---|---|---|"]
        md += [f"| {n_} | {_f(a)} s / {b} | {_f(c)} s / {d} | {'evet' if ok else 'HAYIR'} |"
               for n_, a, b, c, d, ok in res["reproducibility"]] + [""]
    if res.get("paper_capacity"):
        md += ["## Ek koşu: makale kapasiteleri (2 İHA 1200 s [G §V-A], 1500 s [G Fig. 4]; 4 İHA 750 s [G Fig. 4–5])",
               "", table_full(res["paper_capacity"], n)]
    if res.get("sensitivity"):
        md += [f"## Duyarlılık: {len(res['random_depots'])} rastgele ortak kalkış (K4, tohum {res['seed']}), "
               "sınırsız kapasite, 1/2/4 İHA", "",
               "Kalkış noktaları: " + "; ".join(f"({x:.2f}, {y:.2f})" for x, y in res["random_depots"]), "",
               d7.sensitivity_md(res["sensitivity"], sorted({r["n_uav"] for r in res["sensitivity"]})),
               "Aşağıdaki satırlar kalkış noktası sırasıyla (yukarıdaki listeye göre 1.–5.), her kalkış için "
               "1/2/4 İHA.", "",
               table_full(res["sensitivity"], n)]
    (out_dir / "results.md").write_text("\n".join(md))
    pend = sorted({n_ for _, n_, g in res["pending"] if g == "main"})
    tag = f" — ARA: {', '.join(map(str, pend))} İHA sürüyor" if pend else ""
    d7.plot(res["main"], res.get("sensitivity", []), fig_path,
            f"D7: İHA sayısı – makespan ({Path(res['scenario']).stem}, {n} görev, CBBA corrected){tag}")
    plot_messages(res["main"], msg_fig_path,
                  f"D7: İHA sayısı – mesaj sayısı ({Path(res['scenario']).stem}, tam bağlı ağ){tag}")
    return res


if __name__ == "__main__":
    build()
    print((OUT_DIR / "results.md").read_text())
