"""D8 raporu (şerit bölme): koşu sonuçlarını D7'nin bölmesiz sonuçlarıyla birleştirir; tablo, şekil, kontrol.

- L_bölme = ∞ satırları D7 ana koşusundan (docs/evidence/d7/results_all.json; aynı ayarlar: AC10_0000,
  ortak kalkış (0,0), corrected, sınırsız kapasite). Yeniden koşulmaz.
- Mesaj sayısı ve boyutu D7 tanımıyla (d7_report.message_stats); boyut bölünmüş görev sayısıyla.
- Orta nokta çakışması, bekleme ve "beklemeli makespan": d8_split.analyse (tanım ve basitleştirme orada).
- Yakınlaşma (< 10 m): D7 tanımıyla, bölünmüş rotalardan.
- 1 İHA doğruluk kontrolü (plan): bölme makespan'ı azaltmamalı; artış bölünen şerit başına en fazla
  v_max/a_max = 3 s (yarı başına bir ek rampa). Sonuç tabloda "geçti / GEÇMEDİ" olarak yazılır.

Çalıştırma:  python -m experiments.d8_report   -> docs/evidence/d8/results.md, results_all.json;
             docs/figures/d8_makespan.png
"""

import json
import math
import textwrap
from pathlib import Path

from experiments import d7_uav_count as d7
from experiments import d8_split as d8
from experiments.d7_report import message_stats
from experiments.d7_uav_count import GRID, INK, INK2, PROJECT_ROOT, UAV_BLUE, _f
from swarm_core.params import A_MAX_MS2, V_MAX_MS
from swarm_sim import separation

OUT_DIR = PROJECT_ROOT / "docs" / "evidence" / "d8"
FIG_PATH = PROJECT_ROOT / "docs" / "figures" / "d8_makespan.png"
D7_RESULTS = PROJECT_ROOT / "docs" / "evidence" / "d7" / "results_all.json"
RAMP_EXTRA_S = V_MAX_MS / A_MAX_MS2          # 3 s: ortada bir ek duruş-kalkış (motion.ramp_time farkı)
CHECK_TOL_S = 0.05                           # sayısal tolerans (test ayarı)


def _th_label(th):
    return "∞" if th is None or math.isinf(th) else f"{th:.0f} m"


def load(runs_dir, d7_path=D7_RESULTS, counts=(1, 2, 4)):
    """Döner: satır listesi (∞ = D7) ve bekleyen koşular."""
    from experiments import d8_runner
    d7res = json.loads(Path(d7_path).read_text())
    rows = []
    for r in d7res["main"]:
        if r["n_uav"] in counts:
            r = dict(r, threshold_m=math.inf, halves={}, source="D7 ana koşu")
            rows.append(r)
    done = {p.stem: json.loads(p.read_text()) for p in Path(runs_dir).glob("*.json")}
    for jid, n, th in d8_runner.jobs():
        if jid in done:
            rows.append(dict(done[jid], source="D8"))
    pending = [(jid, n, th) for jid, n, th in d8_runner.jobs() if jid not in done]
    rows.sort(key=lambda r: (r["n_uav"], -r["threshold_m"]))
    return rows, pending


def enrich(rows, scenario=d7.SCENARIO, dt=separation.DT):
    env = d7.Environment(d7.load_boundary(scenario), d7.load_obstacles(scenario))
    base = d7.load_tasks(scenario)
    for r in rows:
        tasks, halves = d8.split_tasks(base, r["threshold_m"])
        assert len(tasks) == r["n_tasks"], (r.get("job"), len(tasks), r["n_tasks"])
        r["messages"], r["bytes_per_message"], r["message_bytes"] = message_stats(r["n_uav"], r["n_tasks"], r["rounds"])
        r["d8"] = d8.analyse(tasks, halves, r, env, dt)
    ref = {r["n_uav"]: r for r in rows if math.isinf(r["threshold_m"])}
    for r in rows:
        b = ref.get(r["n_uav"])
        if b:
            r["delta_s"] = r["makespan_s"] - b["makespan_s"]
            r["delta_pct"] = 100.0 * r["delta_s"] / b["makespan_s"]
            r["rounds_x"] = r["rounds"] / b["rounds"] if b["rounds"] else None
            r["messages_x"] = r["messages"] / b["messages"] if b["messages"] else None
    return rows


def split_cost_check(row_inf, threshold_m, scenario=d7.SCENARIO):
    """Uygulama kontrolü: D7'nin 1 İHA sırası, bölünen şeritler yarılarıyla AYNI yönde art arda uçulursa
    süre tam olarak D7 + 3 s × bölünen olmalı (bölme yalnızca ortada bir duruş ekler).
    Döner: (bölünmüş D7 sırasının süresi s, beklenen s, puanı, bölünmüş görev listesi, yarılar)."""
    from swarm_core.allocation import Scorer
    env = d7.Environment(d7.load_boundary(scenario), d7.load_obstacles(scenario))
    tasks, halves = d8.split_tasks(d7.load_tasks(scenario), threshold_m)
    lanes = d8.lane_map(tasks)
    path, rev = [], []
    for t, r in zip(row_inf["assignment"]["1"], row_inf["reversed"]["1"]):
        if t in halves:
            a, b, _ = halves[t]
            path += [b, a] if r else [a, b]
            rev += [r, r]
        else:
            path.append(t)
            rev.append(r)
    seq = [(lanes[t][1], lanes[t][0]) if r else lanes[t] for t, r in zip(path, rev)]
    sc = Scorer(env, d7.MODE)
    depot = tuple(map(float, row_inf["depot"]))
    return (sc.path_cost(depot, seq), row_inf["makespan_s"] + RAMP_EXTRA_S * len(halves),
            sc.path_reward(depot, seq))


def single_uav_check(rows):
    """[(L, bölünen, fark s, üst sınır s, geçti mi)] — 1 İHA'da 0 ≤ fark ≤ 3 s × bölünen (± tolerans)."""
    out = []
    for r in rows:
        if r["n_uav"] == 1 and not math.isinf(r["threshold_m"]) and "delta_s" in r:
            k = r["d8"]["n_split"]
            ok = -CHECK_TOL_S <= r["delta_s"] <= RAMP_EXTRA_S * k + CHECK_TOL_S
            out.append((r["threshold_m"], k, r["delta_s"], RAMP_EXTRA_S * k, ok))
    return out


def table(rows):
    head = ("| İHA | L_bölme | Bölünen şerit | Görev | Makespan (s) | Fark (s) | Fark (%) | Beklemeli makespan (s) | "
            "Tur | Mesaj | Mesaj (KiB) | Yarıları farklı İHA'da | Orta nokta çakışması | Toplam bekleme (s) | "
            "Yakınlaşma (<10 m) | Hesap süresi (s) |\n|" + "---|" * 16 + "\n")
    lines = []
    for r in rows:
        d = r["d8"]
        lines.append(
            f"| {r['n_uav']} | {_th_label(r['threshold_m'])} | {d['n_split']} | {r['n_tasks']} | {_f(r['makespan_s'])} | "
            f"{_f(r.get('delta_s'))} | {_f(r.get('delta_pct'))} | {_f(d['makespan_with_wait_s'])} | {r['rounds']} | "
            f"{r['messages']} | {_f(r['message_bytes'] / 1024)} | {d['split_two_uavs']} | {d['midpoint_conflicts']} | "
            f"{_f(d['wait_total_s'])} | {d['proximity']['events']} | {r['wall_s']:.0f} |")
    return head + "\n".join(lines) + "\n"


def plot(rows, path, title):
    """Küçük çoklu şekil: her İHA sayısı ayrı panel (kendi y ölçeği); x = L_bölme (∞ -> 30 m, bölme artar)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    counts = sorted({r["n_uav"] for r in rows})
    fig, axes = plt.subplots(1, len(counts), figsize=(3.3 * len(counts), 3.9), dpi=150, squeeze=False)
    order = list(d8.THRESHOLDS_M)
    for ax, n in zip(axes[0], counts):
        rs = sorted((r for r in rows if r["n_uav"] == n), key=lambda r: order.index(r["threshold_m"]))
        xs = [order.index(r["threshold_m"]) for r in rs]
        ms = [r["makespan_s"] for r in rs]
        mw = [r["d8"]["makespan_with_wait_s"] for r in rs]
        if any(abs(a - b) > 1e-6 for a, b in zip(ms, mw)):
            ax.plot(xs, mw, color=INK2, lw=1.4, ls=(0, (4, 2)), marker="o", ms=5, mfc="white", zorder=2)
        ax.plot(xs, ms, color=UAV_BLUE, lw=2, marker="o", ms=7, mec="white", mew=2, zorder=3)
        for x, m in zip(xs, ms):
            ax.annotate(f"{m:.0f}", (x, m), xytext=(0, 8), textcoords="offset points", ha="center",
                        fontsize=8, color=INK)
        lo, hi = min(ms + mw), max(ms + mw)
        pad = max(0.04 * hi, 10.0)
        ax.set_ylim(lo - pad, hi + 2.2 * pad)
        ax.set_xticks(range(len(order)), [_th_label(t) for t in order])
        ax.set_xlim(-0.4, len(order) - 0.6)
        ax.set_title(f"{n} İHA", fontsize=10, color=INK, loc="left")
        ax.set_xlabel("bölme eşiği L_bölme", fontsize=9, color=INK)
        ax.grid(axis="y", color=GRID, lw=0.8)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color(INK2)
        ax.tick_params(colors=INK2, labelsize=8)
    axes[0][0].set_ylabel("makespan (s)", fontsize=9, color=INK)
    handles = [Line2D([], [], color=UAV_BLUE, lw=2, marker="o", ms=6, mec="white", label="makespan (CBBA rotası)"),
               Line2D([], [], color=INK2, lw=1.4, ls=(0, (4, 2)), marker="o", ms=5, mfc="white",
                      label="orta noktada bekleme eklenmiş")]
    fig.legend(handles=handles, loc="lower center", ncol=2, frameon=False, fontsize=8, bbox_to_anchor=(0.5, -0.04))
    fig.suptitle(textwrap.fill(title, 110), fontsize=10, color=INK, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)


def build(runs_dir=None, out_dir=OUT_DIR, fig_path=FIG_PATH, d7_path=D7_RESULTS):
    from experiments import d8_runner
    rows, pending = load(runs_dir or d8_runner.RUNS_DIR, d7_path)
    enrich(rows)
    check = single_uav_check(rows)
    inf1 = next((r for r in rows if r["n_uav"] == 1 and math.isinf(r["threshold_m"])), None)
    impl = []                                       # (L, bölünmüş D7 sırası s, beklenen s, CBBA s, CBBA - D7 sırası s)
    for r in rows:
        if inf1 and r["n_uav"] == 1 and not math.isinf(r["threshold_m"]):
            c, e, _ = split_cost_check(inf1, r["threshold_m"])
            impl.append((r["threshold_m"], c, e, r["makespan_s"], r["makespan_s"] - c))
    out_dir.mkdir(parents=True, exist_ok=True)
    inf_none = lambda t: None if math.isinf(t) else t                           # noqa: E731 (JSON'da ∞ = null)
    (out_dir / "results_all.json").write_text(json.dumps(
        {"rows": [dict(r, threshold_m=inf_none(r["threshold_m"])) for r in rows],
         "pending": [list(j) for j in pending],
         "single_uav_check": [[inf_none(t), *rest] for t, *rest in check],
         "split_cost_check": [[inf_none(t), *rest] for t, *rest in impl]}, ensure_ascii=False, indent=1))
    md = ["# D8 — Şerit bölme (AC10_0000, ortak kalkış (0,0), corrected, sınırsız kapasite)", "",
          "Bizim genişletmemiz, hocanın önerisi (makalede yok). Plan: docs/cbba_plan.md \"D7 ve D8\". Koşular: "
          "`python -m experiments.d8_runner --run`; tablo ve şekil `python -m experiments.d8_report`.", "",
          "- L_bölme = ∞: bölme yok; satırlar **D7 ana koşusundan** (aynı ayarlar, yeniden koşulmadı).",
          "- Uzunluğu ≥ L_bölme (ve ≥ 18 m) olan şerit ortadan ikiye bölünür; giriş yönünü CBBA seçer.",
          "- Makespan = en uzun İHA rota süresi (depoya dönüş dahil). Fark = aynı İHA sayısında ∞'a göre.",
          "- Orta nokta çakışması: yarıları farklı İHA'lara düşen şeritte iki İHA'nın orta noktaya 10 m'den yakın "
          "olduğu zamanların örtüşmesi (hız modeli, ortak kalkıştan aynı anda). Bekleme: geç gelen 14,5 m kala "
          "bekler; süre o İHA'nın rotasına eklenir (zincirleme etki hesaplanmadı) -> beklemeli makespan.",
          "- Mesaj = tur × N × (N−1); boyut 8·2·n_görev + 16·N bayt (D7 tanımı). Yakınlaşma: D7 tanımı.",
          "- Hesap süresi duvar saati; koşular paralel çalıştı, makine yükü süreyi etkiler.", ""]
    if pending:
        md += ["> **ARA RAPOR.** Bitmemiş koşular: " + ", ".join(f"`{j}`" for j, _, _ in pending) + ".", ""]
    md += ["## Sonuçlar", "", table(rows)]
    if check:
        md += ["## Doğruluk kontrolü: 1 İHA", "",
               f"Bölme tek İHA'da makespan'ı azaltmamalı; artış bölünen şerit başına en fazla {RAMP_EXTRA_S:.0f} s "
               "(ortada bir ek duruş-kalkış, v_max/a_max).", "",
               "| L_bölme | Bölünen | Fark (s) | Üst sınır (s) | Sonuç |", "|---|---|---|---|---|"]
        md += [f"| {_th_label(t)} | {k} | {_f(d, 2)} | {_f(u)} | {'geçti' if ok else 'GEÇMEDİ'} |"
               for t, k, d, u, ok in check] + [""]
        if impl:
            md += ["**Bölmenin kendi maliyeti (uygulama kontrolü).** D7'nin 1 İHA sırası korunup bölünen şeritler "
                   "yarılarıyla aynı yönde art arda uçulursa süre tam olarak D7 + 3 s × bölünen çıkmalı:", "",
                   "| L_bölme | D7 sırası, bölünmüş (s) | Beklenen (s) | Aynı mı | CBBA'nın bulduğu (s) | CBBA − D7 sırası (s) |",
                   "|---|---|---|---|---|---|"]
            md += [f"| {_th_label(t)} | {_f(c)} | {_f(e)} | {'evet' if abs(c - e) < CHECK_TOL_S else 'HAYIR'} | "
                   f"{_f(m)} | {_f(d)} |" for t, c, e, m, d in impl] + [""]
    (out_dir / "results.md").write_text("\n".join(md))
    tag = " — ARA RAPOR" if pending else ""
    plot(rows, fig_path, "D8: şerit bölme eşiği – makespan (AC10_0000, ortak kalkış (0,0), CBBA corrected, "
                         f"sınırsız kapasite; ∞ = D7, bölme yok){tag}")
    return rows, pending, check


if __name__ == "__main__":
    build()
    print((OUT_DIR / "results.md").read_text())
