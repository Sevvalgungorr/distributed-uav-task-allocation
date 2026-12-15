"""D9 raporu: CBBA (corrected, paper_compat) ile GA, 30 AC300 haritası; eşleştirilmiş karşılaştırma ve şekiller.

- Birim harita. GA'nın 10 tohumunun ORTANCASI CBBA'nın (deterministik) sonucuyla eşleştirilir; GA'nın en iyi
  tohumu ayrıca verilir (GA'yı kayıran bilgi).
- Test: Wilcoxon işaretli sıralar, iki yönlü [Wilcoxon 1945; algoritma karşılaştırması için Demšar 2006],
  scipy.stats.wilcoxon (sıfır farklar atılır, varsayılan "wilcox"). 16 test (2 İHA sayısı × 2 bütçe × 2 CBBA modu ×
  2 ölçüt) Holm 1979 ile düzeltilir.
- Puan yüksek iyi; makespan düşük iyi. "GA kazanır" = GA'nın ortancası CBBA'dan kesinlikle iyi.
- Hızlı puanlayıcı doğrulaması: verify_* (AC10_0000) ve ref_* (ilk 5 harita, eski puanlayıcı) koşuları, atama,
  yön, tur ve rota sürelerinde `==`.
- Yazarlarla karşılaştırma: paper_compat makespan / toplam süre / tur, yazarların sonuç dosyasındaki aynı harita.

Çalıştırma:  python -m experiments.d9_report  -> docs/evidence/d9/results.md, results_all.json; docs/figures/d9_*.png
"""

import json
import statistics as st
import textwrap
from pathlib import Path

from experiments import d9_benchmark as b
from experiments.d7_uav_count import GRID, INK, INK2, _f

FIG_DIR = b.PROJECT_ROOT / "docs" / "figures"
COLORS = {"cbba_corrected": "#257de0", "cbba_paper_compat": "#f47230"}   # flight_report'ta doğrulanmış çift
GA_COLOR = "#666666"
LABEL = {"cbba_corrected": "CBBA corrected", "cbba_paper_compat": "CBBA paper_compat", "ga": "GA"}


def load(runs_dir=None):
    from experiments import d9_runner
    runs_dir = Path(runs_dir or d9_runner.RUNS_DIR)
    m = json.loads(b.MAPS_JSON.read_text())
    runs = {p.stem: json.loads(p.read_text()) for p in runs_dir.glob("*.json")}
    pending = [j[0] for j in d9_runner.jobs(m) if j[0] not in runs]
    return m, runs, pending


def tables(m, runs):
    """{(n, harita): {"cbba_corrected": r, "cbba_paper_compat": r, "ga": [r...]}}"""
    out = {}
    for r in runs.values():
        if "map" not in r or r["method"].startswith("ref_") or r.get("variant"):
            continue                                       # tarama varyantları ana karşılaştırmaya girmez
        d = out.setdefault((r["n_uav"], r["map"]), {"ga": []})
        if r["method"] == "ga":
            d["ga"].append(r)
        else:
            d[r["method"]] = r
    return out


def ga_stat(ga_runs, budget, key, best_high):
    vals = [g["budgets"][budget][key] for g in ga_runs]
    if not vals:
        return None, None
    return st.median(vals), (max(vals) if best_high else min(vals))


def holm(pvals):
    order = sorted(range(len(pvals)), key=lambda i: pvals[i])
    adj, run = [None] * len(pvals), 0.0
    for rank, i in enumerate(order):
        run = max(run, min(1.0, (len(pvals) - rank) * pvals[i]))
        adj[i] = run
    return adj


def paired(data, n_uav, budget, mode, key, high_better):
    from scipy.stats import wilcoxon
    rows = []
    for (n, mp), d in sorted(data.items()):
        if n != n_uav or mode not in d or len(d["ga"]) < len(b.GA_SEEDS):
            continue
        med, best = ga_stat(d["ga"], budget, key, high_better)
        rows.append((mp, d[mode][key], med, best))
    if not rows:
        return None
    diff = [g - c for _, c, g, _ in rows]                 # GA − CBBA
    sign = 1 if high_better else -1
    ga_w = sum(1 for x in diff if sign * x > 0)
    cb_w = sum(1 for x in diff if sign * x < 0)
    best_w = sum(1 for _, c, _, bb in rows if sign * (bb - c) > 0)
    pct = [100 * (g - c) / c for _, c, g, _ in rows if c]
    try:
        p = wilcoxon(diff, alternative="two-sided").pvalue if any(diff) else 1.0
    except ValueError:
        p = 1.0
    return {"n_uav": n_uav, "budget": budget, "mode": mode, "metric": key, "n": len(rows),
            "ga_wins": ga_w, "ties": len(rows) - ga_w - cb_w, "cbba_wins": cb_w, "ga_best_seed_wins": best_w,
            "mean_diff": st.mean(diff), "median_diff": st.median(diff), "mean_pct": st.mean(pct) if pct else None,
            "p": float(p), "rows": rows}


def sweep(m, runs, data):
    """Duyarlılık taraması: varyant × İHA × bütçe -> ilk 5 haritada, harita başına 10 tohum ortancasının
    ortalaması; ayrıca CBBA corrected'a göre GA'nın kazandığı harita sayısı. "kaynak" = ana koşudaki GA."""
    maps = m["maps"][:b.N_SWEEP_MAPS]
    out = []
    for v in ["kaynak"] + list(b.SWEEP):
        for n in sorted(b.CONFIGS):
            for bud in ("1", "5"):
                meds, mks, wins, cnt = [], [], 0, 0
                for mp in maps:
                    if v == "kaynak":
                        gs = data.get((n, mp), {}).get("ga", [])
                    else:
                        gs = [r for r in runs.values() if r.get("variant") == v and r["map"] == mp and r["n_uav"] == n]
                    cb = data.get((n, mp), {}).get("cbba_corrected")
                    if len(gs) < len(b.GA_SEEDS) or not cb:
                        continue
                    med = st.median(g["budgets"][bud]["reward"] for g in gs)
                    meds.append(med)
                    mks.append(st.median(g["budgets"][bud]["makespan_s"] for g in gs))
                    wins += med > cb["reward"]
                    cnt += 1
                if cnt:
                    params = b.GA_BASE if v == "kaynak" else dict(b.GA_BASE, **b.SWEEP[v])
                    out.append({"variant": v, "params": params, "n_uav": n, "budget": bud, "maps": cnt,
                                "mean_reward": st.mean(meds), "mean_makespan_s": st.mean(mks), "ga_wins": wins})
    return out


def verification(runs):
    ver = [r for k, r in sorted(runs.items()) if k.startswith("verify_")]
    refs = []
    for k, r in sorted(runs.items()):
        if r.get("method", "").startswith("ref_"):
            fk = k.replace("_ref_", "_cbba_")
            f = runs.get(fk)
            if f:
                same = all(f[x] == r[x] for x in ("assignment", "reversed", "rounds", "own_route_costs"))
                refs.append((r["map"], r["n_uav"], r["method"][4:], same, r["cpu_s"], f["cpu_s"]))
    return ver, refs


def authors(m, data):
    out = []
    for (n, mp), d in sorted(data.items()):
        a = m["authors"][str(n)].get(mp)
        r = d.get("cbba_paper_compat")
        if a and r:
            mx, tot = max(r["own_route_costs"].values()), sum(r["own_route_costs"].values())
            out.append({"map": mp, "n_uav": n, "ours_max": mx, "auth_max": a["maxRouteCost"], "ours_total": tot,
                        "auth_total": a["totalRouteCosts"], "ours_rounds": r["rounds"], "auth_rounds": a["iterations"],
                        "exact": abs(mx - a["maxRouteCost"]) < 1e-6 and abs(tot - a["totalRouteCosts"]) < 1e-6
                        and r["rounds"] == a["iterations"]})
    return out


def method_summary(data, n_uav):
    rows = []
    for meth in ("cbba_corrected", "cbba_paper_compat"):
        rs = [d[meth] for (n, _), d in data.items() if n == n_uav and meth in d]
        if rs:
            rows.append((LABEL[meth], len(rs), st.mean(r["reward"] for r in rs), st.mean(r["makespan_s"] for r in rs),
                         st.mean(r["unassigned"] for r in rs), sum(r["conflicts"] for r in rs),
                         st.mean(r["cpu_s"] for r in rs), st.mean(r["messages"] for r in rs),
                         st.mean(r["message_bytes"] for r in rs) / 1024))
    for bud in ("1", "5"):
        gs = [g["budgets"][bud] for (n, _), d in data.items() if n == n_uav for g in d["ga"]]
        if gs:
            rows.append((f"GA {bud}× (bütün tohumlar)", len(gs), st.mean(g["reward"] for g in gs),
                         st.mean(g["makespan_s"] for g in gs), st.mean(g["unassigned"] for g in gs),
                         sum(g["conflicts"] for g in gs), st.mean(g["cpu_s"] for g in gs),
                         st.mean(g["central"]["messages"] for g in gs),
                         st.mean(g["central"]["uplink_state_B"] + g["central"]["uplink_tasks_B"]
                                 + g["central"]["downlink_B"] for g in gs) / 1024))
    return rows


# ---------- şekiller ----------
def _style(ax):
    ax.grid(color=GRID, lw=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)


def plot_paired(tests, key, path, title, high_better):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    fig, axes = plt.subplots(2, 2, figsize=(8.6, 8.2), dpi=150)
    for i, n in enumerate(sorted(b.CONFIGS)):
        for k, bud in enumerate(("1", "5")):
            ax = axes[i][k]
            allv = []
            for mode in ("cbba_corrected", "cbba_paper_compat"):
                t = tests.get((n, bud, mode, key))
                if not t:
                    continue
                xs = [c for _, c, _, _ in t["rows"]]
                ys = [g for _, _, g, _ in t["rows"]]
                allv += xs + ys
                ax.scatter(xs, ys, s=26, color=COLORS[mode], edgecolor="white", lw=0.8, zorder=3)
            if allv:
                lo, hi = min(allv), max(allv)
                pad = 0.04 * (hi - lo or 1)
                ax.plot([lo - pad, hi + pad], [lo - pad, hi + pad], color=INK2, lw=1, ls=(0, (4, 2)), zorder=1)
                better = "üstünde" if high_better else "altında"
                ax.annotate(f"çizginin {better}: GA iyi", (0.03, 0.95), xycoords="axes fraction", fontsize=8,
                            color=INK2, va="top")
            ax.set_title(f"{n} İHA × {b.CONFIGS[n]:.0f} s, GA bütçesi {bud}×", fontsize=9, color=INK, loc="left")
            ax.set_xlabel(f"CBBA {key_label(key)}", fontsize=8, color=INK)
            ax.set_ylabel(f"GA {key_label(key)} (10 tohum ortancası)", fontsize=8, color=INK)
            _style(ax)
    handles = [Line2D([], [], marker="o", ls="none", color=COLORS[m], mec="white", ms=7, label=LABEL[m] + " (x ekseni)")
               for m in COLORS] + [Line2D([], [], color=INK2, ls=(0, (4, 2)), label="eşitlik (y = x)")]
    fig.legend(handles=handles, loc="lower center", ncol=3, frameon=False, fontsize=8, bbox_to_anchor=(0.5, -0.01))
    fig.suptitle(textwrap.fill(title, 100), fontsize=10, color=INK, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(path, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)


def key_label(key):
    return {"reward": "toplam puan", "makespan_s": "makespan (s)"}[key]


def plot_compute_comm(data, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9.4, 3.9), dpi=150)
    labels, cpu, comm = [], [], []
    for n in sorted(b.CONFIGS):
        for meth in ("cbba_corrected", "cbba_paper_compat"):
            rs = [d[meth] for (nn, _), d in data.items() if nn == n and meth in d]
            if rs:
                labels.append(f"{LABEL[meth].replace('CBBA ', '')}\n{n} İHA")
                cpu.append([r["cpu_s"] for r in rs])
                comm.append([r["message_bytes"] / 1024 for r in rs])
        gs = [g["budgets"]["5"] for (nn, _), d in data.items() if nn == n for g in d["ga"]]
        if gs:
            labels.append(f"GA 5×\n{n} İHA")
            cpu.append([g["cpu_s"] for g in gs])
            comm.append([(g["central"]["uplink_state_B"] + g["central"]["uplink_tasks_B"] + g["central"]["downlink_B"])
                         / 1024 for g in gs])
    for ax, vals, yl in ((a1, cpu, "hesap süresi, CPU (s)"), (a2, comm, "iletişim (KiB, harita başına)")):
        if vals:
            ax.boxplot(vals, tick_labels=labels, widths=0.55, medianprops={"color": INK},
                       boxprops={"color": INK2}, whiskerprops={"color": INK2}, capprops={"color": INK2},
                       flierprops={"markeredgecolor": INK2, "markersize": 3})
        ax.set_yscale("log")
        from matplotlib.ticker import NullFormatter, ScalarFormatter
        ax.yaxis.set_major_formatter(ScalarFormatter())
        ax.yaxis.set_minor_formatter(NullFormatter())
        ax.set_ylabel(yl, fontsize=8, color=INK)
        _style(ax)
        ax.tick_params(axis="x", labelsize=7)
    a2.annotate("CBBA: tur × N(N−1) mesaj; GA: merkeze görevler + İHA durumları,\nİHA'lara yollar (8 bayt/değer)",
                (0.0, -0.32), xycoords="axes fraction", fontsize=7, color=INK2, va="top")
    fig.suptitle(textwrap.fill(title, 110), fontsize=10, color=INK, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(path, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)


def plot_authors(rows, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    fig, ax = plt.subplots(figsize=(5.4, 5.0), dpi=150)
    cols = {2: "#257de0", 4: "#f47230"}
    for n in cols:
        rs = [r for r in rows if r["n_uav"] == n]
        ax.scatter([r["auth_max"] for r in rs], [r["ours_max"] for r in rs], s=26, color=cols[n],
                   edgecolor="white", lw=0.8, zorder=3)
    if rows:
        v = [r["auth_max"] for r in rows] + [r["ours_max"] for r in rows]
        ax.plot([min(v), max(v)], [min(v), max(v)], color=INK2, lw=1, ls=(0, (4, 2)))
    ax.legend(handles=[Line2D([], [], marker="o", ls="none", color=cols[n], mec="white", ms=7,
                              label=f"{n} İHA × {b.CONFIGS[n]:.0f} s") for n in cols], frameon=False, fontsize=8)
    ax.set_xlabel("yazarların sonuç dosyası: makespan (s)", fontsize=8, color=INK)
    ax.set_ylabel("bizim paper_compat: makespan (s)", fontsize=8, color=INK)
    ax.set_title(textwrap.fill(title, 60), fontsize=10, color=INK, loc="left")
    _style(ax)
    fig.tight_layout()
    fig.savefig(path, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)


# ---------- ana akış ----------
def build(runs_dir=None, out_dir=b.EVIDENCE, fig_dir=FIG_DIR):
    m, runs, pending = load(runs_dir)
    data = tables(m, runs)
    tests = {}
    for n in sorted(b.CONFIGS):
        for bud in ("1", "5"):
            for mode in ("cbba_corrected", "cbba_paper_compat"):
                for key, hb in (("reward", True), ("makespan_s", False)):
                    t = paired(data, n, bud, mode, key, hb)
                    if t:
                        tests[(n, bud, mode, key)] = t
    keys = list(tests)
    for k, p in zip(keys, holm([tests[k]["p"] for k in keys])):
        tests[k]["p_holm"] = p
    ver, refs = verification(runs)
    auth = authors(m, data)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "results_all.json").write_text(json.dumps(
        {"pending": pending, "tests": [dict(v, rows=[list(r) for r in v["rows"]]) for v in tests.values()],
         "verify": ver, "ref_checks": refs, "authors": auth, "sweep": sweep(m, runs, data),
         "summary": {str(n): method_summary(data, n) for n in b.CONFIGS}}, ensure_ascii=False, indent=1))
    md = ["# D9 — \"Neden CBBA?\": CBBA ile Genetik Algoritma (30 AC300 haritası)", "",
          "Bizim genişletmemiz. Plan: docs/cbba_plan.md \"D9\". Koşular `python -m experiments.d9_runner --run`, "
          "rapor `python -m experiments.d9_report`.", "",
          f"- Haritalar: CoverageTasks commit `{m['coverage_tasks_commit'][:7]}` (MIT), `random.Random({m['select_seed']})` "
          f"ile {len(m['maps'])}/{m['n_all_maps']}: " + ", ".join(x[:-5] for x in m["maps"]) + ".",
          "- Kalkış: yazarların rastgele dizisi (tohum 1352323) yeniden oynatıldı (K4). İHA × kapasite: 2 × 1500 s, 4 × 750 s.",
          "- Puan: Σ λ^τ (λ = 0,95, τ = birikmiş geçiş süresi) [G Eq. 6], bütün yöntemler aynı değerlendiriciyle. "
          "Makespan: en uzun rota süresi, depoya dönüş dahil.",
          "- GA: merkezi, iki parçalı kromozom [Carter & Ragsdale 2006]; µ+λ düzeni ve parametreler (µ 10, λ 20, "
          "turnuva 2, çaprazlama 1,0, mutasyon 0,1) Mahmoudinazlou & Kwon 2023 (arXiv:2307.07120, s. 9, 14, 18); "
          "işleçler ve yerel aramasızlık bizim seçimimiz (baselines/ga.py). 10 tohum; bütçe = aynı haritada hızlandırılmış CBBA corrected'ın CPU "
          "süresinin 1× ve 5×'i.",
          "- Test: Wilcoxon işaretli sıralar (iki yönlü) [Wilcoxon 1945; Demšar 2006], Holm düzeltmesi [Holm 1979], "
          f"{len(tests)} test.", ""]
    if pending:
        md += [f"> **ARA RAPOR.** {len(pending)} koşu bitmedi; tablolar yalnızca biten koşuları içeriyor.", ""]
    md += ["## Hızlı puanlayıcının doğrulaması (eski puanlayıcıyla bit bit aynı mı)", "",
           "| Durum | Mod | İHA | Kapasite | Aynı mı | Tur | Makespan (s) | Hızlı CPU (s) | Referans süre (s) | Referans |",
           "|---|---|---|---|---|---|---|---|---|---|"]
    md += [f"| AC10_0000 | {v['mode']} | {v['n_uav']} | {'sınırsız' if v['capacity_s'] is None else _f(v['capacity_s'], 0)} | "
           f"{'evet' if v['identical'] else 'HAYIR'} | {v['rounds']} | {_f(v['makespan_s'])} | {v['fast_cpu_s']:.0f} | "
           f"{v['ref_time_s']:.0f} | {v['ref_source']} |" for v in ver]
    md += [f"| {mp[:-5]} | {mode} | {n} | {b.CONFIGS[n]:.0f} s | {'evet' if same else 'HAYIR'} | | | {fc:.0f} | {rc:.0f} | "
           "eski puanlayıcı (CPU) |" for mp, n, mode, same, rc, fc in refs] + [""]
    for n in sorted(b.CONFIGS):
        md += [f"## Özet: {n} İHA × {b.CONFIGS[n]:.0f} s (harita ortalamaları)", "",
               "| Yöntem | Koşu | Puan | Makespan (s) | Atanmamış | Çakışma (toplam) | CPU (s) | Mesaj | İletişim (KiB) |",
               "|---|---|---|---|---|---|---|---|---|"]
        md += [f"| {a} | {c} | {_f(d, 3)} | {_f(e)} | {_f(f_)} | {g} | {_f(h)} | {_f(i_, 0)} | {_f(j, 1)} |"
               for a, c, d, e, f_, g, h, i_, j in method_summary(data, n)] + [""]
    md += ["## Eşleştirilmiş karşılaştırma (GA 10 tohum ortancası − CBBA; harita başına)", "",
           "| İHA | GA bütçesi | CBBA modu | Ölçüt | Harita | GA kazanır | Eşit | CBBA kazanır | GA en iyi tohum kazanır | "
           "Ortalama fark | Ortanca fark | Ortalama fark (%) | p (Wilcoxon) | p (Holm) |", "|" + "---|" * 14]
    for (n, bud, mode, key), t in tests.items():
        md.append(f"| {n} | {bud}× | {mode[5:]} | {key_label(key)} | {t['n']} | {t['ga_wins']} | {t['ties']} | "
                  f"{t['cbba_wins']} | {t['ga_best_seed_wins']} | {_f(t['mean_diff'], 3)} | {_f(t['median_diff'], 3)} | "
                  f"{_f(t['mean_pct'], 2)} | {t['p']:.2g} | {t['p_holm']:.2g} |")
    md += ["", "Puanda pozitif fark GA lehine; makespan'de negatif fark GA lehine.", ""]
    sw = sweep(m, runs, data)
    if sw:
        md += [f"## GA duyarlılık taraması (ilk {b.N_SWEEP_MAPS} harita, 10 tohum ortancası; bir seferde bir parametre)", "",
               "Ana karşılaştırmada önceden belirlenen kaynak değerleri kullanılır (µ 10, λ 20, k 2, çaprazlama 1,0, "
               "mutasyon 0,1 [Mahmoudinazlou & Kwon 2023]); bu tablodan sonradan \"en iyi\" değer seçilmez.", "",
               "| Varyant | µ / λ | Çaprazlama | Mutasyon | İHA | Bütçe | Harita | Ortalama puan | Ortalama makespan (s) | "
               "GA > CBBA corrected (harita) |", "|---|---|---|---|---|---|---|---|---|---|"]
        md += [f"| {r['variant']} | {r['params']['mu']} / {r['params']['lam']} | {_f(r['params']['p_cross'], 2)} | "
               f"{_f(r['params']['p_mut'], 2)} | {r['n_uav']} | {r['budget']}× | {r['maps']} | {_f(r['mean_reward'], 3)} | "
               f"{_f(r['mean_makespan_s'])} | {r['ga_wins']} |" for r in sw] + [""]
    if auth:
        md += ["## Bizim paper_compat ile yazarların sonuç dosyaları (aynı harita, aynı kalkış)", "",
               f"Birebir aynı (makespan, toplam süre ve tur): {sum(r['exact'] for r in auth)}/{len(auth)}.", "",
               "| Harita | İHA | Makespan bizim / yazar (s) | Toplam bizim / yazar (s) | Tur bizim / yazar | Aynı mı |",
               "|---|---|---|---|---|---|"]
        md += [f"| {r['map'][:-5]} | {r['n_uav']} | {_f(r['ours_max'])} / {_f(r['auth_max'])} | {_f(r['ours_total'])} / "
               f"{_f(r['auth_total'])} | {r['ours_rounds']} / {r['auth_rounds']:.0f} | {'evet' if r['exact'] else 'hayır'} |"
               for r in auth] + [""]
    (out_dir / "results.md").write_text("\n".join(md))
    tag = " — ARA RAPOR" if pending else ""
    fig_dir.mkdir(parents=True, exist_ok=True)
    plot_paired(tests, "reward", fig_dir / "d9_score_paired.png", f"D9: harita başına toplam puan, CBBA ve GA{tag}", True)
    plot_paired(tests, "makespan_s", fig_dir / "d9_makespan_paired.png", f"D9: harita başına makespan, CBBA ve GA{tag}", False)
    plot_compute_comm(data, fig_dir / "d9_compute_comm.png", f"D9: hesap süresi ve iletişim (harita başına){tag}")
    plot_authors(auth, fig_dir / "d9_authors.png", f"D9: bizim paper_compat ile yazarların sonuçları (makespan){tag}")
    return tests, ver, refs, auth, pending


if __name__ == "__main__":
    build()
    print((b.EVIDENCE / "results.md").read_text())
