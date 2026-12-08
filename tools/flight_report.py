"""Uçuş sonrası rapor ve iki şekil: PX4 .ulg kayıtları + fly_multi uçuş kaydı (A6.3).

Ne yapar (her şey kayıtlardan yeniden hesaplanır, tekrar üretilebilir):
  1. Her İHA'nın uçtuğu yol (veri seti x, y; irtifa) .ulg'deki vehicle_local_position'dan.
  2. Gerçek boyuttaki (%100) engellere giriş: 0,10 m ve 0,25 m'den derin giren yol uzunluğu, en derin nokta.
     Planlanan rota için de aynısı (fly_multi'nin kullandığı ortamla: %95 küçültme ya da güvenlik payı).
  3. Takip hatası (planlanan rotaya yatay uzaklık), ORCA aralıkları ve sonrası hariç.
  4. Uçulan ve planlanan yol uzunluğu.
  5. İki İHA arasındaki en kısa 3B ve yatay mesafe; 10 m'nin altında geçen süre.
  6. ORCA kaç kez, ne kadar süre devredeydi: TAHMİN DEĞİL, fly_multi'nin yazdığı orca_events.csv'den.
Şekiller (docs/figures/<ad>_top.png, <ad>_distance.png):
  (a) yukarıdan bakış: gerçek boyutta engeller, planlanan rotalar (kesikli), uçulan izler, ORCA kısımları koyu kırmızı
  (b) zaman–mesafe: iki İHA arası 3B ve yatay mesafe, 10 m eşik, ORCA aralıkları gölgeli (İHA başına ayrı tarama deseni)

Zaman: iki .ulg aynı simülasyon saatini kullanır (SITL, Gazebo saati); ORCA olayları PX4 saatiyle yazılır
(swarm_sim/flight_log.py). PX4 saati yoksa arm anından hizalanır.

Kullanım:
  python -m tools.flight_report logs/flight_20261209_101500           # en yeni .ulg'ler otomatik
  python -m tools.flight_report docs/evidence/flight_2026-12-08 \\
      --ulog1 ~/PX4-Autopilot/build/px4_sitl_default/rootfs/0/fs/log/2026-12-08/19_37_22.ulg \\
      --ulog2 ~/PX4-Autopilot/build/px4_sitl_default/rootfs/1/fs/log/2026-12-08/19_38_13.ulg

run.json alanları: scenario, assignment, reversed, start, alt_offset_m, obstacle_inflate_m (fly_multi yazar).
İsteğe bağlı "analysis": {"exclude_first_s": ...} — ORCA kaydı olmayan eski uçuşlarda takip hatasından
dışlanacak ilk saniyeler (8 Aralık uçuşu: 35 s, kalkış bölgesi + ORCA).
"""

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np
import shapely
from shapely.geometry import LineString, Polygon

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from swarm_core.dataset import load_boundary, load_obstacles  # noqa: E402
from swarm_core.environment import inflated_obstacles  # noqa: E402
from swarm_core.params import SIM_MIN_SEPARATION_M  # noqa: E402
from swarm_sim import cbba_assign  # noqa: E402
from swarm_sim.flight_log import orca_intervals, read_events  # noqa: E402

PX4_LOG_DIRS = {1: Path.home() / "PX4-Autopilot/build/px4_sitl_default/rootfs/0/fs/log",
                2: Path.home() / "PX4-Autopilot/build/px4_sitl_default/rootfs/1/fs/log"}
FIG_DIR = PROJECT_ROOT / "docs" / "figures"

# Analiz ayarları (TEST AYARI, deney parametresi değil)
AIRBORNE_MIN_ALT_M = 0.5     # bunun altı yerde sayılır (live_markers TRAIL_MIN_ALT_M ile aynı)
GROUND_WINDOW_S = 2.0        # arm'dan önceki bu süre: yerdeki başlangıç konumu (fly_multi "ground" ile aynı fikir)
DEPTH_BANDS_M = (0.10, 0.25)  # engele giriş derinliği bantları ("kenarda" = ~0: şeritler engel kenarında)
AFTER_ORCA_S = 15.0          # ORCA bittikten sonra rotaya dönüş süresi; takip hatasından dışlanır
GRID_DT_S = 0.1              # iki İHA mesafesi için ortak zaman adımı (uçuş döngüsü 10 Hz)
PATH_MIN_STEP_M = 0.25       # yol uzunluğunda konum gürültüsünü bastırmak için en kısa adım

# Renkler: Gazebo'daki İHA tonları (mavi, turuncu) + ORCA koyu kırmızı. OKLab ΔE (×100), normal ve
# protan/deutan/tritan benzetiminde her çift ≥ 17 (dataviz hedefi ≥ 8); hesap: docs/cbba_plan.md A6.3.
UAV_COLORS = {1: "#257de0", 2: "#f47230"}
ORCA_COLOR = "#b0181b"
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
OBST_FILL, OBST_EDGE = "#d9d9d9", "#8c8c8c"


# ---------- kayıtlar ----------
def latest_ulog(directory):
    files = sorted(Path(directory).rglob("*.ulg"), key=lambda p: p.stat().st_mtime)
    if not files:
        raise FileNotFoundError(f"{directory} altinda .ulg yok")
    return files[-1]


def sha12(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()[:12]


def load_run(run):
    run = Path(run).expanduser()
    run_json = run / "run.json" if run.is_dir() else run
    info = json.loads(run_json.read_text())
    csv_path = run_json.parent / "orca_events.csv"
    return info, run_json.parent, (csv_path if csv_path.is_file() else None)


def resolve_scenario(text):
    p = Path(text).expanduser()
    for cand in (p, PROJECT_ROOT / p):
        if cand.is_file():
            return cand
    raise FileNotFoundError(text)


def load_track(ulog_path, start):
    """.ulg -> {t, x, y, alt, vx, vy, t_arm, t_disarm}; x, y veri seti metresi (start = kalkış noktası)."""
    from pyulog import ULog
    u = ULog(str(ulog_path), ["vehicle_local_position", "vehicle_status"])
    lp = next(d.data for d in u.data_list if d.name == "vehicle_local_position")
    st = next(d.data for d in u.data_list if d.name == "vehicle_status")
    t = lp["timestamp"] / 1e6
    ts, armed = st["timestamp"] / 1e6, np.where(st["arming_state"] == 2)[0]
    if not len(armed):
        raise ValueError(f"{ulog_path}: hic arm edilmemis")
    t_arm, t_disarm = ts[armed[0]], ts[armed[-1]]
    pre = (t > t_arm - GROUND_WINDOW_S) & (t < t_arm)
    n0, e0, d0 = lp["x"][pre].mean(), lp["y"][pre].mean(), lp["z"][pre].mean()
    return {"t": t, "x": lp["y"] - e0 + start[0], "y": lp["x"] - n0 + start[1], "alt": -(lp["z"] - d0),
            "t_arm": t_arm, "t_disarm": t_disarm}


# ---------- geometri ----------
def penetration(xs, ys, obstacles):
    """Engellere giriş: derinlik bantlarında yol uzunluğu, en derin nokta, ilgili engeller."""
    xs, ys = np.asarray(xs, float), np.asarray(ys, float)
    depth, which = np.zeros(len(xs)), np.full(len(xs), -1)
    pts = shapely.points(xs, ys)
    for i, poly in enumerate(obstacles):
        inside = shapely.contains_xy(poly, xs, ys)
        if inside.any():
            d = shapely.distance(poly.exterior, pts[inside])
            depth[inside] = np.maximum(depth[inside], d)
            which[inside] = i
    seg = np.hypot(np.diff(xs), np.diff(ys))
    out = {"max_depth_m": float(depth.max()) if len(depth) else 0.0,
           "obstacles": sorted({int(i) for i in which[depth > DEPTH_BANDS_M[0]]})}
    for b in DEPTH_BANDS_M:
        out[f"len_over_{b:.2f}_m"] = float(seg[depth[:-1] > b].sum())
    return out


def densify(points, ds=0.05):
    line = LineString(points)
    n = max(2, int(line.length / ds) + 1)
    xy = np.array([line.interpolate(s).coords[0] for s in np.linspace(0.0, line.length, n)])
    return xy[:, 0], xy[:, 1]


def path_length(xs, ys, min_step=PATH_MIN_STEP_M):
    total, lx, ly = 0.0, xs[0], ys[0]
    for x, y in zip(xs[1:], ys[1:]):
        d = math.hypot(x - lx, y - ly)
        if d >= min_step:
            total, lx, ly = total + d, x, y
    return total


def in_intervals(t, intervals, pad_after=0.0):
    mask = np.zeros(len(t), bool)
    for a, b in intervals:
        mask |= (t >= a) & (t <= b + pad_after)
    return mask


# ---------- analiz ----------
def analyse(info, tracks, events):
    scen = resolve_scenario(info["scenario"])
    obst = [Polygon(o) for o in load_obstacles(scen)]
    starts = {int(k): tuple(v) for k, v in info["start"].items()}
    assignment = {int(k): v for k, v in info["assignment"].items()}
    reversed_flags = {int(k): v for k, v in info.get("reversed", {}).items()}
    inflate = info.get("obstacle_inflate_m")
    routes = cbba_assign.planned_routes(scen, assignment, starts, reversed_flags, inflate_m=inflate)
    t0 = min(tr["t_arm"] for tr in tracks.values())
    orca = orca_intervals(events, {u: tr["t_arm"] for u, tr in tracks.items()}) if events is not None else None
    excl0 = float(info.get("analysis", {}).get("exclude_first_s", 0.0))
    res = {"t0": t0, "routes": routes, "obstacles": obst, "orca": orca, "inflate": inflate, "uav": {},
           "boundary": Polygon(load_boundary(scen)), "starts": starts}
    if inflate is not None:
        res["inflated"] = inflated_obstacles(load_obstacles(scen), inflate,
                                             Polygon(load_boundary(scen)).buffer(1.0))
    for u, tr in tracks.items():
        air = tr["alt"] > AIRBORNE_MIN_ALT_M
        x, y, t = tr["x"][air], tr["y"][air], tr["t"][air]
        rx, ry = densify(routes[u])
        route_line = LineString(routes[u])
        dev = shapely.distance(route_line, shapely.points(x, y))
        cruise = tr["alt"][air] > 0.9 * tr["alt"].max()                       # kendi uçuş irtifasında
        mask = cruise & (t - t0 >= excl0)
        if orca:
            mask &= ~in_intervals(t, orca.get(u, []), AFTER_ORCA_S)
        d = dev[mask]
        res["uav"][u] = {
            "flight_s": tr["t_disarm"] - tr["t_arm"], "max_alt_m": float(tr["alt"].max()),
            "flown": penetration(x, y, obst), "planned": penetration(rx, ry, obst),
            "flown_len_m": path_length(x[cruise], y[cruise]), "planned_len_m": cbba_assign.route_length(routes[u]),
            "track": {"n": int(mask.sum()), "mean": float(d.mean()), "p95": float(np.percentile(d, 95)),
                      "max": float(d.max())} if len(d) else None,
            "orca": orca.get(u, []) if orca else None}
    # iki İHA arası mesafe, ortak zaman ızgarasında
    a, b = tracks[1], tracks[2]
    lo, hi = max(a["t_arm"], b["t_arm"]), min(a["t_disarm"], b["t_disarm"])
    tt = np.arange(lo, hi, GRID_DT_S)
    ax, ay, aal = (np.interp(tt, a["t"], a[c]) for c in ("x", "y", "alt"))
    bx, by, bal = (np.interp(tt, b["t"], b[c]) for c in ("x", "y", "alt"))
    h = np.hypot(ax - bx, ay - by)
    d3 = np.hypot(h, bal - aal)
    cruise = (aal > 0.9 * a["alt"].max()) & (bal > 0.9 * b["alt"].max())
    res["sep"] = {"t": tt, "h": h, "d3": d3, "dz": bal - aal, "cruise": cruise}
    return res


def fmt_report(res, info, sources):
    L = [f"Ucus raporu ({info.get('source', '?')}, mod {info.get('mode')}, senaryo {info['scenario']})"]
    L += [f"  kayit {u}: {p} (sha256 {h})" for u, (p, h) in sorted(sources.items())]
    inf = res["inflate"]
    L.append(f"  engel guvenlik payi (ucus): {'%95 kucultme (T23)' if inf is None else f'{inf:.2f} m disa buyutme'}; "
             f"kalkis noktalari {res['starts']}")
    L.append(f"  ORCA kaydi: {'VAR (orca_events.csv)' if res['orca'] is not None else 'YOK (bu ucus A6.3 oncesi)'}")
    for u, r in sorted(res["uav"].items()):
        L.append(f"\nIHA-{u}: ucus {r['flight_s']:.0f} s, en yuksek irtifa {r['max_alt_m']:.2f} m")
        for k, lab in (("planned", "planlanan rota"), ("flown", "ucus")):
            p = r[k]
            L.append(f"  {lab:15s} gercek engele giris: >0,10 m {p['len_over_0.10_m']:.2f} m yol, "
                     f">0,25 m {p['len_over_0.25_m']:.2f} m, en derin {p['max_depth_m']:.2f} m, engeller {p['obstacles']}")
        L.append(f"  yol uzunlugu: planlanan {r['planned_len_m']:.1f} m, ucus irtifasinda uculan {r['flown_len_m']:.1f} m")
        if r["track"]:
            tk = r["track"]
            L.append(f"  takip hatasi (ORCA ve sonrasi haric, {tk['n']} olcum): ort {tk['mean']:.2f}, %95 {tk['p95']:.2f}, "
                     f"en buyuk {tk['max']:.2f} m")
        if r["orca"] is not None:
            tot = sum(b - a for a, b in r["orca"])
            spans = ", ".join(f"{a - res['t0']:.1f}-{b - res['t0']:.1f} s" for a, b in r["orca"])
            L.append(f"  ORCA: {len(r['orca'])} kez, toplam {tot:.1f} s ({spans or '-'})")
    s = res["sep"]
    i, j = int(s["d3"].argmin()), int(s["h"].argmin())
    dt = GRID_DT_S
    L.append(f"\nIki IHA arasi (arm -> ilk disarm):")
    L.append(f"  en kisa 3B {s['d3'][i]:.2f} m ({s['t'][i] - res['t0']:.1f}. s; yatay {s['h'][i]:.2f}, dz {s['dz'][i]:.2f})")
    L.append(f"  en kisa yatay {s['h'][j]:.2f} m ({s['t'][j] - res['t0']:.1f}. s)")
    if s["cruise"].any():
        c = np.where(s["cruise"])[0]
        k = c[s["d3"][c].argmin()]
        L.append(f"  ikisi de ucus irtifasindayken en kisa 3B {s['d3'][k]:.2f} m ({s['t'][k] - res['t0']:.1f}. s; "
                 f"yatay {s['h'][k]:.2f}, dz {s['dz'][k]:.2f}); 3B < {SIM_MIN_SEPARATION_M:.0f} m sure "
                 f"{dt * np.sum(s['d3'][c] < SIM_MIN_SEPARATION_M):.1f} s")
    L.append(f"  tum ucusta 3B < {SIM_MIN_SEPARATION_M:.0f} m sure {dt * np.sum(s['d3'] < SIM_MIN_SEPARATION_M):.1f} s "
             "(kalkis ve irtifa ayari dahil; ORCA bu asamalarda calismaz)")
    return "\n".join(L)


# ---------- şekiller ----------
def _style(ax):
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)


def plot_top(res, tracks, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    fig, ax = plt.subplots(figsize=(8, 8), dpi=150)
    bx, by = res["boundary"].exterior.xy
    ax.plot(bx, by, color=INK2, linewidth=1.0)
    for poly in res["obstacles"]:
        x, y = poly.exterior.xy
        ax.fill(x, y, facecolor=OBST_FILL, edgecolor=OBST_EDGE, linewidth=0.8, zorder=1)
    for poly in res.get("inflated", []):
        x, y = poly.exterior.xy
        ax.plot(x, y, color=OBST_EDGE, linewidth=0.7, linestyle=(0, (2, 2)), zorder=1)
    t0 = res["t0"]
    for u, tr in sorted(tracks.items()):
        rx, ry = zip(*res["routes"][u])
        ax.plot(rx, ry, color=UAV_COLORS[u], linewidth=1.2, linestyle=(0, (4, 3)), zorder=2)
        air = tr["alt"] > AIRBORNE_MIN_ALT_M
        ax.plot(tr["x"][air], tr["y"][air], color=UAV_COLORS[u], linewidth=1.6, zorder=3)
        if res["orca"]:
            for a, b in res["orca"].get(u, []):
                m = (tr["t"] >= a) & (tr["t"] <= b)
                ax.plot(tr["x"][m], tr["y"][m], color=ORCA_COLOR, linewidth=3.5, solid_capstyle="round", zorder=4)
        sx, sy = res["starts"][u]
        ax.plot([sx], [sy], marker="o", markersize=8, color=UAV_COLORS[u], markeredgecolor="white",
                markeredgewidth=1.5, zorder=5)
        ax.annotate(f"İHA-{u} kalkış", (sx, sy), xytext=(6, -3), textcoords="offset points", fontsize=8, color=INK)
    handles = []
    for u in sorted(tracks):
        handles.append(Line2D([], [], color=UAV_COLORS[u], linewidth=1.6, label=f"İHA-{u} uçulan iz"))
        handles.append(Line2D([], [], color=UAV_COLORS[u], linewidth=1.2, linestyle=(0, (4, 3)),
                              label=f"İHA-{u} planlanan rota"))
    if res["orca"] is not None:
        handles.append(Line2D([], [], color=ORCA_COLOR, linewidth=3.5, label="ORCA etkin (kalın)"))
    handles.append(Patch(facecolor=OBST_FILL, edgecolor=OBST_EDGE, label="Engel (gerçek boyut, %100)"))
    if res.get("inflated"):
        handles.append(Line2D([], [], color=OBST_EDGE, linewidth=0.7, linestyle=(0, (2, 2)),
                              label=f"Güvenlik payı {res['inflate']:.2f} m (uçuşta)"))
    ax.legend(handles=handles, loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=8, frameon=False)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m, doğu)", fontsize=9, color=INK)
    ax.set_ylabel("y (m, kuzey)", fontsize=9, color=INK)
    note = "" if res["orca"] is not None else " — ORCA kaydı yok (A6.3 öncesi uçuş)"
    ax.set_title(f"{title}: yukarıdan bakış{note}", fontsize=10, color=INK, loc="left")
    _style(ax)
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)


def plot_distance(res, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    s, t0 = res["sep"], res["t0"]
    t = s["t"] - t0
    fig, ax = plt.subplots(figsize=(9, 4), dpi=150)
    hatches = {1: "////", 2: "\\\\\\\\"}
    handles = []
    if res["orca"]:
        for u, spans in sorted(res["orca"].items()):
            for a, b in spans:
                ax.axvspan(a - t0, b - t0, facecolor=ORCA_COLOR, alpha=0.12, edgecolor=ORCA_COLOR,
                           hatch=hatches.get(u, "xx"), linewidth=0)
            handles.append(Patch(facecolor=ORCA_COLOR, alpha=0.25, hatch=hatches.get(u, "xx"),
                                 edgecolor=ORCA_COLOR, label=f"ORCA etkin (İHA-{u})"))
    ax.plot(t, s["d3"], color=INK, linewidth=1.6)
    ax.plot(t, s["h"], color=INK2, linewidth=1.2, linestyle=(0, (4, 2)))
    ax.axhline(SIM_MIN_SEPARATION_M, color=ORCA_COLOR, linewidth=1.0, linestyle=(0, (1, 2)))
    ax.annotate(f"{SIM_MIN_SEPARATION_M:.0f} m eşik", (t[-1], SIM_MIN_SEPARATION_M), xytext=(-4, 3),
                textcoords="offset points", ha="right", fontsize=8, color=INK)
    handles = [Line2D([], [], color=INK, linewidth=1.6, label="3B mesafe"),
               Line2D([], [], color=INK2, linewidth=1.2, linestyle=(0, (4, 2)), label="yatay mesafe")] + handles
    ax.legend(handles=handles, loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=8, frameon=False)
    ax.set_xlabel("arm'dan itibaren süre (s)", fontsize=9, color=INK)
    ax.set_ylabel("iki İHA arası mesafe (m)", fontsize=9, color=INK)
    ax.set_ylim(bottom=0)
    note = "" if res["orca"] is not None else " — ORCA kaydı yok (A6.3 öncesi uçuş)"
    ax.set_title(f"{title}: zaman–mesafe{note}", fontsize=10, color=INK, loc="left")
    _style(ax)
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)


# ---------- giriş ----------
def main(argv=None):
    p = argparse.ArgumentParser(description="Ucus sonrasi rapor ve sekiller (PX4 .ulg + fly_multi ucus kaydi).")
    p.add_argument("run", help="ucus kaydi klasoru (run.json [+ orca_events.csv]) ya da run.json")
    p.add_argument("--ulog1", help="IHA-1 .ulg (varsayilan: rootfs/0 altindaki en yeni)")
    p.add_argument("--ulog2", help="IHA-2 .ulg (varsayilan: rootfs/1 altindaki en yeni)")
    p.add_argument("--out", default=str(FIG_DIR), help="sekil klasoru (varsayilan docs/figures)")
    p.add_argument("--name", help="sekil adi oneki (varsayilan: kayit klasorunun adi)")
    a = p.parse_args(argv)
    info, run_dir, csv_path = load_run(a.run)
    ulogs = {1: Path(a.ulog1).expanduser() if a.ulog1 else latest_ulog(PX4_LOG_DIRS[1]),
             2: Path(a.ulog2).expanduser() if a.ulog2 else latest_ulog(PX4_LOG_DIRS[2])}
    starts = {int(k): tuple(v) for k, v in info["start"].items()}
    tracks = {u: load_track(ulogs[u], starts[u]) for u in (1, 2)}
    events = read_events(csv_path) if csv_path else None
    res = analyse(info, tracks, events)
    text = fmt_report(res, info, {u: (ulogs[u], sha12(ulogs[u])) for u in ulogs})
    name = a.name or run_dir.name
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    top, dist = out / f"{name}_top.png", out / f"{name}_distance.png"
    plot_top(res, tracks, top, name)
    plot_distance(res, dist, name)
    text += f"\n\nSekiller: {top}\n          {dist}"
    (run_dir / "report.txt").write_text(text + "\n")
    print(text)
    print(f"Rapor: {run_dir / 'report.txt'}")
    return res


if __name__ == "__main__":
    main()
