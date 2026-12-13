"""Planlanan rota, aktif şerit ve biten şerit: geometri ve durum (A0.4.1, saf Python).

Gazebo'ya bağımlı değildir; live_markers.py buradaki sonuçları işaretçiye çevirir.
Plan: docs/cbba_plan.md, A0.4.1.

Veri yalnızca A0.0.5 arayüzünden gelir (swarm_sim/mission_events.py):
- `assignment`: senaryo dosyası, her İHA'nın görev sırası, isteğe bağlı `reversed`
- `event`: task_started / task_finished
- `formation` (A8.2c, isteğe bağlı): liderin gidiş yolu ("path") ve şekil değişimi ("mode")
Böylece CBBA eklendiğinde (source="cbba") bu kod değişmez.

Rota, İHA'nın gerçekten uçtuğu yolla aynıdır: geçişler fly_task.transit_waypoints ile
(engelden kaçınan en kısa yol, K13) hesaplanır. Başlangıç: mesajdaki isteğe bağlı `start`
(A0.4.2, her İHA'nın kalkış noktası); yoksa fly_task gibi alanın sol alt köşesi.
Dünya koordinatı = veri seti koordinatı (make_world.py şeritleri veri seti x, y ile çizer).
"""

import json
import math
from pathlib import Path

from swarm_core.dataset import load_boundary, load_obstacles, load_tasks
from swarm_core.environment import Environment
from swarm_sim.fly_task import transit_waypoints
from swarm_viz import viz_config as cfg

PROJECT_ROOT = Path(__file__).resolve().parent.parent


# ---------- geometri ----------
def planned_legs(env, start, lanes, reversed_flags=None):
    """Her görev için (görev_id, geçiş köşeleri, şerit başı, şerit sonu).

    lanes: [(görev_id, (x0, y0), (x1, y1)), ...] uçuş sırasıyla.
    Geçiş köşeleri `here` hariç, şerit başı dahil (fly_task ile aynı).
    """
    flags = reversed_flags or [False] * len(lanes)
    legs, here = [], tuple(start)
    for (task_id, a, b), rev in zip(lanes, flags):
        s, e = (tuple(b), tuple(a)) if rev else (tuple(a), tuple(b))
        via, _ = transit_waypoints(env, here, s)
        legs.append((task_id, via, s, e))
        here = e
    return legs


def route_polyline(start, legs):
    """Rotanın bütün köşeleri: başlangıç, geçişler, şeritler."""
    pts = [tuple(start)]
    for _, via, _, e in legs:
        pts.extend(tuple(p) for p in via)   # via şerit başıyla biter
        pts.append(tuple(e))
    out = [pts[0]]
    for p in pts[1:]:
        if math.dist(p, out[-1]) > 1e-9:
            out.append(p)
    return out


def dashes(points, dash, gap):
    """Çoklu çizgiyi kesik parçalara böler: [((x0, y0), (x1, y1)), ...].

    Kesik/boşluk düzeni köşelerde kesilmeden devam eder; köşeye denk gelen kesik iki parçaya bölünür.
    """
    out, pos, period = [], 0.0, dash + gap     # pos: düzen içindeki konum (0..period)
    for p, q in zip(points, points[1:]):
        seg = math.dist(p, q)
        if seg == 0:
            continue
        ux, uy = (q[0] - p[0]) / seg, (q[1] - p[1]) / seg
        t = 0.0
        while t < seg - 1e-12:
            if pos < dash:                     # kesik içindeyiz
                step = min(dash - pos, seg - t)
                a = (p[0] + ux * t, p[1] + uy * t)
                b = (p[0] + ux * (t + step), p[1] + uy * (t + step))
                out.append((a, b))
            else:
                step = min(period - pos, seg - t)
            t += step
            pos = (pos + step) % period
            if abs(pos - period) < 1e-12:
                pos = 0.0
    return out


def quad(a, b, width, z):
    """a -> b doğrusu boyunca yatay dikdörtgen: TRIANGLE_LIST için 6 köşe (yüzler yukarı bakar).

    a == b ise (sıfır uzunlukta şerit) a merkezli width kenarlı kare.
    """
    h = width / 2
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(dx, dy)
    if n < 1e-9:
        a, b, dx, dy, n = (a[0] - h, a[1]), (a[0] + h, a[1]), width, 0.0, width
    lx, ly = -dy / n * h, dx / n * h             # sola dik
    l0, r0 = (a[0] + lx, a[1] + ly, z), (a[0] - lx, a[1] - ly, z)
    l1, r1 = (b[0] + lx, b[1] + ly, z), (b[0] - lx, b[1] - ly, z)
    return [l0, r0, l1, l1, r0, r1]


def lighten(rgb, k):
    return tuple(c + (1.0 - c) * k for c in rgb)


# ---------- senaryo ----------
def resolve_scenario(path_text):
    """Mesajdaki senaryo yolu: olduğu gibi, ~ açılmış ya da proje köküne göre."""
    p = Path(path_text).expanduser()
    for cand in (p, PROJECT_ROOT / p):
        if cand.is_file():
            return cand
    return None


class Scenario:
    def __init__(self, path, inflate_m=None):
        """inflate_m: uçuştaki engel büyütmesi (A6.3, mesajdaki obstacle_inflate_m); None = %95 küçültme."""
        boundary = load_boundary(path)
        self.start = (min(x for x, _ in boundary), min(y for _, y in boundary))   # fly_task ile aynı
        self.env = Environment(boundary, load_obstacles(path), obstacle_inflate_m=inflate_m)
        self.lanes = {t.task_id: (tuple(t.waypoints[0]), tuple(t.waypoints[1])) for t in load_tasks(path)}


# ---------- durum ----------
class MissionView:
    """Arayüz mesajlarını işler, çizim isteklerini döndürür (Gazebo'ya göndermeden).

    Çizim istekleri:
      ("route", uav, vertices)        -> İHA'nın rotası (TRIANGLE_LIST)
      ("lane", task_id, state, uav, vertices)  state: "active" | "done"
      ("clear", None)                 -> önceki atamanın bütün çizimleri silinsin
      ("formation_path", leader, vertices)       -> liderin formasyonla gidiş yolu (noktalı, A8.2c)
      ("formation_mode", mode, leader, (x, y), k, vertices)  -> şekil değişti; zemine k. etiket
    Uyarılar `warnings` listesine eklenir (terminale yazdırılır).
    """

    def __init__(self, route_z=cfg.ROUTE_Z_M + cfg.ROUTE_ABOVE_TRAIL_M):
        self.route_z = route_z
        self.scenario = None
        self.assignment = {}
        self.lane_state = {}
        self.warnings = []
        self.formation_mode = None
        self.label_count = 0

    def handle_bytes(self, data):
        try:
            msg = json.loads(data.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            self.warnings.append("Bozuk mesaj atlandi.")
            return []
        return self.handle(msg)

    def handle(self, msg):
        kind = msg.get("type") if isinstance(msg, dict) else None
        if kind == "assignment":
            return self._assignment(msg)
        if kind == "event":
            return self._event(msg)
        if kind == "formation":
            return self._formation(msg)
        self.warnings.append(f"Bilinmeyen mesaj turu: {kind!r}")
        return []

    def _assignment(self, msg):
        path = resolve_scenario(str(msg.get("scenario", "")))
        if path is None:
            self.warnings.append(f"Senaryo dosyasi bulunamadi: {msg.get('scenario')!r}; rota cizilmedi.")
            return []
        inflate = msg.get("obstacle_inflate_m")
        self.scenario = Scenario(path, inflate_m=None if inflate is None else float(inflate))
        self.assignment = {int(u): [int(t) for t in ts] for u, ts in msg.get("assignment", {}).items()}
        self.lane_state = {}
        rev = {int(u): f for u, f in msg.get("reversed", {}).items()}
        starts = {int(u): (float(p[0]), float(p[1])) for u, p in msg.get("start", {}).items()}
        out = [("clear", None)]
        for uav, task_ids in sorted(self.assignment.items()):
            unknown = [t for t in task_ids if t not in self.scenario.lanes]
            if unknown:
                self.warnings.append(f"IHA {uav}: senaryoda olmayan gorevler {unknown}; rota cizilmedi.")
                continue
            lanes = [(t, *self.scenario.lanes[t]) for t in task_ids]
            start = starts.get(uav, self.scenario.start)
            legs = planned_legs(self.scenario.env, start, lanes, rev.get(uav))
            pts = route_polyline(start, legs)
            verts = []
            for a, b in dashes(pts, cfg.ROUTE_DASH_M, cfg.ROUTE_GAP_M):
                verts.extend(quad(a, b, cfg.ROUTE_WIDTH_M, self.route_z))
            out.append(("route", uav, verts))
        return out

    def _event(self, msg):
        event, task = msg.get("event"), msg.get("task")
        if event not in ("task_started", "task_finished"):
            return []                                  # takeoff / landed: çizim yok
        if self.scenario is None:
            self.warnings.append(f"{event} {task}: once atama gelmedi (live_markers fly_task'tan once acilmali).")
            return []
        if task not in self.scenario.lanes:
            self.warnings.append(f"{event}: senaryoda olmayan gorev {task!r}")
            return []
        state = "active" if event == "task_started" else "done"
        self.lane_state[task] = state
        a, b = self.scenario.lanes[task]
        width = cfg.LANE_ACTIVE_WIDTH_M if state == "active" else cfg.LANE_DONE_WIDTH_M
        return [("lane", task, state, int(msg.get("uav", 0)), quad(a, b, width, cfg.LANE_Z_M))]

    def _formation(self, msg):
        """A8.2c: formasyon mesajları. Atamadan bağımsız (senaryo gerekmez)."""
        event, leader = msg.get("event"), int(msg.get("leader", 0))
        if event == "path":
            pts = [(float(p[0]), float(p[1])) for p in msg.get("path", [])]
            if len(pts) < 2:
                self.warnings.append("Formasyon yolu 2 noktadan kisa; cizilmedi.")
                return []
            verts = []
            for a, b in dashes(pts, cfg.FORMATION_PATH_DASH_M, cfg.FORMATION_PATH_GAP_M):
                verts.extend(quad(a, b, cfg.FORMATION_PATH_WIDTH_M, self.route_z))
            return [("formation_path", leader, verts)]
        if event == "mode":
            from swarm_viz.label import text_triangles
            mode = msg.get("mode")
            if mode not in cfg.FORMATION_LABEL_TEXT:
                self.warnings.append(f"Bilinmeyen formasyon sekli: {mode!r}")
                return []
            if mode == self.formation_mode:
                return []                               # aynı şekil tekrar bildirildi: yeni etiket yok
            self.formation_mode = mode
            x, y = (float(v) for v in msg.get("position", (0.0, 0.0)))
            dx, dy = cfg.FORMATION_LABEL_OFFSET_M
            verts = text_triangles(cfg.FORMATION_LABEL_TEXT[mode], (x + dx, y + dy), cfg.FORMATION_LABEL_HEIGHT_M,
                                   cfg.FORMATION_LABEL_STROKE_M, cfg.FORMATION_LABEL_Z_M)
            k = self.label_count
            self.label_count += 1
            return [("formation_mode", mode, leader, (x, y), k, verts)]
        self.warnings.append(f"Bilinmeyen formasyon olayi: {event!r}")
        return []
