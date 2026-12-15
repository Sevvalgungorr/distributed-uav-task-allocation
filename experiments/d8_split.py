"""D8 — Şerit bölme (hocanın önerisi). BİZİM GENİŞLETMEMİZ (makalede yok).

Plan ve onaylı kararlar: docs/cbba_plan.md "D7 ve D8" -> "D8" (kullanıcı onayı 9 Aralık 2026; uygulama 15 Aralık 2026).
- Uzunluğu L ≥ L_bölme olan şerit ORTADAN ikiye bölünür, iki ayrı yörünge görevi olur. Bölme yalnızca görev
  LİSTESİNDE yapılır; CBBA'nın iç koduna dokunulmaz. Giriş yönünü CBBA seçer (corrected: her yer, her yön; K14).
- Alt sınır L ≥ 2·v_max²/a_max = 18 m (her yarı ≥ v_max²/a_max = 9 m: tam hıza çıkıp durabildiği mesafe [G §V]).
- L_bölme ∈ {∞, 100, 60, 30} m: deney değişkeni (akademik kaynağı yok; AC10 uzunluk dağılımından). ∞ = D7.
- Ortada kafa kafaya gelme: iki yarı farklı İHA'lara düşerse, ortak kalkıştan aynı anda başlayan rotalar hız
  rampası modeliyle (separation.ramp_positions) zamanlanır; iki İHA'nın orta noktaya 10 m'den
  (SIM_MIN_SEPARATION_M) yakın olduğu zaman aralıkları örtüşürse "orta nokta çakışması" sayılır.
  Bekleme kuralı (onaylı): geç gelen İHA orta noktaya 10 + 4,5 = 14,5 m kala bekler, diğeri 10 m bölgesinden
  çıkınca devam eder. Bekleme süresi = diğerinin bölgeden çıkışı − geç gelenin bölgeye giriş anı.
  BASİTLEŞTİRME (bizim): bekleme sonraki zamanlamayı kaydırmaz (zincirleme etki hesaplanmaz); bekleme süresi
  o İHA'nın rota süresine eklenerek "beklemeli makespan" verilir. CBBA puanı beklemeyi bilmez.

Görev kimlikleri: bölünmeyen görev kendi kimliğini korur; bölünen t şeridinin yarıları HALF_A + t (ilk uçtan
orta noktaya) ve HALF_B + t (orta noktadan ikinci uca). Yarılar listede asıl şeridin yerinde, sırayla durur.
"""

import math
from itertools import combinations

from swarm_core.models import Task
from swarm_core.motion import ramp_distance
from swarm_core.params import A_MAX_MS2, SIM_MIN_SEPARATION_M, V_MAX_MS

THRESHOLDS_M = (math.inf, 100.0, 60.0, 30.0)          # onaylı karar (9 Aralık 2026)
MIN_SPLIT_M = 2 * ramp_distance()                        # 2·v²/a = 18 m (onaylı alt sınır)
STOP_DIST_M = V_MAX_MS ** 2 / (2 * A_MAX_MS2)            # 4,5 m durma mesafesi [G §V hareket modeli]
HOLD_DIST_M = SIM_MIN_SEPARATION_M + STOP_DIST_M         # 14,5 m bekleme noktası (onaylı)
HALF_A, HALF_B = 1000, 2000                              # yarı kimlikleri (bizim seçimimiz; AC300'de ≤ 161 görev)


def lane_length(task):
    return math.dist(task.waypoints[0], task.waypoints[-1])


def split_tasks(tasks, threshold_m, min_len_m=MIN_SPLIT_M):
    """Döner: (yeni görev listesi, {asıl kimlik: (yarı A kimliği, yarı B kimliği, orta nokta)})."""
    out, halves = [], {}
    for t in tasks:
        L = lane_length(t)
        if math.isinf(threshold_m) or L < max(threshold_m, min_len_m):
            out.append(t)
            continue
        (x0, y0), (x1, y1) = t.waypoints[0], t.waypoints[-1]
        m = ((x0 + x1) / 2, (y0 + y1) / 2)
        a = Task(task_id=HALF_A + t.task_id, x=(x0 + m[0]) / 2, y=(y0 + m[1]) / 2, waypoints=[(x0, y0), m])
        b = Task(task_id=HALF_B + t.task_id, x=(m[0] + x1) / 2, y=(m[1] + y1) / 2, waypoints=[m, (x1, y1)])
        out += [a, b]
        halves[t.task_id] = (a.task_id, b.task_id, m)
    return out, halves


def lane_map(tasks):
    return {t.task_id: (tuple(t.waypoints[0]), tuple(t.waypoints[-1])) for t in tasks}


def routes_from_lanes(env, lanes, assignment, reversed_flags, starts):
    """{iha: rota köşeleri} — cbba_assign.planned_routes ile aynı, ama bölünmüş görev listesinden."""
    from swarm_viz import route as rt
    out = {}
    for u, ids in assignment.items():
        legs = rt.planned_legs(env, starts[u], [(t, *lanes[t]) for t in ids], reversed_flags.get(u))
        out[u] = rt.route_polyline(starts[u], legs)
    return out


def _intervals(pos, centre, radius, dt):
    """pos (dt aralıklı) dizisinde merkeze < radius olunan [giriş, çıkış] zaman aralıkları (s)."""
    out, start = [], None
    for k, p in enumerate(pos):
        inside = math.dist(p, centre) < radius
        if inside and start is None:
            start = k * dt
        elif not inside and start is not None:
            out.append((start, k * dt))
            start = None
    if start is not None:
        out.append((start, len(pos) * dt))
    return out


def midpoint_conflicts(positions, halves, owner, dt, radius=SIM_MIN_SEPARATION_M):
    """Yarıları farklı İHA'lara düşen şeritlerde orta nokta çakışmaları ve bekleme.

    positions: {iha: konum listesi (dt aralıklı, ortak kalkıştan aynı anda; biten İHA son noktada bekler)}
    owner: {görev kimliği: iha}. Döner: (çakışma listesi, {iha: toplam bekleme s}).
    Bir şeritte iki İHA'nın orta noktaya < 10 m olduğu her örtüşen aralık çifti 1 çakışma; geç giren bekler.
    """
    conflicts, wait = [], {}
    for tid, (ida, idb, m) in sorted(halves.items()):
        ua, ub = owner.get(ida), owner.get(idb)
        if ua is None or ub is None or ua == ub:
            continue
        ia, ib = _intervals(positions[ua], m, radius, dt), _intervals(positions[ub], m, radius, dt)
        for (sa, ea) in ia:
            for (sb, eb) in ib:
                if sa < eb and sb < ea:                 # aynı anda 10 m bölgesinde
                    late, w = (ub, ea - sb) if sb >= sa else (ua, eb - sa)
                    conflicts.append({"task": tid, "uavs": [ua, ub], "late_uav": late, "wait_s": w,
                                      "t_s": max(sa, sb)})
                    wait[late] = wait.get(late, 0.0) + w
    return conflicts, wait


def close_pairs(positions, close_events):
    """D7 yakınlaşma ölçütü (d7_report.close_events) bütün İHA çiftleri için."""
    events, below = 0, 0
    for a, b in combinations(sorted(positions), 2):
        e, s = close_events([math.dist(x, y) for x, y in zip(positions[a], positions[b])])
        events, below = events + e, below + s
    return events, below


def analyse(tasks, halves, row, env, dt):
    """Bir koşunun D8 ölçütleri (koşuyu tekrarlamadan, kayıtlı atamadan)."""
    from experiments.d7_report import close_events
    from swarm_sim import separation
    assignment = {int(k): v for k, v in row["assignment"].items() if v}
    rev = {int(k): v for k, v in row["reversed"].items()}
    starts = {u: tuple(row["depot"]) for u in assignment}
    routes = routes_from_lanes(env, lane_map(tasks), assignment, rev, starts)
    pos = {u: separation.ramp_positions(r, dt=dt) for u, r in routes.items()}
    n = max((len(p) for p in pos.values()), default=0)
    for p in pos.values():
        p += [p[-1]] * (n - len(p))
    owner = {t: u for u, ids in assignment.items() for t in ids}
    conflicts, wait = midpoint_conflicts(pos, halves, owner, dt)
    events, below = close_pairs(pos, close_events)
    costs = {int(k): v["cost_s"] for k, v in row["per_uav"].items()}
    split_diff = sum(1 for a, b, _ in halves.values() if owner.get(a) != owner.get(b))
    return {
        "n_split": len(halves),
        "split_two_uavs": split_diff,
        "split_unassigned": sum(1 for a, b, _ in halves.values() if a not in owner or b not in owner),
        "midpoint_conflicts": len(conflicts),
        "conflicts": conflicts,
        "wait_total_s": sum(wait.values()),
        "makespan_with_wait_s": max((costs[u] + wait.get(u, 0.0) for u in costs), default=0.0),
        "proximity": {"events": events, "below_s": below * dt, "pairs": len(pos) * (len(pos) - 1) // 2},
    }
