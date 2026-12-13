"""CBBA atamasını uçuşa hazırlar (A6 başlangıcı): görev alt kümesi -> run_cbba -> yönlü görevler + rotalar.

fly_multi --cbba ve fake_mission --two --cbba bunu kullanır. MAVSDK import etmez.
- Görev alt kümesi veri setindeki sırada verilir (CBBA'da görev indeksi eşitlik kuralını etkiler).
- Kapasite varsayılanı D1: 2 İHA × 1200 s [G §V-A, PDF s. 6] (swarm_core/params.CAPACITY_D1_S).
- Yön: Allocation.reversed True ise şerit veri setinin tersine uçulur (waypoints yer değiştirir).
- Uçuştaki geçiş yolları (A6.3): corrected modda engeller params.OBSTACLE_INFLATE_M dışa büyütülerek
  hesaplanır (flight_inflate_m). CBBA puanı ve paper_compat değişmez (%95 küçültme, T23).
"""

import math
from dataclasses import replace

from swarm_core.allocation import run_cbba
from swarm_core.dataset import load_boundary, load_obstacles, load_tasks
from swarm_core.environment import Environment
from swarm_core.params import CAPACITY_D1_S, OBSTACLE_INFLATE_M
from swarm_sim import separation
from swarm_viz import route as rt

MODES = ("paper_compat", "corrected")


def flight_inflate_m(mode):
    """Uçuştaki geçiş yolları için engel büyütmesi (m): corrected -> OBSTACLE_INFLATE_M; diğerleri None (%95)."""
    return OBSTACLE_INFLATE_M if mode == "corrected" else None


def flight_environment(scenario_path, inflate_m=None):
    """Uçuşta geçiş yollarını hesaplayan ortam: inflate_m None ise %95 küçültme (eski davranış)."""
    return Environment(load_boundary(scenario_path), load_obstacles(scenario_path), obstacle_inflate_m=inflate_m)


def plan_cbba(scenario_path, task_ids, starts, mode, capacity_s=CAPACITY_D1_S):
    """task_ids alt kümesini len(starts) İHA arasında CBBA ile paylaştırır -> Allocation."""
    all_tasks = load_tasks(scenario_path)
    known = {t.task_id for t in all_tasks}
    unknown = sorted(set(task_ids) - known)
    if unknown:
        raise ValueError(f"senaryoda olmayan gorevler: {unknown}")
    subset = [t for t in all_tasks if t.task_id in set(task_ids)]
    env = Environment(load_boundary(scenario_path), load_obstacles(scenario_path))
    return run_cbba(subset, list(starts), capacity_s, env, mode)


def oriented(task, rev):
    """Uçulacak yöndeki görev kopyası (fly_mission waypoints[0] -> waypoints[1] uçar)."""
    return replace(task, waypoints=list(reversed(task.waypoints))) if rev else task


def planned_routes(scenario_path, assignment, starts, reversed_flags=None, inflate_m=None):
    """{iha: rota köşeleri} — live_markers'ın çizdiği rotanın aynısı (swarm_viz.route).

    inflate_m: uçuştaki engel büyütmesi (flight_inflate_m); None = %95 küçültme.
    """
    scen = rt.Scenario(rt.resolve_scenario(str(scenario_path)), inflate_m=inflate_m)
    out = {}
    for uav, ids in assignment.items():
        lanes = [(t, *scen.lanes[t]) for t in ids]
        flags = (reversed_flags or {}).get(uav)
        out[uav] = rt.route_polyline(starts[uav], rt.planned_legs(scen.env, starts[uav], lanes, flags))
    return out


def route_length(points):
    """Rota köşelerinin toplam yatay uzunluğu (m)."""
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def inflation_report(scenario_path, assignment, starts, reversed_flags=None, inflate_m=OBSTACLE_INFLATE_M):
    """{iha: (%95 küçültmeli uzunluk, büyütülmüş engelli uzunluk)} — uçulan yol ne kadar uzuyor (A6.3)."""
    base = planned_routes(scenario_path, assignment, starts, reversed_flags)
    grown = planned_routes(scenario_path, assignment, starts, reversed_flags, inflate_m=inflate_m)
    return {u: (route_length(base[u]), route_length(grown[u])) for u in base}


def describe_inflation(rep, inflate_m=OBSTACLE_INFLATE_M):
    parts = [f"IHA-{u}: {a:.1f} -> {b:.1f} m (+{b - a:.1f} m, %{100 * (b - a) / a:.1f})" for u, (a, b) in sorted(rep.items())]
    return f"Engel guvenlik payi {inflate_m:.2f} m (Lozano-Perez 1983) ile rota uzunlugu: " + "; ".join(parts)


def safety_report(scenario_path, assignment, starts, reversed_flags=None, dz=0.0, inflate_m=None):
    """İki İHA'lı atama için separation.check sonucu; dz = iki İHA arasındaki irtifa farkı (m)."""
    r = planned_routes(scenario_path, assignment, starts, reversed_flags, inflate_m=inflate_m)
    u1, u2 = sorted(r)
    return separation.check(r[u1], r[u2], dz=dz)


def phase_report(scenario_path, assignment, starts, reversed_flags=None, dz=0.0, inflate_m=None):
    """Aşamalara ayrılmış uçuş öncesi kontrol (separation.check_phases; 9 Aralık 2026)."""
    r = planned_routes(scenario_path, assignment, starts, reversed_flags, inflate_m=inflate_m)
    u1, u2 = sorted(r)
    return separation.check_phases(r[u1], r[u2], dz=dz)


def phase_reports(scenario_path, assignment, starts, reversed_flags=None, offsets=None, inflate_m=None):
    """N İHA (A8.3): her İHA çifti için check_phases. offsets: {iha: ek irtifa (m)}; dz = fark.

    Döner: {(u, v): rapor} (u < v). 2 İHA'da tek çift = phase_report(..., dz=offsets[2] - offsets[1]).
    """
    r = planned_routes(scenario_path, assignment, starts, reversed_flags, inflate_m=inflate_m)
    offsets = offsets or {u: 0.0 for u in r}
    ids = sorted(r)
    return {(u, v): separation.check_phases(r[u], r[v], dz=offsets[v] - offsets[u])
            for k, u in enumerate(ids) for v in ids[k + 1:]}


def describe_phase_reports(reps):
    """2 İHA: describe_phases ile aynı metin. 3+ İHA: her çift kendi başlığıyla."""
    if len(reps) == 1:
        (u, v), rep = next(iter(reps.items()))
        return describe_phases(rep, f"IHA-{u}", f"IHA-{v}")
    return "\n".join(f"[IHA-{u} / IHA-{v}]\n" + "\n".join("  " + line for line in
                                                         describe_phases(rep, f"IHA-{u}", f"IHA-{v}").splitlines())
                     for (u, v), rep in sorted(reps.items()))


def describe_phases(rep, name1="IHA-1", name2="IHA-2"):
    """İki satır: kalkış aşaması (bilgi) ve görev aşaması (eşik)."""
    thr = separation.MIN_SEPARATION_M
    take = (f"Kalkis asamasi (bilgi, esik uygulanmaz): yatay aralik {rep['takeoff_gap_m']:.2f} m, "
            "IHA'lar kalkis noktalarinin ustunde dikey yukselir")
    if rep["clear_t_s"] is None:
        clr = f"mesafe hic {thr:.0f} m'ye ulasmiyor (en kisa {rep['min_m']:.2f} m)"
    elif rep["min_before_clear_m"] is None:      # görev başında zaten eşiğin üstünde (ör. --formation, A8.2b)
        clr = f"baslangicta {thr:.0f} m'nin ustunde; en kisa {rep['min_after_clear_m']:.2f} m"
    else:
        clr = (f"{rep['clear_t_s']:.1f}. s'de {thr:.0f} m'yi geciyor; o ana kadar en kisa {rep['min_before_clear_m']:.2f} m, "
               f"sonra en kisa {rep['min_after_clear_m']:.2f} m")
    head = "GUVENLI" if rep["ok"] else f"GUVENSIZ ({rep['approach_t_s']:.1f}. s'de yaklasiyor)"
    mission = (f"Gorev asamasi: {head}: irtifa farki {rep['dz_m']:.1f} m, baslangic 3B {rep['d0_m']:.2f} m; {clr}; "
               f"yatayda kesisme {'VAR' if rep['crosses'] else 'yok'}")
    for x, y, t1, t2 in rep["crossings"]:
        mission += f"\n  kesisme noktasi ({x:.2f}, {y:.2f}): {name1} {t1:.1f}. s, {name2} {t2:.1f}. s'de geciyor"
    return take + "\n" + mission


def describe(rep):
    s = (f"irtifa farki {rep['dz_m']:.1f} m, yatayda kesisme {'VAR' if rep['crosses'] else 'yok'}, "
         f"en kisa 3B mesafe {rep['min_m']:.2f} m "
         f"({rep['min_t_s']:.1f}. s), {separation.GRACE_S:.0f}. s sonrasi en kisa 3B {rep['min_after_grace_m']:.2f} m "
         f"(esik {separation.MIN_SEPARATION_M:.0f} m)")
    return ("GUVENLI: " if rep["ok"] else "GUVENSIZ: ") + s


# ---------- A8.2b: formasyonu bilen CBBA (yalnızca başlangıç noktası girdisi değişir) ----------
def first_task_entry(scenario_path, al):
    """Giriş noktası = her İHA'nın ilk görevinin (uçulacak yönde) giriş noktalarının ortalaması (plan A8)."""
    from swarm_sim import formation as fm
    tasks = {t.task_id: t for t in load_tasks(scenario_path)}
    firsts = [oriented(tasks[al.assignment[u][0]], al.reversed[u][0]).waypoints[0]
              for u in sorted(al.assignment) if al.assignment[u]]
    return fm.entry_point(firsts)


def plan_cbba_formation(scenario_path, task_ids, starts, mode, capacity_s=CAPACITY_D1_S):
    """--formation için CBBA: başlangıç noktası = formasyonun dağılma noktasındaki konumlar.

    Kural (bizim seçimimiz, docs/cbba_plan.md A8.2b): giriş noktası atamaya bağlı, dağılma noktası girişe bağlı
    (döngü). Döngüyü tek geçişte keseriz: (1) kalkış noktalarından CBBA -> giriş noktası SABİTLENİR; (2) dağılma
    noktaları = giriş + formasyon yeri (girişteki moda göre yan yana ya da tek sıra); (3) CBBA dağılma
    noktalarından yeniden. Formasyon (2)'deki girişe uçar, yani CBBA'nın varsaydığı başlangıç uçuştakiyle aynıdır.
    Sabit nokta yinelemesi denendi; AC10 8 görevde salınıyor (yakınsamıyor), bu yüzden kullanılmadı.
    CBBA'nın iç koduna dokunulmaz. Döner: (kalkıştan atama, formasyonlu atama, giriş, dağılma noktaları, mod).
    """
    from swarm_sim import formation as fm
    base = plan_cbba(scenario_path, task_ids, starts, mode, capacity_s)
    entry = first_task_entry(scenario_path, base)
    env = flight_environment(scenario_path, flight_inflate_m(mode))
    disp, fmode = fm.dispersal_points(env, load_obstacles(scenario_path), list(starts), entry)
    al = plan_cbba(scenario_path, task_ids, disp, mode, capacity_s)
    return base, al, entry, disp, fmode
