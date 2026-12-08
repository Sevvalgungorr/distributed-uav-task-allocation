"""CBBA atamasını uçuşa hazırlar (A6 başlangıcı): görev alt kümesi -> run_cbba -> yönlü görevler + rotalar.

fly_multi --cbba ve fake_mission --two --cbba bunu kullanır. MAVSDK import etmez.
- Görev alt kümesi veri setindeki sırada verilir (CBBA'da görev indeksi eşitlik kuralını etkiler).
- Kapasite varsayılanı D1: 2 İHA × 1200 s [G §V-A, PDF s. 6] (swarm_core/params.CAPACITY_D1_S).
- Yön: Allocation.reversed True ise şerit veri setinin tersine uçulur (waypoints yer değiştirir).
"""

from dataclasses import replace

from swarm_core.allocation import run_cbba
from swarm_core.dataset import load_boundary, load_obstacles, load_tasks
from swarm_core.environment import Environment
from swarm_core.params import CAPACITY_D1_S
from swarm_sim import separation
from swarm_viz import route as rt

MODES = ("paper_compat", "corrected")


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


def planned_routes(scenario_path, assignment, starts, reversed_flags=None):
    """{iha: rota köşeleri} — live_markers'ın çizdiği rotanın aynısı (swarm_viz.route)."""
    scen = rt.Scenario(rt.resolve_scenario(str(scenario_path)))
    out = {}
    for uav, ids in assignment.items():
        lanes = [(t, *scen.lanes[t]) for t in ids]
        flags = (reversed_flags or {}).get(uav)
        out[uav] = rt.route_polyline(starts[uav], rt.planned_legs(scen.env, starts[uav], lanes, flags))
    return out


def safety_report(scenario_path, assignment, starts, reversed_flags=None, dz=0.0):
    """İki İHA'lı atama için separation.check sonucu; dz = iki İHA arasındaki irtifa farkı (m)."""
    r = planned_routes(scenario_path, assignment, starts, reversed_flags)
    u1, u2 = sorted(r)
    return separation.check(r[u1], r[u2], dz=dz)


def describe(rep):
    s = (f"irtifa farki {rep['dz_m']:.1f} m, yatayda kesisme {'VAR' if rep['crosses'] else 'yok'}, "
         f"en kisa 3B mesafe {rep['min_m']:.2f} m "
         f"({rep['min_t_s']:.1f}. s), {separation.GRACE_S:.0f}. s sonrasi en kisa 3B {rep['min_after_grace_m']:.2f} m "
         f"(esik {separation.MIN_SEPARATION_M:.0f} m)")
    return ("GUVENLI: " if rep["ok"] else "GUVENSIZ: ") + s
