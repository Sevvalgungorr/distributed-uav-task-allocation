"""CBBA ile görev atama: veri seti görevleri + başlangıç noktaları -> atama (A1.5).

Plan: docs/cbba_plan.md C6.1 (A1.5). Çıktı, A0 arayüzündeki `assignment` mesajına
(swarm_sim/mission_events.build_assignment, source="cbba") doğrudan verilebilir; bu modül
swarm_sim'i import etmez, yalnızca sözlükleri hazırlar.

İHA kimlikleri: CBBA ajanı i (0..N−1) -> İHA i+1 (fly_multi ile aynı numaralama).
Şeritler veri setindeki yönde verilir: (waypoints[0], waypoints[-1]) [T23 CoverageProblem.py:30].
"""

from dataclasses import dataclass

from swarm_core import network
from swarm_core.cbba import CbbaAgent
from swarm_core.scoring import Scorer

SOURCE = "cbba"


@dataclass
class Allocation:
    assignment: dict    # {iha_id: [görev_id, ...]} uçuş sırasıyla
    reversed: dict      # {iha_id: [bool, ...]} görev veri setine göre ters mi uçulacak
    start: dict         # {iha_id: (x, y)}
    route_costs: dict   # {iha_id: rota süresi (s)} kapasite maliyeti [T23 CBBA.py:107-119]
    iterations: int
    mode: str
    source: str = SOURCE

    def message_kwargs(self):
        """build_assignment(..., **bu) / send_assignment(..., **bu) için anahtar sözcükler."""
        return {"assignment": self.assignment, "reversed_flags": self.reversed,
                "start": self.start, "source": self.source}


def run_cbba(tasks, starts, capacity_s, env, mode="paper_compat", graph=None, max_rounds=network.MAX_ROUNDS,
             on_round=None):
    """tasks: swarm_core.models.Task listesi (load_tasks); starts: İHA başına (x, y)."""
    lanes = [(tuple(map(float, t.waypoints[0])), tuple(map(float, t.waypoints[-1]))) for t in tasks]
    ids = [t.task_id for t in tasks]
    scorer = Scorer(env, mode)
    agents = [CbbaAgent(i, s, lanes, capacity_s, scorer, len(starts), mode=mode) for i, s in enumerate(starts)]
    iterations = network.run(agents, graph, max_rounds, on_round)
    return Allocation(
        assignment={a.id + 1: [ids[j] for j in a.path] for a in agents},
        reversed={a.id + 1: a.path_reversed() for a in agents},
        start={a.id + 1: a.start for a in agents},
        route_costs={a.id + 1: a.path_cost() for a in agents},
        iterations=iterations,
        mode=mode,
    )
