"""Senkron CBBA turları ve haberleşme grafı (A1.5).

Plan: docs/cbba_plan.md C6.1 (A1.5), K6, K19. Kaynak: [T23 Experiment.py:102-157] (makale dönemi
trajallocpy, commit 13b7bb3); tam bağlı ağ [G §V].

Bir tur: herkes demet oluşturur -> herkes mesajını bırakır -> herkes komşularınınkini alır ->
herkes uzlaşır. Her İHA o turda demetinden görev çıkarmadıysa durulur [T23 152-153].

K19-2 (gözlemlenen T23 davranışı): uzlaşma döngüsündeki `if Y is not None` koşulu, mesaj döngüsünden
kalan SON İHA'nın Y'sine bakar [T23 Experiment.py:129, 133-137].
  paper_compat: aynen. Son İHA'nın komşusu yoksa kimse uzlaşmaz (tur yakınsamış sayılmaz);
                son İHA'nın komşusu var ama başka bir İHA'nın yoksa T23 o İHA'da çöker
                (self.Y = None) -> burada açık bir hata verilir.
  corrected:    her İHA kendi komşu bilgisine bakar; komşusu olmayan İHA yalnızca kendi saatini
                ilerletir (update_task({})).
Paket kaybı ve İHA düşmesi A5'te; graf parametresi bunun için.

Bu modül Gazebo, MAVSDK veya arayüz kütüphanesi import etmez.
"""

MAX_ROUNDS = 1000   # TEST AYARI: sonsuz döngü koruması, kaynağı yok. Aşılırsa hata verilir.


def full_graph(n):
    """Tam bağlı haberleşme grafı [T23 Experiment.py:27; G §V]."""
    return [[1] * n for _ in range(n)]


def neighbours(graph, i):
    """i'nin komşuları, küçük kimlikten büyüğe (T23: np.where sırası) [T23 123-127]."""
    return [k for k, g in enumerate(graph[i]) if g and k != i]


def run_round(agents, graph):
    """Bir senkron tur. Döner: her İHA'nın yakınsama bayrağı listesi (uzlaşma yapılmadıysa boş)."""
    for a in agents:                                              # 1. aşama [T23 105-109]
        a.build_bundle()
    pool = [a.message() for a in agents]                          # [T23 120]
    inbox = [{k: pool[k] for k in neighbours(graph, i)} for i in range(len(agents))]   # [T23 121-131]
    if agents[0].mode == "paper_compat":
        if not inbox[-1]:                                         # K19-2 [T23 135]
            return []
        out = []
        for i, a in enumerate(agents):
            if not inbox[i]:
                raise RuntimeError(f"IHA {i} komsusuz: T23 bu durumda cokuyor (self.Y = None), K19-2")
            out.append(a.update_task(inbox[i]))
        return out
    return [a.update_task(inbox[i]) for i, a in enumerate(agents)]


def run(agents, graph=None, max_rounds=MAX_ROUNDS, on_round=None):
    """Bütün İHA'lar aynı turda yakınsayana kadar tur atar. Döner: tur sayısı [T23 102-157].

    on_round(t, yakınsayan_sayısı): isteğe bağlı ilerleme bildirimi (D7 deneyi); algoritmayı etkilemez.
    """
    n = len(agents)
    if [a.id for a in agents] != list(range(n)):
        raise ValueError("ajan kimlikleri 0..N-1 sirasinda olmali (graf indeksleri)")
    if len({a.mode for a in agents}) != 1:
        raise ValueError("butun ajanlar ayni modda olmali")
    graph = full_graph(n) if graph is None else graph
    for t in range(1, max_rounds + 1):
        converged = run_round(agents, graph)
        if on_round is not None:
            on_round(t, sum(converged))
        if sum(converged) == n:                                   # [T23 152-153]
            return t
    raise RuntimeError(f"CBBA {max_rounds} turda yakinsamadi (MAX_ROUNDS test ayari)")
