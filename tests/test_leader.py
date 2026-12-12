"""Lider seçimi (A8.1, swarm_core/leader.py — Bully, Garcia-Molina 1982): uçuşsuz testler.

Zaman adımı 0,1 s (TEST AYARI, uçuş döngüsünün 10 Hz'i). Mesaj gecikmesi 1 adım (comms.Bus).
Kimlik 0 = İHA-1. Pil modeli yok -> öncelik küçük kimlik (plan A8).
"""

import pytest

from swarm_core import comms, network
from swarm_core.leader import BullyNode, Swarm
from swarm_core.params import (
    ELECTION_ANSWER_TIMEOUT_S,
    LEADER_HEARTBEAT_PERIOD_S,
    LEADER_HEARTBEAT_TIMEOUT_S,
)


def make(n, start=True):
    bus = comms.Bus(network.full_graph(n))
    sw = Swarm(bus, [BullyNode(i, comms.Transport(bus, i)) for i in range(n)])
    if start:
        sw.start_all()
    return sw


def settled(sw):
    """Tek lider var ve canlı herkes onu biliyor."""
    ls = sw.leaders()
    return len(ls) == 1 and all(v == ls[0] for v in sw.views().values())


def test_params_from_plan():
    assert LEADER_HEARTBEAT_PERIOD_S == 1.0                 # MAVLink: 1 Hz
    assert LEADER_HEARTBEAT_TIMEOUT_S == 5.0                # 5 kayıp (kullanıcı kararı, A8)


# 1) Normal seçim: hepsi aynı anda açılır (hepsi aynı anda seçim başlatır), en yüksek öncelikli lider olur
@pytest.mark.parametrize("n", [2, 4, 6])
def test_normal_election(n):
    sw = make(n)
    sw.run(10.0)
    assert settled(sw) and sw.leaders() == [0]


def test_priority_uses_battery_when_available():
    """Pil modeli gelince (A5): yüksek pil kazanır; eşitlikte küçük kimlik."""
    bus = comms.Bus(network.full_graph(3))
    nodes = [BullyNode(i, comms.Transport(bus, i), battery=b) for i, b in enumerate([40.0, 90.0, 90.0])]
    sw = Swarm(bus, nodes)
    sw.start_all()
    sw.run(10.0)
    assert settled(sw) and sw.leaders() == [1]


# 2) Lider düşer -> 5 s duyulmazsa (daha önce değil) yeni lider
def test_leader_failure_new_leader_after_timeout():
    sw = make(4)
    sw.run(10.0)
    # liderin bir kalp atışı takipçiye az önce ulaştı (son duyulma anı = last_hb); lider tam o anda düşer
    sw.run(5.0, until=lambda s: abs(s.now - s.nodes[1]._last_hb - s.dt) < 1e-6)
    last_hb = sw.nodes[1]._last_hb
    sw.kill(0)
    sw.run(LEADER_HEARTBEAT_TIMEOUT_S - 0.2)                 # 5 s dolmadan: kimse seçim başlatmaz
    assert sw.leaders() == [] and all(v == 0 for v in sw.views().values())
    assert not any(e.startswith("secim") for n in sw.nodes for t, e in n.log if t > last_hb)
    sw.run(10.0, until=lambda s: s.leaders() == [1])
    assert sw.leaders() == [1]
    elapsed = sw.now - last_hb                               # son duyulan kalp atışından yeni lidere
    assert LEADER_HEARTBEAT_TIMEOUT_S < elapsed <= LEADER_HEARTBEAT_TIMEOUT_S + ELECTION_ANSWER_TIMEOUT_S + 0.3
    sw.run(3.0)
    assert settled(sw) and sw.views() == {1: 1, 2: 1, 3: 1}


# 3) Eski lider geri gelir -> Bully kuralı: geri gelen seçim başlatır, önceliği en yüksek olduğu için devralır
def test_old_leader_returns_and_takes_over():
    sw = make(3)
    sw.run(10.0)
    sw.kill(0)
    sw.run(10.0)
    assert sw.leaders() == [1]
    sw.revive(0)
    sw.run(5.0)
    assert settled(sw) and sw.leaders() == [0]
    assert any(e == "lider kabul: 0" for _, e in sw.nodes[1].log)     # İHA-2 liderliği bıraktı


def test_returning_lower_priority_node_does_not_take_over():
    sw = make(3)
    sw.run(10.0)
    sw.kill(2)
    sw.run(8.0)
    sw.revive(2)
    sw.run(5.0)
    assert settled(sw) and sw.leaders() == [0]


# 4) İki İHA aynı anda seçim başlatır -> tek lider
def test_simultaneous_elections_single_leader():
    sw = make(4)
    sw.run(10.0)
    sw.kill(0)                                               # 1, 2, 3 aynı kalp atışını kaybeder
    for uid in (1, 2, 3):                                    # ...ve aynı adımda seçim başlatır
        sw.nodes[uid]._start_election(sw.now)
    starts = sw.now
    max_leaders = 0
    for _ in range(80):
        sw.run(0.1)
        max_leaders = max(max_leaders, len(sw.leaders()))
    assert max_leaders == 1                                  # hiçbir anda iki lider yok
    assert settled(sw) and sw.leaders() == [1]
    assert all(e != "lider oldu" for t, e in sw.nodes[2].log + sw.nodes[3].log if t >= starts)


# 5) SINIRLILIK: ağ bölünmesi iki lider doğurur (Bully tam bağlı ağ varsayar)
def test_partition_gives_two_leaders_known_limitation():
    sw = make(4)
    sw.run(10.0)
    sw.bus.partition({0, 1}, {2, 3})
    sw.run(LEADER_HEARTBEAT_TIMEOUT_S + 3.0)
    assert sw.leaders() == [0, 2]                            # İKİ LİDER: her parçada bir tane
    assert sw.views() == {0: 0, 1: 0, 2: 2, 3: 2}
    # Ağ birleşince (bizim eklediğimiz kural: düşük öncelikli lideri duyan seçim başlatır) tek lidere iner
    sw.bus.heal()
    sw.run(5.0)
    assert settled(sw) and sw.leaders() == [0]


def test_bus_drops_messages_of_dead_and_cut_links():
    bus = comms.Bus(network.full_graph(3))
    t = [comms.Transport(bus, i) for i in range(3)]
    bus.set_down(2)
    t[0].broadcast({"x": 1})
    bus.tick()
    assert t[1].receive() == [(0, {"x": 1})] and t[2].receive() == []
    bus.set_down(2, False)
    bus.partition({0}, {1, 2})
    t[0].send(1, {"y": 2})
    bus.tick()
    assert t[1].receive() == []
