"""Lider seçimi: Bully algoritması (A8.1).

Kaynak: Garcia-Molina, H. (1982). Elections in a distributed computing system. IEEE Transactions on
Computers, C-31(1), 48–59. DOI: 10.1109/TC.1982.1675885. (Künye doğrulandı; tam metin okunmadı, aşağıdaki
kural özeti ders kitabı biçimidir -> sayfa numarasıyla doğrulanmalı.)
Plan ve kararlar: docs/cbba_plan.md "A8" ve "A8.1".

Bully kuralı: en yüksek öncelikli canlı İHA lider olur.
  1. Lideri duymayan (kalp atışı zaman aşımı) ya da yeni açılan İHA SEÇİM başlatır: SEÇİM mesajı gönderir.
  2. SEÇİM'i alan daha yüksek öncelikli İHA CEVAP döner ve kendi seçimini başlatır ("zorba" devralır).
  3. Cevap süresi içinde hiç CEVAP gelmezse seçimi başlatan lider olur ve KOORDİNATÖR yayınlar.
  4. CEVAP gelip KOORDİNATÖR süresi içinde lider ilanı gelmezse seçim baştan başlar.
  5. Lider düzenli KALP ATIŞI yayınlar (MAVLink HEARTBEAT gibi, 1 Hz); 5 s duyulmazsa lider düşmüş sayılır.

Bizim uyarlamalarımız (yazıldı, tezde belirtilecek):
  - Öncelik = (pil, −kimlik): pil modeli A5'te gelene kadar pil hepsinde 0, yani küçük kimlik kazanır
    (plan: "önce batarya, eşitlikte küçük İHA kimliği"). Pil değişken olduğu için öncelik mesajlarda taşınır ve
    SEÇİM herkese gönderilir (klasik Bully yalnızca kimliği büyük olanlara gönderir; kimlik sabitken sonuç aynı).
  - Daha düşük öncelikli bir İHA'nın lider ilanını ya da kalp atışını duyan İHA seçim başlatır. Böylece geri
    gelen eski lider ve birleşen ağ parçaları tek lidere iner. Garcia-Molina 1982 ağ bölünmesi için ayrı bir
    "Invitation" algoritması öneriyor (doğrulanmalı); burada o yok, yalnızca bu basit kural var.

Zaman: algoritma `now` (s) ile dışarıdan sürülür (belirlenimci, uçuşsuz test edilebilir). Haberleşme
swarm_core.comms.Transport üzerinden (A9'da MAVLink).

Bu modül Gazebo, MAVSDK veya arayüz kütüphanesi import etmez.
"""

from swarm_core.params import (
    ELECTION_ANSWER_TIMEOUT_S,
    ELECTION_COORDINATOR_TIMEOUT_S,
    LEADER_HEARTBEAT_PERIOD_S,
    LEADER_HEARTBEAT_TIMEOUT_S,
)

ELECTION, ANSWER, COORDINATOR, HEARTBEAT = "SECIM", "CEVAP", "KOORDINATOR", "KALP_ATISI"


class BullyNode:
    """Bir İHA'nın lider seçimi durumu. step(now) her kontrol adımında çağrılır."""

    def __init__(self, uid, transport, battery=None, heartbeat_period=LEADER_HEARTBEAT_PERIOD_S,
                 heartbeat_timeout=LEADER_HEARTBEAT_TIMEOUT_S, answer_timeout=ELECTION_ANSWER_TIMEOUT_S,
                 coordinator_timeout=ELECTION_COORDINATOR_TIMEOUT_S):
        self.uid, self.transport = uid, transport
        self.battery = battery                  # None: pil modeli yok (A5) -> öncelik yalnızca kimlik
        self.hb_period, self.hb_timeout = heartbeat_period, heartbeat_timeout
        self.answer_timeout, self.coord_timeout = answer_timeout, coordinator_timeout
        self.leader = None
        self.alive = False
        self._answer_deadline = None            # seçimdeyim, cevap bekliyorum
        self._coord_deadline = None             # cevap aldım, lider ilanı bekliyorum
        self._last_hb = None
        self._next_hb = None
        self.log = []                           # (zaman, olay) — testler ve rapor için

    # ---------- öncelik ----------
    def priority(self):
        return (self.battery if self.battery is not None else 0.0, -self.uid)

    def _msg(self, kind):
        return {"type": kind, "prio": self.priority()}

    # ---------- yaşam döngüsü ----------
    def start(self, now):
        """Açılış ya da geri gelme: Bully kuralı gereği seçim başlatılır."""
        self.alive, self.leader = True, None
        self._coord_deadline = self._last_hb = self._next_hb = None
        self._start_election(now)

    def stop(self):
        """İHA düştü: hiçbir şey göndermez, durumunu unutur."""
        self.alive = False
        self.leader = self._answer_deadline = self._coord_deadline = None

    @property
    def is_leader(self):
        return self.alive and self.leader == self.uid

    @property
    def electing(self):
        return self._answer_deadline is not None or self._coord_deadline is not None

    # ---------- algoritma ----------
    def _start_election(self, now):
        self.leader = None
        self._answer_deadline, self._coord_deadline = now + self.answer_timeout, None
        self.log.append((now, "secim basladi"))
        self.transport.broadcast(self._msg(ELECTION))

    def _become_leader(self, now):
        self.leader = self.uid
        self._answer_deadline = self._coord_deadline = None
        self._next_hb = now + self.hb_period
        self.log.append((now, "lider oldu"))
        self.transport.broadcast(self._msg(COORDINATOR))

    def _accept(self, src, now):
        if self.leader != src:
            self.log.append((now, f"lider kabul: {src}"))
        self.leader, self._last_hb = src, now
        self._answer_deadline = self._coord_deadline = None

    def step(self, now):
        if not self.alive:
            return
        mine = self.priority()
        for src, m in self.transport.receive():
            higher = tuple(m["prio"]) > mine
            if m["type"] == ELECTION:
                if not higher:
                    self.transport.send(src, self._msg(ANSWER))     # kural 2: zorba devralır
                    if not self.electing and not self.is_leader:
                        self._start_election(now)
                    elif self.is_leader:
                        self.transport.send(src, self._msg(COORDINATOR))   # zaten liderim
            elif m["type"] == ANSWER:
                if higher and self._answer_deadline is not None:
                    self._answer_deadline, self._coord_deadline = None, now + self.coord_timeout
            elif m["type"] in (COORDINATOR, HEARTBEAT):
                if higher:
                    self._accept(src, now)
                elif not self.electing:                              # daha düşük öncelikli "lider": devral
                    self._start_election(now)

        if self.is_leader and now >= self._next_hb - 1e-9:          # kural 5
            self.transport.broadcast(self._msg(HEARTBEAT))
            self._next_hb += self.hb_period
        if self._answer_deadline is not None and now >= self._answer_deadline - 1e-9:
            self._become_leader(now)                                 # kural 3
        elif self._coord_deadline is not None and now >= self._coord_deadline - 1e-9:
            self.log.append((now, "lider ilani gelmedi"))
            self._start_election(now)                                # kural 4
        elif (self.leader is not None and not self.is_leader and not self.electing
              and now - self._last_hb > self.hb_timeout + 1e-9):
            self.log.append((now, f"lider {self.leader} {self.hb_timeout:.0f} s duyulmadi"))
            self._start_election(now)                                # kural 1


class Swarm:
    """Uçuşsuz sürücü: bütün İHA'ları aynı saatle adım adım yürütür (testler ve ileride fake_mission için)."""

    def __init__(self, bus, nodes, dt=0.1):
        self.bus, self.nodes, self.dt, self.now = bus, nodes, dt, 0.0

    def start_all(self):
        for n in self.nodes:
            n.start(self.now)

    def kill(self, uid):
        self.nodes[uid].stop()
        self.bus.set_down(uid, True)

    def revive(self, uid):
        self.bus.set_down(uid, False)
        self.nodes[uid].start(self.now)

    def leaders(self):
        return sorted(n.uid for n in self.nodes if n.is_leader)

    def views(self):
        """Canlı her İHA'nın bildiği lider: {uid: lider}."""
        return {n.uid: n.leader for n in self.nodes if n.alive}

    def run(self, seconds, until=None):
        """seconds kadar yürütür; until(self) True olursa erken durur. Döner: geçen süre."""
        t0 = self.now
        for _ in range(int(round(seconds / self.dt))):
            for n in self.nodes:
                n.step(self.now)
            self.bus.tick()
            self.now = round(self.now + self.dt, 9)
            if until is not None and until(self):
                break
        return self.now - t0
