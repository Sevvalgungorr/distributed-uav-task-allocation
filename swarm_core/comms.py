"""İHA'lar arası mesaj katmanı için ince arayüz (A8.1).

CBBA'nın haberleşmesi (swarm_core/network.py) bir haberleşme grafı üzerinden senkron turlarla yapılıyor;
ayrı bir "gönder / al" arayüzü yok. Lider seçimi zaman uyumsuz mesajlarla çalıştığı için burada ince bir
arayüz var. AYNI graf biçimini ve aynı komşuluk kuralını (network.neighbours) kullanır, böylece A5'te
grafa eklenecek bağlantı kesintileri iki algoritmayı da aynı biçimde etkiler.

Arayüz (Transport): send(dst, msg), broadcast(msg), receive() -> [(src, msg), ...], peers().
A9'da (MAVLink veri takası) aynı arayüzü uygulayan bir MAVLink taşıyıcısı yazılınca lider seçimi kodu
değişmeden taşınır. CBBA'nın da bu arayüze geçmesi A9'un konusu (şimdi CBBA'ya dokunulmadı).

Model (test ayarı): bir adımda gönderilen mesaj bir sonraki adımda teslim edilir (gecikme = 1 adım);
bağlantı yoksa ya da uçlardan biri düşmüşse mesaj sessizce kaybolur (kayıp bildirimi yok, UDP gibi).

Bu modül Gazebo, MAVSDK veya arayüz kütüphanesi import etmez.
"""

from swarm_core import network


class Bus:
    """Paylaşılan ortam: haberleşme grafı + teslim kuyruğu. Graf network.full_graph biçiminde (N × N)."""

    def __init__(self, graph):
        self.graph = [list(row) for row in graph]
        self.down = set()
        self._pending = []
        self._inbox = {i: [] for i in range(len(graph))}
        self.sent = 0                                     # gönderilmeye çalışılan mesaj (ölçü için)

    def link_up(self, a, b):
        return a not in self.down and b not in self.down and b in network.neighbours(self.graph, a)

    def post(self, src, dst, msg):
        self.sent += 1
        if self.link_up(src, dst):
            self._pending.append((src, dst, msg))

    def tick(self):
        """Bir adım: bekleyen mesajlar teslim edilir (alıcı hâlâ erişilebilirse)."""
        pending, self._pending = self._pending, []
        for src, dst, msg in pending:
            if self.link_up(src, dst):
                self._inbox[dst].append((src, msg))

    def take(self, i):
        out, self._inbox[i] = self._inbox[i], []
        return out

    def set_down(self, i, flag=True):
        """İHA düştü (True) / geri geldi (False): düşmüş İHA ne gönderir ne alır."""
        (self.down.add if flag else self.down.discard)(i)
        if flag:
            self._inbox[i] = []

    def partition(self, *groups):
        """Ağı bölünmüş gruplara ayırır: yalnızca aynı gruptakiler haberleşir (A5 önizlemesi)."""
        n = len(self.graph)
        member = {i: g for g, grp in enumerate(groups) for i in grp}
        self.graph = [[int(member.get(i) == member.get(j)) for j in range(n)] for i in range(n)]

    def heal(self):
        self.graph = network.full_graph(len(self.graph))


class Transport:
    """Bir İHA'nın mesaj arayüzü. A9'da MAVLink sürümü aynı yöntemleri sağlayacak."""

    def __init__(self, bus, me):
        self._bus, self.me = bus, me

    def peers(self):
        """Adı bilinen bütün İHA'lar (erişilebilir olsun olmasın; Bully herkesin kimliğini bilir)."""
        return [i for i in range(len(self._bus.graph)) if i != self.me]

    def send(self, dst, msg):
        self._bus.post(self.me, dst, msg)

    def broadcast(self, msg):
        for k in self.peers():
            self.send(k, msg)

    def receive(self):
        return self._bus.take(self.me)
