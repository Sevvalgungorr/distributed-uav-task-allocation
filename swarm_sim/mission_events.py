"""Görselleştirme arayüzünün gönderen tarafı: görev ataması ve görev olayları.

Arayüzün tanımı: docs/cbba_plan.md, bölüm A0.0.5. `formation` mesajı A8.2c'de eklendi (isteğe bağlı; eski
alıcılar bilinmeyen tür diye uyarıp geçer).

- Mesajlar JSON'dur ve yerel UDP ile "gönder ve unut" biçiminde gönderilir.
- Dinleyen yoksa ya da ağ hatası olursa sessizce geçilir; uçuş kodu asla beklemez
  ve hata almaz. Böylece görselleştirme kapalıyken uçuş betikleri aynen çalışır.
- Yalnızca standart kütüphane kullanılır.
- Yanlış kullanım (bilinmeyen kaynak veya olay adı) ise programlama hatasıdır ve
  ValueError verir.
"""

import json
import socket
import time

# Arayüz ayarı: alıcı (2D harita) bu adresi dinler. Deney parametresi değildir.
MISSION_EVENTS_HOST = "127.0.0.1"
MISSION_EVENTS_PORT = 15600

ASSIGNMENT_SOURCES = ("manual", "cbba")
TASK_EVENTS = ("task_started", "task_finished")
STATUS_EVENTS = ("takeoff", "landed")


def build_assignment(assignment, source, scenario, reversed_flags=None, now=None, start=None,
                     obstacle_inflate_m=None):
    """`assignment` mesajını sözlük olarak oluşturur (ağa göndermeden).

    assignment: {iha_id: [görev_id, ...]} (uçuş sırasıyla)
    source: "manual" veya "cbba"
    reversed_flags: isteğe bağlı {iha_id: [bool, ...]}; her liste ilgili görev listesiyle aynı uzunlukta
    start: isteğe bağlı {iha_id: (x, y)}; İHA'nın başlangıç noktası, veri seti metresi (A0.4.2).
           Verilmezse alıcı alanın sol alt köşesini kullanır (fly_task ile aynı).
    obstacle_inflate_m: isteğe bağlı; uçuştaki geçiş yolları engeller bu kadar dışa büyütülerek
           hesaplandıysa (A6.3) alıcı rotayı da aynı ortamla çizer. Verilmezse %95 küçültme.
    """
    if source not in ASSIGNMENT_SOURCES:
        raise ValueError(f"Bilinmeyen atama kaynagi: {source!r} (izin verilenler: {ASSIGNMENT_SOURCES})")

    message = {
        "type": "assignment",
        "time": time.time() if now is None else now,
        "scenario": str(scenario),
        "source": source,
        "assignment": {str(uav): [int(t) for t in tasks] for uav, tasks in assignment.items()},
    }

    if reversed_flags is not None:
        for uav, flags in reversed_flags.items():
            if len(flags) != len(assignment.get(uav, [])):
                raise ValueError(f"IHA {uav}: reversed listesi gorev listesiyle ayni uzunlukta olmali")
        message["reversed"] = {str(uav): [bool(f) for f in flags] for uav, flags in reversed_flags.items()}

    if start is not None:
        for uav, point in start.items():
            if len(point) != 2:
                raise ValueError(f"IHA {uav}: start (x, y) olmali")
        message["start"] = {str(uav): [float(point[0]), float(point[1])] for uav, point in start.items()}

    if obstacle_inflate_m is not None:
        if obstacle_inflate_m < 0:
            raise ValueError("obstacle_inflate_m negatif olamaz")
        message["obstacle_inflate_m"] = float(obstacle_inflate_m)

    return message


def build_event(uav, event, task=None, now=None):
    """`event` mesajını sözlük olarak oluşturur (ağa göndermeden)."""
    if event in TASK_EVENTS:
        if task is None:
            raise ValueError(f"'{event}' olayi icin gorev numarasi gerekli")
    elif event in STATUS_EVENTS:
        if task is not None:
            raise ValueError(f"'{event}' olayi gorev numarasi almaz")
    else:
        raise ValueError(f"Bilinmeyen olay: {event!r} (izin verilenler: {TASK_EVENTS + STATUS_EVENTS})")

    message = {
        "type": "event",
        "time": time.time() if now is None else now,
        "uav": int(uav),
        "event": event,
    }
    if task is not None:
        message["task"] = int(task)
    return message


FORMATION_MODES = ("yan", "sira")   # A8.2b: yan yana / tek sıra (swarm_sim/formation.py YAN, SIRA)


def build_formation_path(leader, path, now=None):
    """`formation` mesajı, olay "path" (A8.2c): liderin formasyonla gidiş yolu [(x, y), ...] (başlangıç dahil)."""
    pts = [[float(p[0]), float(p[1])] for p in path]
    if len(pts) < 2:
        raise ValueError("formasyon yolu en az 2 nokta olmali")
    return {"type": "formation", "time": time.time() if now is None else now, "event": "path",
            "leader": int(leader), "path": pts}


def build_formation_mode(leader, mode, position, now=None):
    """`formation` mesajı, olay "mode" (A8.2c): formasyon şekli değişti; position = o anki lider konumu (x, y)."""
    if mode not in FORMATION_MODES:
        raise ValueError(f"Bilinmeyen formasyon sekli: {mode!r} (izin verilenler: {FORMATION_MODES})")
    return {"type": "formation", "time": time.time() if now is None else now, "event": "mode",
            "leader": int(leader), "mode": mode, "position": [float(position[0]), float(position[1])]}


class MissionEventSender:
    """Atama ve olay mesajlarını yerel UDP'ye gönderir; ağ hatalarını yutar."""

    def __init__(self, host=MISSION_EVENTS_HOST, port=MISSION_EVENTS_PORT):
        self.address = (host, port)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setblocking(False)

    def _send(self, message):
        try:
            self._sock.sendto(json.dumps(message).encode("utf-8"), self.address)
        except OSError:
            pass  # Dinleyen yok ya da ağ hatası: görselleştirme isteğe bağlıdır.

    def send_assignment(self, assignment, source, scenario, reversed_flags=None, start=None, obstacle_inflate_m=None):
        self._send(build_assignment(assignment, source, scenario, reversed_flags, start=start,
                                    obstacle_inflate_m=obstacle_inflate_m))

    def send_event(self, uav, event, task=None):
        self._send(build_event(uav, event, task))

    def send_formation_path(self, leader, path):
        self._send(build_formation_path(leader, path))

    def send_formation_mode(self, leader, mode, position):
        self._send(build_formation_mode(leader, mode, position))

    def close(self):
        self._sock.close()
