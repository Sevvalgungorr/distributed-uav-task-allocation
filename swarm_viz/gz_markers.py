"""Gazebo işaretçi (marker) servisi için ince bir katman (A0.4).

İşaretçi: Gazebo çalışırken sahneye dışarıdan eklenen geçici şekil (küre, şerit...). Dünya
dosyasına yazılmaz; fiziği etkilemez, çarpışması yoktur. Gazebo GUI'sindeki MarkerManager
eklentisi çizer (worlds/<ad>.gui.config içinde açık).

gz-transport ve gz-msgs Python modülleri yalnızca sistem Python'unda kurulu (A0.0.2). Sistem
Python'u ile .venv aynı sürüm (3.12) olduğu için modüller buradan yüklenir; .venv'de protobuf
olmadığından sistemdeki protobuf kullanılır, çakışma yoktur (26 Kasım 2026 kontrolü).
"""

import sys

_SYSTEM_SITE = "/usr/lib/python3/dist-packages"
_added = _SYSTEM_SITE not in sys.path
if _added:
    sys.path.append(_SYSTEM_SITE)  # sona eklenir: .venv paketleri önceliğini korur
try:
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.marker_pb2 import Marker
    from gz.msgs10.marker_v_pb2 import Marker_V
    from gz.transport13 import Node
finally:
    if _added:
        sys.path.remove(_SYSTEM_SITE)

from swarm_viz import viz_config as cfg


def _set_color(marker, rgb, alpha=1.0):
    for c in (marker.material.ambient, marker.material.diffuse):
        c.r, c.g, c.b, c.a = rgb[0], rgb[1], rgb[2], alpha
    e = marker.material.emissive          # kendinden ışıklı: gölgede de parlak görünsün
    e.r, e.g, e.b, e.a = rgb[0] * 0.6, rgb[1] * 0.6, rgb[2] * 0.6, alpha


def sphere(marker_id, center, diameter, rgb, ns=cfg.MARKER_NAMESPACE):
    m = Marker(ns=ns, id=marker_id, action=Marker.ADD_MODIFY, type=Marker.SPHERE)
    m.pose.position.x, m.pose.position.y, m.pose.position.z = center
    m.scale.x = m.scale.y = m.scale.z = diameter
    _set_color(m, rgb)
    return m


def vertical_cylinder(marker_id, x, y, z_bottom, z_top, diameter, rgb, ns=cfg.MARKER_NAMESPACE, alpha=1.0):
    m = Marker(ns=ns, id=marker_id, action=Marker.ADD_MODIFY, type=Marker.CYLINDER)
    h = max(z_top - z_bottom, 0.01)
    m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z_bottom + h / 2
    m.scale.x = m.scale.y = diameter
    m.scale.z = h
    _set_color(m, rgb, alpha)
    return m


def _triangles(kind, marker_id, vertices, rgb, alpha, ns):
    m = Marker(ns=ns, id=marker_id, action=Marker.ADD_MODIFY, type=kind)
    m.scale.x = m.scale.y = m.scale.z = 1.0
    for x, y, z in vertices:
        p = m.point.add()
        p.x, p.y, p.z = x, y, z
    _set_color(m, rgb, alpha)
    return m


def triangle_strip(marker_id, vertices, rgb, alpha=1.0, ns=cfg.MARKER_NAMESPACE):
    return _triangles(Marker.TRIANGLE_STRIP, marker_id, vertices, rgb, alpha, ns)


def triangle_fan(marker_id, vertices, rgb, alpha=1.0, ns=cfg.MARKER_NAMESPACE):
    return _triangles(Marker.TRIANGLE_FAN, marker_id, vertices, rgb, alpha, ns)


def triangle_list(marker_id, vertices, rgb, alpha=1.0, ns=cfg.MARKER_NAMESPACE):
    return _triangles(Marker.TRIANGLE_LIST, marker_id, vertices, rgb, alpha, ns)


def delete(marker_id, ns=cfg.MARKER_NAMESPACE):
    return Marker(ns=ns, id=marker_id, action=Marker.DELETE_MARKER)


def delete_all(ns=cfg.MARKER_NAMESPACE):
    return Marker(ns=ns, action=Marker.DELETE_ALL)


class MarkerClient:
    """/marker servisine işaretçi gönderir ("gönder ve bekleme").

    /marker TEK YÖNLÜ bir servistir: yanıt türü gz.msgs.Empty ve Gazebo hiç yanıt göndermez
    (`gz service -i --service /marker`, 26 Kasım 2026). Python modülünde yanıtsız istek yöntemi
    olmadığı için istek kısa bir zaman aşımıyla gönderilir ve sonucu dikkate alınmaz; işaretçi
    yine çizilir (50/50 istek 5 ms ile çizildi, /marker/list ile sayıldı). Bağlantı kontrolü
    yanıt veren /marker/list servisiyle yapılır (count).
    """

    def __init__(self, timeout_ms=cfg.MARKER_TIMEOUT_MS):
        self.node = Node()
        self.timeout_ms = timeout_ms

    def available(self):
        return "/marker" in self.node.service_list()

    def send(self, marker):
        self.node.request("/marker", marker, Marker, Empty, self.timeout_ms)

    def count(self, ns=cfg.MARKER_NAMESPACE, timeout_ms=1000):
        """Gazebo'da bu gruptaki işaretçi sayısı; ulaşılamazsa None."""
        ok, resp = self.node.request("/marker/list", Empty(), Empty, Marker_V, timeout_ms)
        if not ok:
            return None
        return sum(1 for m in resp.marker if m.ns == ns)
