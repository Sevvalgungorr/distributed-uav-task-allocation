"""Geçilen iz: nokta seyreltme, parçalara bölme ve şerit geometrisi (saf Python, A0.4).

Gazebo'ya bağımlı değildir; live_markers.py bu sonuçları işaretçiye çevirir.
"""

import math

from swarm_viz import viz_config as cfg


class Trail:
    """Bir İHA'nın izi. Nokta, son noktadan en az `spacing` uzaklaşınca eklenir."""

    def __init__(self, spacing=cfg.TRAIL_SPACING_M, chunk_points=cfg.TRAIL_CHUNK_POINTS):
        if chunk_points < 2:
            raise ValueError("chunk_points en az 2 olmali")
        self.spacing = spacing
        self.chunk_points = chunk_points
        self.points = []

    def add(self, x, y, z):
        """Nokta eklendiyse True (çizimin güncellenmesi gerekir)."""
        if self.points and math.dist(self.points[-1][:2], (x, y)) < self.spacing:
            return False
        self.points.append((x, y, z))
        return True

    def chunk_count(self):
        n = len(self.points)
        if n < 2:
            return 0
        return math.ceil((n - 1) / (self.chunk_points - 1))

    def chunk(self, k):
        """k. parçanın noktaları. Parçalar birer nokta örtüşür, böylece iz kesintisiz görünür."""
        step = self.chunk_points - 1
        return self.points[k * step: k * step + self.chunk_points]


def ribbon(points, width=cfg.TRAIL_WIDTH_M):
    """Noktalardan zemine paralel şerit: TRIANGLE_STRIP köşeleri [sol0, sağ0, sol1, sağ1, ...].

    Her noktada sol/sağ, komşu noktalar arasındaki yönün dik açısıyla bulunur. Sıra (sol, sağ)
    üçgenlerin yukarı bakmasını sağlar (yukarıdan bakınca saat yönünün tersi).
    """
    if len(points) < 2:
        return []
    half = width / 2
    out = []
    for i, (x, y, z) in enumerate(points):
        a = points[max(i - 1, 0)]
        b = points[min(i + 1, len(points) - 1)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = math.hypot(dx, dy) or 1.0
        lx, ly = -dy / n, dx / n                       # sola dik birim vektör
        out.append((x + lx * half, y + ly * half, z))
        out.append((x - lx * half, y - ly * half, z))
    return out
