"""Zemine çizgi parçalarıyla yazı (A8.2c): Gazebo'da formasyon şekli değişince kısa etiket.

Neden kendi yazı tipimiz: Gazebo Harmonic varsayılan olarak ogre2 ile çiziyor; gz-rendering'de yazı nesnesi
(OgreText) yalnızca eski ogre1'de var (kütüphane sembollerinden, 14 Aralık 2026; Gazebo'da denenmedi). Bu
yüzden işaretçinin TEXT türü büyük olasılıkla görünmez. Burada harfler 4 × 6'lık bir ızgarada çizgi
parçalarıdır; her parça zemine yatay ince dikdörtgen (route.quad) olarak çizilir.
Yalnızca gereken harfler var (YAN YANA, TEK SIRA ve birkaç yedek); bilinmeyen karakter boşluk sayılır.
Yazı +x yönünde okunur, harfin üstü +y (kamera güneyden kuzeye bakıyor, viz_config.CAMERA_AZIMUTH_DEG).
"""

from swarm_viz.route import quad

GRID_W, GRID_H = 4.0, 6.0
ADVANCE = 5.5            # harf aralığı (ızgara birimi; harf 4 + boşluk 1,5)

STROKES = {
    "A": [((0, 0), (0, 4)), ((0, 4), (2, 6)), ((2, 6), (4, 4)), ((4, 4), (4, 0)), ((0, 3), (4, 3))],
    "E": [((0, 0), (0, 6)), ((0, 6), (4, 6)), ((0, 3), (3, 3)), ((0, 0), (4, 0))],
    "I": [((2, 0), (2, 6)), ((1, 6), (3, 6)), ((1, 0), (3, 0))],
    "K": [((0, 0), (0, 6)), ((0, 3), (4, 6)), ((0, 3), (4, 0))],
    "N": [((0, 0), (0, 6)), ((0, 6), (4, 0)), ((4, 0), (4, 6))],
    "R": [((0, 0), (0, 6)), ((0, 6), (3, 6)), ((3, 6), (4, 5)), ((4, 5), (4, 4)), ((4, 4), (3, 3)),
          ((3, 3), (0, 3)), ((1, 3), (4, 0))],
    "S": [((4, 6), (0, 6)), ((0, 6), (0, 3)), ((0, 3), (4, 3)), ((4, 3), (4, 0)), ((4, 0), (0, 0))],
    "T": [((0, 6), (4, 6)), ((2, 6), (2, 0))],
    "Y": [((0, 6), (2, 3)), ((4, 6), (2, 3)), ((2, 3), (2, 0))],
    "O": [((0, 0), (0, 6)), ((0, 6), (4, 6)), ((4, 6), (4, 0)), ((4, 0), (0, 0))],
    "F": [((0, 0), (0, 6)), ((0, 6), (4, 6)), ((0, 3), (3, 3))],
    "M": [((0, 0), (0, 6)), ((0, 6), (2, 3)), ((2, 3), (4, 6)), ((4, 6), (4, 0))],
}


def segments(text, origin, height):
    """Yazının çizgi parçaları [((x0, y0), (x1, y1)), ...]; origin = ilk harfin sol alt köşesi (m)."""
    k = height / GRID_H
    out, x = [], 0.0
    for ch in text.upper():
        for (a, b) in STROKES.get(ch, []):
            out.append(((origin[0] + (x + a[0]) * k, origin[1] + a[1] * k),
                        (origin[0] + (x + b[0]) * k, origin[1] + b[1] * k)))
        x += ADVANCE
    return out


def width(text, height):
    return (len(text) * ADVANCE - (ADVANCE - GRID_W)) * height / GRID_H if text else 0.0


def text_triangles(text, origin, height, stroke, z):
    """TRIANGLE_LIST köşeleri (her parça bir dikdörtgen)."""
    verts = []
    for a, b in segments(text, origin, height):
        verts.extend(quad(a, b, stroke, z))
    return verts
