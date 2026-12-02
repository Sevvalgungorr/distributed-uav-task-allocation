"""Zemindeki tarama izi dairesi ve hareket yönü oku: saf geometri (A0.4, Gazebo'ya bağımlı değil).

Daire çapı = tarama genişliği 3 m. Kaynak: CoverageTasks README, "sweep-width of 3 meters"
(Grøntved vd. 2023 veri seti; docs/cbba_plan.md). Bu değer görselleştirme ayarı DEĞİLDİR.
Çizgi kalınlığı, saydamlık, ok boyu gibi görünüş değerleri görselleştirme ayarıdır (viz_config).

Bütün üçgenler yukarıdan bakınca saat yönünün tersine sıralanır (yüzleri yukarı bakar),
trail.ribbon ile aynı kural.
"""

import math


def ring(cx, cy, z, radius, width, segments):
    """Daire kenarı: TRIANGLE_STRIP köşeleri [dış0, iç0, dış1, iç1, ...], kapalı halka."""
    r_out, r_in = radius, max(radius - width, 0.0)
    out = []
    for k in range(segments + 1):
        a = 2 * math.pi * k / segments
        c, s = math.cos(a), math.sin(a)
        out.append((cx + r_in * c, cy + r_in * s, z))
        out.append((cx + r_out * c, cy + r_out * s, z))
    return out


def disc(cx, cy, z, radius, segments):
    """Dolu daire: TRIANGLE_FAN köşeleri [merkez, kenar0, kenar1, ..., kenar0]."""
    out = [(cx, cy, z)]
    for k in range(segments + 1):
        a = 2 * math.pi * k / segments
        out.append((cx + radius * math.cos(a), cy + radius * math.sin(a), z))
    return out


def heading(vx, vy, min_speed):
    """Yatay hız vektöründen yön açısı (radyan, x ekseninden saat yönünün tersine); yavaşsa None."""
    if math.hypot(vx, vy) < min_speed:
        return None
    return math.atan2(vy, vx)


def arrow(cx, cy, z, yaw, start, length, width):
    """Dairenin dışında, gidiş yönünü gösteren düz üçgen: TRIANGLE_LIST köşeleri [sol, uç, sağ].

    start: merkezden okun tabanına uzaklık (daire yarıçapı + boşluk).
    """
    ux, uy = math.cos(yaw), math.sin(yaw)       # ileri
    lx, ly = -uy, ux                            # sol
    bx, by = cx + ux * start, cy + uy * start
    tip = (bx + ux * length, by + uy * length, z)
    left = (bx + lx * width / 2, by + ly * width / 2, z)
    right = (bx - lx * width / 2, by - ly * width / 2, z)
    return [right, tip, left]
