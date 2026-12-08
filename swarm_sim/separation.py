"""İki İHA'nın planlanan rotaları arasındaki güvenlik mesafesi (uçuştan ÖNCE kontrol).

Çarpışmadan kaçınma YOKTUR (CLAUDE.md §15): iki İHA aynı irtifada uçar, güvenlik yalnızca görev
seçimine dayanır. Bu modül, tests/test_fly_multi.py'de elle atama için yapılan hesabı uçuş koduna
taşır; CBBA ataması da bu koşulu kendiliğinden sağlamaz (docs/cbba_plan.md A0.4.2, A6).

Model: iki İHA aynı anda yola çıkar ve rotalarını makaledeki hız rampasıyla uçar
(v_max = 3 m/s, a_max = 1 m/s², her köşede tam duruş; Grøntved vd. 2023, swarm_core/params.py).
İrtifa farkı dz sabittir: fly_multi, iki İHA da kendi irtifasına çıkmadan görevlere başlamaz.
Mesafe 3 boyutludur: sqrt(yatay² + dz²).
Eşik ve irtifa farkı BİZİM SEÇİMİMİZ (simülasyon güvenlik ayarı, params.py); GRACE_S ve DT test ayarı.
"""

import math

from shapely.geometry import LineString

from swarm_core.params import A_MAX_MS2, SIM_MIN_SEPARATION_M, V_MAX_MS

DT = 0.1                    # zaman adımı (s), test ayarı
GRACE_S = 5.0               # kalkıştan sonra bu süre boyunca yakınlık sayılmaz (yerdeki 3 m aralık), test ayarı
MIN_SEPARATION_M = SIM_MIN_SEPARATION_M   # bizim seçimimiz (simülasyon güvenlik ayarı), params.py


def ramp_positions(points, v=V_MAX_MS, a=A_MAX_MS2, dt=DT):
    """Her köşede durarak, hız rampasıyla çoklu çizgi boyunca konumlar (dt aralıklı)."""
    out = []
    for p, q in zip(points, points[1:]):
        d = math.dist(p, q)
        if d < 1e-9:
            continue
        ta = v / a
        if a * ta * ta > d:                          # tam hıza çıkamadan yavaşlamaya başlar
            ta, vpk, tt = math.sqrt(d / a), math.sqrt(d * a), 2 * math.sqrt(d / a)
        else:
            vpk, tt = v, 2 * ta + (d - a * ta * ta) / v
        for k in range(int(tt / dt) + 1):
            s = k * dt
            if s < ta:
                x = 0.5 * a * s * s
            elif s > tt - ta:
                x = d - 0.5 * a * (tt - s) ** 2
            else:
                x = 0.5 * a * ta * ta + vpk * (s - ta)
            out.append((p[0] + (q[0] - p[0]) * x / d, p[1] + (q[1] - p[1]) * x / d))
    return out or [tuple(points[0])]


def separation_over_time(r1, r2, dt=DT, dz=0.0):
    """Aynı anda yola çıkan iki İHA arasındaki 3B mesafe, dt aralıklı (biten İHA yerinde bekler)."""
    p1, p2 = ramp_positions(r1, dt=dt), ramp_positions(r2, dt=dt)
    n = max(len(p1), len(p2))
    p1 += [p1[-1]] * (n - len(p1))
    p2 += [p2[-1]] * (n - len(p2))
    return [math.hypot(math.dist(a, b), dz) for a, b in zip(p1, p2)]


def check(r1, r2, grace_s=GRACE_S, min_m=MIN_SEPARATION_M, dt=DT, dz=0.0):
    """Döner: {"ok", "crosses", "dz_m", "min_after_grace_m", "min_m", "min_t_s"}.

    crosses: rotalar YATAY düzlemde kesişiyor mu.
    dz = 0 (aynı irtifa): ok = yatayda kesişme yok VE grace_s'den sonra mesafe hep >= min_m
                          (A0.4.2'deki ölçüt, değişmedi).
    dz > 0 (farklı irtifa): 3B rotalar kesişmez; ok = grace_s'den sonra 3B mesafe hep >= min_m.
        Yatay kesişme yine raporlanır: kesişme noktasında 3B mesafe yalnızca dz'dir; gerçek uçuşta
        zamanlama modelden saparsa en zayıf nokta burasıdır (belgede sınırlılık).
    """
    crosses = len(r1) > 1 and len(r2) > 1 and LineString(r1).intersects(LineString(r2))
    d = separation_over_time(r1, r2, dt, dz)
    i = min(range(len(d)), key=d.__getitem__)
    after = d[int(grace_s / dt):] or [d[-1]]
    ok = min(after) >= min_m and (dz > 0 or not crosses)
    return {"ok": ok, "crosses": crosses, "dz_m": dz,
            "min_after_grace_m": min(after), "min_m": d[i], "min_t_s": i * dt}
