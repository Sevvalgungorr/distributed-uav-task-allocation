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
GRACE_S = 5.0               # LEGACY (check): kalkıştan sonra bu süre boyunca yakınlık sayılmaz, test ayarı
CLOSE_TOL_M = 0.01          # check_phases: başlangıç aralığına göre sayısal tolerans, test ayarı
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
    """LEGACY (A6.1–A6.3; 9 Aralık 2026'dan beri fly_multi check_phases kullanır). Döner: {"ok", "crosses", "dz_m", "min_after_grace_m", "min_m", "min_t_s"}.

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


def crossing_points(r1, r2, dt=DT):
    """Rotaların yatay kesişme noktaları ve her İHA'nın oradan geçtiği an: [(x, y, t1_s, t2_s), ...]."""
    if len(r1) < 2 or len(r2) < 2:
        return []
    inter = LineString(r1).intersection(LineString(r2))
    pts = [g for g in getattr(inter, "geoms", [inter]) if not g.is_empty]
    out = []
    for g in pts:
        x, y = g.coords[0]
        times = []
        for r in (r1, r2):
            pos = ramp_positions(r, dt=dt)
            k = min(range(len(pos)), key=lambda i: math.dist(pos[i], (x, y)))
            times.append(k * dt)
        out.append((x, y, *times))
    return out


def check_phases(r1, r2, min_m=MIN_SEPARATION_M, dt=DT, dz=0.0, tol=CLOSE_TOL_M):
    """Uçuş öncesi kontrol, aşamalara ayrılmış (9 Aralık 2026 kararı, docs/cbba_plan.md A6.3).

    Kalkış aşaması (arm -> İHA-2 kendi irtifasına ulaşır): İHA'lar kalkış noktalarının üstünde dikey
    yükselir, birbirine yaklaşmaz. Eşik UYGULANMAZ; yatay aralık yalnızca bilgi olarak döner
    (takeoff_gap_m = iki rotanın başlangıç noktaları arası).
    Görev aşaması (rota modelinde t = 0'dan itibaren; dz sabit): 10 m eşik YAKINLAŞMAYA uygulanır.
      - Görev başında mesafe d0 = sqrt(kalkış aralığı² + dz²) kalkıştan devralınır (yakınlaşma değil).
      - Mesafe ilk kez min_m'yi geçene kadar (clear_t_s): d0'dan daha yakına gelinmemeli.
      - Sonra: mesafe min_m'nin altına düşmemeli.
    Döner: {"ok", "crosses", "crossings", "dz_m", "takeoff_gap_m", "d0_m", "clear_t_s",
            "min_before_clear_m", "min_after_clear_m", "min_m", "min_t_s", "approach_t_s"}
    approach_t_s: kuralı bozan ilk an (yoksa None).
    """
    d = separation_over_time(r1, r2, dt, dz)
    d0 = d[0]
    clear = next((k for k, v in enumerate(d) if v >= min_m), None)
    before = d[:clear] if clear is not None else d
    after = d[clear:] if clear is not None else []
    bad = None
    for k, v in enumerate(d):
        limit = min_m if (clear is not None and k >= clear) else d0 - tol
        if v < limit:
            bad = k
            break
    i = min(range(len(d)), key=d.__getitem__)
    return {"ok": bad is None, "crosses": len(r1) > 1 and len(r2) > 1 and LineString(r1).intersects(LineString(r2)),
            "crossings": crossing_points(r1, r2, dt), "dz_m": dz, "takeoff_gap_m": math.dist(r1[0], r2[0]),
            "d0_m": d0, "clear_t_s": None if clear is None else clear * dt,
            "min_before_clear_m": min(before) if before else None, "min_after_clear_m": min(after) if after else None,
            "min_m": d[i], "min_t_s": i * dt, "approach_t_s": None if bad is None else bad * dt}
