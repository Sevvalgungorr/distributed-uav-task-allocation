"""Gerçek zamanlı çarpışma önleme: ORCA (Optimal Reciprocal Collision Avoidance), yatay düzlemde.

Kaynak: van den Berg, J., Guy, S. J., Lin, M., Manocha, D. (2011). Reciprocal n-body collision
avoidance. Robotics Research: The 14th International Symposium ISRR, Springer Tracts in Advanced
Robotics, vol. 70, pp. 3–19. DOI: 10.1007/978-3-642-19457-3_1.
  §4 (ORCA_A|B^τ yarı düzlemi: u ve n vektörleri), §5.2 (doğrusal programlama ile yeni hız).
  Uygulama yapısı yazarların açık kaynak RVO2 kütüphanesindeki computeNewVelocity / linearProgram1-3
  akışını izler; kod burada sıfırdan yazıldı (kopyalanmadı).

Neden ORCA:
  - Dağıtık: her İHA yalnızca komşunun konum ve hızını bilerek kendi hızını seçer; merkezi karar
    yok (projenin ana fikriyle uyumlu). Karşılıklı (reciprocal): iki İHA kaçınmanın yarısını üstlenir.
  - Hız komutu üretir; fly_task.fly_to zaten hız komutu gönderdiği için uçuş döngüsüne ayrı bir
    katman olarak takılabilir (fly_to'nun hızı "tercih edilen hız" olur).
  - Tercih edilen hıza EN YAKIN güvenli hızı seçer: tehlike yokken hız hiç değişmez, İHA rotasına döner.

3B uyarlama (bizim türetmemiz, yeni parametre değil): İHA'lar yarıçapı r olan küre kabul edilir.
İrtifa farkı dz olan iki kürenin yatay düzlemde çakışabileceği bileşik yarıçap
R_yatay = sqrt((2r)² − dz²); dz >= 2r ise komşu yok sayılır. Böylece irtifa ayrımı (A6.1) ek
katman olarak kalır ve 3B mesafe kontrolüyle tutarlıdır.

Simetri: Tam kafa kafaya gelişte ORCA iki İHA'yı aynı doğru üzerinde yavaşlatıp durdurabilir
(simetrik kilitlenme). Bunu kırmak için tercih edilen hız çok az sağa döndürülür (SYMMETRY_BREAK_RAD,
bizim seçimimiz; RVO2 örnekleri aynı amaçla küçük rastgele sapma kullanır). İki İHA da sağa
saptığı için birbirlerinin solundan geçerler.

Statik engeller (A6.4) [§5.4]: engel kenarları için yarım düzlemler, payın tamamı İHA'da (share = 1),
v_opt = 0 (durmak her zaman geçerli), τ_engel = AVOID_OBST_TIME_HORIZON_S. Engel kısıtları doğrusal
programda ÖNCE gelir ve HİÇ gevşetilmez (RVO2 linearProgram3'teki numObstLines yapısı). Kullanıcı kararı
(9 Aralık 2026): yalnızca ORCA bir komşu İHA yüzünden devredeyken eklenir; normal uçuşta engelden kaçınmayı
geçiş yolu planlayıcısı (büyütülmüş engeller, A6.3) yapar. Ayrıntı: docs/cbba_plan.md "A6.4 kararları".

ORCA'dan sonra rotaya dönüş (A6.5, 12 Aralık 2026): ORCA bitince İHA bulunduğu yerden sıradaki noktaya
düz gidiyordu; bu düz gidiş engellere bakmıyordu (A6.4 testinde engelin köşesi kesildi). Artık ORCA biter
bitmez düz gidiş kontrol edilir (gerçek engel + İHA yarıçapı); engele çarpıyorsa uçuşun geçiş yolu
planlayıcısıyla (büyütülmüş engeller, A6.3) bulunulan noktadan sıradaki noktaya engelden kaçan yol
hesaplanır ve fly_to bu yolun köşelerini izler. Düz gidiş güvenliyse davranış değişmez.

Bu modül MAVSDK import etmez; uçuş katmanı (AvoidingOffboard) mavsdk nesnelerini dışarıdan alır.
"""

import math

from shapely.geometry import LineString, Point, Polygon

from swarm_core.environment import NoPathError
from swarm_core.params import (
    AVOID_OBST_TIME_HORIZON_S,
    AVOID_RADIUS_M,
    AVOID_SYMMETRY_BREAK_RAD,
    AVOID_TIME_HORIZON_S,
    UAV_RADIUS_M,
    V_MAX_MS,
)

EPS = 1e-9


# ---------- 2B vektör yardımcıları ----------
def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1])


def _mul(a, k):
    return (a[0] * k, a[1] * k)


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def _det(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _norm(a):
    return math.hypot(a[0], a[1])


def rotate(v, angle):
    c, s = math.cos(angle), math.sin(angle)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1])


# ---------- ORCA yarı düzlemi [van den Berg vd. 2011, §4] ----------
def orca_line(p_a, v_a, p_b, v_b, combined_radius, tau, dt, share=0.5):
    """A için ORCA_A|B^τ yarı düzlemi: (nokta, yön). İzin verilen bölge yönün SOLU.

    p, v: yatay konum ve hız (veri seti x, y). combined_radius: r_A + r_B (3B uyarlanmış).
    share: A'nın üstlendiği düzeltme payı. 0,5 = karşılıklı (iki İHA da ORCA uyguluyor) [§4];
           1,0 = komşu kaçınmıyor (ör. görevini bitirip Hold'da bekliyor) -> A düzeltmenin tamamını yapar
           (makale §6'daki tepkisiz engel durumu; RVO2 statik engelleri de tam sorumlulukla işler).
    """
    rel_pos = _sub(p_b, p_a)
    rel_vel = _sub(v_a, v_b)
    dist_sq = _dot(rel_pos, rel_pos)
    r = combined_radius
    r_sq = r * r
    if dist_sq > r_sq:                                   # henüz çakışma yok
        w = _sub(rel_vel, _mul(rel_pos, 1.0 / tau))      # kesme dairesi merkezinden göreli hız
        w_len_sq = _dot(w, w)
        dot1 = _dot(w, rel_pos)
        if dot1 < 0.0 and dot1 * dot1 > r_sq * w_len_sq:  # kesme dairesine izdüşüm
            w_len = math.sqrt(w_len_sq)
            unit_w = _mul(w, 1.0 / w_len)
            direction = (unit_w[1], -unit_w[0])
            u = _mul(unit_w, r / tau - w_len)
        else:                                            # bacaklardan birine izdüşüm
            leg = math.sqrt(dist_sq - r_sq)
            if _det(rel_pos, w) > 0.0:                   # sol bacak
                direction = ((rel_pos[0] * leg - rel_pos[1] * r) / dist_sq,
                             (rel_pos[0] * r + rel_pos[1] * leg) / dist_sq)
            else:                                        # sağ bacak
                direction = (-(rel_pos[0] * leg + rel_pos[1] * r) / dist_sq,
                             -(-rel_pos[0] * r + rel_pos[1] * leg) / dist_sq)
            u = _sub(_mul(direction, _dot(rel_vel, direction)), rel_vel)
    else:                                                # zaten çakışıyor: bir adımda ayrıl
        inv_dt = 1.0 / dt
        w = _sub(rel_vel, _mul(rel_pos, inv_dt))
        w_len = max(_norm(w), EPS)
        unit_w = _mul(w, 1.0 / w_len)
        direction = (unit_w[1], -unit_w[0])
        u = _mul(unit_w, r * inv_dt - w_len)
    return (_add(v_a, _mul(u, share)), direction)        # karşılıklılık: düzeltmenin yarısı (share)


# ---------- doğrusal programlama [§5.2] ----------
def _lp1(lines, i, radius, opt, direction_opt):
    point, d = lines[i]
    dot = _dot(point, d)
    disc = dot * dot + radius * radius - _dot(point, point)
    if disc < 0.0:
        return None                                      # hız dairesi bu doğruyu kesmiyor
    sq = math.sqrt(disc)
    t_left, t_right = -dot - sq, -dot + sq
    for j in range(i):
        pj, dj = lines[j]
        denom = _det(d, dj)
        numer = _det(dj, _sub(point, pj))
        if abs(denom) <= EPS:
            if numer < 0.0:
                return None
            continue
        t = numer / denom
        if denom >= 0.0:
            t_right = min(t_right, t)
        else:
            t_left = max(t_left, t)
        if t_left > t_right:
            return None
    if direction_opt:
        t = t_right if _dot(opt, d) > 0.0 else t_left
    else:
        t = max(t_left, min(t_right, _dot(d, _sub(opt, point))))
    return _add(point, _mul(d, t))


def _lp2(lines, radius, opt, direction_opt=False):
    """Döner: (başarısız doğru indeksi ya da len(lines), sonuç hızı)."""
    if direction_opt:
        result = _mul(opt, radius)
    elif _dot(opt, opt) > radius * radius:
        result = _mul(opt, radius / _norm(opt))
    else:
        result = opt
    for i, (point, d) in enumerate(lines):
        if _det(d, _sub(point, result)) > 0.0:           # sonuç i. kısıtı ihlal ediyor
            new = _lp1(lines, i, radius, opt, direction_opt)
            if new is None:
                return i, result
            result = new
    return len(lines), result


def _lp3(lines, num_obst, begin, radius, result):
    """Uygun hız yoksa kısıt ihlalini en aza indiren hız [§5.2, son paragraf].

    İlk num_obst satır engel kısıtıdır [§5.4]: projeksiyona olduğu gibi girer, yani hiç gevşetilmez.
    """
    distance = 0.0
    for i in range(begin, len(lines)):
        point, d = lines[i]
        if _det(d, _sub(point, result)) > distance:
            proj = list(lines[:num_obst])
            for j in range(num_obst, i):
                pj, dj = lines[j]
                det = _det(d, dj)
                if abs(det) <= EPS:
                    if _dot(d, dj) > 0.0:
                        continue
                    p = _mul(_add(point, pj), 0.5)
                else:
                    p = _add(point, _mul(d, _det(dj, _sub(point, pj)) / det))
                nd = _sub(dj, d)
                nn = _norm(nd)
                proj.append((p, _mul(nd, 1.0 / nn) if nn > EPS else d))
            prev = result
            fail, result = _lp2(proj, radius, (-d[1], d[0]), direction_opt=True)
            if fail < len(proj):
                result = prev
            distance = _det(d, _sub(point, result))
    return result


def new_velocity(lines, v_pref, v_max, num_obst=0):
    """Tüm ORCA kısıtlarını sağlayan, v_pref'e en yakın ve |v| <= v_max olan hız.

    lines'ın ilk num_obst satırı engel kısıtıdır (A6.4); çözümsüzlükte yalnızca robot satırları gevşer.
    """
    fail, result = _lp2(lines, v_max, v_pref)
    if fail < len(lines):
        result = _lp3(lines, num_obst, fail, v_max, result)
    return result


# ---------- statik engel kısıtı [§5.4] (A6.4) ----------
def _closest_on_segment(p, a, b):
    ab = _sub(b, a)
    L2 = _dot(ab, ab)
    t = 0.0 if L2 <= EPS else max(0.0, min(1.0, _dot(_sub(p, a), ab) / L2))
    return _add(a, _mul(ab, t))


def _ring(poly):
    pts = [tuple(q) for q in poly]
    return pts[:-1] if len(pts) > 1 and pts[0] == pts[-1] else pts


def _inside(p, ring):
    """Işın atma ile nokta-poligon içi testi (kenar üstü belirsiz; güvenli tarafta önemsiz)."""
    x, y = p
    inside = False
    for (x1, y1), (x2, y2) in zip(ring, ring[1:] + ring[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def _signed_area(ring):
    return 0.5 * sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2) in zip(ring, ring[1:] + ring[:1]))


def obstacle_lines(p, obstacles, r=UAV_RADIUS_M, tau=AVOID_OBST_TIME_HORIZON_S, v_max=V_MAX_MS):
    """İHA'ya yakın engel kenarlarından yarım düzlemler: [(nokta, yön), ...], izin verilen bölge yönün SOLU.

    Her kenar ⊕ D(0, r) dışbükey bir kapsüldür. v_opt = 0 iken VO^τ'nun 0'a en yakın noktası (d − r)·n/τ;
    teğet yarım düzlem v·n <= (d − r)/τ (n: İHA'dan kenarın en yakın noktasına birim vektör). Dışbükeylikten
    kenarın VO'su tamamen yasak tarafta kalır. d <= r ise v·n <= 0: daha fazla yaklaşamaz, dışarı itilmez
    (RVO2 "collision with obstacle"). d − r >= τ·v_max olan kenar hiçbir hızı yasaklamaz, atlanır.
    İHA merkezi poligonun içindeyse o engel atlanır (yoksa dışarı çıkış da yasaklanır; sınırlılık).
    """
    lines = []
    reach = tau * v_max
    for poly in obstacles:
        ring = _ring(poly)
        if len(ring) < 2 or _inside(p, ring):
            continue
        ccw = _signed_area(ring) > 0.0
        for a, b in zip(ring, ring[1:] + ring[:1]):
            q = _sub(_closest_on_segment(p, a, b), p)
            dist = _norm(q)
            if dist - r >= reach:
                continue
            if dist > EPS:
                n = _mul(q, 1.0 / dist)
            else:                                        # tam kenar üstünde: içe dönük kenar normali
                e = _sub(b, a)
                le = max(_norm(e), EPS)
                n = _mul((-e[1], e[0]) if ccw else (e[1], -e[0]), 1.0 / le)
            bound = max(dist - r, 0.0) / tau
            lines.append((_mul(n, bound), (-n[1], n[0])))
    return lines


# ---------- tek İHA için karar ----------
def horizontal_radius(combined_radius, dz):
    """3B kürelerin yatay bileşik yarıçapı; irtifa farkı yeterliyse None (komşu yok sayılır)."""
    if abs(dz) >= combined_radius:
        return None
    return math.sqrt(combined_radius ** 2 - dz ** 2)


def avoid(p, v, alt, neighbours, v_pref, dt, radius=AVOID_RADIUS_M, tau=AVOID_TIME_HORIZON_S,
          v_max=V_MAX_MS, symmetry=AVOID_SYMMETRY_BREAK_RAD, obstacles=()):
    """Döner: (yeni yatay hız, kaçınma etkin mi).

    p, v, alt: kendi yatay konum, yatay hız, irtifa.
    neighbours: [(p, v, alt), ...] ya da [(p, v, alt, kaçınıyor_mu), ...] (varsayılan: kaçınıyor).
    v_pref: uçuş döngüsünün istediği yatay hız (fly_to). Tehlike yoksa aynen döner.
    obstacles: veri seti engel poligonları [[(x, y), ...], ...] (A6.4). Yalnızca kaçınma etkinken
               kısıt olarak eklenir; boşsa davranış A6.2 ile aynı.
    """
    lines = []
    for nb in neighbours:
        pb, vb, altb = nb[:3]
        cooperative = nb[3] if len(nb) > 3 else True
        r_h = horizontal_radius(2.0 * radius, altb - alt)
        if r_h is None:
            continue
        lines.append(orca_line(p, v, pb, vb, r_h, tau, dt, 0.5 if cooperative else 1.0))
    if not lines:
        return v_pref, False
    if all(_det(d, _sub(pt, v_pref)) <= 0.0 for pt, d in lines) and _norm(v_pref) <= v_max + EPS:
        return v_pref, False                             # tercih edilen hız zaten güvenli
    pref = rotate(v_pref, -symmetry)                     # simetriyi kır: hafif sağa
    obst = obstacle_lines(p, obstacles, v_max=v_max) if obstacles else []
    return new_velocity(obst + lines, pref, v_max, num_obst=len(obst)), True


# ---------- ORCA'dan sonra rotaya dönüş (A6.5) ----------
REJOIN_MIN_STEP_M = 0.3   # Test ayarı: fly_task.ARRIVAL_TOLERANCE_M ile aynı (daha kısa ara köşe atlanır)


def straight_is_clear(p, goal, obstacles, r=UAV_RADIUS_M):
    """p -> goal düz parçası her engelden en az r uzakta mı? (gerçek engel + İHA yarıçapı, ORCA ile aynı)"""
    if math.dist(p, goal) < EPS:
        return all(Point(p).distance(Polygon(o)) >= r for o in obstacles)
    seg = LineString([p, goal])
    return all(seg.distance(Polygon(o)) >= r for o in obstacles)


def rejoin_waypoints(p, goal, obstacles, env, r=UAV_RADIUS_M, min_step=REJOIN_MIN_STEP_M):
    """ORCA bittiğinde p'den goal'e uçulacak ara köşeler (goal HARİÇ). Boş liste = düz git (eski davranış).

    Düz gidiş güvenliyse boş döner. Değilse env (uçuşun geçiş yolu ortamı: corrected modda engeller
    OBSTACLE_INFLATE_M büyütülmüş) ile engelden kaçan en kısa yol hesaplanır. Yol bulunamazsa boş döner
    (düz gidişe geri düşülür; çağıran uyarı yazar).
    """
    if env is None or not obstacles or straight_is_clear(p, goal, obstacles, r):
        return []
    try:
        path, _ = env.shortest_path(p, goal)
    except NoPathError:
        return []
    points, last = [], tuple(p)
    for q in path[1:-1]:
        if math.dist(q, last) >= min_step and math.dist(q, goal) >= min_step:
            points.append(tuple(q))
            last = q
    return points


# ---------- uçuş katmanı ----------
class Board:
    """İHA'ların son bilinen durumu (veri seti x, y; yatay hız; irtifa). MAVLink telemetrisinden doldurulur.

    Not: Tek bir yer istasyonu betiği iki İHA'nın telemetrisini okuyup paylaştırır (İHA'lar arası
    doğrudan haberleşmenin yerine geçer). Karar dağıtıktır: her İHA kendi hızını kendisi hesaplar.
    """

    def __init__(self):
        self.state = {}
        self.cooperative = {}

    def update(self, uav, p, v, alt):
        self.state[uav] = (p, v, alt)

    def set_cooperative(self, uav, flag):
        """İHA görev uçuşundayken (ORCA uyguluyorken) True; Hold'da beklerken False."""
        self.cooperative[uav] = flag

    def others(self, uav):
        return [(*s, self.cooperative.get(k, False)) for k, s in self.state.items() if k != uav]


def ned_to_state(pv, frame):
    """MAVSDK PositionVelocityNed -> (veri seti konumu, veri seti hızı (x=doğu, y=kuzey), irtifa)."""
    p, v = pv.position, pv.velocity
    return frame.to_dataset(p.north_m, p.east_m), (v.east_m_s, v.north_m_s), -p.down_m


class AvoidingOffboard:
    """Offboard nesnesinin önüne takılan ORCA katmanı. fly_to'nun gönderdiği yatay hızı ayarlar.

    set_velocity_ned: tercih edilen hız -> ORCA -> PX4. set_position_ned (hedefe son 0,5 m) ve diğer
    çağrılar değişmeden geçer (sınırlılık: konum tutma sırasında kaçınma yok).
    """

    def __init__(self, offboard, telemetry, frame, uav, board, dt, velocity_cls, tag="", enabled=True,
                 obstacles=(), env=None):
        self._offboard, self._telemetry, self._frame = offboard, telemetry, frame
        self._obstacles = list(obstacles)                # A6.4: veri seti engelleri (gerçek boyut)
        self._env = env                                  # A6.5: geçiş yolu ortamı (None: dönüş planlanmaz)
        self.needs_rejoin = False                        # A6.5: ORCA bitti, fly_to dönüş yolunu sorsun
        self._uav, self._board, self._dt = uav, board, dt
        self._velocity_cls, self._tag, self.enabled = velocity_cls, tag, enabled
        self.active = False
        self.activations = 0
        self.on_change = None          # A6.3: on_change(active, p, alt) -> uçuş kaydı (flight_log)

    def __getattr__(self, name):                         # start, stop, set_position_ned, ...
        return getattr(self._offboard, name)

    def rejoin_waypoints(self, here, goal):
        """fly_to çağırır (ORCA bittikten sonra): here -> goal için ara köşeler; boş = düz git."""
        self.needs_rejoin = False
        if straight_is_clear(here, goal, self._obstacles):
            return []
        via = rejoin_waypoints(here, goal, self._obstacles, self._env)
        if via:
            print(f"  {self._tag}ORCA sonrasi donus: duz yol engele cok yakin; engelden kacan yol "
                  f"{len(via)} ara kose ({', '.join(f'({x:.1f}, {y:.1f})' for x, y in via)})")
        else:
            print(f"  {self._tag}UYARI: ORCA sonrasi donus icin yol bulunamadi; duz gidiliyor")
        return via

    async def set_velocity_ned(self, sp):
        if not self.enabled:
            return await self._offboard.set_velocity_ned(sp)
        p, v, alt = ned_to_state(await self._telemetry.position_velocity_ned(), self._frame)
        self._board.update(self._uav, p, v, alt)
        pref = (sp.east_m_s, sp.north_m_s)
        (vx, vy), active = avoid(p, v, alt, self._board.others(self._uav), pref, self._dt,
                                 obstacles=self._obstacles)
        if active != self.active:
            self.active = active
            if active:
                self.activations += 1
            print(f"  {self._tag}Carpisma onleme {'BASLADI' if active else 'bitti; rotaya donuluyor'}")
            if self.on_change is not None:
                self.on_change(active, p, alt)
            if not active and self._env is not None and self._obstacles:
                self.needs_rejoin = True
        return await self._offboard.set_velocity_ned(
            self._velocity_cls(vy, vx, sp.down_m_s, sp.yaw_deg))


async def track(uav, telemetry, frame, board, period_s, stop):
    """Bir İHA'nın telemetrisini sürekli okuyup Board'a yazar (konum tutarken de güncel kalsın)."""
    import asyncio
    while not stop.is_set():
        board.update(uav, *ned_to_state(await telemetry.position_velocity_ned(), frame))
        await asyncio.sleep(period_s)
