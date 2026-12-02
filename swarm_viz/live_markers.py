"""Gazebo'da canlı çizim: geçilen iz + zemindeki tarama izi dairesi ve yön oku (docs/cbba_plan.md, A0.4).

Ayrı bir programdır; uçuş koduna (fly_task.py, mission_events.py) dokunmaz ve İHA'ya komut
göndermez. Kapatılınca çizdiği işaretçileri siler.

Veri:
- Konum: PX4 yer istasyonu telemetrisi, UDP 14550 (her PX4 örneği 18570+i portundan yollar).
  MAVSDK bu bağlantıdaki bütün İHA'ları ayrı ayrı bulur (Sistem ID 1, 2, ...).
- Enlem/boylam -> dünya metresi: swarm_viz/geo.py, başlangıç noktası dünya SDF'inden.

Çizilenler (her İHA için, İHA renginde):
- Geçilen iz: zemine paralel ince şerit, İHA irtifasında; TRAIL_SPACING_M'de bir nokta
- (FOOTPRINT_ENABLED, varsayılan kapalı) İHA'nın altında zeminde 3 m çaplı tarama izi dairesi: ince kenar + çok
  saydam dolgu; dairenin dışında gidiş yönünü gösteren küçük ok (yavaşken gizlenir)
İHA'nın kendisi büyütülmüş model olarak görünür (swarm_viz/uav_model.py).
LEGACY (30 Kasım 2026): İHA üstündeki küre + çubuk artık çizilmiyor (uav_markers, kullanılmıyor).

Sonraki parça (henüz yok): planlanan rota (kesik çizgi), aktif şerit vurgusu, biten şeridin yeşile dönmesi.

Kullanım (Gazebo ve PX4 açıkken, ayrı bir terminalde):
  python -m swarm_viz.live_markers                  # yalnızca iz (varsayılan; daire + ok kapalı)
  python -m swarm_viz.live_markers --footprint      # iz + 3 m daire + yön oku
"""

import argparse
import asyncio
import time
from contextlib import aclosing

from mavsdk.asyncio import ComponentType, Configuration, Mavsdk
from mavsdk.asyncio.plugins.telemetry import TelemetryAsync

from swarm_viz import footprint as fp
from swarm_viz import gz_markers as gm
from swarm_viz import viz_config as cfg
from swarm_viz.geo import GeoFrame, read_world_origin
from swarm_viz.make_world import WORLDS_DIR
from swarm_viz.trail import Trail, ribbon

STATUS_PERIOD_S = 5.0   # terminal durum satırı aralığı
DISCOVERY_PERIOD_S = 1.0


def uav_color(system_id):
    palette = list(cfg.UAV_COLORS.values())
    return cfg.UAV_COLORS.get(system_id, palette[(system_id - 1) % len(palette)])


def marker_ids(system_id):
    """Her İHA'ya 1000'lik bir kimlik aralığı: küre, çubuk, iz parçaları."""
    base = system_id * 1000
    return {"sphere": base + 1, "stem": base + 2, "fill": base + 3, "rim": base + 4, "arrow": base + 5,
            "trail": base + 100}


def footprint_markers(system_id, x, y, vx, vy):
    """Zemindeki daire (dolgu + kenar) ve yön oku. Yavaşken okun yerine silme isteği döner."""
    ids, rgb, z = marker_ids(system_id), uav_color(system_id), cfg.FOOTPRINT_Z_M
    r, n = cfg.FOOTPRINT_DIAMETER_M / 2, cfg.FOOTPRINT_SEGMENTS
    out = []
    if cfg.FOOTPRINT_FILL_ALPHA > 0:
        out.append(gm.triangle_fan(ids["fill"], fp.disc(x, y, z, r, n), rgb, cfg.FOOTPRINT_FILL_ALPHA))
    out.append(gm.triangle_strip(ids["rim"], fp.ring(x, y, z + 0.005, r, cfg.FOOTPRINT_RIM_WIDTH_M, n),
                                 rgb, cfg.FOOTPRINT_RIM_ALPHA))
    yaw = fp.heading(vx, vy, cfg.ARROW_MIN_SPEED_MS)
    if yaw is None:
        out.append(gm.delete(ids["arrow"]))
    else:
        tri = fp.arrow(x, y, z + 0.005, yaw, r + cfg.ARROW_GAP_M, cfg.ARROW_LENGTH_M, cfg.ARROW_WIDTH_M)
        out.append(gm.triangle_list(ids["arrow"], tri, rgb, cfg.FOOTPRINT_RIM_ALPHA))
    return out


def uav_markers(system_id, x, y, z):
    """LEGACY (30 Kasım 2026, kullanılmıyor): küre + çubuk işaretçileri."""
    ids, rgb = marker_ids(system_id), uav_color(system_id)
    zc = z + cfg.MARKER_HEIGHT_ABOVE_M
    return [
        gm.sphere(ids["sphere"], (x, y, zc), cfg.MARKER_SPHERE_DIAMETER_M, rgb),
        gm.vertical_cylinder(ids["stem"], x, y, 0.0, zc - cfg.MARKER_SPHERE_DIAMETER_M / 2,
                             cfg.MARKER_STEM_DIAMETER_M, rgb),
    ]


def trail_marker(system_id, trail):
    """İzin son (değişen) parçası; iz en az 2 noktalı değilse None."""
    k = trail.chunk_count() - 1
    if k < 0:
        return None
    return gm.triangle_strip(marker_ids(system_id)["trail"] + k, ribbon(trail.chunk(k)), uav_color(system_id))


async def watch_position(system, system_id, frame, state):
    telemetry = TelemetryAsync(system)
    async with aclosing(telemetry.subscribe_position()) as stream:
        async for pos in stream:
            x, y = frame.to_world(pos.latitude_deg, pos.longitude_deg)
            state[system_id] = (x, y, pos.relative_altitude_m, time.monotonic())


async def watch_velocity(system, system_id, velocity):
    """Yatay hız; dünya ekseni x = doğu, y = kuzey (NED'den)."""
    telemetry = TelemetryAsync(system)
    async with aclosing(telemetry.subscribe_velocity_ned()) as stream:
        async for v in stream:
            velocity[system_id] = (v.east_m_s, v.north_m_s)


async def watch(system, system_id, frame, state, velocity):
    await asyncio.gather(watch_position(system, system_id, frame, state),
                         watch_velocity(system, system_id, velocity))


async def discover(mavsdk, frame, state, velocity, tasks):
    while True:
        for system in await mavsdk.get_systems():
            if not await system.has_autopilot():
                continue
            sid = await system.get_system_id()
            if sid not in tasks:
                print(f"  Yeni IHA: Sistem ID {sid} (renk {uav_color(sid)})")
                tasks[sid] = asyncio.create_task(watch(system, sid, frame, state, velocity))
        await asyncio.sleep(DISCOVERY_PERIOD_S)


async def render(client, state, velocity, show_footprint):
    trails, last_status = {}, 0.0
    period = 1.0 / cfg.MARKER_RATE_HZ
    while True:
        t0 = time.monotonic()
        for sid, (x, y, z, _) in list(state.items()):
            if show_footprint:
                for m in footprint_markers(sid, x, y, *velocity.get(sid, (0.0, 0.0))):
                    await asyncio.to_thread(client.send, m)
            trail = trails.setdefault(sid, Trail())
            if z >= cfg.TRAIL_MIN_ALT_M and trail.add(x, y, z):
                m = trail_marker(sid, trail)
                if m is not None:
                    await asyncio.to_thread(client.send, m)
        if t0 - last_status >= STATUS_PERIOD_S:
            last_status = t0
            parts = [f"IHA {sid}: ({x:6.2f}, {y:6.2f}, {z:4.2f}) m, iz {len(trails.get(sid, Trail()).points)} nokta"
                     for sid, (x, y, z, _) in sorted(state.items())]
            n = await asyncio.to_thread(client.count)
            shown = "ulasilamadi" if n is None else str(n)
            print("  " + (" | ".join(parts) or "henuz IHA yok") + f" | Gazebo'daki isaretci: {shown}")
        await asyncio.sleep(max(0.0, period - (time.monotonic() - t0)))


async def main(world_sdf, url, show_footprint):
    lat0, lon0 = read_world_origin(world_sdf)
    frame = GeoFrame(lat0, lon0)
    client = gm.MarkerClient()
    print(f"Dunya baslangici ({world_sdf}): {lat0}, {lon0}")
    if not client.available():
        print("UYARI: /marker servisi bulunamadi. Gazebo penceresi acik mi? (Isaretcileri GUI cizer.)")
    client.send(gm.delete_all())
    state, velocity, tasks = {}, {}, {}
    config = Configuration.create_with_component_type(ComponentType.GROUND_STATION)
    async with Mavsdk(config) as mavsdk:
        await mavsdk.add_any_connection(url)
        print(f"Telemetri dinleniyor: {url}  (daire+ok: {'acik' if show_footprint else 'kapali'}; durdurmak icin Ctrl+C)")
        try:
            await asyncio.gather(discover(mavsdk, frame, state, velocity, tasks),
                                 render(client, state, velocity, show_footprint))
        finally:
            for t in tasks.values():
                t.cancel()
            client.send(gm.delete_all())
            print("Isaretciler silindi.")


def cli():
    parser = argparse.ArgumentParser(description="Gazebo'da gecilen izi ve tarama izi dairesini cizer.")
    parser.add_argument("--world", default=str(WORLDS_DIR / "ac10_0000.sdf"), help="baslangic noktasi bu dunyadan okunur")
    parser.add_argument("--url", default=cfg.TELEMETRY_URL)
    parser.add_argument("--footprint", action=argparse.BooleanOptionalAction, default=cfg.FOOTPRINT_ENABLED,
                        help="3 m tarama izi dairesi + yon oku (varsayilan: viz_config.FOOTPRINT_ENABLED)")
    args = parser.parse_args()
    try:
        asyncio.run(main(args.world, args.url, args.footprint))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    cli()
