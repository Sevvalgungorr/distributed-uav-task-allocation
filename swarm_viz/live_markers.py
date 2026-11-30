"""Gazebo'da canlı çizim: İHA üstünde büyük renkli işaret + geçilen iz (docs/cbba_plan.md, A0.4).

Ayrı bir programdır; uçuş koduna (fly_task.py, mission_events.py) dokunmaz ve İHA'ya komut
göndermez. Kapatılınca çizdiği işaretçileri siler.

Veri:
- Konum: PX4 yer istasyonu telemetrisi, UDP 14550 (her PX4 örneği 18570+i portundan yollar).
  MAVSDK bu bağlantıdaki bütün İHA'ları ayrı ayrı bulur (Sistem ID 1, 2, ...).
- Enlem/boylam -> dünya metresi: swarm_viz/geo.py, başlangıç noktası dünya SDF'inden.

Çizilenler (her İHA için, İHA renginde):
- Küre (Ø MARKER_SPHERE_DIAMETER_M), İHA'nın MARKER_HEIGHT_ABOVE_M üstünde
- Küreden yere inen ince çubuk (yükseklik algısı için)
- Geçilen iz: zemine paralel ince şerit, İHA irtifasında; TRAIL_SPACING_M'de bir nokta

Sonraki parça (henüz yok): planlanan rota (kesik çizgi), aktif şerit vurgusu, biten şeridin yeşile dönmesi.

Kullanım (Gazebo ve PX4 açıkken, ayrı bir terminalde):
  python -m swarm_viz.live_markers
"""

import argparse
import asyncio
import time
from contextlib import aclosing

from mavsdk.asyncio import ComponentType, Configuration, Mavsdk
from mavsdk.asyncio.plugins.telemetry import TelemetryAsync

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
    return {"sphere": base + 1, "stem": base + 2, "trail": base + 100}


def uav_markers(system_id, x, y, z):
    """Küre + çubuk işaretçileri (Gazebo'ya göndermeden)."""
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


async def discover(mavsdk, frame, state, tasks):
    while True:
        for system in await mavsdk.get_systems():
            if not await system.has_autopilot():
                continue
            sid = await system.get_system_id()
            if sid not in tasks:
                print(f"  Yeni IHA: Sistem ID {sid} (renk {uav_color(sid)})")
                tasks[sid] = asyncio.create_task(watch_position(system, sid, frame, state))
        await asyncio.sleep(DISCOVERY_PERIOD_S)


async def render(client, state):
    trails, last_status = {}, 0.0
    period = 1.0 / cfg.MARKER_RATE_HZ
    while True:
        t0 = time.monotonic()
        for sid, (x, y, z, _) in list(state.items()):
            for m in uav_markers(sid, x, y, z):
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


async def main(world_sdf, url):
    lat0, lon0 = read_world_origin(world_sdf)
    frame = GeoFrame(lat0, lon0)
    client = gm.MarkerClient()
    print(f"Dunya baslangici ({world_sdf}): {lat0}, {lon0}")
    if not client.available():
        print("UYARI: /marker servisi bulunamadi. Gazebo penceresi acik mi? (Isaretcileri GUI cizer.)")
    client.send(gm.delete_all())
    state, tasks = {}, {}
    config = Configuration.create_with_component_type(ComponentType.GROUND_STATION)
    async with Mavsdk(config) as mavsdk:
        await mavsdk.add_any_connection(url)
        print(f"Telemetri dinleniyor: {url}  (durdurmak icin Ctrl+C)")
        try:
            await asyncio.gather(discover(mavsdk, frame, state, tasks), render(client, state))
        finally:
            for t in tasks.values():
                t.cancel()
            client.send(gm.delete_all())
            print("Isaretciler silindi.")


def cli():
    parser = argparse.ArgumentParser(description="Gazebo'da IHA isareti ve gecilen iz cizer.")
    parser.add_argument("--world", default=str(WORLDS_DIR / "ac10_0000.sdf"), help="baslangic noktasi bu dunyadan okunur")
    parser.add_argument("--url", default=cfg.TELEMETRY_URL)
    args = parser.parse_args()
    try:
        asyncio.run(main(args.world, args.url))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    cli()
