"""Enlem/boylam <-> Gazebo dünya koordinatı (metre) dönüşümü (docs/cbba_plan.md, A0.1).

Dünya koordinatı: x doğu, y kuzey; (0,0) = dünya SDF'indeki <spherical_coordinates> noktası
(PX4 default.sdf'ten kopyalanır, swarm_viz/make_world.py). Veri seti (0,0) = dünya (0,0).

Yöntem: WGS84 elipsoidinde başlangıç noktasındaki eğrilik yarıçaplarıyla yerel düzlem
yaklaşımı. 100 m'lik alanda hata santimetrenin çok altındadır. Uçuş logundaki groundtruth
ile ölçülen hizalama (docs/anlatim_notlari.md 1.5) da bu dönüşümle yapıldı.
"""

import math
from xml.etree import ElementTree as ET

WGS84_A = 6378137.0
WGS84_F = 1 / 298.257223563


def read_world_origin(world_sdf):
    """Dünya SDF'inden (enlem, boylam) derece."""
    sc = ET.parse(world_sdf).getroot().find("world/spherical_coordinates")
    if sc is None:
        raise ValueError(f"{world_sdf} icinde <spherical_coordinates> yok")
    return float(sc.find("latitude_deg").text), float(sc.find("longitude_deg").text)


class GeoFrame:
    def __init__(self, lat0_deg, lon0_deg):
        self.lat0, self.lon0 = lat0_deg, lon0_deg
        e2 = WGS84_F * (2 - WGS84_F)
        s = math.sin(math.radians(lat0_deg))
        self.rn = WGS84_A / math.sqrt(1 - e2 * s * s)                 # doğu-batı eğrilik yarıçapı
        self.rm = WGS84_A * (1 - e2) / (1 - e2 * s * s) ** 1.5        # kuzey-güney eğrilik yarıçapı
        self.cos0 = math.cos(math.radians(lat0_deg))

    def to_world(self, lat_deg, lon_deg):
        """(enlem, boylam) -> (x doğu, y kuzey) metre."""
        return (math.radians(lon_deg - self.lon0) * self.rn * self.cos0,
                math.radians(lat_deg - self.lat0) * self.rm)

    def to_geo(self, x, y):
        """(x doğu, y kuzey) metre -> (enlem, boylam)."""
        return (self.lat0 + math.degrees(y / self.rm),
                self.lon0 + math.degrees(x / (self.rn * self.cos0)))
