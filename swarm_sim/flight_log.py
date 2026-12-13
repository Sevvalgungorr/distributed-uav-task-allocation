"""Uçuş kaydı (A6.3): uçuş ayarları (run.json) ve ORCA başlangıç/bitiş olayları (orca_events.csv).

Neden: ORCA'nın ne zaman devrede olduğu PX4'ün .ulg kaydında yoktur; 8 Aralık 2026 uçuşunda bu
yüzden kayıttan yalnızca tahmin edilebildi. fly_multi artık her olayı zamanıyla yazar ve
tools/flight_report.py bu dosyaları .ulg kayıtlarıyla birlikte okur.

Zaman: her satırda İHA'nın PX4 saati (px4_time_s) yazılır. PX4'ün .ulg zaman damgaları da aynı saattir
(SITL'de iki PX4 örneği Gazebo'nun ortak simülasyon saatini kullanır; 8 Aralık kayıtlarında iki İHA'nın
arm anı iki kayıtta da 475,6 s). PX4 saati MAVLink ATTITUDE mesajının time_boot_ms alanından gelir
(MAVSDK telemetry.attitude_euler().timestamp_us). Ek güvenlik: her İHA'nın arm anı da yazılır
("armed" satırı); PX4 saati okunamazsa rapor betiği zamanları bu andan hizalar (mono_s farkıyla).

Dosyalar repoya girmez (.gitignore: logs/). Yalnızca standart kütüphane.
"""

import csv
import json
import time
from contextlib import aclosing
from datetime import datetime
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
LOG_ROOT = PROJECT_ROOT / "logs"
CSV_FIELDS = ("uav", "event", "px4_time_s", "mono_s", "wall_time", "x", "y", "alt", "value")
EVENTS = ("armed", "mission_start", "orca_start", "orca_end", "mission_end")   # mission_start: görev aşaması başı
# A8.5 (14 Aralık 2026): formasyon aşaması (fly_multi --formation). value sütunu: formation_mode'da "yan"/"sira",
# formation_err'de takipçinin formasyon hatası (m, saniyede bir). Eski kayıtlarda value sütunu yok (okuma etkilenmez).
FORMATION_EVENTS = ("formation_start", "formation_assembled", "formation_mode", "formation_err", "formation_end")
EVENTS = EVENTS + FORMATION_EVENTS


class Px4Clock:
    """Bir İHA'nın PX4 saatini (s) telemetriden izler; son değeri yerel saatle ileri taşır."""

    def __init__(self):
        self._px4_s = None
        self._mono = None

    def update(self, timestamp_us, mono=None):
        if timestamp_us:                                  # 0 = PX4 saati gelmiyor
            self._px4_s = timestamp_us / 1e6
            self._mono = time.monotonic() if mono is None else mono

    def now_s(self, mono=None):
        if self._px4_s is None:
            return None
        mono = time.monotonic() if mono is None else mono
        return self._px4_s + (mono - self._mono)

    async def run(self, telemetry, stop):
        """telemetry.subscribe_attitude_euler() akışını okur; stop (asyncio.Event) kurulunca biter."""
        async with aclosing(telemetry.subscribe_attitude_euler()) as stream:
            async for att in stream:
                self.update(att.timestamp_us)
                if stop.is_set():
                    return


class FlightLog:
    """logs/flight_<zaman>/ altında run.json ve orca_events.csv yazar."""

    def __init__(self, root=LOG_ROOT, stamp=None):
        stamp = stamp or datetime.now().strftime("%Y%m%d_%H%M%S")
        self.dir = Path(root) / f"flight_{stamp}"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.csv_path = self.dir / "orca_events.csv"
        with open(self.csv_path, "w", newline="") as f:
            csv.writer(f).writerow(CSV_FIELDS)

    def write_run(self, info):
        with open(self.dir / "run.json", "w") as f:
            json.dump(info, f, indent=2, ensure_ascii=False)

    def event(self, uav, event, clock=None, p=None, alt=None, mono=None, value=None):
        if event not in EVENTS:
            raise ValueError(f"bilinmeyen olay {event!r} (izin verilenler: {EVENTS})")
        mono = time.monotonic() if mono is None else mono
        px4 = clock.now_s(mono) if clock is not None else None
        row = (int(uav), event, "" if px4 is None else f"{px4:.3f}", f"{mono:.3f}",
               datetime.now().isoformat(timespec="milliseconds"),
               "" if p is None else f"{p[0]:.3f}", "" if p is None else f"{p[1]:.3f}",
               "" if alt is None else f"{alt:.3f}",
               "" if value is None else (f"{value:.3f}" if isinstance(value, float) else str(value)))
        with open(self.csv_path, "a", newline="") as f:       # her satır hemen diske (uçuş yarıda kesilse de kalsın)
            csv.writer(f).writerow(row)
        return row


def read_events(csv_path):
    """orca_events.csv -> [dict]; sayısal alanlar float (boşsa None)."""
    out = []
    with open(csv_path, newline="") as f:
        for r in csv.DictReader(f):
            for k in ("px4_time_s", "mono_s", "x", "y", "alt"):
                r[k] = float(r[k]) if r.get(k) not in (None, "") else None
            r["uav"] = int(r["uav"])
            r["value"] = r.get("value") or None                 # A8.5; eski kayıtta sütun yok
            out.append(r)
    return out


def event_times(events, name, t_arm_ulog=None):
    """{iha: an (ULog saati)} — belirli olayın her İHA için ilk zamanı (ör. mission_start)."""
    armed = {e["uav"]: e for e in events if e["event"] == "armed"}
    out = {}
    for e in events:
        if e["event"] != name or e["uav"] in out:
            continue
        if e["px4_time_s"] is not None:
            out[e["uav"]] = e["px4_time_s"]
        elif t_arm_ulog and e["uav"] in armed and e["uav"] in t_arm_ulog:
            out[e["uav"]] = t_arm_ulog[e["uav"]] + (e["mono_s"] - armed[e["uav"]]["mono_s"])
    return out


def orca_intervals(events, t_arm_ulog=None):
    """{iha: [(başlangıç_s, bitiş_s), ...]} ULog saatinde.

    PX4 saati varsa doğrudan kullanılır. Yoksa ve t_arm_ulog ({iha: arm anı, ULog saati}) verildiyse
    zaman = t_arm_ulog[iha] + (mono_s - armed satırının mono_s'i). Kapanmamış aralık mission_end'de biter.
    """
    armed = {e["uav"]: e for e in events if e["event"] == "armed"}

    def t_of(e):
        if e["px4_time_s"] is not None:
            return e["px4_time_s"]
        if t_arm_ulog and e["uav"] in armed and e["uav"] in t_arm_ulog:
            return t_arm_ulog[e["uav"]] + (e["mono_s"] - armed[e["uav"]]["mono_s"])
        raise ValueError(f"IHA {e['uav']}: PX4 saati yok ve arm anindan hizalanamiyor")

    out, open_at = {}, {}
    for e in events:
        u = e["uav"]
        if e["event"] == "orca_start":
            open_at[u] = t_of(e)
        elif e["event"] in ("orca_end", "mission_end") and u in open_at:
            out.setdefault(u, []).append((open_at.pop(u), t_of(e)))
    return out
