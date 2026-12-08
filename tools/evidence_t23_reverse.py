"""KANIT BETİĞİ (K18): trajallocpy makale dönemi sürümündeki Task.reverse() davranışını gösterir.

Yazarların kodu repoya KOPYALANMAZ; yerel klondaki task_allocation/Task.py dosyası verilen
yoldan yüklenip olduğu gibi çalıştırılır. Görev, yazarların oluşturduğu biçimde kurulur:
TrajectoryTask(id, trajectory, trajectory.coords[0], trajectory.coords[-1])
[T23 task_allocation/CoverageProblem.py:30].

Kullanım:
  python -m tools.evidence_t23_reverse ~/makaleler/trajallocpy_2023 > docs/evidence/t23_task_reverse.txt

Çıktı: klonun commit'i, Task.py'nin SHA-256 özeti ve reverse() çağrılarından sonra
start / end / trajectory değerleri. Yorum katmaz; yalnızca gözlemlenen davranışı yazdırır.
"""

import argparse
import hashlib
import importlib.util
import subprocess
from pathlib import Path

import shapely


def load_task_module(repo):
    path = Path(repo).expanduser() / "task_allocation" / "Task.py"
    spec = importlib.util.spec_from_file_location("t23_task", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module, path


def commit_of(repo):
    try:
        out = subprocess.run(["git", "-C", str(Path(repo).expanduser()), "rev-parse", "HEAD"],
                             capture_output=True, text=True, check=True)
        return out.stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "bilinmiyor"


def fmt(p):
    return f"({p[0]:g}, {p[1]:g})"


def run(repo, calls=3):
    module, path = load_task_module(repo)
    lines = [
        "K18 kanıtı: trajallocpy Task.reverse() — gözlemlenen davranış",
        f"klon: {Path(repo).expanduser()}",
        f"commit: {commit_of(repo)}",
        f"Task.py SHA-256: {hashlib.sha256(path.read_bytes()).hexdigest()}",
        "görev kuruluşu: TrajectoryTask(1, LineString([(0,0), (10,0)]), coords[0], coords[-1])  [CoverageProblem.py:30]",
        "",
        f"{'durum':<14}{'start':<14}{'end':<14}trajectory",
    ]
    traj = shapely.LineString([(0, 0), (10, 0)])
    task = module.TrajectoryTask(1, traj, traj.coords[0], traj.coords[-1])
    lines.append(f"{'başlangıç':<14}{fmt(task.start):<14}{fmt(task.end):<14}{[fmt(c) for c in task.trajectory.coords]}")
    states = []
    for i in range(1, calls + 1):
        task.reverse()
        states.append((tuple(task.start), tuple(task.end)))
        lines.append(f"{f'reverse #{i}':<14}{fmt(task.start):<14}{fmt(task.end):<14}{[fmt(c) for c in task.trajectory.coords]}")
    lines += [
        "",
        "gözlem: 1. çağrıdan sonra start/end " + ("DEĞİŞMEDİ" if states[0] == ((0.0, 0.0), (10.0, 0.0)) else "değişti")
        + "; 2. çağrıdan sonra start/end " + ("yer değiştirdi" if states[1] == ((10.0, 0.0), (0.0, 0.0)) else "yer değiştirmedi") + ".",
        "not: puan ve kapasite hesapları start/end'i kullanır [T23 CBBA.py:107-219].",
    ]
    return "\n".join(lines), states


def cli():
    p = argparse.ArgumentParser(description="K18 kanıtı: trajallocpy Task.reverse() davranışı")
    p.add_argument("repo", help="trajallocpy makale dönemi klonu, ör. ~/makaleler/trajallocpy_2023")
    p.add_argument("--calls", type=int, default=3)
    a = p.parse_args()
    print(run(a.repo, a.calls)[0])


if __name__ == "__main__":
    cli()
