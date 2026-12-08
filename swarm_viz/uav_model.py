"""Görüntüsü büyütülmüş x500 kopyası üretir ve Gazebo'ya yerleştirir (A0.4, görünüm).

Neden: Sabit kamera bütün alanı gösterdiği için 0,5 m'lik x500 birkaç piksel kalıyor.
Gazebo işaretçilerinde hazır 3B model (mesh) türü yok (gz.msgs.Marker türleri: BOX, CYLINDER,
SPHERE, ... MESH yok; 30 Kasım 2026 kontrolü), bu yüzden İHA'nın kendisinin YALNIZCA GÖRSELİ
büyütülür.

Ne değişir, ne değişmez:
- Değişen: yalnızca <visual> öğeleri (konum ve boyut UAV_VISUAL_SCALE kadar büyütülür).
- Değişmeyen: kütle, eylemsizlik, <collision>, eklemler, sensörler, motor eklentileri.
  Bunlar PX4'ün dosyalarından OKUNUP aynen kopyalanır; PX4 klasörüne hiçbir şey yazılmaz.
- Büyütme, iniş takımının tabanına göre yapılır: yerdeyken büyük görüntünün ayakları da yere basar.
- Pervaneler: dönen pervane bağlantısının (rotor link) merkezi fizik gereği yerinde kalmalı;
  büyütülmüş pervane oraya sığmaz. Bu yüzden büyütülmüş pervane ve motor çanı gövdeye (base_link)
  sabit görsel olarak eklenir (dönmez); rotor bağlantılarının kendi küçük görselleri kaldırılır.

Yerleştirme: PX4'ün başlatma betiği modeli yalnızca kendi klasöründen yükleyebildiği için
(px4-rc.gzsim, PX4_GZ_MODELS), model bu programla Gazebo'ya konur ve PX4,
PX4_GZ_MODEL_NAME ile hazır modele bağlanır (px4-rc.gzsim'in "attach to existing model" dalı).

Üretilenler (commit edilmez, .gitignore): models/x500_vis/model.sdf, models/x500_base_vis/model.sdf

Kullanım (Gazebo açıkken, PX4'leri başlatmadan önce):
  python -m swarm_viz.uav_model --count 2
"""

import argparse
import copy
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

from swarm_viz import viz_config as cfg
from swarm_core.params import SIM_START_SPACING_M

PX4_MODELS = Path.home() / "PX4-Autopilot/Tools/simulation/gz/models"
MODELS_DIR = Path(__file__).resolve().parent.parent / "models"
MODEL_NAME = "x500_vis"
BASE_NAME = "x500_base_vis"


def _floats(text):
    return [float(v) for v in text.split()]


def _fmt(values):
    return " ".join(f"{v:.6g}" for v in values)


def _pose(elem):
    p = elem.find("pose")
    return _floats(p.text) if p is not None else [0.0] * 6


def _set_pose(elem, pose):
    p = elem.find("pose")
    if p is None:
        p = ET.Element("pose")
        elem.insert(0, p)
    p.text = _fmt(pose)


def foot_z(base_link):
    """İniş takımı tabanının base_link'e göre yüksekliği (en alçak çarpışma kutusunun alt yüzü)."""
    lows = []
    for col in base_link.findall("collision"):
        box = col.find("geometry/box/size")
        if box is not None:
            lows.append(_pose(col)[2] - _floats(box.text)[2] / 2)
    return min(lows)


def scale_visual(visual, pivot, s, offset=(0.0, 0.0, 0.0)):
    """Görseli pivot noktasına göre s kat büyütür. offset: görselin base_link'e göre ek konumu."""
    pose = _pose(visual)
    xyz = [pivot[i] + s * (pose[i] + offset[i] - pivot[i]) for i in range(3)]
    _set_pose(visual, xyz + pose[3:])
    geom = visual.find("geometry")
    mesh_scale = geom.find("mesh/scale")
    if mesh_scale is not None:
        mesh_scale.text = _fmt([v * s for v in _floats(mesh_scale.text)])
    elif geom.find("mesh") is not None:
        ET.SubElement(geom.find("mesh"), "scale").text = _fmt([s] * 3)
    for size in geom.findall("plane/size") + geom.findall("box/size"):
        size.text = _fmt([v * s for v in _floats(size.text)])
    for tag in ("cylinder/radius", "cylinder/length", "sphere/radius"):
        e = geom.find(tag)
        if e is not None:
            e.text = _fmt([float(e.text) * s])
    return visual


def build_base(base_tree, s):
    """x500_base'in yalnızca görselleri s kat büyütülmüş kopyası (ElementTree)."""
    tree = copy.deepcopy(base_tree)
    model = tree.getroot().find("model")
    model.set("name", BASE_NAME)
    links = {link.get("name"): link for link in model.findall("link")}
    base = links["base_link"]
    pivot = (0.0, 0.0, foot_z(base))
    for v in base.findall("visual"):
        scale_visual(v, pivot, s)
    for name, link in links.items():
        if name == "base_link":
            continue
        lpose = _pose(link)
        if any(abs(a) > 1e-9 for a in lpose[3:]):
            raise ValueError(f"{name}: donuk rotor baglantisi beklenmiyordu")
        for v in link.findall("visual"):
            link.remove(v)
            moved = scale_visual(copy.deepcopy(v), pivot, s, offset=lpose[:3])
            moved.set("name", f"{name}__{v.get('name')}")
            base.append(moved)
    return tree


def build_top(top_tree):
    """x500: tek fark, içerdiği taban modelinin adresi bizim kopyamız."""
    tree = copy.deepcopy(top_tree)
    model = tree.getroot().find("model")
    model.set("name", MODEL_NAME)
    uri = model.find("include/uri")
    uri.text = (MODELS_DIR / BASE_NAME / "model.sdf").as_uri()
    return tree


def _write(tree, path, s):
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree)
    note = (f" ÜRETİLDİ: swarm_viz/uav_model.py. PX4 x500 modelinin kopyası; yalnızca görseller x{s:g} "
            "(görselleştirme ayarı, viz_config.UAV_VISUAL_SCALE). Fizik değişmedi. Elle düzenlemeyin. ")
    body = ET.tostring(tree.getroot(), encoding="unicode")
    path.write_text(f'<?xml version="1.0" encoding="UTF-8"?>\n<!--{note}-->\n{body}\n', encoding="utf-8")


def make_model(s=cfg.UAV_VISUAL_SCALE, px4_models=PX4_MODELS, out_dir=MODELS_DIR):
    """İki SDF dosyasını üretir; üst modelin yolunu döndürür."""
    base = build_base(ET.parse(px4_models / "x500_base" / "model.sdf"), s)
    top = build_top(ET.parse(px4_models / "x500" / "model.sdf"))
    if out_dir != MODELS_DIR:
        top.getroot().find("model/include/uri").text = (out_dir / BASE_NAME / "model.sdf").as_uri()
    _write(base, out_dir / BASE_NAME / "model.sdf", s)
    top_path = out_dir / MODEL_NAME / "model.sdf"
    _write(top, top_path, s)
    return top_path


def instance_name(i):
    return f"{MODEL_NAME}_{i}"


def spawn(world, name, sdf_path, x, y, timeout_ms=5000):
    """Modeli çalışan dünyaya koyar (PX4'ün kendi yerleştirme isteğiyle aynı biçim)."""
    site = "/usr/lib/python3/dist-packages"   # gz Python modülleri sistemde (bkz. gz_markers.py)
    sys.path.append(site)
    try:
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        from gz.transport13 import Node
    finally:
        sys.path.remove(site)
    req = EntityFactory(name=name, allow_renaming=False,
                        sdf=f"<sdf version='1.9'><include><uri>{Path(sdf_path).as_uri()}</uri></include></sdf>")
    req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, 0.0
    ok, resp = Node().request(f"/world/{world}/create", req, EntityFactory, Boolean, timeout_ms)
    return ok and resp.data


def running_world():
    """Çalışan Gazebo dünyasının adı (PX4'ün yöntemi: /world/<ad>/clock konusu)."""
    site = "/usr/lib/python3/dist-packages"
    sys.path.append(site)
    try:
        from gz.transport13 import Node
    finally:
        sys.path.remove(site)
    for topic in Node().topic_list():
        if topic.startswith("/world/") and topic.endswith("/clock"):
            return topic.split("/")[2]
    return None


def cli():
    p = argparse.ArgumentParser(description="Gorseli buyutulmus x500 kopyasini uretir ve Gazebo'ya koyar.")
    p.add_argument("--count", type=int, default=2, help="kac IHA (x500_vis_0, x500_vis_1, ...)")
    p.add_argument("--spacing", type=float, default=SIM_START_SPACING_M,
                   help="IHA'lar arasi y mesafesi, m (varsayilan params.SIM_START_SPACING_M = 11: (0,0) ve "
                        "(0,11); bizim secimimiz, A6.3. Eski 8 Aralik denemesi: --spacing 3)")
    p.add_argument("--make-only", action="store_true", help="yalnizca SDF uret, Gazebo'ya koyma")
    args = p.parse_args()

    path = make_model()
    print(f"Model uretildi: {path} (gorsel x{cfg.UAV_VISUAL_SCALE:g}, fizik degismedi)")
    if args.make_only:
        return
    world = running_world()
    if world is None:
        sys.exit("HATA: Calisan Gazebo dunyasi bulunamadi. Once Terminal 0'da gz sim'i baslatin.")
    for i in range(args.count):
        name, y = instance_name(i), i * args.spacing
        ok = spawn(world, name, path, 0.0, y)
        print(f"  {name} -> ({0.0:g}, {y:g})  {'tamam' if ok else 'HATA (ayni ad zaten var olabilir)'}")
        if ok:
            print(f"    PX4: PX4_GZ_MODEL_NAME={name} ... px4 -i {i}")


if __name__ == "__main__":
    cli()
