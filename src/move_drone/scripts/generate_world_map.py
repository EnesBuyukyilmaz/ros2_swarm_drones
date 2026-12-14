#!/usr/bin/env python3
"""Gazebo world mesh'inden Nav2 occupancy grid'i uretir (lidar'siz).

Baylands zemin mesh'i (baylands_03.DAE) materyale gore alt parcalara
bolunmus: Road, Asphalt, Sidewalk, Curb, ParkingLotMedian, Grass ... Her
parcanin ucgenleri XY duzlemine izdusurulup rasterize edilir:

  free  = --drivable materyalleri
  engel = --barriers (varsayilan: kaldirim kenarlari Curb, Curb_Red)
          --include-objects verilirse ek olarak diger 3B objelerin robotun
          dikey bandina ([zemin+min_h, zemin+robot_h]) giren ucgenleri
          (agac govdesi, direk, masa evet; yaprak, cati hayir)
  dolu  = free degil  VEYA  engel

World SDF'teki spherical_coordinates world orijinini navsat datum'una
sabitledigi icin harita dogrudan map frame'indedir.

Kullanim:
  python3 src/move_drone/scripts/generate_world_map.py
  python3 src/move_drone/scripts/generate_world_map.py --drivable Road,Asphalt,ParkingMarkings,Sidewalk,DirtPath

Cikti: <out>.pgm, <out>.yaml (map_server formati), <out>_preview.png
"""

import argparse
import gc
import math
import os
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import yaml

COLLADA = '{http://www.collada.org/2005/11/COLLADASchema}'

# Engel degil, zemin yuzeyi olan materyaller (yukseklik haritasi icin).
# Sira = boyama sirasi; sonraki oncekinin ustune yazar.
GROUND_ORDER = [
    'MurkyWater', 'Grass', 'Sand', 'DirtPath', 'ConcreteGround_01',
    'ConcreteGround_02', 'Sidewalk', 'Asphalt', 'ParkingMarkings', 'Road',
]


# --------------------------------------------------------------------------
# Pose / transform
# --------------------------------------------------------------------------

def pose_matrix(vals):
    """SDF pose 'x y z roll pitch yaw' -> 4x4."""
    x, y, z, r, p, yw = (list(vals) + [0.0] * 6)[:6]
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(yw), math.sin(yw))
    T = np.eye(4)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    T[:3, 3] = [x, y, z]
    return T


def parse_pose(elem):
    if elem is None or not (elem.text or '').strip():
        return np.eye(4)
    return pose_matrix([float(v) for v in elem.text.split()[:6]])


def include_pose(world_sdf, include_name):
    """World SDF'teki <include><name>include_name</name> pose'u."""
    root = ET.parse(world_sdf).getroot()
    for inc in root.iter('include'):
        if (inc.findtext('name') or '').strip() == include_name:
            return parse_pose(inc.find('pose'))
    raise SystemExit(f"{world_sdf} icinde '{include_name}' adli include yok.")


def model_meshes(model_dir):
    """model.sdf -> [(yerel DAE yolu, model frame'ine 4x4)]."""
    root = ET.parse(os.path.join(model_dir, 'model.sdf')).getroot()
    model = root.find('model')
    T_model = parse_pose(model.find('pose'))
    out = []
    for link in model.findall('link'):
        T_link = T_model @ parse_pose(link.find('pose'))
        # Collision geometrisi robotun gercekten carpacagi seydir.
        for col in link.findall('collision'):
            uri = col.findtext('geometry/mesh/uri')
            if not uri:
                continue
            path = os.path.join(model_dir, 'media', os.path.basename(uri.strip()))
            out.append((path, T_link @ parse_pose(col.find('pose'))))
    return out


# --------------------------------------------------------------------------
# COLLADA
# --------------------------------------------------------------------------

def load_dae(path, T_parent):
    """DAE -> {materyal/node adi: (N,3,3) world ucgenleri}.

    Node agaci boyunca <matrix>'ler birikir; node adi materyal adidir
    (Baylands'te her alt mesh tek materyal tasiyor).
    """
    root = ET.parse(path).getroot()
    unit = root.find(f'{COLLADA}asset/{COLLADA}unit')
    scale = float(unit.get('meter', 1.0)) if unit is not None else 1.0

    geoms = {}
    for g in root.iter(f'{COLLADA}geometry'):
        mesh = g.find(f'{COLLADA}mesh')
        if mesh is None:
            continue
        srcs = {s.get('id'): s for s in mesh.findall(f'{COLLADA}source')}
        pos_id = mesh.find(
            f'{COLLADA}vertices/{COLLADA}input[@semantic="POSITION"]').get('source')[1:]
        P = np.array(srcs[pos_id].find(f'{COLLADA}float_array').text.split(),
                     dtype=np.float64).reshape(-1, 3) * scale
        tris = []
        for tr in mesh.findall(f'{COLLADA}triangles'):
            pe = tr.find(f'{COLLADA}p')
            if pe is None or not pe.text:
                continue
            inputs = tr.findall(f'{COLLADA}input')
            stride = max(int(i.get('offset')) for i in inputs) + 1
            voff = int(tr.find(f'{COLLADA}input[@semantic="VERTEX"]').get('offset'))
            idx = np.array(pe.text.split(), dtype=np.int64).reshape(-1, stride)[:, voff]
            tris.append(P[idx.reshape(-1, 3)])
        for other in ('polylist', 'polygons', 'trifans', 'tristrips'):
            if mesh.find(f'{COLLADA}{other}') is not None:
                print(f'  UYARI: {os.path.basename(path)}/{g.get("id")} icinde '
                      f'{other} var, atlandi.')
        geoms[g.get('id')] = np.concatenate(tris) if tris else np.zeros((0, 3, 3))
        del P, srcs

    out = {}

    def walk(node, T):
        mat = node.find(f'{COLLADA}matrix')
        if mat is not None:
            T = T @ np.array(mat.text.split(), dtype=np.float64).reshape(4, 4)
        for ig in node.findall(f'{COLLADA}instance_geometry'):
            X = geoms[ig.get('url')[1:]]
            if len(X) == 0:
                continue
            Xh = np.c_[X.reshape(-1, 3), np.ones(len(X) * 3)]
            W = (Xh @ T.T)[:, :3].reshape(-1, 3, 3)
            name = node.get('name') or ig.get('url')[1:]
            out[name] = np.concatenate([out[name], W]) if name in out else W
        for child in node.findall(f'{COLLADA}node'):
            walk(child, T)

    for scene in root.iter(f'{COLLADA}visual_scene'):
        for node in scene.findall(f'{COLLADA}node'):
            walk(node, T_parent)

    del root, geoms
    gc.collect()
    return out


# --------------------------------------------------------------------------
# Rasterization
# --------------------------------------------------------------------------

class Grid:
    def __init__(self, x_min, y_min, x_max, y_max, res):
        self.res = res
        self.x_min, self.y_min = x_min, y_min
        self.w = int(math.ceil((x_max - x_min) / res))
        self.h = int(math.ceil((y_max - y_min) / res))

    def px(self, xy):
        """Dunya XY -> (col, row) int32; row 0 = y_min (alt)."""
        return np.round((xy - [self.x_min, self.y_min]) / self.res).astype(np.int32)

    def zeros(self, dtype=np.uint8):
        return np.zeros((self.h, self.w), dtype)

    def area(self, mask):
        return float(np.count_nonzero(mask)) * self.res * self.res


def fill_tris(img, grid, tris, value, outline=False):
    """Her ucgeni ayri boyar; ust uste binen ucgenler birbirini silmez."""
    if len(tris) == 0:
        return
    pts = grid.px(tris[:, :, :2])
    vals = value if np.ndim(value) else np.full(len(pts), value, dtype=np.float64)
    for p, v in zip(pts, vals):
        cv2.fillConvexPoly(img, p, float(v))
    if outline:
        # Dikey yuzeyler (govde, direk) XY'de cizgiye iner; fillConvexPoly
        # dejenere ucgenleri garanti cizmedigi icin kenarlar ayrica cizilir.
        cv2.polylines(img, list(pts), True, float(value) if not np.ndim(value) else 1.0)


def height_band_filter(tris, ground, grid, z_lo, z_hi):
    """Robotun dikey bandiyla ([zemin+z_lo, zemin+z_hi]) kesisen ucgenler."""
    if len(tris) == 0:
        return tris
    c = grid.px(tris[:, :, :2].mean(axis=1))
    inside = (c[:, 0] >= 0) & (c[:, 0] < grid.w) & (c[:, 1] >= 0) & (c[:, 1] < grid.h)
    tris, c = tris[inside], c[inside]
    g = ground[c[:, 1], c[:, 0]]
    zmin, zmax = tris[:, :, 2].min(axis=1), tris[:, :, 2].max(axis=1)
    keep = np.isfinite(g) & (zmin < g + z_hi) & (zmax > g + z_lo)
    return tris[keep]


# --------------------------------------------------------------------------
# Preview
# --------------------------------------------------------------------------

CLASS_COLORS = {             # BGR
    'Road': (175, 175, 175),
    'Asphalt': (120, 105, 95),
    'ParkingMarkings': (120, 105, 95),
    'Sidewalk': (150, 200, 215),
    'DirtPath': (60, 110, 160),
}


def write_preview(path, grid, class_masks, free, obstacle, spawns, max_width):
    img = np.full((grid.h, grid.w, 3), (35, 35, 35), np.uint8)
    for name, m in class_masks.items():
        img[m & free] = CLASS_COLORS.get(name, (200, 200, 200))
    img[obstacle & ~free & np.any(np.stack(list(class_masks.values())), axis=0)] = (40, 40, 210)
    img[obstacle & ~np.any(np.stack(list(class_masks.values())), axis=0)] = (30, 30, 90)

    img = np.flipud(img).copy()               # kuzey yukari
    s = min(1.0, max_width / grid.w)
    if s < 1.0:
        img = cv2.resize(img, (int(grid.w * s), int(grid.h * s)), interpolation=cv2.INTER_AREA)
    H, W = img.shape[:2]

    def to_img(x, y):
        c = (x - grid.x_min) / grid.res * s
        r = H - 1 - (y - grid.y_min) / grid.res * s
        return int(round(c)), int(round(r))

    # 50 m grid + etiketler
    step = 50.0
    for gx in np.arange(math.ceil(grid.x_min / step) * step, grid.x_min + grid.w * grid.res, step):
        c, _ = to_img(gx, grid.y_min)
        cv2.line(img, (c, 0), (c, H - 1), (70, 70, 70), 1)
        cv2.putText(img, f'{gx:.0f}', (c + 3, H - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    for gy in np.arange(math.ceil(grid.y_min / step) * step, grid.y_min + grid.h * grid.res, step):
        _, r = to_img(grid.x_min, gy)
        cv2.line(img, (0, r), (W - 1, r), (70, 70, 70), 1)
        cv2.putText(img, f'{gy:.0f}', (4, r - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

    for (x, y) in spawns:
        c, r = to_img(x, y)
        cv2.circle(img, (c, r), 9, (60, 220, 60), 2)
        cv2.putText(img, f'({x:g},{y:g})', (c + 12, r - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (60, 220, 60), 2)

    # olcek cubugu + lejant
    bar = int(round(step / grid.res * s))
    cv2.line(img, (W - bar - 20, H - 25), (W - 20, H - 25), (255, 255, 255), 3)
    cv2.putText(img, f'{step:.0f} m', (W - bar - 20, H - 35), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    legend = [(n, CLASS_COLORS.get(n, (200, 200, 200))) for n in class_masks]
    legend += [('engel (yol ustunde)', (40, 40, 210)), ('engel (yol disi)', (30, 30, 90)), ('dolu', (35, 35, 35))]
    for i, (n, col) in enumerate(legend):
        y0 = 15 + i * 24
        cv2.rectangle(img, (W - 230, y0), (W - 212, y0 + 16), col, -1)
        cv2.rectangle(img, (W - 230, y0), (W - 212, y0 + 16), (220, 220, 220), 1)
        cv2.putText(img, n, (W - 205, y0 + 13), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1)
    cv2.putText(img, 'x (dogu) ->   y (kuzey) ^   frame: map', (10, 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 2)
    cv2.imwrite(path, img)


# --------------------------------------------------------------------------

def main():
    home = os.path.expanduser('~')
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', default=os.path.join(home, '.simulation-gazebo/worlds/baylands.sdf'))
    ap.add_argument('--include-name', default='park', help='World SDF icindeki <include><name>')
    ap.add_argument('--model-dir', default=os.path.join(
        home, '.gz/fuel/fuel.gazebosim.org/openrobotics/models/baylands/3'))
    ap.add_argument('--resolution', type=float, default=0.2)
    ap.add_argument('--drivable', default='Road,Asphalt,ParkingMarkings,Sidewalk')
    ap.add_argument('--barriers', default='Curb,Curb_Red')
    ap.add_argument('--include-objects', action='store_true',
                    help='Agac govdesi, direk, masa gibi 3B objeleri de yukseklik bandina gore engel say')
    ap.add_argument('--robot-height', type=float, default=1.0, help='Engel bandinin ust siniri [m]')
    ap.add_argument('--min-obstacle-height', type=float, default=0.15, help='Engel bandinin alt siniri [m]')
    ap.add_argument('--margin', type=float, default=10.0)
    ap.add_argument('--spawn', default='0,0', help='Kontrol noktalari: "x,y;x,y"')
    ap.add_argument('--preview-width', type=int, default=3000)
    ap.add_argument('--out', default=os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'maps', 'baylands_roads'))
    args = ap.parse_args()

    drivable = [s for s in args.drivable.split(',') if s]
    barriers = [s for s in args.barriers.split(',') if s]
    spawns = [tuple(float(v) for v in p.split(',')) for p in args.spawn.split(';') if p]

    # ---- geometri -------------------------------------------------------
    T_inc = include_pose(args.world, args.include_name)
    tris = {}
    for dae, T_model in model_meshes(args.model_dir):
        print(f'okunuyor: {os.path.basename(dae)}')
        for name, W in load_dae(dae, T_inc @ T_model).items():
            tris[name] = np.concatenate([tris[name], W]) if name in tris else W
    print('materyaller:', ', '.join(f'{k}({len(v)})' for k, v in sorted(tris.items())))

    missing = [m for m in drivable + barriers if m not in tris]
    if missing:
        raise SystemExit(f'Mesh icinde bulunamayan materyal(ler): {missing}')

    # ---- grid -----------------------------------------------------------
    D = np.concatenate([tris[m] for m in drivable])
    lo = D[:, :, :2].reshape(-1, 2).min(axis=0) - args.margin
    hi = D[:, :, :2].reshape(-1, 2).max(axis=0) + args.margin
    grid = Grid(math.floor(lo[0]), math.floor(lo[1]), math.ceil(hi[0]), math.ceil(hi[1]), args.resolution)
    print(f'grid: {grid.w} x {grid.h} hucre, {args.resolution} m, '
          f'x[{grid.x_min}, {grid.x_min + grid.w * grid.res:.1f}] '
          f'y[{grid.y_min}, {grid.y_min + grid.h * grid.res:.1f}]')

    # ---- free ------------------------------------------------------------
    class_masks = {}
    for name in drivable:
        m = grid.zeros()
        fill_tris(m, grid, tris[name], 1)
        class_masks[name] = m.astype(bool)
    free = np.any(np.stack(list(class_masks.values())), axis=0)

    # ---- engeller --------------------------------------------------------
    obst = grid.zeros()
    obst_report = {}
    for name in barriers:
        before = np.count_nonzero(obst & free)
        fill_tris(obst, grid, tris[name], 1, outline=True)
        obst_report[name] = (np.count_nonzero(obst & free) - before) * grid.res ** 2
    others = []
    if args.include_objects:
        # Zemin yukseklik haritasi: 3B objelerin robot bandina girip girmedigi
        # buna gore olculur.
        ground = np.full((grid.h, grid.w), np.nan, np.float32)
        for name in GROUND_ORDER + barriers:
            if name in tris:
                fill_tris(ground, grid, tris[name], tris[name][:, :, 2].mean(axis=1))
        others = [n for n in tris if n not in set(drivable) | set(barriers) | set(GROUND_ORDER)]
    for name in others:
        kept = height_band_filter(tris[name], ground, grid,
                                  args.min_obstacle_height, args.robot_height)
        before = np.count_nonzero(obst & free)
        fill_tris(obst, grid, kept, 1, outline=True)
        obst_report[name] = (np.count_nonzero(obst & free) - before) * grid.res ** 2
        print(f'  {name:18s} {len(tris[name]):7d} ucgen -> robot bandinda {len(kept):6d}')
    obst = obst.astype(bool)

    final_free = free & ~obst

    # ---- kayit -----------------------------------------------------------
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    # Yalnizca iki deger: beyaz = free, siyah = dolu. Gri (bilinmeyen) yok.
    pgm = np.where(final_free, 255, 0).astype(np.uint8)
    cv2.imwrite(args.out + '.pgm', np.flipud(pgm))
    meta = {
        'image': os.path.basename(args.out) + '.pgm',
        'mode': 'trinary',
        'resolution': args.resolution,
        'origin': [float(grid.x_min), float(grid.y_min), 0.0],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.25,
    }
    with open(args.out + '.yaml', 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False)
    write_preview(args.out + '_preview.png', grid, class_masks, final_free, obst,
                  spawns, args.preview_width)

    # ---- rapor -----------------------------------------------------------
    print('\nsurulebilir alan (engeller dusulmeden / dusuldukten sonra):')
    for name, m in class_masks.items():
        print(f'  {name:18s} {grid.area(m):9.0f} m2  ->  {grid.area(m & final_free):9.0f} m2')
    print(f'  {"TOPLAM":18s} {grid.area(free):9.0f} m2  ->  {grid.area(final_free):9.0f} m2')
    print('yol ustune dusen engel alani:')
    for name, a in sorted(obst_report.items(), key=lambda kv: -kv[1]):
        if a > 0:
            print(f'  {name:18s} {a:9.0f} m2')

    n, lab, stats, _ = cv2.connectedComponentsWithStats(final_free.astype(np.uint8), connectivity=8)
    areas = sorted((stats[1:, cv2.CC_STAT_AREA] * grid.res ** 2).tolist(), reverse=True)
    print(f'free bilesen sayisi: {n - 1}; en buyukler (m2): {[round(a) for a in areas[:6]]}')
    print(f'  1 m2 alti kucuk parcalar: {sum(1 for a in areas if a < 1.0)}')
    for (x, y) in spawns:
        c, r = grid.px(np.array([x, y]))
        if 0 <= c < grid.w and 0 <= r < grid.h:
            comp = lab[r, c]
            area = stats[comp, cv2.CC_STAT_AREA] * grid.res ** 2 if comp else 0.0
            print(f'nokta ({x:g},{y:g}): free={bool(final_free[r, c])}, bulundugu bilesen {area:.0f} m2')
        else:
            print(f'nokta ({x:g},{y:g}): harita disinda')

    print(f'\nyazildi: {args.out}.pgm / .yaml / _preview.png')


if __name__ == '__main__':
    main()
