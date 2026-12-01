#!/usr/bin/env python3
"""Lay a GRID of AprilTags over the free floor of an occupancy map -> tag graph (nodes + edges) + printable tags.

  make_tag_grid.py --map maps/warehouse.yaml --name warehouse_grid [--tags-out ~/tags_to_print]

Nodes : grid points (spacing --spacing) whose clearance to any obstacle/unknown cell >= --node-clear (robot half-diagonal + margin)
Edges : 4-neighbours (+ diagonals with --diagonals) when the whole segment keeps >= --edge-clear (half robot width + margin)
        -> a lane exists only where the robot really fits; tags on two sides of a shelf row are NOT joined.
Each tag id is a key into the table: the yaml stores id -> (x, y, yaw) in the world frame (+ its grid cell), so detecting a tag
gives the robot its absolute position. 36h11 has ids 0..586, so at most 587 tags.
Out   : config/tag_map_<name>.yaml, maps/<name>_preview.png, and with --tags-out one printable PNG per tag id
"""
import argparse, math, os, sys
import numpy as np
import yaml


def load_map(path):
    m = yaml.safe_load(open(path))
    img = open(os.path.join(os.path.dirname(path), m['image']), 'rb').read()
    toks, pos = [], 0
    while len(toks) < 4:                                           # P5 / w h / maxval
        while img[pos:pos + 1].isspace(): pos += 1
        if img[pos:pos + 1] == b'#':
            while img[pos:pos + 1] != b'\n': pos += 1
            continue
        s = pos
        while not img[pos:pos + 1].isspace(): pos += 1
        toks.append(img[s:pos])
    pos += 1
    w, h = int(toks[1]), int(toks[2])
    a = np.frombuffer(img, np.uint8, offset=pos).reshape(h, w)
    return a, m['resolution'], m['origin'][0], m['origin'][1]


def map_bounds(img, res, ox, oy):
    """whole map extent [x0, x1, y0, y1] (m)"""
    H, W = img.shape
    return [ox, ox + W * res, oy, oy + H * res]


def write_tag_images(n_tags, out_dir, px=400):
    """tag36h11 ids 0..n_tags-1 as PNGs with a white quiet zone. Print so the BLACK square is tag_size (0.20 m) wide."""
    import cv2
    os.makedirs(out_dir, exist_ok=True)
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    draw = cv2.aruco.generateImageMarker if hasattr(cv2.aruco, 'generateImageMarker') else cv2.aruco.drawMarker
    for n in range(n_tags):
        m = cv2.copyMakeBorder(draw(d, n, px, borderBits=1), px // 8, px // 8, px // 8, px // 8, cv2.BORDER_CONSTANT, value=255)
        cv2.putText(m, f'id {n}', (px // 8, m.shape[0] - px // 32), cv2.FONT_HERSHEY_SIMPLEX, px / 800, 128, 1, cv2.LINE_AA)
        cv2.imwrite(os.path.join(out_dir, f'tag36_11_{n:05d}.png'), m)
    return out_dir


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True); ap.add_argument('--name', required=True)
    ap.add_argument('--spacing', type=float, default=2.0)
    ap.add_argument('--node-clear', type=float, default=0.55); ap.add_argument('--edge-clear', type=float, default=0.42)
    ap.add_argument('--bounds', type=float, nargs=4, default=None, metavar=('X0', 'X1', 'Y0', 'Y1'),
                    help='area to cover [m] (default: the whole map)')
    ap.add_argument('--diagonals', action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument('--tags-out', help='also write one printable PNG per tag id into this folder')
    ap.add_argument('--pkg', default=os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')))
    a = ap.parse_args()
    from scipy import ndimage as ndi

    img, res, ox, oy = load_map(a.map)
    H, W = img.shape
    blocked = img != 254                                                  # obstacle or unknown
    dt = ndi.distance_transform_edt(~blocked) * res                      # clearance to obstacle/unknown [m]

    def clear(x, y):
        c, r = int((x - ox) / res), H - 1 - int((y - oy) / res)
        return dt[r, c] if 0 <= c < W and 0 <= r < H else 0.0

    # ---- nodes on a regular grid (centred in the bounds)
    x0, x1, y0, y1 = a.bounds or map_bounds(img, res, ox, oy)
    nx, ny = int((x1 - x0) / a.spacing) + 1, int((y1 - y0) / a.spacing) + 1
    gx = x0 + ((x1 - x0) - (nx - 1) * a.spacing) / 2 + np.arange(nx) * a.spacing
    gy = y0 + ((y1 - y0) - (ny - 1) * a.spacing) / 2 + np.arange(ny) * a.spacing
    cand = {(i, j): (float(gx[i]), float(gy[j])) for i in range(nx) for j in range(ny) if clear(gx[i], gy[j]) >= a.node_clear}

    def seg_ok(p, q):
        n = max(2, int(math.dist(p, q) / 0.1))
        return all(clear(p[0] + (q[0] - p[0]) * t / n, p[1] + (q[1] - p[1]) * t / n) >= a.edge_clear for t in range(n + 1))

    nbrs = [(1, 0), (0, 1)] + ([(1, 1), (1, -1)] if a.diagonals else [])
    edges = [((i, j), (i + di, j + dj)) for (i, j) in cand for di, dj in nbrs
             if (i + di, j + dj) in cand and seg_ok(cand[(i, j)], cand[(i + di, j + dj)])]
    # ---- keep the largest connected part
    adj = {k: [] for k in cand}
    for u, v in edges: adj[u].append(v); adj[v].append(u)
    seen, best = set(), []
    for k in cand:
        if k in seen: continue
        comp, st = [], [k]; seen.add(k)
        while st:
            u = st.pop(); comp.append(u)
            for v in adj[u]:
                if v not in seen: seen.add(v); st.append(v)
        if len(comp) > len(best): best = comp
    keep = set(best)
    dropped = len(cand) - len(keep)
    order = sorted(keep, key=lambda k: (k[1], k[0]))                     # ids row by row, south -> north, west -> east
    if len(order) > 587: sys.exit(f'{len(order)} tags > 587 ids of tag36h11: raise --spacing')
    tid = {k: n for n, k in enumerate(order)}
    edges = [(tid[u], tid[v]) for u, v in edges if u in keep and v in keep]

    # ---- tag map yaml (id -> world coordinates)
    out = {'family': 'tag36h11', 'tag_size': 0.2, 'frame': 'map',
           'grid': {'spacing': a.spacing, 'diagonals': a.diagonals},
           'nodes': {tid[k]: {'x': round(cand[k][0], 3), 'y': round(cand[k][1], 3), 'yaw': 0.0, 'grid': [k[0], k[1]]} for k in order},
           'edges': [{'from': u, 'to': v, 'is_bidirectional': True} for u, v in edges]}
    ypath = f'{a.pkg}/config/tag_map_{a.name}.yaml'
    with open(ypath, 'w') as f:
        f.write(f'# Tag grid for the warehouse: node = AprilTag id -> world (x, y); edge = lane the robot fits through.\n'
                f'# Generated by scripts/make_tag_grid.py (spacing {a.spacing} m, node clearance {a.node_clear} m, edge clearance {a.edge_clear} m)\n')
        yaml.safe_dump(out, f, sort_keys=False, default_flow_style=None)

    if a.tags_out:
        write_tag_images(len(order), a.tags_out)

    # ---- preview image
    from PIL import Image, ImageDraw
    sc = 2                                                                # preview px per map cell... drawn at 0.5 scale
    pv = Image.fromarray(np.where(blocked, np.where(img == 254, 120, 70), 235).astype(np.uint8)).convert('RGB')
    pv = pv.resize((W // sc, H // sc)); dr = ImageDraw.Draw(pv)
    P = lambda x, y: ((x - ox) / res / sc, (H - 1 - (y - oy) / res) / sc)
    for u, v in edges:
        pu, pw = [(out['nodes'][z]['x'], out['nodes'][z]['y']) for z in (u, v)]
        dr.line([P(*pu), P(*pw)], fill=(60, 140, 255), width=1)
    for n, nd in out['nodes'].items():
        px, py = P(nd['x'], nd['y']); dr.ellipse([px - 3, py - 3, px + 3, py + 3], fill=(255, 80, 0))
    pv.save(f'{a.pkg}/maps/{a.name}_preview.png')
    deg = np.mean([len(adj[k]) for k in keep])
    print(f'{len(order)} tags (dropped {dropped} unreachable), {len(edges)} lanes, mean {deg:.1f} lanes/tag, grid {nx}x{ny}')
    print(f'wrote {ypath}\n      {a.pkg}/maps/{a.name}_preview.png' + (f'\n      {len(order)} printable tags in {a.tags_out}' if a.tags_out else ''))


if __name__ == '__main__':
    main()
