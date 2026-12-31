"""
The views of the release film. Each takes (run, sim time, camera, options) and returns a BGR
uint8 frame at the camera's size. Synthetic views are rendered supersampled (SS) and filtered.

  isaac      the simulator camera frame, graded, with overlays draped on the ground
  cloud      the registered LiDAR sweeps on the SLAM's poses (the rover's point map)
  obstacles  the same points coloured by the ground map's verdict at that time
  cost       the ground map's cost draped on its own ground estimate
Overlays (goal beacon, path, trail, rings) are splatted with depth so terrain and rocks hide them.
"""
import cv2
import numpy as np

from core import BG, Camera, edl, finish, fog, grade, splat, smoothstep

SS = 2
# BGR
GOLD = np.array([40, 190, 255], np.float32)
CYAN = np.array([255, 225, 60], np.float32)
TRAIL = np.array([235, 235, 235], np.float32)
FRESH = np.array([255, 250, 230], np.float32)
GROUND_LO = np.array([70, 52, 18], np.float32)
GROUND_HI = np.array([235, 215, 110], np.float32)
COSTLY_LO = np.array([90, 215, 245], np.float32)
COSTLY_HI = np.array([30, 120, 250], np.float32)
LETHAL = np.array([80, 60, 240], np.float32)
SLOPE = np.array([200, 70, 170], np.float32)
DROP = np.array([230, 140, 40], np.float32)
FREE = np.array([128, 124, 118], np.float32)
RING_OK = np.array([90, 235, 90], np.float32)
RING_MISS = np.array([255, 60, 255], np.float32)


def rover_box(pose, n=900):
    """Points on a simple rover body (for synthetic views without a depth cut-out)."""
    rng = np.random.default_rng(1)
    L, Wd, Hh = 0.99, 0.67, 0.30
    p = rng.uniform(-0.5, 0.5, (n, 3)) * [L, Wd, Hh]
    face = rng.integers(0, 3, n)
    side = np.where(rng.random(n) < 0.5, -0.5, 0.5)
    p[np.arange(n), face] = side * np.array([L, Wd, Hh])[face]
    p[:, 2] += 0.22
    w = p @ pose[:3, :3].T + pose[:3, 3]
    top = p[:, 2] > 0.36
    col = np.where(top[:, None], np.array([30, 190, 235], np.float32), np.array([60, 60, 66], np.float32))
    return w, col


def polyline3d(xy, z, step=0.03):
    """Densely resampled 3D polyline."""
    if len(xy) < 2:
        return np.zeros((0, 3))
    pts = np.c_[xy, z]
    seg = np.diff(pts, axis=0)
    ln = np.linalg.norm(seg, axis=1)
    out = [pts[:1]]
    for a, s, l in zip(pts[:-1], seg, ln):
        k = max(1, int(l / step))
        out.append(a + s * (np.arange(1, k + 1) / k)[:, None])
    return np.concatenate(out)


def beacon(g, z, pulse=0.0, height=1.6):
    """Goal beacon: a ring on the ground and a pillar of light."""
    a = np.linspace(0, 2 * np.pi, 160, endpoint=False)
    r = 0.42 + 0.04 * np.sin(pulse)
    ring = np.c_[g[0] + r * np.cos(a), g[1] + r * np.sin(a), np.full(len(a), z + 0.03)]
    inner = np.c_[g[0] + 0.12 * np.cos(a[::4]), g[1] + 0.12 * np.sin(a[::4]), np.full(len(a[::4]), z + 0.03)]
    hz = np.linspace(0, height, 90)
    pillar = np.c_[np.full(90, g[0]), np.full(90, g[1]), z + hz]
    alpha = np.r_[np.ones(len(ring) + len(inner)), np.clip(1 - hz / height, 0, 1) ** 1.3]
    return np.r_[ring, inner, pillar], alpha


def ground_line(run, xy, lift=0.04, est=False):
    if len(xy) < 2:
        return np.zeros((0, 3))
    p = polyline3d(xy, np.zeros(len(xy)))
    p[:, 2] = run.ground_z(p[:, :2]) + lift
    return p


class Layer:
    """Overlay splats with their own colour, alpha and depth; composited with depth testing."""

    def __init__(self, cam):
        self.cam = cam
        self.img = np.zeros((cam.h, cam.w, 3), np.float32)
        self.alpha = np.zeros((cam.h, cam.w), np.float32)
        self.depth = np.full((cam.h, cam.w), np.inf, np.float32)

    def add(self, pts, colour, radius, alpha=1.0, min_px=2, max_px=10):
        if len(pts) == 0:
            return
        cam = self.cam
        u, v, d = cam.project(pts)
        ok = (d > 0.2) & (u >= -max_px) & (u < cam.w + max_px) & (v >= -max_px) & (v < cam.h + max_px)
        if not ok.any():
            return
        a = np.broadcast_to(np.asarray(alpha, np.float32), (len(pts),))[ok]
        col = np.asarray(colour, np.float32)
        col = col[ok] if col.ndim == 2 else np.broadcast_to(col, (int(ok.sum()), 3))
        u, v, d = u[ok], v[ok], d[ok]
        size = np.clip(np.rint(2 * radius * cam.f / d), min_px, max_px).astype(np.int64)
        ui, vi = np.floor(u).astype(np.int64), np.floor(v).astype(np.int64)
        idx_all, z_all, c_all = [], [], []
        for sz in np.unique(size):
            m = np.nonzero(size == sz)[0]
            o = -(sz // 2)
            for du in range(sz):
                for dv in range(sz):
                    uu, vv = ui[m] + o + du, vi[m] + o + dv
                    good = (uu >= 0) & (uu < cam.w) & (vv >= 0) & (vv < cam.h)
                    idx_all.append(vv[good] * cam.w + uu[good])
                    z_all.append(d[m][good])
                    c_all.append(m[good])
        idx, zz, ci = np.concatenate(idx_all), np.concatenate(z_all), np.concatenate(c_all)
        if len(idx) == 0:
            return
        order = np.lexsort((zz, idx))
        idx, zz, ci = idx[order], zz[order], ci[order]
        first = np.r_[True, idx[1:] != idx[:-1]]
        idx, zz, ci = idx[first], zz[first], ci[first]
        fd, fi, fa = self.depth.reshape(-1), self.img.reshape(-1, 3), self.alpha.reshape(-1)
        closer = zz < fd[idx]
        idx, zz, ci = idx[closer], zz[closer], ci[closer]
        fd[idx] = zz
        fi[idx] = col[ci]
        fa[idx] = a[ci]

    def add_polygon(self, poly_xyz, colour, alpha=1.0):
        """Filled ground polygon (drawn flat in image space with the depth of its centre)."""
        cam = self.cam
        u, v, d = cam.project(poly_xyz)
        if (d <= 0.2).any():
            return
        mask = np.zeros((cam.h, cam.w), np.uint8)
        cv2.fillPoly(mask, [np.c_[u, v].round().astype(np.int32)], 1, lineType=cv2.LINE_AA)
        m = mask.astype(bool)
        dc = float(d.mean())
        closer = m & (dc < self.depth)
        self.depth[closer] = dc
        self.img[closer] = colour
        self.alpha[closer] = alpha

    def composite(self, base, scene_depth=None, glow=0.6, tolerance=0.08):
        vis = self.alpha.copy()
        if scene_depth is not None:
            hidden = self.depth > scene_depth * (1 + tolerance) + 0.05
            vis[hidden] = 0
        col = self.img * vis[..., None]
        if glow > 0:
            k = max(3, int(self.cam.w / 160) | 1)
            g = cv2.GaussianBlur(col, (0, 0), k)
            base = base.astype(np.float32) + glow * g
        out = base.astype(np.float32) * (1 - vis[..., None]) + col
        return np.clip(out, 0, 255)


def overlays(run, t, cam, layer, show_goal=True, show_path=True, show_trail=True, trail_t0=None,
             trail_est=True, path_on_ground=None, beacon_scale=1.0, trail_width=0.018, trail_fade=0.0, show_past=False):
    gi, g = run.goal_at(t)
    z_of = path_on_ground or (lambda xy: run.ground_z(xy))
    if show_trail:
        tr = run.trail(trail_t0 if trail_t0 is not None else run.sw_t[0], t, est=trail_est)
        if len(tr) > 2:
            tr = tr[::2]
            p = polyline3d(tr[:, :2], z_of(tr[:, :2]) + 0.03, step=0.04)
            # older track fades out
            n = len(p)
            age = np.linspace(1.0, 0.0, n) if n else np.zeros(0)
            a = 0.25 + 0.55 * np.clip(1 - age * trail_fade, 0, 1)
            layer.add(p, TRAIL * 0.85, trail_width, alpha=a, min_px=1)
    if show_path:
        path = run.path_at(t)
        if g is not None and len(path) > 1:
            p = polyline3d(path, z_of(path) + 0.05, step=0.03)
            layer.add(p, CYAN, 0.03, alpha=0.95)
    if show_past:
        for k in range(gi if g is None else gi):
            pg = run.goals[k]
            if not pg['ok']:
                continue
            xy = np.array([pg['x'], pg['y']])
            z = float(z_of(xy[None])[0])
            many = len(run.goals) > 10  # a long mission: small, quiet markers
            rr, rd, al = (0.16, 0.0, 0.55) if many else (0.32, 0.08, 0.9)
            a = np.linspace(0, 2 * np.pi, 96, endpoint=False)
            ring = np.c_[xy[0] + rr * np.cos(a), xy[1] + rr * np.sin(a), np.full(96, z + 0.03)]
            if rd > 0:
                ring = np.r_[ring, np.c_[xy[0] + rd * np.cos(a[::6]), xy[1] + rd * np.sin(a[::6]), np.full(16, z + 0.03)]]
            layer.add(ring, GOLD * 0.9, 0.025 if many else 0.03, alpha=al, min_px=1 if many else 2)
    if show_goal and g is not None:
        xy = np.array([g['x'], g['y']])
        z = float(z_of(xy[None])[0])
        pts, a = beacon(xy, z, pulse=t * 3.0, height=1.6 * beacon_scale)
        layer.add(pts, GOLD, 0.035 * beacon_scale, alpha=a)


# ------------------------------------------------------------------------------------- views


def view_isaac(run, t, opts=None):
    opts = opts or {}
    img = grade(run.image(t), **opts.get('grade', {}))
    cam = run.camera(t)
    if not opts.get('overlays', True):
        return img
    depth = run.depth(t)
    layer = Layer(cam)
    overlays(run, t, cam, layer, **opts.get('overlay_args', {}))
    return np.clip(layer.composite(img, depth), 0, 255).astype(np.uint8)


def rover_cutout(run, t, cam, depth):
    """Mask of the rover's pixels in the Isaac frame (depth back-projected inside its box)."""
    if depth is None:
        return None
    rec = run.recs[run.frame_at(t)]
    pose = np.eye(4)
    from scipy.spatial.transform import Rotation
    pose[:3, :3] = Rotation.from_quat(rec['rover_q']).as_matrix()
    pose[:3, 3] = rec['rover']
    h, w = depth.shape
    vs, us = np.mgrid[0:h, 0:w]
    rays = cam.rays(us.astype(np.float32) + 0.5, vs.astype(np.float32) + 0.5)
    # z-depth -> distance along ray
    zc = rays @ cam.R[2]
    pts = cam.eye + rays * (depth / np.maximum(zc, 1e-3))[..., None]
    local = (pts - pose[:3, 3]) @ pose[:3, :3]
    m = (np.abs(local[..., 0]) < 0.62) & (np.abs(local[..., 1]) < 0.45) & (local[..., 2] > -0.05) & (local[..., 2] < 0.95)
    m &= np.isfinite(depth)
    m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return cv2.GaussianBlur(m.astype(np.float32), (0, 0), 1.0)


def colour_height(pts, base_z):
    h = np.clip((pts[:, 2] - base_z + 0.6) / 1.6, 0, 1)[:, None]
    return GROUND_LO + (GROUND_HI - GROUND_LO) * h


def render_points(run, t, cam, mode='height', fresh_s=0.6, history=None, ss=SS, mix=1.0,
                  rover=True, extra=None, fog_far=30.0, mix_radius=None):
    """mode: height | class; mix blends class colours over height colours (0..1) for transitions."""
    c = cam.scaled(ss)
    pts, _ = run.map_points(t, None if history is None else t - history)
    fresh, st = run.points(t - fresh_s, t) if fresh_s > 0 else (np.zeros((0, 3)), np.zeros(0))
    pose = run.est_pose(t)
    base_z = pose[2, 3] - 0.3
    col = colour_height(pts, base_z)
    if mode == 'class' and mix > 0 and len(pts):
        mos = run.mosaic().advance(t)
        cost, reason, ground = mos.lookup(pts)
        # height of the point above the map's ground (odometry z)
        z_odom = (np.c_[pts, np.ones(len(pts))] @ run.T_ow.T)[:, 2]
        above = z_odom - np.nan_to_num(ground, nan=z_odom)
        cls = np.full(pts.shape, GROUND_LO + 0.35 * (GROUND_HI - GROUND_LO), np.float32)
        cls *= 0.75
        costly = (cost > 0) & (cost < 100)
        k = np.clip(cost.astype(np.float32) / 90, 0, 1)[:, None]
        w = 0.35 + 0.55 * k
        cls[costly] = (cls * (1 - w) + (COSTLY_LO + (COSTLY_HI - COSTLY_LO) * k) * w)[costly]
        leth = cost == 100
        cls[leth] = LETHAL
        cls[leth & (reason == 4)] = SLOPE
        cls[leth & (reason >= 5)] = DROP
        # only points standing proud of the ground take the obstacle colour; the ground beside a
        # rock stays ground-coloured
        flat = above < 0.025
        cls[flat & leth] = cls[flat & leth] * 0.35 + GROUND_LO * 0.65
        if mix_radius is not None:
            # the verdict spreads out from the rover: per-point mix by distance
            dxy = np.linalg.norm(pts[:, :2] - pose[:2, 3], axis=1)
            m = np.clip((mix_radius - dxy) / 1.2, 0, 1)[:, None]
            front = np.exp(-((dxy - mix_radius) / 0.35) ** 2)[:, None] * (mix_radius > 0.1)
            col = col * (1 - m) + cls * m + front * np.array([60, 60, 40], np.float32)
        else:
            col = col * (1 - mix) + cls * mix
    img, depth = splat(c, pts, col, 0.016, min_px=1, max_px=6 * ss)
    if len(fresh):
        f = np.clip(1 - (t - st) / fresh_s, 0, 1)[:, None] ** 1.5
        fc = colour_height(fresh, base_z) * (1 - f) + FRESH * f
        img, depth = splat(c, fresh + [0, 0, 0.005], fc, 0.02, min_px=2, max_px=5, img=img, depth=depth)
    if rover:
        rp, rc = rover_box(pose)
        img, depth = splat(c, rp, rc, 0.03, min_px=2, max_px=12, img=img, depth=depth)
    if extra is not None:
        for p, colr, rad in extra:
            img, depth = splat(c, p, colr, rad, min_px=2, max_px=14, img=img, depth=depth)
    edl(img, depth, radius=ss, strength=1.4)
    fog(img, depth, near=8.0, far=fog_far, amount=0.8)
    return finish(img, ss), depth[::ss, ::ss]


def render_cost(run, t, cam, ss=SS, rover=True, sub=2, alpha=1.0, under=None, rings=0.0, fog_amount=0.6):
    """The cost of everything seen, draped on the map's own ground estimate, hillshaded."""
    c = cam.scaled(ss)
    mos = run.mosaic().advance(t)
    pts, cost, reason, (iy, ix) = mos.cells_world()
    if len(pts) == 0:
        img = np.empty((c.h, c.w, 3), np.float32)
        img[:] = BG
        return finish(img, ss), np.full((cam.h, cam.w), np.inf)
    g = mos.ground
    gy, gx = np.gradient(np.where(np.isfinite(g), g, np.nan), run.res)
    shade = -(gx[iy, ix] * 0.6 + gy[iy, ix] * 0.6)
    shade = np.clip(0.62 + 0.38 * np.clip(np.nan_to_num(shade) * 2.5, -1, 1), 0.3, 1.0)[:, None]
    col = FREE * shade
    costly = (cost > 0) & (cost < 100)
    k = np.clip(cost.astype(np.float32) / 90, 0, 1)[:, None]
    amber = (COSTLY_LO + (COSTLY_HI - COSTLY_LO) * k) * (0.75 + 0.25 * shade)
    w = 0.30 + 0.55 * k  # low costs stay close to the ground colour
    col[costly] = (FREE * shade * (1 - w) + amber * w)[costly]
    leth = cost == 100
    col[leth] = LETHAL
    col[leth & (reason == 4)] = SLOPE
    col[leth & (reason >= 5)] = DROP
    # sub-cell jitter so the drape reads as a surface, not dots
    if sub > 1:
        o = (np.stack(np.meshgrid(np.arange(sub), np.arange(sub)), -1).reshape(-1, 2) + 0.5) / sub - 0.5
        o = o * run.res
        R2 = run.T_wo[:2, :2]
        o = o @ R2.T
        pts = (pts[:, None, :] + np.c_[o, np.zeros(len(o))][None]).reshape(-1, 3)
        col = np.repeat(col, len(o), axis=0)
    img, depth = splat(c, pts, col, run.res / sub * 1.25, min_px=2, max_px=36)
    if rover:
        rp, rc = rover_box(run.est_pose(t))
        img, depth = splat(c, rp, rc, 0.03, min_px=2, max_px=12, img=img, depth=depth)
    edl(img, depth, radius=ss, strength=0.8)
    if fog_amount > 0:
        fog(img, depth, near=12.0, far=45.0, amount=fog_amount)
    return finish(img, ss), depth[::ss, ::ss]


def rings_layer(run, t, cam, layer, alpha=1.0, lethal_h=0.07):
    """Simulator rocks of lethal height as rings: green where the map has them lethal."""
    mos = run.mosaic().advance(t)
    for x, y, r, proud, top in run.rocks:
        if proud < lethal_h:
            continue
        cost, _, _ = mos.lookup(np.array([[x, y, top]]))
        if cost[0] == 255:
            continue
        ok = cost[0] == 100
        # also lethal anywhere within the rock's footprint
        if not ok:
            a = np.linspace(0, 2 * np.pi, 12)
            pp = np.c_[x + 0.6 * r * np.cos(a), y + 0.6 * r * np.sin(a), np.full(12, top)]
            ok = (mos.lookup(pp)[0] == 100).any()
        a = np.linspace(0, 2 * np.pi, 72, endpoint=False)
        rr = r + 0.12
        z = float(run.ground_z(np.array([[x, y]]))[0]) + 0.05
        ring = np.c_[x + rr * np.cos(a), y + rr * np.sin(a), np.full(len(a), z)]
        layer.add(ring, RING_OK if ok else RING_MISS, 0.022, alpha=alpha)
