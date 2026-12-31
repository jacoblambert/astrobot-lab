"""
Shared pieces of the release-film renderer: a capture (Run), cameras, the point splatter, the
cost mosaic and colour grading.

Frames: the simulator's world frame (Z up) is the frame every view is drawn in. The rover's own
estimate lives in its odometry frame; it is placed in the world once, with the ground-truth pose
at the first registered sweep (T_world_odom), and never corrected by ground truth after that, so
whatever drift the SLAM has shows. Paths and goals arrive in the map frame and are brought into
the odometry frame with the map <- odom correction of their own time.
"""
import json
import math
import os

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

W, H = 1920, 1080
BG = np.array([16, 12, 10], np.float32)  # BGR, near-black blue


def matrix(p):
    """x y z qx qy qz qw -> 4x4."""
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat(p[3:7]).as_matrix()
    m[:3, 3] = p[:3]
    return m


def smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3 - 2 * x)


def ease(x):
    """Cosine ease in-out on [0, 1]."""
    x = float(np.clip(x, 0.0, 1.0))
    return 0.5 - 0.5 * math.cos(math.pi * x)


# --------------------------------------------------------------------------------------- camera


class Camera:
    """Pinhole camera looking from eye to target, world Z up (as the OmniLRS demo cameras)."""

    def __init__(self, eye, target, f_px, w=W, h=H, yaw_up=None):
        """yaw_up: world heading (rad) the top of the image points to; by default the view
        direction's own heading. Given explicitly, the camera never flips when looking straight
        down, and lerp_camera can turn it smoothly."""
        self.eye = np.asarray(eye, float)
        self.target = np.asarray(target, float)
        self.w, self.h, self.f = w, h, float(f_px)
        fwd = self.target - self.eye
        fwd /= np.linalg.norm(fwd)
        if yaw_up is None:
            yaw_up = math.atan2(fwd[1], fwd[0]) if np.hypot(fwd[0], fwd[1]) > 1e-3 else math.pi / 2
        self.yaw_up = float(yaw_up)
        ref = np.array([math.cos(self.yaw_up), math.sin(self.yaw_up), 1.0])  # never parallel to a downward view
        right = np.cross(fwd, ref)
        right /= np.linalg.norm(right)
        self.R = np.stack([right, np.cross(right, fwd), fwd])

    @classmethod
    def from_record(cls, rec, scale=1.0):
        f = rec['w'] * rec['focal_mm'] / rec['h_aperture_mm']
        return cls(rec['eye'], rec['target'], f * scale, int(rec['w'] * scale), int(rec['h'] * scale))

    def scaled(self, s):
        return Camera(self.eye, self.target, self.f * s, int(self.w * s), int(self.h * s), self.yaw_up)

    def project(self, pts):
        p = (np.asarray(pts, np.float64).reshape(-1, 3) - self.eye) @ self.R.T
        d = p[:, 2]
        dd = np.where(d > 1e-3, d, 1e-3)
        u = self.w / 2 + self.f * p[:, 0] / dd
        v = self.h / 2 - self.f * p[:, 1] / dd
        return u, v, d

    def rays(self, us, vs):
        """World directions of pixel centres."""
        x = (us - self.w / 2) / self.f
        y = -(vs - self.h / 2) / self.f
        d = np.stack([x, y, np.ones_like(x)], -1) @ self.R
        return d / np.linalg.norm(d, axis=-1, keepdims=True)


def lerp_camera(a, b, s, arc=0.0, turn=None):
    """Camera between a and b (s in 0..1); arc lifts the eye along the way (m). turn: the
    expected image rotation (rad); the actual one is the equivalent angle nearest to it, so a
    move whose ends face nearly opposite ways keeps one direction of turn from frame to frame."""
    eye = a.eye + (b.eye - a.eye) * s + np.array([0, 0, arc * math.sin(math.pi * s)])
    target = a.target + (b.target - a.target) * s
    f = math.exp(math.log(a.f) + (math.log(b.f) - math.log(a.f)) * s)
    dyaw = (b.yaw_up - a.yaw_up + math.pi) % (2 * math.pi) - math.pi
    if turn is not None:
        dyaw += 2 * math.pi * round((turn - dyaw) / (2 * math.pi))
    return Camera(eye, target, f, a.w, a.h, a.yaw_up + dyaw * s)


# --------------------------------------------------------------------------------------- splatter


def splat(cam, pts, colours, radius_m, min_px=1, max_px=6, img=None, depth=None):
    """Z-buffered square splats. radius_m: world radius per point (scalar or array).
    Returns (img float32 HxWx3 BGR, depth HxW with inf where empty)."""
    h, w = cam.h, cam.w
    if img is None:
        img = np.empty((h, w, 3), np.float32)
        img[:] = BG
    if depth is None:
        depth = np.full((h, w), np.inf, np.float32)
    if len(pts) == 0:
        return img, depth
    u, v, d = cam.project(pts)
    ok = (d > 0.2) & (u > -max_px) & (u < w + max_px) & (v > -max_px) & (v < h + max_px)
    if not ok.any():
        return img, depth
    u, v, d = u[ok], v[ok], d[ok]
    col = np.asarray(colours, np.float32)
    col = col[ok] if col.ndim == 2 else np.broadcast_to(col, (len(u), 3))
    r = np.asarray(radius_m, np.float64)
    r = r[ok] if r.ndim else np.full(len(u), float(r))
    size = np.clip(np.rint(2 * r * cam.f / d), min_px, max_px).astype(np.int64)
    ui, vi = np.floor(u).astype(np.int64), np.floor(v).astype(np.int64)
    idx_all, z_all, c_all = [], [], []
    for s in np.unique(size):
        m = np.nonzero(size == s)[0]
        o = -(s // 2)
        for du in range(s):
            for dv in range(s):
                uu, vv = ui[m] + o + du, vi[m] + o + dv
                good = (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
                idx_all.append(vv[good] * w + uu[good])
                z_all.append(d[m][good])
                c_all.append(m[good])
    idx, zz, ci = np.concatenate(idx_all), np.concatenate(z_all), np.concatenate(c_all)
    order = np.lexsort((zz, idx))
    idx, zz, ci = idx[order], zz[order], ci[order]
    first = np.r_[True, idx[1:] != idx[:-1]]
    idx, zz, ci = idx[first], zz[first], ci[first]
    fd, fi = depth.reshape(-1), img.reshape(-1, 3)
    closer = zz < fd[idx]
    fd[idx[closer]] = zz[closer]
    fi[idx[closer]] = col[ci[closer]]
    return img, depth


def edl(img, depth, radius=2, strength=1.6):
    """Eye-dome lighting: darken pixels whose neighbours are closer (silhouettes and relief)."""
    fin = np.isfinite(depth)
    logd = np.where(fin, np.log(np.where(fin, depth, 1.0)), 30.0)
    acc = np.zeros_like(logd)
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)):
        n = np.roll(np.roll(logd, dy * radius, 0), dx * radius, 1)
        acc += np.maximum(0.0, logd - n)
    shade = np.exp(-strength * 100.0 * acc / 8.0)
    out = BG + (img - BG) * shade[..., None]
    img[fin] = out[fin]
    return img


def fog(img, depth, near=6.0, far=28.0, amount=0.75):
    """Fade far splats into the background."""
    fin = np.isfinite(depth)
    k = amount * smoothstep((np.where(fin, depth, far) - near) / (far - near))
    out = img + (BG - img) * k[..., None]
    img[fin] = out[fin]
    return img


def finish(img_ss, ss):
    """Supersampled float image -> uint8 at output size (area filter)."""
    out = cv2.resize(img_ss, (img_ss.shape[1] // ss, img_ss.shape[0] // ss), interpolation=cv2.INTER_AREA)
    return np.clip(out, 0, 255).astype(np.uint8)


# --------------------------------------------------------------------------------------- grading


def grade(bgr, gain=0.82, gamma=1.30, s_curve=1.20, pivot=0.45, sat=0.92, tint=(1.01, 1.0, 0.99)):
    """Tone the Isaac frames down: under the default tonemap the regolith sits near 185/255 with no
    clipping, so a gain + gamma brings mid-tones to ~130 and an S curve around the pivot keeps
    the texture's contrast; shadows stay black."""
    x = bgr.astype(np.float32) / 255.0
    y = np.power(np.clip(x * gain, 0, 1), gamma)
    lo = pivot * np.power(np.clip(y / pivot, 0, 1), s_curve)
    hi = 1 - (1 - pivot) * np.power(np.clip((1 - y) / (1 - pivot), 0, 1), s_curve)
    y = np.where(y < pivot, lo, hi)
    if sat != 1.0:
        m = y.mean(axis=2, keepdims=True)
        y = m + (y - m) * sat
    y = y * np.asarray(tint, np.float32)
    return np.clip(y * 255, 0, 255).astype(np.uint8)


# --------------------------------------------------------------------------------------- run


class Run:
    """A capture: camera frames (+ depth), the bag extraction (viz/), records and scene."""

    def __init__(self, root, cam='chase'):
        self.root = root
        cdir = os.path.join(root, 'sim', 'demo_cams', cam)
        self.cam_dir = cdir
        self.recs = [json.loads(line) for line in open(os.path.join(cdir, 'frames.jsonl'))]
        self.cam_t = np.array([r['t'] for r in self.recs])
        viz = os.path.join(root, 'viz')
        sw = np.load(os.path.join(viz, 'sweeps.npz'))
        self.sw_t, self.sw_pose, self.sw_count = sw['t'], sw['pose'], sw['count']
        self.sw_off = np.r_[0, np.cumsum(self.sw_count)]
        self.sw_pts = sw['points']
        g = np.load(os.path.join(viz, 'grids.npz'))
        self.g_t, self.g_origin = g['t'], g['origin']
        self.gh, self.gw, self.res = int(g['shape'][0]), int(g['shape'][1]), float(g['shape'][2])
        self.g_ground, self.g_cost, self.g_reason, self.g_relief = g['ground'], g['cost'], g['reason'], g['relief']
        nav = np.load(os.path.join(viz, 'nav.npz'))
        self.truth = np.load(os.path.join(viz, 'truth.npy'))
        # odometry -> world, fixed at the first sweep
        g0 = self.truth_at(self.sw_t[0])
        self.T_wo = matrix(g0[1:8]) @ np.linalg.inv(matrix(self.sw_pose[0]))
        self.T_ow = np.linalg.inv(self.T_wo)
        self.corr = nav['corrections']
        self.paths, self.path_t = [], nav['path_t']
        a = 0
        for t, n in zip(nav['path_t'], nav['path_n']):
            xy = nav['path_xy'][a:a + n].astype(np.float64)
            a += n
            self.paths.append(self.map_to_world_xy(xy, t))
        self.events = []
        ev = os.path.join(viz, 'events.jsonl')
        if not os.path.exists(ev):
            ev = os.path.join(root, 'record', 'raw_exploration_events.jsonl')
        if os.path.exists(ev):
            self.events = [json.loads(line) for line in open(ev)]
        self.goals = self._goals()
        scene = json.load(open(os.path.join(root, 'sim', 'natural_scene.json')))
        self.rocks = []
        tile = np.load(os.path.join(root, 'sim', 'clearance_tile.npz'))
        from scipy.spatial import cKDTree
        tree = cKDTree(tile['xy'])
        for obj in scene['objects']:
            lo, hi = np.array(obj['minimum']), np.array(obj['maximum'])
            c = (lo[:2] + hi[:2]) / 2
            proud = hi[2] - tile['z'][tree.query(c)[1]]
            self.rocks.append((c[0], c[1], float((hi[:2] - lo[:2]).max() / 2), float(proud), float(hi[2])))
        self.rocks = np.array(self.rocks)
        self.tile_xy, self.tile_z, self.tile_tree = tile['xy'], tile['z'], tree
        self.home = self.truth_at(self.sw_t[0])[1:4]
        self._mosaic = None

    # time lookups
    def truth_at(self, t):
        return self.truth[int(np.clip(np.searchsorted(self.truth[:, 0], t), 0, len(self.truth) - 1))]

    def frame_at(self, t):
        return int(np.clip(np.searchsorted(self.cam_t, t), 0, len(self.cam_t) - 1))

    def camera(self, t, scale=1.0):
        rec = self.recs[self.frame_at(t)]
        return Camera.from_record(rec, scale * W / rec['w'])

    def image(self, t):
        n = self.frame_at(t)
        img = cv2.imread(os.path.join(self.cam_dir, f'{n:06d}.jpg'))
        if img.shape[1] != W:
            img = cv2.resize(img, (W, H), interpolation=cv2.INTER_CUBIC)
        return img

    def depth(self, t):
        """Z-depth (m) at full camera resolution, or None (capture without depth)."""
        n = self.frame_at(t)
        p = os.path.join(self.cam_dir, f'{n:06d}_depth.npz')
        if not os.path.exists(p):
            return None
        d = np.load(p)['depth'].astype(np.float32)
        return cv2.resize(d, (W, H), interpolation=cv2.INTER_NEAREST)

    def correction(self, t):
        k = int(np.searchsorted(self.corr[:, 0], t, side='right')) - 1
        return matrix(self.corr[k, 1:]) if k >= 0 else np.eye(4)

    def map_to_world_xy(self, xy, t):
        m = self.T_wo @ np.linalg.inv(self.correction(t))
        return xy @ m[:2, :2].T + m[:2, 3]

    def ground_z(self, xy):
        """Ground-truth terrain height (for draping overlays on the simulator view only)."""
        return self.tile_z[self.tile_tree.query(np.atleast_2d(xy))[1]]

    def path_at(self, t):
        p = int(np.searchsorted(self.path_t, t, side='right')) - 1
        return self.paths[p] if p >= 0 else np.zeros((0, 2))

    def est_pose(self, t):
        """The rover's own pose (world placement of its odometry), 4x4."""
        i = int(np.clip(np.searchsorted(self.sw_t, t), 0, len(self.sw_t) - 1))
        return self.T_wo @ matrix(self.sw_pose[i])

    def trail(self, t0, t1, est=True):
        if est:
            m = (self.sw_t >= t0) & (self.sw_t <= t1)
            p = self.sw_pose[m][:, :3]
            return p @ self.T_wo[:3, :3].T + self.T_wo[:3, 3]
        m = (self.truth[:, 0] >= t0) & (self.truth[:, 0] <= t1)
        return self.truth[m][:, 1:4]

    def _goals(self):
        out, sent = [], {}
        for e in self.events:
            kind = e.get('event')
            if kind == 'goal_sent':
                sent = e
            if kind in ('goal_succeeded', 'goal_failed', 'goal_aborted', 'goal_timeout', 'goal_canceled'):
                p = sent.get('pose') or sent.get('candidate') or {}
                xy = self.map_to_world_xy(np.array([[p.get('x', 0.0), p.get('y', 0.0)]]), sent['stamp'])[0]
                out.append({'x': xy[0], 'y': xy[1], 't_sent': sent['stamp'], 't_end': e['stamp'],
                            'ok': kind == 'goal_succeeded'})
        return out

    def goal_at(self, t):
        """(index, goal) of the goal active at t, else (index of last ended, None)."""
        done = 0
        for i, g in enumerate(self.goals):
            if g['t_sent'] <= t < g['t_end']:
                return i, g
            if g['t_end'] <= t:
                done = i + 1
        return done, None

    # points
    def voxels(self, size=0.025):
        """Every registered point, thinned to one per voxel (odometry frame, mean position), with the
        time the voxel was first seen. Cached next to the extraction."""
        if getattr(self, '_vox', None) is not None:
            return self._vox
        cdir = os.path.join(os.environ.get('FILM_CACHE', '/media/jacoblambert/6c8aadd0-9332-4357-aea4-437b6aadef261/astrobot-lab/film/cache'),
                            os.path.basename(os.path.normpath(self.root)))
        os.makedirs(cdir, exist_ok=True)
        cache = os.path.join(cdir, f'voxels_{int(size * 1000)}mm.npz')
        if os.path.exists(cache):
            z = np.load(cache)
            self._vox = (z['xyz'], z['t'])
            return self._vox
        p = self.sw_pts.astype(np.float64)
        st = np.repeat(self.sw_t, self.sw_count)
        key = np.floor(p / size).astype(np.int64)
        key = (key[:, 0] + 200000) * 400000 * 400000 + (key[:, 1] + 200000) * 400000 + (key[:, 2] + 200000)
        order = np.lexsort((st, key))
        key, p, st = key[order], p[order], st[order]
        first = np.r_[True, key[1:] != key[:-1]]
        grp = np.cumsum(first) - 1
        n = grp[-1] + 1
        cnt = np.bincount(grp, minlength=n)
        mean = np.stack([np.bincount(grp, p[:, i], minlength=n) for i in range(3)], 1) / cnt[:, None]
        t_first = st[first]
        o = np.argsort(t_first)
        xyz, tf = mean[o].astype(np.float32), t_first[o]
        np.savez(cache, xyz=xyz, t=tf)
        self._vox = (xyz, tf)
        return self._vox

    def map_points(self, t, t0=None):
        """The point map at time t (world frame): voxels first seen in [t0, t]."""
        xyz, tf = self.voxels()
        b = int(np.searchsorted(tf, t, side='right'))
        a = 0 if t0 is None else int(np.searchsorted(tf, t0))
        p = xyz[a:b].astype(np.float64)
        return p @ self.T_wo[:3, :3].T + self.T_wo[:3, 3], tf[a:b]

    def sweep_index(self, t):
        return int(np.searchsorted(self.sw_t, t, side='right'))

    def points(self, t0, t1):
        """Registered sweep points (world) of sweeps stamped in [t0, t1], and their stamps."""
        a, b = int(np.searchsorted(self.sw_t, t0)), int(np.searchsorted(self.sw_t, t1, side='right'))
        p = self.sw_pts[self.sw_off[a]:self.sw_off[b]].astype(np.float64)
        st = np.repeat(self.sw_t[a:b], self.sw_count[a:b])
        return p @ self.T_wo[:3, :3].T + self.T_wo[:3, 3], st

    # grids
    def grid(self, t):
        k = int(np.clip(np.searchsorted(self.g_t, t, side='right') - 1, 0, len(self.g_t) - 1))
        sh = (self.gh, self.gw)
        return (k, self.g_origin[k], self.g_ground[k].astype(np.float32).reshape(sh),
                self.g_cost[k].reshape(sh), self.g_reason[k].reshape(sh))

    def mosaic(self):
        if self._mosaic is None:
            self._mosaic = Mosaic(self)
        return self._mosaic


class Mosaic:
    """Cost of everything seen up to a time: the local windows pasted in order (odometry frame)."""

    def __init__(self, run):
        self.run = run
        res, gh, gw = run.res, run.gh, run.gw
        self.lo = np.floor(run.g_origin.min(axis=0)) - 1
        size = np.ceil((run.g_origin.max(axis=0) + [gw * res, gh * res] + 1 - self.lo) / res).astype(int)
        self.size = size
        self.reset()

    def reset(self):
        sx, sy = self.size
        self.ground = np.full((sy, sx), np.nan, np.float32)
        self.cost = np.full((sy, sx), 255, np.uint8)
        self.reason = np.zeros((sy, sx), np.uint8)
        self.pasted = -1

    def advance(self, t):
        run = self.run
        k = int(np.clip(np.searchsorted(run.g_t, t, side='right') - 1, -1, len(run.g_t) - 1))
        if k < self.pasted:
            self.reset()
        while self.pasted < k:
            self.pasted += 1
            j = self.pasted
            c0 = np.round((run.g_origin[j] - self.lo) / run.res).astype(int)
            sl = (slice(c0[1], c0[1] + run.gh), slice(c0[0], c0[0] + run.gw))
            cost = run.g_cost[j].reshape(run.gh, run.gw)
            seen = cost != 255
            np.copyto(self.cost[sl], cost, where=seen)
            np.copyto(self.reason[sl], run.g_reason[j].reshape(run.gh, run.gw), where=seen)
            np.copyto(self.ground[sl], run.g_ground[j].astype(np.float32).reshape(run.gh, run.gw), where=seen)
        return self

    def cells_world(self, step=1):
        """Known cells as world points (x, y, ground z) with cost and reason."""
        iy, ix = np.nonzero(self.cost[::step, ::step] != 255)
        iy, ix = iy * step, ix * step
        res = self.run.res
        x = self.lo[0] + (ix + 0.5) * res
        y = self.lo[1] + (iy + 0.5) * res
        z = self.ground[iy, ix]
        p = np.stack([x, y, z, np.ones_like(x)], 1) @ self.run.T_wo.T
        return p[:, :3], self.cost[iy, ix], self.reason[iy, ix], (iy, ix)

    def lookup(self, pts_world):
        """Cost and reason of the cells under world points (255 outside)."""
        p = np.c_[pts_world, np.ones(len(pts_world))] @ self.run.T_ow.T
        ix = np.floor((p[:, 0] - self.lo[0]) / self.run.res).astype(int)
        iy = np.floor((p[:, 1] - self.lo[1]) / self.run.res).astype(int)
        ok = (ix >= 0) & (iy >= 0) & (ix < self.size[0]) & (iy < self.size[1])
        cost = np.full(len(p), 255, np.uint8)
        reason = np.zeros(len(p), np.uint8)
        cost[ok] = self.cost[iy[ok], ix[ok]]
        reason[ok] = self.reason[iy[ok], ix[ok]]
        ground = np.full(len(p), np.nan, np.float32)
        ground[ok] = self.ground[iy[ok], ix[ok]]
        return cost, reason, ground
