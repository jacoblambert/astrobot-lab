"""Pinhole projection for the headless demo cameras (OmniLRS demo_camera.py frames.jsonl records).

The camera looks from eye to target with world Z up (as set_camera_view does); USD lens:
fx = fy = w * focal_mm / h_aperture_mm (the vertical aperture is set to keep square pixels).
"""
import numpy as np


class Cam:
    def __init__(self, rec):
        self.w, self.h = rec['w'], rec['h']
        self.f = self.w * rec['focal_mm'] / rec['h_aperture_mm']
        self.eye = np.asarray(rec['eye'], float)
        fwd = np.asarray(rec['target'], float) - self.eye
        fwd /= np.linalg.norm(fwd)
        right = np.cross(fwd, [0.0, 0.0, 1.0])
        right /= np.linalg.norm(right)
        up = np.cross(right, fwd)
        self.R = np.stack([right, up, fwd])  # rows: camera x (right), y (up), z (forward)

    def project(self, pts):
        """World points (N, 3) -> pixels (N, 2) and depth (N,); depth <= 0 is behind the camera."""
        p = (np.asarray(pts, float).reshape(-1, 3) - self.eye) @ self.R.T
        d = p[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            u = self.w / 2 + self.f * p[:, 0] / d
            v = self.h / 2 - self.f * p[:, 1] / d
        return np.stack([u, v], 1), d


class Terrain:
    """Ground-truth heights from the sim's clearance_tile.npz (scattered xy, z on a regular grid)."""

    def __init__(self, npz):
        z = np.load(npz)
        xy, zz = z['xy'], z['z']
        xs, ys = np.unique(xy[:, 0]), np.unique(xy[:, 1])
        self.x0, self.y0 = xs[0], ys[0]
        self.res = float(np.median(np.diff(xs)))
        grid = np.full((len(ys), len(xs)), np.nan)
        ix = np.rint((xy[:, 0] - self.x0) / self.res).astype(int)
        iy = np.rint((xy[:, 1] - self.y0) / self.res).astype(int)
        grid[iy, ix] = zz
        self.grid = grid

    def height(self, x, y):
        x, y = np.asarray(x, float), np.asarray(y, float)
        fx = np.clip((x - self.x0) / self.res, 0, self.grid.shape[1] - 1.001)
        fy = np.clip((y - self.y0) / self.res, 0, self.grid.shape[0] - 1.001)
        i, j = fy.astype(int), fx.astype(int)
        a, b = fy - i, fx - j
        g = self.grid
        return ((1 - a) * (1 - b) * g[i, j] + (1 - a) * b * g[i, j + 1] + a * (1 - b) * g[i + 1, j] + a * b * g[i + 1, j + 1])
