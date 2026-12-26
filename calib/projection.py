#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Camera projection for pinhole (plumb_bob) and fisheye (equidistant) models."""
import numpy as np


def project_points(cam_pts, K, dist, model="plumb_bob"):
    """Project camera-frame 3D points to pixels.

    Parameters
    ----------
    cam_pts : (N, 3) array
        Points in the camera optical frame (x right, y down, z forward).
    K : (3, 3) array or list
        Camera intrinsic matrix.
    dist : sequence
        ``plumb_bob``: ``[k1, k2, p1, p2, k3]`` (OpenCV convention).
        ``equidistant``: ``[k1, k2, k3, k4]`` (Kannala-Brandt fisheye).
    model : {"plumb_bob", "equidistant"}
        Distortion model.

    Returns
    -------
    (N, 2) array of pixel coordinates ``(u, v)``.
    """
    cf = np.asarray(cam_pts, dtype=np.float64)
    if cf.ndim == 1:
        cf = cf.reshape(1, 3)
    X, Y, Z = cf[:, 0], cf[:, 1], cf[:, 2]
    Z = np.where(np.abs(Z) < 1e-8, 1e-8, Z)
    x, y = X / Z, Y / Z

    d = list(np.asarray(dist, dtype=np.float64).ravel())
    if model == "equidistant":
        k = (d + [0.0] * 4)[:4]
        r = np.hypot(x, y)
        theta = np.arctan(r)
        t2 = theta * theta
        theta_d = theta * (1.0 + k[0] * t2 + k[1] * t2**2 +
                           k[2] * t2**3 + k[3] * t2**4)
        r_safe = np.where(r < 1e-10, 1e-10, r)
        s = np.where(r < 1e-10, 1.0, theta_d / r_safe)
        xd, yd = x * s, y * s
    else:
        k = (d + [0.0] * 5)[:5]
        k1, k2, p1, p2, k3 = k
        r2 = x * x + y * y
        radial = 1.0 + k1 * r2 + k2 * r2**2 + k3 * r2**3
        xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
        yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y

    K = np.asarray(K, dtype=np.float64)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    return np.stack([fx * xd + cx, fy * yd + cy], axis=-1)
