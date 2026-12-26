#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Generate a synthetic offline demo frame for ``interactive_calib.py``.

This lets anyone try the interactive tool without ROS, a bag or a real sensor.
It creates:

    examples/demo_frame/image.jpg
    examples/demo_frame/cloud.npy
    examples/demo_frame/meta.json
    examples/demo_calib.json

The image and the LiDAR cloud are rendered from the same synthetic 3D scene,
so projecting the cloud with the shipped demo_calib.json aligns perfectly.
"""
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from calib import (  # noqa: E402
    pose_vector_to_matrix,
    project_points,
    rotation_to_quaternion,
)

W, H = 1280, 720
K = np.array([[900.0, 0.0, 640.0],
              [0.0, 900.0, 360.0],
              [0.0, 0.0, 1.0]])
# LiDAR frame: x forward, y left, z up.
# Camera optical frame: x right, y down, z forward, mounted looking forward.
R = np.array([[0.0, -1.0, 0.0],
              [0.0, 0.0, -1.0],
              [1.0, 0.0, 0.0]])
T_VEC = [0.0, 0.0, 0.5] + list(rotation_to_quaternion(R))
T = pose_vector_to_matrix(T_VEC)

GROUND_Z = -1.5
OBJECTS = [
    ((4.0, 1.2, 0.0), 0.45, (40, 40, 220)),     # BGR: red
    ((6.0, -1.0, -0.3), 0.60, (30, 170, 40)),   # green
    ((3.2, -1.8, -0.4), 0.35, (30, 200, 230)),  # yellow
    ((7.0, 0.4, 0.4), 0.50, (220, 90, 30)),     # blue
    ((5.0, 0.2, -0.8), 0.25, (200, 60, 200)),   # magenta
]


def sample_sphere(center, radius, n, rng):
    v = rng.randn(n, 3)
    v /= np.linalg.norm(v, axis=1, keepdims=True)
    return v * radius + np.asarray(center, dtype=np.float64)


def main():
    rng = np.random.RandomState(0)
    out_dir = os.path.join(HERE, "demo_frame")
    os.makedirs(out_dir, exist_ok=True)

    # ------------------------------------------------------------ point cloud
    clouds = []
    for center, radius, _ in OBJECTS:
        clouds.append(sample_sphere(center, radius, 1200, rng))
    gx = rng.uniform(0.8, 11.0, 5000)
    gy = rng.uniform(-4.5, 4.5, 5000)
    clouds.append(np.stack([gx, gy, np.full_like(gx, GROUND_Z)], axis=1))
    cloud = np.concatenate(clouds, axis=0).astype(np.float32)

    # ------------------------------------------------------------------ image
    img = np.zeros((H, W, 3), dtype=np.uint8)
    horizon = H // 2
    for y in range(H):
        if y < horizon:
            t = y / float(horizon)
            col = np.array([150, 140, 130]) * (1 - t) + np.array([200, 190, 180]) * t
        else:
            t = (y - horizon) / float(H - horizon)
            col = np.array([95, 100, 105]) * (1 - t) + np.array([45, 50, 55]) * t
        img[y, :, :] = col.astype(np.uint8)
    cv2.line(img, (0, horizon), (W - 1, horizon), (110, 110, 110), 1)

    # ground grid (also drawn from geometry, so cloud points align with it)
    def _proj_lidar(pts):
        p = np.asarray(pts, dtype=np.float64).reshape(-1, 3)
        cam = p.dot(T[:3, :3].T) + T[:3, 3]
        ok = cam[:, 2] > 0.1
        uv = project_points(cam, K, [0, 0, 0, 0, 0], "plumb_bob")
        return uv, ok

    for x in np.arange(1.0, 11.1, 1.0):
        uv, ok = _proj_lidar([[x, -4.5, GROUND_Z], [x, 4.5, GROUND_Z]])
        if ok.all():
            cv2.line(img, tuple(uv[0].astype(int)), tuple(uv[1].astype(int)),
                     (125, 125, 125), 1)
    for y in np.arange(-4.0, 4.1, 2.0):
        uv, ok = _proj_lidar([[0.8, y, GROUND_Z], [11.0, y, GROUND_Z]])
        if ok.all():
            cv2.line(img, tuple(uv[0].astype(int)), tuple(uv[1].astype(int)),
                     (125, 125, 125), 1)

    # spheres: filled circles matching the projected silhouette
    for center, radius, color in OBJECTS:
        cam = np.asarray(center).dot(T[:3, :3].T) + T[:3, 3]
        if cam[2] <= 0.1:
            continue
        uv = project_points(cam.reshape(1, 3), K, [0, 0, 0, 0, 0], "plumb_bob")[0]
        r_px = int(round(K[0, 0] * radius / cam[2]))
        cv2.circle(img, (int(uv[0]), int(uv[1])), r_px, color, -1)
        cv2.circle(img, (int(uv[0]), int(uv[1])), r_px, (30, 30, 30), 2)
        cv2.circle(img, (int(uv[0] - 0.3 * r_px), int(uv[1] - 0.3 * r_px)),
                   max(2, r_px // 5), (230, 230, 230), -1)

    img_path = os.path.join(out_dir, "image.jpg")
    cloud_path = os.path.join(out_dir, "cloud.npy")
    cv2.imwrite(img_path, img, [cv2.IMWRITE_JPEG_QUALITY, 92])
    np.save(cloud_path, cloud)

    meta = {
        "synthetic": True,
        "image_path": "image.jpg",
        "cloud_path": "cloud.npy",
        "image_w": W,
        "image_h": H,
        "n_points": int(cloud.shape[0]),
        "T_lidar_camera": T_VEC,
    }
    with open(os.path.join(out_dir, "meta.json"), "w") as f:
        json.dump(meta, f, indent=2)

    calib = {
        "camera": {
            "camera_model": "plumb_bob",
            "intrinsics": [float(K[0, 0]), float(K[1, 1]),
                           float(K[0, 2]), float(K[1, 2])],
            "distortion_coeffs": [0.0, 0.0, 0.0, 0.0, 0.0],
        },
        "meta": {
            "image_topic": "/usb_cam0/image_raw",
            "points_topic": "/point_cloud_raw",
            "note": "synthetic demo; replace with your own calibration",
        },
        "results": {
            "T_lidar_camera": [float(v) for v in T_VEC],
        },
    }
    calib_path = os.path.join(HERE, "demo_calib.json")
    with open(calib_path, "w") as f:
        json.dump(calib, f, indent=2)

    print("wrote %s (%d points)" % (cloud_path, cloud.shape[0]))
    print("wrote %s" % img_path)
    print("wrote %s" % calib_path)
    print("demo T_lidar_camera = %s" % [round(v, 6) for v in T_VEC])


if __name__ == "__main__":
    main()
