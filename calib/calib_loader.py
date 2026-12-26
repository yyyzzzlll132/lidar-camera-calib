#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Rigid-transform helpers and ``calib.json`` loader.

``calib.json`` format (compatible with the output of
koide3/direct_visual_lidar_calibration, plus hand-written files)::

    {
      "camera": {
        "camera_model": "plumb_bob",            # or "equidistant"
        "intrinsics": [fx, fy, cx, cy],
        "distortion_coeffs": [k1, k2, p1, p2, k3]
        # equidistant: [k1, k2, k3, k4]
      },
      "meta": {                                  # optional
        "image_topic": "/usb_cam0/image_raw",
        "points_topic": "/point_cloud_raw"
      },
      "results": {
        "T_lidar_camera": [tx, ty, tz, qx, qy, qz, qw]
      }
    }

Conventions
-----------
* ``T_lidar_camera`` is **lidar -> camera**::

      p_cam = R * p_lidar + t

  This matches the field emitted by direct_visual_lidar_calibration and the
  ``manual_T`` vectors printed by ``interactive_calib.py``.
* Camera frame is the optical frame: x right, y down, z forward.
* Quaternions are ordered ``(x, y, z, w)``.
"""
import json

import numpy as np


def _normalize_quaternion(q):
    q = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(q)
    if n < 1e-12:
        raise ValueError("zero-length quaternion")
    return q / n


def quaternion_to_rotation(qx, qy, qz, qw):
    """Quaternion ``(x, y, z, w)`` -> 3x3 rotation matrix."""
    x, y, z, w = _normalize_quaternion([qx, qy, qz, qw])
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def rotation_to_quaternion(R):
    """3x3 rotation matrix -> quaternion ``(x, y, z, w)`` with ``w >= 0``.

    Uses Shepperd's method to stay numerically stable near 180 degrees.
    """
    R = np.asarray(R, dtype=np.float64)[:3, :3]
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    q /= np.linalg.norm(q)
    if q[3] < 0.0:
        q = -q
    return q


def euler_matrix(ai, aj, ak):
    """Rotation matrix from static-axis xyz Euler angles ``(rx, ry, rz)``.

    Returns a 4x4 matrix with ``R = Rz(rz) @ Ry(ry) @ Rx(rx)``, identical to
    ``tf.transformations.euler_matrix(ai, aj, ak)`` (``axes='sxyz'``).
    """
    rx, ry, rz = float(ai), float(aj), float(ak)
    cx, sx = np.cos(rx), np.sin(rx)
    cy, sy = np.cos(ry), np.sin(ry)
    cz, sz = np.cos(rz), np.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], dtype=np.float64)
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], dtype=np.float64)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], dtype=np.float64)
    T = np.eye(4)
    T[:3, :3] = Rz.dot(Ry).dot(Rx)
    return T


def quaternion_from_matrix(T):
    """4x4 homogeneous matrix (or 3x3 rotation) -> quaternion ``(x, y, z, w)``."""
    T = np.asarray(T, dtype=np.float64)
    return rotation_to_quaternion(T[:3, :3])


def pose_vector_to_matrix(vec):
    """``[tx, ty, tz, qx, qy, qz, qw]`` -> 4x4 homogeneous matrix."""
    vec = [float(v) for v in vec]
    if len(vec) != 7:
        raise ValueError("pose vector must have 7 elements, got %d" % len(vec))
    tx, ty, tz, qx, qy, qz, qw = vec
    T = np.eye(4)
    T[:3, :3] = quaternion_to_rotation(qx, qy, qz, qw)
    T[:3, 3] = [tx, ty, tz]
    return T


def matrix_to_pose_vector(T):
    """4x4 homogeneous matrix -> ``[tx, ty, tz, qx, qy, qz, qw]``."""
    T = np.asarray(T, dtype=np.float64)
    t = T[:3, 3]
    q = rotation_to_quaternion(T[:3, :3])
    return np.array([t[0], t[1], t[2], q[0], q[1], q[2], q[3]], dtype=np.float64)


def load_calib(calib_json_path):
    """Load intrinsics, distortion and the lidar->camera extrinsic.

    Returns a dict with (among others):
      ``T_lidar_camera`` / ``lidar_to_camera``  4x4 lidar->camera
      ``camera_to_lidar``                       4x4 camera->lidar
      ``camera_matrix``                         3x3 K
      ``dist_coeffs``                           distortion coefficients
      ``camera_model``                          ``plumb_bob`` or ``equidistant``
    """
    with open(calib_json_path, "r") as f:
        data = json.load(f)

    results = data.get("results", data)
    vec = results.get("T_lidar_camera")
    if vec is None:
        raise KeyError("results.T_lidar_camera not found in %s" % calib_json_path)
    vec = [float(v) for v in vec]

    T_lidar_camera = pose_vector_to_matrix(vec)   # lidar -> camera
    T_camera_lidar = np.linalg.inv(T_lidar_camera)

    cam_data = data.get("camera", {})
    intrinsics = cam_data.get("intrinsics", [1.0, 1.0, 0.0, 0.0])
    camera_matrix = np.array([
        [intrinsics[0], 0.0, intrinsics[2]],
        [0.0, intrinsics[1], intrinsics[3]],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)
    dist_coeffs = np.array(
        cam_data.get("distortion_coeffs", [0.0, 0.0, 0.0, 0.0, 0.0]),
        dtype=np.float64)
    camera_model = cam_data.get("camera_model", "plumb_bob")

    meta = data.get("meta", {})

    def _opt_matrix(key):
        v = results.get(key)
        return pose_vector_to_matrix(v) if v is not None else None

    return {
        # Extrinsic: lidar -> camera (p_cam = R * p_lidar + t)
        "T_lidar_camera": T_lidar_camera,
        "lidar_to_camera": T_lidar_camera,
        "camera_to_lidar": T_camera_lidar,
        "t_lidar_camera": T_lidar_camera[:3, 3].copy(),
        "q_lidar_camera": rotation_to_quaternion(T_lidar_camera[:3, :3]),
        "t_camera_lidar": T_camera_lidar[:3, 3].copy(),
        "q_camera_lidar": rotation_to_quaternion(T_camera_lidar[:3, :3]),

        # Intrinsics
        "camera_matrix": camera_matrix,
        "dist_coeffs": dist_coeffs,
        "camera_model": camera_model,
        "resolution": cam_data.get("resolution"),

        # Metadata (optional)
        "image_topic": meta.get("image_topic", ""),
        "points_topic": meta.get("points_topic", ""),
        "bag_names": meta.get("bag_names", []),

        # Optional initial guesses from the calibration tool
        "init_T_lidar_camera": _opt_matrix("init_T_lidar_camera"),
        "init_T_lidar_camera_auto": _opt_matrix("init_T_lidar_camera_auto"),
    }


def print_calib_info(calib):
    """Print a human-readable summary of a loaded calibration."""
    K = calib["camera_matrix"]
    t = calib["t_lidar_camera"]
    q = calib["q_lidar_camera"]
    print("=" * 60)
    print("  calib.json")
    print("=" * 60)
    print("  Camera intrinsics: fx=%.2f fy=%.2f cx=%.2f cy=%.2f" % (
        K[0, 0], K[1, 1], K[0, 2], K[1, 2]))
    print("  Camera model: %s" % calib.get("camera_model", "plumb_bob"))
    print("  Distortion: %s" % np.asarray(calib["dist_coeffs"]).round(6).tolist())
    if calib.get("bag_names"):
        print("  Bags: %s" % ", ".join(calib["bag_names"]))
    print("  T_lidar_camera (lidar -> camera):")
    print("    t [tx,ty,tz]: [%.6f, %.6f, %.6f]" % (t[0], t[1], t[2]))
    print("    q [qx,qy,qz,qw]: [%.6f, %.6f, %.6f, %.6f]" % (
        q[0], q[1], q[2], q[3]))
    print("=" * 60)
