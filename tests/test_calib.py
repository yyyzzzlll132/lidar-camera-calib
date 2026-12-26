#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit tests for the calibration math, loader and synthetic demo."""
import json
import math
import os
import sys
import tempfile
import unittest

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from calib import (  # noqa: E402
    euler_matrix,
    load_calib,
    matrix_to_pose_vector,
    pose_vector_to_matrix,
    project_points,
    quaternion_from_matrix,
    quaternion_to_rotation,
    rotation_to_quaternion,
)


class TestTransforms(unittest.TestCase):
    def test_rx90_quaternion(self):
        s = math.sqrt(0.5)
        R = quaternion_to_rotation(s, 0.0, 0.0, s)
        expected = np.array([[1.0, 0.0, 0.0],
                             [0.0, 0.0, -1.0],
                             [0.0, 1.0, 0.0]])
        np.testing.assert_allclose(R, expected, atol=1e-12)

    def test_euler_matrix(self):
        T = euler_matrix(math.pi / 2, 0.0, 0.0)
        expected = np.array([[1.0, 0.0, 0.0, 0.0],
                             [0.0, 0.0, -1.0, 0.0],
                             [0.0, 1.0, 0.0, 0.0],
                             [0.0, 0.0, 0.0, 1.0]])
        np.testing.assert_allclose(T, expected, atol=1e-12)

    def test_rotation_quaternion_roundtrip(self):
        rng = np.random.RandomState(1)
        for _ in range(200):
            R = euler_matrix(*rng.uniform(-math.pi, math.pi, 3))[:3, :3]
            q = rotation_to_quaternion(R)
            self.assertAlmostEqual(float(np.linalg.norm(q)), 1.0, places=12)
            self.assertGreaterEqual(q[3], 0.0)
            R2 = quaternion_to_rotation(*q)
            np.testing.assert_allclose(R, R2, atol=1e-10)

    def test_pose_vector_roundtrip(self):
        rng = np.random.RandomState(2)
        for _ in range(100):
            R = euler_matrix(*rng.uniform(-math.pi, math.pi, 3))[:3, :3]
            q = rotation_to_quaternion(R)
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3] = rng.uniform(-2, 2, 3)
            vec = matrix_to_pose_vector(T)
            self.assertEqual(vec.shape, (7,))
            T2 = pose_vector_to_matrix(vec)
            np.testing.assert_allclose(T, T2, atol=1e-10)
            q2 = quaternion_from_matrix(T)
            np.testing.assert_allclose(R, quaternion_to_rotation(*q2), atol=1e-10)

    def test_pose_vector_validation(self):
        with self.assertRaises(ValueError):
            pose_vector_to_matrix([0, 0, 0])


class TestProjection(unittest.TestCase):
    K = np.array([[900.0, 0.0, 640.0],
                  [0.0, 900.0, 360.0],
                  [0.0, 0.0, 1.0]])

    def test_pinhole_center(self):
        uv = project_points([[0.0, 0.0, 2.0]], self.K, [0, 0, 0, 0, 0],
                            "plumb_bob")
        np.testing.assert_allclose(uv, [[640.0, 360.0]], atol=1e-9)

    def test_pinhole_offset(self):
        uv = project_points([[1.0, 0.5, 2.0]], self.K, [0, 0, 0, 0, 0],
                            "plumb_bob")
        np.testing.assert_allclose(uv, [[640.0 + 450.0, 360.0 + 225.0]],
                                   atol=1e-9)

    def test_plumb_bob_uses_k3(self):
        # k3 (5th coefficient) must not be truncated.
        K = self.K
        dist = [0.0, 0.0, 0.0, 0.0, 0.1]
        pt = [[0.5, 0.0, 1.0]]
        uv = project_points(pt, K, dist, "plumb_bob")
        r2 = 0.25
        radial = 1.0 + 0.1 * r2 ** 3
        expected_u = 640.0 + 900.0 * 0.5 * radial
        self.assertAlmostEqual(float(uv[0, 0]), expected_u, places=9)
        self.assertAlmostEqual(float(uv[0, 1]), 360.0, places=9)

    def test_plumb_bob_tangential(self):
        dist = [0.0, 0.0, 0.01, 0.02, 0.0]
        x, y, z = 0.3, 0.2, 1.0
        uv = project_points([[x, y, z]], self.K, dist, "plumb_bob")
        r2 = x * x + y * y
        xd = x + 2 * 0.01 * x * y + 0.02 * (r2 + 2 * x * x)
        yd = y + 0.01 * (r2 + 2 * y * y) + 2 * 0.02 * x * y
        self.assertAlmostEqual(float(uv[0, 0]), 640.0 + 900.0 * xd, places=9)
        self.assertAlmostEqual(float(uv[0, 1]), 360.0 + 900.0 * yd, places=9)

    def test_equidistant_zero_distortion(self):
        # 45 degrees off-axis: theta = pi/4, r = 1 -> r_d = pi/4
        uv = project_points([[1.0, 0.0, 1.0]], self.K, [0, 0, 0, 0],
                            "equidistant")
        expected_u = 640.0 + 900.0 * (math.pi / 4.0)
        self.assertAlmostEqual(float(uv[0, 0]), expected_u, places=9)
        self.assertAlmostEqual(float(uv[0, 1]), 360.0, places=9)

    def test_equidistant_k1(self):
        k1 = 0.1
        x, y, z = 1.0, 0.0, 1.0
        uv = project_points([[x, y, z]], self.K, [k1, 0, 0, 0], "equidistant")
        theta = math.atan(1.0)
        theta_d = theta * (1.0 + k1 * theta ** 2)
        self.assertAlmostEqual(float(uv[0, 0]), 640.0 + 900.0 * theta_d,
                               places=9)

    def test_center_equidistant(self):
        uv = project_points([[0.0, 0.0, 3.0]], self.K, [0, 0, 0, 0],
                            "equidistant")
        np.testing.assert_allclose(uv, [[640.0, 360.0]], atol=1e-9)

    def test_1d_input(self):
        uv = project_points(np.array([0.0, 0.0, 2.0]), self.K,
                            [0, 0, 0, 0, 0], "plumb_bob")
        self.assertEqual(uv.shape, (1, 2))


class TestLoader(unittest.TestCase):
    def test_demo_calib(self):
        path = os.path.join(ROOT, "examples", "demo_calib.json")
        calib = load_calib(path)
        self.assertEqual(calib["camera_model"], "plumb_bob")
        np.testing.assert_allclose(
            calib["camera_matrix"],
            [[900.0, 0.0, 640.0], [0.0, 900.0, 360.0], [0.0, 0.0, 1.0]])
        # T_lidar_camera must be lidar->camera, exactly as in the JSON.
        with open(path) as f:
            vec = json.load(f)["results"]["T_lidar_camera"]
        np.testing.assert_allclose(calib["T_lidar_camera"],
                                   pose_vector_to_matrix(vec), atol=1e-12)
        # camera_to_lidar is the inverse.
        np.testing.assert_allclose(
            calib["T_lidar_camera"].dot(calib["camera_to_lidar"]),
            np.eye(4), atol=1e-10)

    def test_equidistant_json(self):
        data = {
            "camera": {
                "camera_model": "equidistant",
                "intrinsics": [500.0, 495.0, 921.0, 485.0],
                "distortion_coeffs": [0.13, -0.01, -0.02, 0.005],
            },
            "results": {
                "T_lidar_camera": [0.05, 0.7, 1.7, 0.73, 0.0, 0.0, 0.68],
            },
        }
        fd, path = tempfile.mkstemp(suffix=".json")
        os.close(fd)
        try:
            with open(path, "w") as f:
                json.dump(data, f)
            calib = load_calib(path)
        finally:
            os.unlink(path)
        self.assertEqual(calib["camera_model"], "equidistant")
        self.assertEqual(len(calib["dist_coeffs"]), 4)
        self.assertAlmostEqual(calib["camera_matrix"][0, 0], 500.0)
        self.assertAlmostEqual(calib["camera_matrix"][1, 2], 485.0)


class TestDemoFrame(unittest.TestCase):
    def test_projection_aligns_with_objects(self):
        frame_dir = os.path.join(ROOT, "examples", "demo_frame")
        cloud_path = os.path.join(frame_dir, "cloud.npy")
        calib_path = os.path.join(ROOT, "examples", "demo_calib.json")
        if not (os.path.isfile(cloud_path) and os.path.isfile(calib_path)):
            self.skipTest("demo frame not generated")
        calib = load_calib(calib_path)
        cloud = np.load(cloud_path).astype(np.float64)
        T = calib["T_lidar_camera"]
        cam = cloud.dot(T[:3, :3].T) + T[:3, 3]
        cam = cam[cam[:, 2] > 0]
        uv = project_points(cam, calib["camera_matrix"],
                            calib["dist_coeffs"], calib["camera_model"])
        inside = ((uv[:, 0] >= 0) & (uv[:, 0] < 1280) &
                  (uv[:, 1] >= 0) & (uv[:, 1] < 720))
        self.assertGreater(int(inside.sum()), 1000)
        # The red sphere center (4.0, 1.2, 0.0) is at (400, 360) in the image.
        p = np.array([[4.0, 1.2, 0.0]])
        c = p.dot(T[:3, :3].T) + T[:3, 3]
        uv_c = project_points(c, calib["camera_matrix"],
                              calib["dist_coeffs"], calib["camera_model"])
        np.testing.assert_allclose(uv_c, [[400.0, 360.0]], atol=1e-6)


if __name__ == "__main__":
    unittest.main()
