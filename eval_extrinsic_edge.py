#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Quantitative LiDAR-camera extrinsic evaluation by edge alignment.

Method
------
1. Organize each LiDAR scan into a range image and select points with a large
   depth discontinuity (object silhouettes). This uses only the LiDAR's own
   polar grid, never the extrinsic.
2. Remove ground points.
3. Project those 3D edge points into the image with the extrinsic + intrinsics.
4. Measure the distance from each projected point to the nearest Canny edge
   pixel (distance transform, sub-pixel on the image grid).
5. Report mean / RMS / median / P95 in pixels and an approximate angular error
   (px / f).

Requires ROS 1 Python packages (``rosbag``, ``cv_bridge``, ``sensor_msgs``),
e.g. run with the system Python of a ROS Noetic installation.

Example::

    python3 eval_extrinsic_edge.py --bag my.bag \\
        --image-topic /usb_cam2/image_raw --cloud-topic /point_cloud_raw \\
        --calib-json calib.json \\
        --manual-t "[tx,ty,tz,qx,qy,qz,qw]"
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from calib import load_calib, pose_vector_to_matrix, project_points  # noqa: E402


def range_image_edges(points, h_bins=2048, v_bins=128, jump=0.5, keep=4000,
                      rng=None):
    """Select depth-discontinuity points from the LiDAR range image.

    The selection uses only the LiDAR's own polar grid (no extrinsic).
    """
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    rng_dist = np.linalg.norm(points, axis=1)
    az = np.arctan2(y, x)
    el = np.arctan2(z, np.sqrt(x * x + y * y))
    hi = ((az + np.pi) / (2 * np.pi) * h_bins).astype(int) % h_bins
    vi = np.clip(((el + np.radians(35)) / np.radians(70) * v_bins).astype(int),
                 0, v_bins - 1)
    img = np.full((v_bins, h_bins), np.inf, np.float32)
    np.minimum.at(img, (vi, hi), rng_dist)
    img[~np.isfinite(img)] = 0.0
    dh = np.abs(np.diff(img, axis=1, append=img[:, :1]))
    dv = np.abs(np.diff(img, axis=0, append=img[:1, :]))
    edge_cell = ((dh > jump) | (dv > jump)) & (img > 0.5)
    edges = edge_cell[vi, hi]
    idx = np.where(edges)[0]
    if len(idx) > keep:
        chooser = rng if rng is not None else np.random
        idx = chooser.choice(idx, keep, replace=False)
    return points[idx]


def parse_vector(s):
    text = str(s).strip().strip("[]").replace(",", " ")
    return [float(x) for x in text.split()]


def build_parser():
    ap = argparse.ArgumentParser(
        description="Evaluate a LiDAR-camera extrinsic by projecting LiDAR "
                    "depth-edge points onto image Canny edges.")
    ap.add_argument("--bag", required=True, help="input rosbag file")
    ap.add_argument("--image-topic", default="/usb_cam0/image_raw")
    ap.add_argument("--cloud-topic", default="/point_cloud_raw")
    ap.add_argument("--calib-json", default=os.path.join(HERE, "calib.json"),
                    help="calib.json with intrinsics/distortion")
    ap.add_argument("--manual-t", default=None,
                    help="extrinsic [tx,ty,tz,qx,qy,qz,qw] to evaluate "
                         "(default: T_lidar_camera from --calib-json)")
    ap.add_argument("--dist-k", default=None,
                    help="override distortion coefficients (comma separated; "
                         "equidistant: k1..k4, plumb_bob: k1,k2,p1,p2,k3)")
    ap.add_argument("--max-frames", type=int, default=8,
                    help="maximum number of LiDAR scans to evaluate")
    ap.add_argument("--max-dist-px", type=float, default=30.0,
                    help="residuals above this are treated as outliers "
                         "(occlusion / missing edge)")
    ap.add_argument("--min-height", type=float, default=0.30,
                    help="keep only points this high above the ground "
                         "(excludes flat ground without edges)")
    ap.add_argument("--out-vis", default="eval_vis.jpg",
                    help="output visualization image")
    return ap


def main():
    args = build_parser().parse_args()

    # Import ROS modules lazily so --help works without ROS.
    import cv2
    import rosbag
    import sensor_msgs.point_cloud2 as pc2
    from cv_bridge import CvBridge

    calib = load_calib(os.path.expanduser(args.calib_json))
    K = calib["camera_matrix"]
    model = calib.get("camera_model", "plumb_bob")
    if args.dist_k:
        D = parse_vector(args.dist_k)
    else:
        D = [float(v) for v in np.asarray(calib["dist_coeffs"]).ravel()]
    if args.manual_t:
        T = pose_vector_to_matrix(parse_vector(args.manual_t))
    else:
        T = calib["T_lidar_camera"]
        print("manual-t not given; evaluating T_lidar_camera from calib.json")

    bag = rosbag.Bag(os.path.expanduser(args.bag), "r")
    imgs, clouds = [], []
    try:
        for topic, msg, t in bag.read_messages(
                topics=[args.image_topic, args.cloud_topic]):
            if topic == args.image_topic:
                imgs.append((t.to_sec(), msg))
            else:
                clouds.append((t.to_sec(), msg))
    finally:
        bag.close()
    print("images: %d   clouds: %d" % (len(imgs), len(clouds)))
    if not imgs or not clouds:
        print("No image or cloud messages found on the requested topics.")
        return 1

    br = CvBridge()
    all_px = []
    best = None  # (median residual, visualization image)
    rng = np.random.RandomState(0)

    for ct, cmsg in clouds[:args.max_frames]:
        # Pair with the closest image in time.
        it, imsg = min(imgs, key=lambda m: abs(m[0] - ct))
        if abs(it - ct) > 0.1:
            continue
        img = br.imgmsg_to_cv2(imsg, "bgr8")
        h, w = img.shape[:2]
        pts = np.array(list(pc2.read_points(
            cmsg, field_names=("x", "y", "z"), skip_nans=True)),
            dtype=np.float64)
        if len(pts) == 0:
            continue

        # Assumes the LiDAR frame has +z up (ground = low z percentile).
        z_ground = np.percentile(pts[:, 2], 5)
        edge_pts = range_image_edges(pts, rng=rng)
        edge_pts = edge_pts[edge_pts[:, 2] > z_ground + args.min_height]
        if len(edge_pts) < 20:
            continue

        cam = edge_pts.dot(T[:3, :3].T) + T[:3, 3]
        cam = cam[cam[:, 2] > 0]
        if len(cam) < 20:
            continue
        uv = project_points(cam, K, D, model)
        u, vv = uv[:, 0], uv[:, 1]
        inside = (u >= 0) & (u < w - 1) & (vv >= 0) & (vv < h - 1)
        u, vv = u[inside], vv[inside]
        if len(u) < 20:
            continue

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        canny = cv2.Canny(gray, 80, 200)
        dist = cv2.distanceTransform(255 - canny, cv2.DIST_L2, 5)
        d = dist[vv.astype(int), u.astype(int)]
        all_px.append(d)

        vis = img.copy()
        vis[canny > 0] = (0, 255, 0)
        for xi, yi, di in zip(u.astype(int), vv.astype(int), d):
            cv2.circle(vis, (int(xi), int(yi)), 2,
                       (0, 0, 255) if di < 3 else (255, 0, 255), -1)
        score = float(np.median(d))
        if best is None or score < best[0]:
            best = (score, vis)

    stats = np.concatenate(all_px) if all_px else np.array([])
    if len(stats) == 0:
        print("No valid edge points collected.")
        return 1

    inliers = stats[stats <= args.max_dist_px]
    f = float(np.sqrt(K[0, 0] * K[1, 1]))
    deg_per_px = np.degrees(1.0 / f)

    print("\n================ extrinsic accuracy (edge alignment) ===========")
    print("samples: %d edge points, %d inliers (<= %.0f px, %.1f%%)" % (
        len(stats), len(inliers), args.max_dist_px,
        100.0 * len(inliers) / len(stats)))
    print("  all points : mean=%.2f px  median=%.2f px" % (
        stats.mean(), np.median(stats)))
    if len(inliers):
        print("  inliers    : mean=%.2f px  RMS=%.2f px  median=%.2f px  "
              "P95=%.2f px  max=%.2f px" % (
                  inliers.mean(), np.sqrt((inliers ** 2).mean()),
                  np.median(inliers), np.percentile(inliers, 95),
                  inliers.max()))
        print("  angular error (inlier mean): %.3f deg  (f=%.1f px, "
              "1 px=%.4f deg)" % (inliers.mean() * deg_per_px, f, deg_per_px))
    print("================================================================")

    if best is not None:
        vis = best[1]
        cv2.putText(vis, "edge-align median %.1f px" % np.median(stats),
                    (20, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 3)
        out_dir = os.path.dirname(os.path.abspath(os.path.expanduser(args.out_vis)))
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        cv2.imwrite(os.path.expanduser(args.out_vis), vis)
        print("visualization: %s  (green=image edges, red=projected <3px, "
              "magenta=larger)" % args.out_vis)
    return 0


if __name__ == "__main__":
    sys.exit(main())
