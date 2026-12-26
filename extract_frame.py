#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Extract one synchronized (image, point cloud) pair from a ROS 1 bag.

Saves ``image.jpg``, ``cloud.npy`` and ``meta.json`` into an output directory
that can be opened directly by ``interactive_calib.py --offline-dir``.

Requires ROS 1 Python packages (``rosbag``, ``cv_bridge``, ``sensor_msgs``),
e.g. run with the system Python of a ROS Noetic installation.

Examples::

    # pick the best-synchronized pair automatically
    python3 extract_frame.py --bag my.bag

    # pick the pair closest to 5 s after the beginning of the bag
    python3 extract_frame.py --bag my.bag --time 5.0

    # use custom topics / output directory
    python3 extract_frame.py --bag my.bag \\
        --image-topic /usb_cam0/image_raw --cloud-topic /point_cloud_raw \\
        --out frame
"""
import argparse
from bisect import bisect_left
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def _closest_sorted(ordered, target):
    """Return the timestamp closest to ``target`` from sorted timestamps."""
    if not ordered:
        return None
    pos = bisect_left(ordered, float(target))
    candidates = []
    if pos < len(ordered):
        candidates.append(ordered[pos])
    if pos > 0:
        candidates.append(ordered[pos - 1])
    return min(candidates, key=lambda value: abs(value - target))


def closest_timestamp(times, target):
    """Return the timestamp closest to ``target`` from a non-empty sequence."""
    return _closest_sorted(sorted(float(t) for t in times), target)


def select_closest_pair(image_times, cloud_times):
    """Select the globally closest image/cloud timestamp pair.

    Returns ``(image_time, cloud_time, abs_time_difference)``, or ``None``
    when either input is empty. Timestamps are normalized to seconds.
    """
    images = sorted(float(t) for t in image_times)
    clouds = sorted(float(t) for t in cloud_times)
    if not images or not clouds:
        return None

    best = None
    if len(images) <= len(clouds):
        for image_t in images:
            cloud_t = _closest_sorted(clouds, image_t)
            candidate = (image_t, cloud_t, abs(cloud_t - image_t))
            if best is None or candidate[2] < best[2]:
                best = candidate
    else:
        for cloud_t in clouds:
            image_t = _closest_sorted(images, cloud_t)
            candidate = (image_t, cloud_t, abs(cloud_t - image_t))
            if best is None or candidate[2] < best[2]:
                best = candidate
    return best


def build_parser():
    ap = argparse.ArgumentParser(
        description="Extract one synchronized image + point cloud from a ROS 1 "
                    "bag for interactive extrinsic calibration.")
    ap.add_argument("--bag", required=True, help="input rosbag file")
    ap.add_argument("--time", type=float, default=None,
                    help="target time (seconds from the start of the bag); "
                         "if omitted, automatically pick the best-synchronized "
                         "image/cloud pair")
    ap.add_argument("--out", default=os.path.join(HERE, "frame"),
                    help="output directory (default: ./frame next to this "
                         "script)")
    ap.add_argument("--image-topic", default="/usb_cam0/image_raw",
                    help="camera image topic")
    ap.add_argument("--cloud-topic", default="/point_cloud_raw",
                    help="PointCloud2 topic")
    return ap


def main():
    args = build_parser().parse_args()

    # Import ROS modules lazily so --help works on machines without ROS.
    import cv2
    import rosbag
    import sensor_msgs.point_cloud2 as pc2
    from cv_bridge import CvBridge

    bag_path = os.path.expanduser(args.bag)
    out_dir = os.path.expanduser(args.out)
    os.makedirs(out_dir, exist_ok=True)

    if not os.path.isfile(bag_path):
        print("Bag not found: %s" % bag_path)
        return 1

    bridge = CvBridge()
    print("bag : %s" % bag_path)
    bag = rosbag.Bag(bag_path, "r")
    try:
        start = bag.get_start_time()
        dur = bag.get_end_time() - start
        target = (start + args.time) if args.time is not None else None
        print("duration: %.1f s   start: %.1f" % (dur, start))
        if target is not None:
            print("target time: %.1f s" % (target - start))
        else:
            print("target time: auto (best-synchronized pair)")

        image_times = []
        cloud_times = []

        for topic, msg, t in bag.read_messages(
                topics=[args.image_topic, args.cloud_topic]):
            t = t.to_sec()
            if topic == args.image_topic:
                image_times.append(t)
            else:
                cloud_times.append(t)

        n_img = len(image_times)
        n_cloud = len(cloud_times)
        print("images: %d   clouds: %d" % (n_img, n_cloud))

        if not image_times or not cloud_times:
            print("No image or cloud messages found on the requested topics.")
            return 1

        if target is not None:
            img_t = closest_timestamp(image_times, target)
            cloud_t = closest_timestamp(cloud_times, target)
        else:
            img_t, cloud_t, _ = select_closest_pair(image_times, cloud_times)
        diff = abs(img_t - cloud_t)

        # A second pass loads only the two selected messages. This keeps the
        # global timestamp search exact without keeping a whole bag in RAM.
        img_msg = cloud_msg = None
        for topic, msg, t in bag.read_messages(
                topics=[args.image_topic, args.cloud_topic]):
            timestamp = t.to_sec()
            if (img_msg is None and topic == args.image_topic and
                    abs(timestamp - img_t) <= 1e-9):
                img_msg = msg
            if (cloud_msg is None and topic == args.cloud_topic and
                    abs(timestamp - cloud_t) <= 1e-9):
                cloud_msg = msg
            if img_msg is not None and cloud_msg is not None:
                break
    finally:
        bag.close()

    if img_msg is None or cloud_msg is None:
        print("Could not load the selected image + point cloud pair.")
        return 1

    print("selected: image t=%.3f s   cloud t=%.3f s   dt=%.0f ms" % (
        img_t - start, cloud_t - start, diff * 1000.0))

    img = bridge.imgmsg_to_cv2(img_msg, "bgr8")
    img_path = os.path.join(out_dir, "image.jpg")
    cv2.imwrite(img_path, img)
    print("image %dx%d -> %s" % (img.shape[1], img.shape[0], img_path))

    pts = np.array(list(pc2.read_points(
        cloud_msg, field_names=("x", "y", "z"), skip_nans=True)),
        dtype=np.float32)
    cloud_path = os.path.join(out_dir, "cloud.npy")
    np.save(cloud_path, pts)
    print("cloud %s -> %s" % (pts.shape, cloud_path))

    meta = {
        "image_path": os.path.abspath(img_path),
        "cloud_path": os.path.abspath(cloud_path),
        "image_time": img_t,
        "cloud_time": cloud_t,
        "diff_ms": diff * 1000.0,
        "frame_id": cloud_msg.header.frame_id,
        "image_w": int(img.shape[1]),
        "image_h": int(img.shape[0]),
        "n_points": int(pts.shape[0]),
    }
    meta_path = os.path.join(out_dir, "meta.json")
    with open(meta_path, "w") as f:
        json.dump(meta, f, indent=2)
    print("meta -> %s" % meta_path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
