#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Interactive LiDAR-camera extrinsic calibration.

Projects a LiDAR point cloud into a camera image and lets you adjust the
lidar->camera extrinsic (and optionally the distortion coefficients) with the
keyboard in real time.  The projected points are colored by depth (near = red,
far = blue); align them with the corresponding objects in the image, then
press ``Esc`` to print the resulting ``manual_T``.

Two modes
---------
Offline (recommended)::

    python3 interactive_calib.py --offline-dir frame

  Reads ``image.jpg`` and ``cloud.npy`` produced by ``extract_frame.py``.
  No ROS dependency.

Online (ROS 1)::

    python3 interactive_calib.py --image-topic /usb_cam0/image_raw \\
        --point-topic /point_cloud_raw

  Subscribes to live topics (or a bag played with ``rosbag play``).

Controls
--------
  A / D          camera X translation   (coarse 0.02 m / fine 0.005 m)
  Q / E          camera Y translation
  W / S          camera Z translation
  Left / Right   yaw   (around Z)       (coarse 0.5 deg / fine 0.1 deg)
  Up / Down      pitch (around Y)
  Z / C          roll  (around X)
  P              cycle point size (0 = single pixel, 1..4 = larger dots)
  1..5           select distortion coefficient (k1,k2,k3,k4; plumb_bob: k1,k2,p1,p2,k3)
  [ / ]          decrease / increase the selected distortion coefficient
  0              reset distortion coefficients
  + / - / =      toggle coarse / fine step
  R              reset all corrections (translation, rotation, distortion)
  Esc            quit and print the resulting manual_T

The printed ``manual_T`` is ``[tx, ty, tz, qx, qy, qz, qw]`` with the
lidar->camera convention ``p_cam = R * p_lidar + t``.
"""
import argparse
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from calib import (  # noqa: E402
    euler_matrix,
    load_calib,
    pose_vector_to_matrix,
    project_points,
    quaternion_from_matrix,
)

DIST_NAMES = {
    "equidistant": ["k1", "k2", "k3", "k4"],
    "plumb_bob": ["k1", "k2", "p1", "p2", "k3"],
}


def parse_vector(s):
    """Parse ``"[1, 2, 3]"`` or ``"1 2 3"`` into a list of floats."""
    if s is None:
        return None
    if isinstance(s, (list, tuple, np.ndarray)):
        return [float(x) for x in s]
    text = str(s).strip().strip("[]").replace(",", " ")
    if not text.strip():
        return None
    return [float(x) for x in text.split()]


class InteractiveCalib(object):
    def __init__(self, args):
        self.args = args
        calib_path = os.path.expanduser(args.calib_json)
        if not os.path.isfile(calib_path):
            raise FileNotFoundError(
                "calib json not found: %s\n"
                "Copy calib.example.json to calib.json and fill in your "
                "intrinsics/extrinsic, or pass --calib-json." % calib_path)

        calib = load_calib(calib_path)
        self.camera_matrix = calib["camera_matrix"]
        self.dist_coeffs = calib["dist_coeffs"]
        self.dist_model = calib.get("camera_model", "plumb_bob")
        print("[calib] distortion model: %s" % self.dist_model)

        # Keep the complete coefficient vector for the model:
        #   equidistant -> 4 values, plumb_bob -> 5 values (k1,k2,p1,p2,k3)
        n_dist = 4 if self.dist_model == "equidistant" else 5
        self.dist_k = [float(v) for v in np.asarray(self.dist_coeffs).ravel()]
        self.dist_k = (self.dist_k + [0.0] * n_dist)[:n_dist]
        self.dist_k0 = list(self.dist_k)
        self.k_sel = 0

        if getattr(args, "dist_k", None):
            k = parse_vector(args.dist_k)
            if k is not None:
                k = (k + [0.0] * n_dist)[:n_dist]
                self.dist_k = k
                self.dist_k0 = list(self.dist_k)
                print("[calib] initial distortion from --dist-k: %s" %
                      [round(v, 6) for v in self.dist_k])

        mt = parse_vector(args.manual_t)
        if mt and len(mt) == 7:
            self.base_T = pose_vector_to_matrix(mt)
            print("[calib] base extrinsic from --manual-t: %s" % mt)
        else:
            # calib.json stores T_lidar_camera in lidar->camera convention.
            self.base_T = calib["T_lidar_camera"]
            print("[calib] base extrinsic: T_lidar_camera from calib.json")

        # Optional: lock rotation to the ideal forward-facing level mounting
        # (R_x(90 deg) in the LiDAR frame) and adjust translation only.
        self.fix_rotation = bool(getattr(args, "fix_rotation", False))
        if self.fix_rotation:
            Rx = euler_matrix(math.radians(90.0), 0.0, 0.0)[:3, :3]
            cam_pos = -self.base_T[:3, :3].T.dot(self.base_T[:3, 3])
            self.base_T = self.base_T.copy()
            self.base_T[:3, :3] = Rx
            self.base_T[:3, 3] = -Rx.dot(cam_pos)
            print("[calib] rotation locked to R_x(90 deg); translation only")
            print("[calib] camera position kept: X=%+.3f Y=%+.3f Z=%+.3f" %
                  (cam_pos[0], cam_pos[1], cam_pos[2]))

        self.max_depth = args.max_depth
        self.view_w = args.view_width
        self.point_size = args.point_size
        self.point_opts = [0, 1, 2, 3, 4]
        self.corr_t = np.zeros(3)
        self.corr_rpy = np.zeros(3)
        self.fine = False
        self.dirty = True

        self.latest_image = None
        self.latest_cloud = None
        self.bridge = None

        if args.offline_dir:
            d = os.path.expanduser(args.offline_dir)
            img_path = os.path.join(d, "image.jpg")
            cloud_path = os.path.join(d, "cloud.npy")
            self.latest_image = cv2.imread(img_path)
            if self.latest_image is None:
                raise FileNotFoundError(img_path)
            self.latest_cloud = np.load(cloud_path).astype(np.float32).reshape(-1, 3)
            print("[calib] offline frame: %dx%d, %d cloud points" % (
                self.latest_image.shape[1], self.latest_image.shape[0],
                self.latest_cloud.shape[0]))
        else:
            # Online mode; ROS is imported lazily so offline mode needs no ROS.
            import rospy
            from cv_bridge import CvBridge
            from sensor_msgs.msg import Image, PointCloud2
            self.bridge = CvBridge()
            rospy.init_node("interactive_calib")
            rospy.Subscriber(args.point_topic, PointCloud2, self._cloud_cb,
                             queue_size=1)
            rospy.Subscriber(args.image_topic, Image, self._image_cb,
                             queue_size=1)
            print("[calib] online mode: subscribing %s + %s" % (
                args.image_topic, args.point_topic))

    # ------------------------------------------------------------- ROS input
    def _image_cb(self, msg):
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.dirty = True
        except Exception as exc:  # pragma: no cover - depends on ROS runtime
            import rospy
            rospy.logwarn_throttle(5.0, "image conversion failed: %s" % exc)

    def _cloud_cb(self, msg):
        import sensor_msgs.point_cloud2 as pc2
        try:
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            xyz = raw.reshape(-1, msg.point_step)[:, 0:12]
            self.latest_cloud = xyz.view(np.float32).reshape(-1, 3).copy()
        except (ValueError, AttributeError):
            self.latest_cloud = np.array(list(pc2.read_points(
                msg, field_names=("x", "y", "z"), skip_nans=True)),
                dtype=np.float32).reshape(-1, 3)
        self.dirty = True

    # ------------------------------------------------------------ projection
    def current_T(self):
        """T = correction * base_T, both in lidar->camera convention."""
        R = euler_matrix(*self.corr_rpy)[:3, :3]
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = self.corr_t
        return T.dot(self.base_T)

    def render(self):
        if self.latest_image is None or self.latest_cloud is None:
            return None
        h, w = self.latest_image.shape[:2]
        scale = float(self.view_w) / float(w)
        disp_h = int(round(h * scale))
        disp = cv2.resize(self.latest_image, (self.view_w, disp_h))

        # Scale intrinsics to the displayed image size.
        K = self.camera_matrix.copy()
        K[0, 0] *= scale
        K[0, 2] *= scale
        K[1, 1] *= scale
        K[1, 2] *= scale

        T = self.current_T()
        cam_pts = self.latest_cloud.dot(T[:3, :3].T) + T[:3, 3]
        valid = cam_pts[:, 2] > 0
        n_total = 0
        if np.any(valid):
            cam_pts = cam_pts[valid]
            img_pts = project_points(cam_pts, K, self.dist_k, self.dist_model)
            in_img = ((img_pts[:, 0] >= 0) & (img_pts[:, 0] < self.view_w - 1) &
                      (img_pts[:, 1] >= 0) & (img_pts[:, 1] < disp_h - 1))
            if np.any(in_img):
                n_total = int(np.sum(in_img))
                px = img_pts[in_img, 0].astype(np.int32)
                py = img_pts[in_img, 1].astype(np.int32)
                z = cam_pts[in_img, 2]
                norm = np.clip(z / self.max_depth, 0.0, 1.0)
                r = (255 * (1 - norm)).astype(int)
                b = (255 * norm).astype(int)
                if self.point_size < 1:
                    disp[py, px, 0] = b
                    disp[py, px, 2] = r
                else:
                    for xi, yi, ri, bi in zip(px, py, r, b):
                        cv2.circle(disp, (int(xi), int(yi)), self.point_size,
                                   (int(bi), 0, int(ri)), -1)

        cv2.putText(disp,
                    "tx=%+.3f ty=%+.3f tz=%+.3f" %
                    (self.corr_t[0], self.corr_t[1], self.corr_t[2]),
                    (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        r2, p2, y2 = np.degrees(self.corr_rpy)
        if self.fix_rotation:
            cv2.putText(disp, "ROT LOCKED: R_x(90)  (translation only)",
                        (20, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (0, 128, 255), 2)
        else:
            cv2.putText(disp,
                        "roll=%+.2f pitch=%+.2f yaw=%+.2f deg" % (r2, p2, y2),
                        (20, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                        (0, 255, 255), 2)
        cv2.putText(disp,
                    "pt=%d  step:%s  %d pts" %
                    (self.point_size, "FINE" if self.fine else "COARSE", n_total),
                    (20, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (255, 255, 255), 1)

        names = DIST_NAMES.get(self.dist_model,
                               ["k1", "k2", "k3", "k4", "k5"])
        items = []
        for i in range(len(self.dist_k)):
            name = names[i] if i < len(names) else "k%d" % (i + 1)
            item = "%s=%+.4f" % (name, self.dist_k[i])
            if i == self.k_sel:
                item = "[" + item + "]"
            items.append(item)
        cv2.putText(disp, " ".join(items), (20, 132),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
        return disp

    # --------------------------------------------------------------- controls
    def _step_t(self):
        return 0.02 if not self.fine else 0.005

    def _step_deg(self):
        return math.radians(0.5 if not self.fine else 0.1)

    def handle_key(self, k):
        st = self._step_t()
        sd = self._step_deg()
        # When rotation is locked, ignore arrow keys and Z/C.
        if self.fix_rotation and k in (81, 82, 83, 84, ord("z"), ord("c")):
            return
        if k == ord("a"):
            self.corr_t[0] -= st
        elif k == ord("d"):
            self.corr_t[0] += st
        elif k == ord("q"):
            self.corr_t[1] -= st
        elif k == ord("e"):
            self.corr_t[1] += st
        elif k == ord("w"):
            self.corr_t[2] += st
        elif k == ord("s"):
            self.corr_t[2] -= st
        elif k == 81:   # Left arrow  -> yaw -
            self.corr_rpy[2] -= sd
        elif k == 83:   # Right arrow -> yaw +
            self.corr_rpy[2] += sd
        elif k == 82:   # Up arrow    -> pitch -
            self.corr_rpy[1] -= sd
        elif k == 84:   # Down arrow  -> pitch +
            self.corr_rpy[1] += sd
        elif k == ord("z"):
            self.corr_rpy[0] -= sd   # roll
        elif k == ord("c"):
            self.corr_rpy[0] += sd
        elif k == ord("p"):
            self.point_size = self.point_opts[
                (self.point_opts.index(self.point_size) + 1) %
                len(self.point_opts)]
        elif k in (ord("+"), ord("="), ord("-")):
            self.fine = not self.fine
        elif k in (ord("1"), ord("2"), ord("3"), ord("4"), ord("5")):
            idx = k - ord("1")
            if idx < len(self.dist_k):
                self.k_sel = idx
        elif k == 91:   # '['
            self.dist_k[self.k_sel] -= (0.0005 if self.fine else 0.005)
        elif k == 93:   # ']'
            self.dist_k[self.k_sel] += (0.0005 if self.fine else 0.005)
        elif k == ord("0"):
            self.dist_k = list(self.dist_k0)
        elif k == ord("r"):
            self.corr_t[:] = 0.0
            self.corr_rpy[:] = 0.0
            self.dist_k = list(self.dist_k0)

    # -------------------------------------------------------------------- run
    def run(self):
        if self.args.preview_out:
            img = self.render()
            out = os.path.expanduser(self.args.preview_out)
            if img is not None:
                cv2.imwrite(out, img)
                print("[calib] preview saved to %s" % out)
            self.print_result()
            return

        print("[calib] A/D=X  Q/E=Y  W/S=Z  Left/Right=yaw  Up/Down=pitch "
              "Z/C=roll")
        print("[calib] P=point size  1-5=distortion coeff  [/]=adjust  0=reset "
              "+/-=step  R=reset  Esc=quit")
        while True:
            if self.args.offline_dir is None:
                import rospy
                if rospy.is_shutdown():
                    break
            if self.dirty:
                img = self.render()
                if img is not None:
                    cv2.imshow("Interactive Extrinsic Calibration "
                               "(Esc to quit)", img)
                self.dirty = False
            k = cv2.waitKey(30) & 0xFF
            if k == 27:          # Esc only ('q' is a translate key)
                break
            if k != 255:
                self.handle_key(k)
                self.dirty = True
            if self.args.offline_dir is None:
                import rospy
                rospy.sleep(0.02)
            else:
                cv2.waitKey(1)
        cv2.destroyAllWindows()
        self.print_result()

    def print_result(self):
        T = self.current_T()
        tx, ty, tz = T[:3, 3]
        q = quaternion_from_matrix(T)
        manual_t = [round(float(tx), 4), round(float(ty), 4),
                    round(float(tz), 4), round(float(q[0]), 6),
                    round(float(q[1]), 6), round(float(q[2]), 6),
                    round(float(q[3]), 6)]
        print("\n======================================================")
        print("manual_T (lidar -> camera, paste into your launch/config):")
        print("  [%s]" % ", ".join(str(v) for v in manual_t))
        print("  correction: t=%s rpy(deg)=%s" % (
            self.corr_t.round(4).tolist(),
            np.degrees(self.corr_rpy).round(3).tolist()))
        if [round(v, 6) for v in self.dist_k] != \
                [round(v, 6) for v in self.dist_k0]:
            names = DIST_NAMES.get(self.dist_model, [])
            labeled = ", ".join(
                "%s=%s" % (names[i] if i < len(names) else "c%d" % i,
                           round(self.dist_k[i], 6))
                for i in range(len(self.dist_k)))
            print("  distortion coeffs: %s" % labeled)
            print("  original distortion: %s" % [round(v, 6)
                                                 for v in self.dist_k0])
        print("======================================================\n")


def build_parser():
    ap = argparse.ArgumentParser(
        description="Interactive LiDAR-camera extrinsic calibration "
                    "(project a point cloud into the camera image and adjust "
                    "the lidar->camera transform with the keyboard).")
    ap.add_argument("--calib-json",
                    default=os.path.join(HERE, "calib.json"),
                    help="camera intrinsics + initial extrinsic "
                         "(default: calib.json next to this script)")
    ap.add_argument("--manual-t", default=None,
                    help="initial extrinsic [tx,ty,tz,qx,qy,qz,qw] "
                         "(default: T_lidar_camera from calib.json)")
    ap.add_argument("--offline-dir", default=None,
                    help="offline mode: directory containing image.jpg and "
                         "cloud.npy (from extract_frame.py)")
    ap.add_argument("--image-topic", default="/usb_cam0/image_raw",
                    help="online mode: camera image topic")
    ap.add_argument("--point-topic", default="/point_cloud_raw",
                    help="online mode: PointCloud2 topic")
    ap.add_argument("--max-depth", type=float, default=20.0,
                    help="depth used to normalize the color map (m)")
    ap.add_argument("--view-width", type=int, default=1280,
                    help="display width in pixels")
    ap.add_argument("--point-size", type=int, default=1,
                    help="projected point size: 0=single pixel, 1=small dot, "
                         "2..4 larger; press P at runtime to cycle")
    ap.add_argument("--dist-k", default=None,
                    help="initial distortion coefficients, comma or space "
                         "separated (equidistant: k1,k2,k3,k4; "
                         "plumb_bob: k1,k2,p1,p2,k3); overrides calib.json")
    ap.add_argument("--fix-rotation", action="store_true",
                    help="lock rotation to ideal level forward mounting "
                         "(R_x(90 deg) in the LiDAR frame), adjust "
                         "translation only")
    ap.add_argument("--preview-out", default=None,
                    help="render one frame to this image file and exit "
                         "(headless / CI use)")
    return ap


def main():
    args = build_parser().parse_args()
    InteractiveCalib(args).run()


if __name__ == "__main__":
    main()
