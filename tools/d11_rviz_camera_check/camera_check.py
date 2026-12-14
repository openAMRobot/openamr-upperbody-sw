#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""RC2-D11 camera check in simulation: do camera_info (intrinsics) and TF (extrinsics) say where Gazebo renders a point?

For each camera, against a running Build 1 scene (build1.launch.py, any profile with extra_sensors:=true):
  1. read camera_info (K, frame) and one image;
  2. choose five pixels (the centre and four points at 30 % of the width and height from it) and put each at depth D on its
     ray through K, in the camera's optical frame;
  3. carry the point into the Gazebo world with TF (base_footprint -> optical frame, robot_state_publisher) and the ground
     truth pose of base_footprint (/build1/ground_truth/odom, Gazebo's own pose of the robot);
  4. spawn a small unlit magenta sphere there (no collision, no shadow), wait for new images, and take the centroid of the pixels
     that changed against the image before the spawn and have the sphere's colour;
  5. report the distance in pixels between the chosen pixel and the rendered centroid, and save an overlay.
A point hidden behind the robot or outside the image is reported as such, never as an error of 0.

The centroid of a sphere's image is not exactly the projection of its centre off the optical axis; with radius 0.02 D the
difference is below 0.1 px for these points (computed in the report, column `sphere_bias_px`).

Usage (in the scene's ROS domain and Gazebo partition):
  python3 camera_check.py --out DIR [--world build1] [--depth base_camera=0.8 ...]
Simulation only. Reads the scene; the only thing it writes into it is the temporary sphere, which it removes.
"""

import argparse
import json
import math
import pathlib
import subprocess
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

CAMERAS = {   # key: (image topic, camera_info topic, depth of the points in m)
    "base_camera": ("/base_camera/rgbd/image", "/base_camera/rgbd/camera_info", 0.8),
    "head_camera": ("/head_camera/rgbd/image", "/head_camera/rgbd/camera_info", 0.8),
    "left_wrist_camera": ("/left_wrist_camera/image", "/left_wrist_camera/camera_info", 0.25),
    "right_wrist_camera": ("/right_wrist_camera/image", "/right_wrist_camera/camera_info", 0.25),
}
OFFSETS = [(0.0, 0.0), (-0.3, -0.3), (0.3, -0.3), (-0.3, 0.3), (0.3, 0.3)]   # fractions of width and height from the centre
RADIUS_PER_M = 0.02
CHANGED = 40          # a pixel changed when one channel differs by more than this (0-255)
MIN_PIXELS = 4


def quat_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def to_rgb(msg: Image) -> np.ndarray:
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if msg.encoding in ("rgb8", "bgr8"):
        image = data.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return image[..., ::-1].copy() if msg.encoding == "bgr8" else image.copy()
    if msg.encoding in ("rgba8", "bgra8"):
        image = data.reshape(msg.height, msg.step)[:, :msg.width * 4].reshape(msg.height, msg.width, 4)[..., :3]
        return image[..., ::-1].copy() if msg.encoding == "bgra8" else image.copy()
    raise ValueError(f"encoding {msg.encoding} not handled")


def sphere_bias_px(fx, cx_off_px, depth, radius):
    """Offset in pixels of the centroid of a sphere's (elliptical) image from the projection of its centre, along the radial
    direction, to first order: f * tan(theta) * (r / d)^2 for a centre at angle theta off the axis."""
    return abs(cx_off_px) * (radius / depth) ** 2


class Check(Node):
    def __init__(self):
        super().__init__("d11_camera_check", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.images, self.infos, self.counts, self.odom = {}, {}, {}, None
        for key, (image, info, _) in CAMERAS.items():
            self.counts[key] = 0
            self.create_subscription(Image, image, lambda m, k=key: self._image(k, m), qos_profile_sensor_data)
            self.create_subscription(CameraInfo, info, lambda m, k=key: self.infos.__setitem__(k, m), qos_profile_sensor_data)
        self.create_subscription(Odometry, "/build1/ground_truth/odom", lambda m: setattr(self, "odom", m), 10)

    def _image(self, key, msg):
        self.images[key] = msg
        self.counts[key] += 1

    def spin_until(self, condition, timeout_s):
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if condition():
                return True
        return False

    def fresh_image(self, key, frames=3, timeout_s=90.0):
        start = self.counts[key]
        if not self.spin_until(lambda: self.counts[key] >= start + frames, timeout_s):
            raise TimeoutError(f"{key}: no new image in {timeout_s} s")
        return self.images[key]


def gz_service(args, world, service, reqtype, reptype, request):
    command = ["gz", "service", "-s", f"/world/{world}/{service}", "--reqtype", reqtype, "--reptype", reptype,
               "--timeout", "10000", "--req", request]
    result = subprocess.run(command, capture_output=True, text=True, timeout=60)
    return result.returncode, result.stdout.strip() + result.stderr.strip()


def sphere_sdf(name, xyz, radius):
    return (f'<sdf version="1.9"><model name="{name}"><static>true</static><pose>{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f} 0 0 0</pose>'
            f'<link name="l"><visual name="v"><cast_shadows>false</cast_shadows><geometry><sphere><radius>{radius:.5f}</radius>'
            '</sphere></geometry><material><ambient>1 0 1 1</ambient><diffuse>1 0 1 1</diffuse><emissive>1 0 1 1</emissive>'
            '</material></visual></link></model></sdf>')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", required=True, type=pathlib.Path)
    parser.add_argument("--world", default="build1")
    parser.add_argument("--cameras", nargs="*", default=list(CAMERAS))
    options = parser.parse_args()
    options.out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Check()
    report = {"cameras": {}, "method": __doc__.split("\n\n")[1], "offsets": OFFSETS, "changed_threshold": CHANGED}
    try:
        if not node.spin_until(lambda: node.odom is not None and all(k in node.infos and k in node.images for k in options.cameras), 180):
            missing = [k for k in options.cameras if k not in node.infos or k not in node.images]
            raise TimeoutError(f"no camera_info or image from {missing}, or no ground truth odometry")
        from PIL import Image as PILImage, ImageDraw
        for key in options.cameras:
            info = node.infos[key]
            fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
            frame = info.header.frame_id
            depth = CAMERAS[key][2]
            radius = RADIUS_PER_M * depth
            node.spin_until(lambda: node.tf.can_transform("base_footprint", frame, rclpy.time.Time()), 30)
            t = node.tf.lookup_transform("base_footprint", frame, rclpy.time.Time()).transform
            r_bc, p_bc = quat_matrix(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w), np.array([t.translation.x, t.translation.y, t.translation.z])
            pose = node.odom.pose.pose
            o = pose.orientation
            r_wb, p_wb = quat_matrix(o.x, o.y, o.z, o.w), np.array([pose.position.x, pose.position.y, pose.position.z])
            camera = {"frame_id": frame, "width": info.width, "height": info.height, "K": list(info.k), "D": list(info.d),
                      "distortion_model": info.distortion_model, "depth_m": depth, "sphere_radius_m": radius,
                      "tf_base_footprint_to_optical": {"xyz": p_bc.tolist(), "R": r_bc.tolist()},
                      "ground_truth_base_footprint": {"xyz": p_wb.tolist(), "R": r_wb.tolist(), "frame": node.odom.header.frame_id},
                      "points": []}
            before = to_rgb(node.fresh_image(key))
            overlay = PILImage.fromarray(before.copy())
            draw = ImageDraw.Draw(overlay)
            for index, (du, dv) in enumerate(OFFSETS):
                u, v = cx + du * info.width, cy + dv * info.height
                p_cam = depth * np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
                p_world = r_wb @ (r_bc @ p_cam + p_bc) + p_wb
                name = f"d11_probe_{key}_{index}"
                rc, text = gz_service(options, options.world, "create", "gz.msgs.EntityFactory", "gz.msgs.Boolean",
                                      f'sdf: {json.dumps(sphere_sdf(name, p_world, radius))}')
                point = {"index": index, "pixel_expected": [u, v], "p_optical_m": p_cam.tolist(), "p_world_m": p_world.tolist(),
                         "create": [rc, text]}
                try:
                    after = to_rgb(node.fresh_image(key, frames=4))
                    # changed AND the sphere's colour: other pixels can change between two frames (seen once on the head camera)
                    changed = (np.abs(after.astype(int) - before.astype(int)).max(axis=2) > CHANGED) & \
                              (after[..., 0] > 150) & (after[..., 1] < 90) & (after[..., 2] > 150)
                    ys, xs = np.nonzero(changed)
                    point["changed_pixels"] = int(len(xs))
                    if len(xs) < MIN_PIXELS:
                        point["result"] = "NOT SEEN (hidden or outside the image)"
                    else:
                        mu, mv = float(xs.mean()) + 0.5, float(ys.mean()) + 0.5   # pixel centres; K uses the corner convention
                        point.update(pixel_rendered=[mu, mv], error_px=math.hypot(mu - u, mv - v),
                                     sphere_bias_px=sphere_bias_px(fx, math.hypot(u - cx, v - cy), depth, radius), result="seen")
                        draw.ellipse([mu - 4, mv - 4, mu + 4, mv + 4], outline=(0, 255, 0))
                    draw.line([u - 8, v, u + 8, v], fill=(255, 255, 0)); draw.line([u, v - 8, u, v + 8], fill=(255, 255, 0))
                    PILImage.fromarray(after).save(options.out / f"{key}_point{index}.png")
                finally:
                    point["remove"] = gz_service(options, options.world, "remove", "gz.msgs.Entity", "gz.msgs.Boolean",
                                                 f'name: "{name}" type: MODEL')
                    node.fresh_image(key, frames=3)
                camera["points"].append(point)
            seen = [p["error_px"] for p in camera["points"] if "error_px" in p]
            camera["summary"] = {"seen": len(seen), "of": len(OFFSETS), "max_error_px": max(seen) if seen else None,
                                 "mean_error_px": float(np.mean(seen)) if seen else None}
            overlay.save(options.out / f"{key}_overlay.png")
            report["cameras"][key] = camera
            print(key, json.dumps(camera["summary"]), flush=True)
    finally:
        (options.out / "camera_check.json").write_text(json.dumps(report, indent=1))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
