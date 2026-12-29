#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""相机外参标定工具（上车系 -> 相机系，PnP 求解）。

原理：相机固连在上车，外参与回转角无关。采集若干组静止姿态下的
关节角 + 图像上铲斗关键点像素标注，用 FK 生成上车系 3D 物点，
cv2.solvePnP 求解 R, t，使 p_cam = R @ p_up + t。

标注 JSON 格式（列表，建议 >= 3 个姿态、每姿态 >= 4 个关键点）：
[
  {
    "boom_deg": 30.0, "arm_deg": -60.0, "bucket_deg": -20.0,
    "image": "可选，备注用图片路径",
    "points": {
      "hinge":       [u, v],
      "tooth":       [u, v],
      "tooth_left":  [u, v],
      "tooth_right": [u, v],
      "rear_left":   [u, v],
      "rear_right":  [u, v]
    }
  }, ...
]

注意：tooth / tooth_left / tooth_right 三点共线，不能只标这三个；
至少包含 hinge 或 rear_* 之一，推荐每姿态标满 6 点。

用法：
  python3 calibrate_extrinsics.py --annotations ann.json \
      --config ../config/bucket_fill_vision.yaml [--output extrinsics.yaml]
内参默认从 config 的 camera 节读取（fx/fy/cx/cy/distortion），
也可用 --fx --fy --cx --cy 覆盖。输出可直接粘回 config 的 camera 节。
"""

import argparse
import json
import os
import sys

import numpy as np

# 支持不经 catkin 安装直接运行本脚本。
_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
if os.path.isdir(_SRC) and _SRC not in sys.path:
    sys.path.insert(0, _SRC)

from bucket_fill_vision.geometry import (  # noqa: E402
    BucketGeometry,
    LinkGeometry,
    bucket_keypoints_upper,
)

# 可标注的物理关键点（mouth_center/interior 是虚拟点，不可标注）。
POINT_NAMES = ("hinge", "tooth", "tooth_left", "tooth_right",
               "rear_left", "rear_right")


def load_config(path):
    import yaml  # ROS 环境自带 PyYAML

    with open(path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    link = LinkGeometry(**(data.get("link") or {}))
    bucket = BucketGeometry(**(data.get("bucket") or {}))
    camera = data.get("camera") or {}
    return link, bucket, camera


def collect_correspondences(samples, link, bucket):
    """展开标注为 (物点 Nx3 上车系, 像素 Nx2)。"""
    obj_points = []
    img_points = []
    labels = []
    for index, sample in enumerate(samples):
        joints = [float(sample[k]) for k in ("boom_deg", "arm_deg", "bucket_deg")]
        if not all(np.isfinite(joints)):
            raise ValueError("sample %d: non-finite joint angles" % index)
        keypoints = bucket_keypoints_upper(link, bucket, *joints)
        points = sample.get("points") or {}
        valid = [name for name in POINT_NAMES if name in points]
        if len(valid) < 4:
            raise ValueError(
                "sample %d: need >= 4 annotated keypoints, got %d" % (index, len(valid))
            )
        for name in valid:
            pixel = np.asarray(points[name], dtype=np.float64)
            if pixel.shape != (2,) or not all(np.isfinite(pixel)):
                raise ValueError("sample %d point %s: bad pixel %r" % (index, name, points[name]))
            obj_points.append(keypoints[name])
            img_points.append(pixel)
            labels.append((index, name))
    return (
        np.asarray(obj_points, dtype=np.float64),
        np.asarray(img_points, dtype=np.float64),
        labels,
    )


def solve_extrinsics(obj_points, img_points, camera_matrix, distortion):
    import cv2

    if len(obj_points) < 4:
        raise ValueError("need >= 4 correspondences in total")
    obj = obj_points.reshape(-1, 1, 3)
    img = img_points.reshape(-1, 1, 2)
    ok, rvec, tvec = cv2.solvePnP(
        obj, img, camera_matrix, distortion, flags=cv2.SOLVEPNP_EPNP
    )
    if not ok:
        raise RuntimeError("solvePnP (EPNP) failed")
    ok, rvec, tvec = cv2.solvePnP(
        obj, img, camera_matrix, distortion,
        rvec=rvec, tvec=tvec, useExtrinsicGuess=True,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )
    if not ok:
        raise RuntimeError("solvePnP (ITERATIVE refine) failed")
    rotation, _ = cv2.Rodrigues(rvec)
    return rotation, tvec.reshape(3)


def reprojection_errors(obj_points, img_points, rotation, translation,
                        camera_matrix, distortion):
    import cv2

    rvec, _ = cv2.Rodrigues(rotation)
    projected, _ = cv2.projectPoints(
        obj_points.reshape(-1, 1, 3), rvec, translation.reshape(3, 1),
        camera_matrix, distortion,
    )
    projected = projected.reshape(-1, 2)
    return np.linalg.norm(projected - img_points, axis=1)


def format_yaml_snippet(camera, rotation, translation):
    lines = ["camera:"]
    for key in ("fx", "fy", "cx", "cy"):
        lines.append("  %s: %.6f" % (key, float(camera[key])))
    lines.append("  rotation: [%s]" % ", ".join("%.8f" % v for v in rotation.reshape(9)))
    lines.append("  translation: [%s]" % ", ".join("%.6f" % v for v in translation))
    dist = list(camera.get("distortion") or [0.0] * 5)
    lines.append("  distortion: [%s]" % ", ".join("%.6f" % float(v) for v in dist))
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--annotations", required=True, help="标注 JSON 路径")
    parser.add_argument("--config", required=True,
                        help="bucket_fill_vision.yaml（读取 link/bucket/camera 内参）")
    parser.add_argument("--fx", type=float, default=None)
    parser.add_argument("--fy", type=float, default=None)
    parser.add_argument("--cx", type=float, default=None)
    parser.add_argument("--cy", type=float, default=None)
    parser.add_argument("--output", default="", help="结果 yaml 输出路径（缺省仅打印）")
    args = parser.parse_args()

    link, bucket, camera = load_config(args.config)
    for key in ("fx", "fy", "cx", "cy"):
        override = getattr(args, key)
        if override is not None:
            camera[key] = override
    if float(camera.get("fx", 0.0)) <= 0.0 or float(camera.get("fy", 0.0)) <= 0.0:
        parser.error("内参未标定：请先在 config 的 camera 节填入 fx/fy/cx/cy 或用命令行覆盖")

    camera_matrix = np.array(
        [[camera["fx"], 0.0, camera["cx"]],
         [0.0, camera["fy"], camera["cy"]],
         [0.0, 0.0, 1.0]], dtype=np.float64,
    )
    distortion = np.asarray(
        list(camera.get("distortion") or [0.0] * 5), dtype=np.float64
    ).reshape(-1)

    with open(args.annotations, "r", encoding="utf-8") as handle:
        samples = json.load(handle)
    if not isinstance(samples, list) or not samples:
        parser.error("标注文件必须是非空 JSON 列表")

    obj_points, img_points, labels = collect_correspondences(samples, link, bucket)
    rotation, translation = solve_extrinsics(
        obj_points, img_points, camera_matrix, distortion
    )
    errors = reprojection_errors(
        obj_points, img_points, rotation, translation, camera_matrix, distortion
    )

    print("样本数: %d，对应点数: %d" % (len(samples), len(obj_points)))
    print("重投影误差(px): mean=%.3f  max=%.3f" % (errors.mean(), errors.max()))
    worst = int(np.argmax(errors))
    print("最大误差点: sample %d / %s (%.3f px)"
          % (labels[worst][0], labels[worst][1], errors[worst]))
    if errors.mean() > 5.0:
        print("警告: 平均重投影误差 > 5px，请检查标注质量/内参/铲斗尺寸参数")
    camera_center = rotation.T @ (-translation)
    print("相机在上车系位置(m): [%s]" % ", ".join("%.3f" % v for v in camera_center))
    snippet = format_yaml_snippet(camera, rotation, translation)
    print("\n# 粘贴到 config/bucket_fill_vision.yaml 覆盖 camera 节：")
    print(snippet)
    if args.output:
        with open(args.output, "w", encoding="utf-8") as handle:
            handle.write(snippet + "\n")
        print("\n已写入 %s" % args.output)


if __name__ == "__main__":
    main()