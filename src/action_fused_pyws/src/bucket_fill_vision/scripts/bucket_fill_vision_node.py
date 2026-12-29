#!/usr/bin/env python3
"""前视相机 + FK 几何引导的挖掘进度识别节点（仅识别，不参与控制）。

图像主路径：数采 camera0_pipeline 的 tee+shmsink 分支 -> shmsrc；
回放路径：image_topic。几何引导：/joints_angle -> 上车系 FK 投影 ROI 与斗口门控。
输出：/bucket_fill_status（周期单调融合充满度 + 档位 + 健康状态）。
"""

import os
import queue
import threading
import time
from typing import Optional, Tuple

import numpy as np
import rospy
from geometry_msgs.msg import Point, Quaternion
from interfaces.msg import BucketFillStatus
from sensor_msgs.msg import Image
from std_msgs.msg import Float64

from bucket_fill_vision.cycle_fusion import CycleFusion, FusionConfig
from bucket_fill_vision.fill_ratio_estimator import (
    EstimatorConfig,
    FillEstimate,
    FillRatioEstimator,
    FillStatus,
)
from bucket_fill_vision.geometry import (
    BucketGeometry,
    BucketProjector,
    CameraModel,
    LinkGeometry,
    tooth_tip_base,
)

try:
    import cv2
except ImportError:
    cv2 = None

try:
    import onnxruntime as ort
except ImportError:
    ort = None

try:
    from cv_bridge import CvBridge
except ImportError:
    CvBridge = None


class BucketFillVisionNode:
    def __init__(self):
        self.status_pub = rospy.Publisher(
            "/bucket_fill_status", BucketFillStatus, queue_size=2
        )
        self.debug_pub = rospy.Publisher(
            "/bucket_fill_vision/debug_image", Image, queue_size=1, latch=False
        )
        self.bridge = CvBridge() if CvBridge is not None else None
        self.frame_queue = queue.Queue(maxsize=1)
        self.record_queue = queue.Queue(maxsize=2)
        self.shutdown = threading.Event()
        self.last_frame_wall = 0.0
        self.frame_seq = 0
        self.status_lock = threading.Lock()
        self.dig_active = False

        # ---- 图像源 ----
        self.source_mode = rospy.get_param("~source_mode", "gstreamer")
        self.image_topic = rospy.get_param("~image_topic", "/camera0/image_raw")
        self.gstreamer_pipeline = rospy.get_param("~gstreamer_pipeline", "")
        self.shm_socket_path = rospy.get_param("~shm_socket_path", "/tmp/cam0_vision")
        self.shm_width = int(rospy.get_param("~shm_width", 1280))
        self.shm_height = int(rospy.get_param("~shm_height", 720))
        self.camera_reconnect_sec = float(rospy.get_param("~camera_reconnect_sec", 2.0))
        self.frame_timeout_sec = float(rospy.get_param("~frame_timeout_sec", 0.6))
        self.startup_grace_sec = float(rospy.get_param("~startup_grace_sec", 5.0))
        self.started_wall = time.monotonic()

        # ---- 模型 ----
        self.model_path = rospy.get_param("~model_path", "")
        self.input_width = int(rospy.get_param("~input_width", 256))
        self.input_height = int(rospy.get_param("~input_height", 256))
        self.input_mean = np.asarray(
            rospy.get_param("~input_mean", [0.485, 0.456, 0.406]), dtype=np.float32
        )
        self.input_std = np.asarray(
            rospy.get_param("~input_std", [0.229, 0.224, 0.225]), dtype=np.float32
        )

        # ---- 记录（训练数据采集用，默认关闭）----
        self.record_enable = bool(rospy.get_param("~record_enable", False))
        self.record_only_dig = bool(rospy.get_param("~record_only_dig", True))
        self.record_dir = rospy.get_param("~record_dir", "")

        # ---- 几何与门控 ----
        self.link = LinkGeometry(
            boom_pivot_x=float(rospy.get_param("~link/boom_pivot_x", 0.09)),
            boom_pivot_y=float(rospy.get_param("~link/boom_pivot_y", 0.03)),
            boom_pivot_z=float(rospy.get_param("~link/boom_pivot_z", 0.0)),
            boom_length=float(rospy.get_param("~link/boom_length", 7.404)),
            arm_length=float(rospy.get_param("~link/arm_length", 2.613)),
            bucket_tooth_length=float(
                rospy.get_param("~link/bucket_tooth_length", 2.194)
            ),
        )
        self.bucket = BucketGeometry(
            width=float(rospy.get_param("~bucket/width", 1.2)),
            rear_along=float(rospy.get_param("~bucket/rear_along", -0.15)),
            rear_perp=float(rospy.get_param("~bucket/rear_perp", 0.75)),
            interior_along=float(rospy.get_param("~bucket/interior_along", 0.9)),
            interior_perp=float(rospy.get_param("~bucket/interior_perp", 0.25)),
            depth=float(rospy.get_param("~bucket/depth", 0.9)),
            roi_margin_ratio=float(rospy.get_param("~bucket/roi_margin_ratio", 0.25)),
        )
        camera = CameraModel(
            fx=float(rospy.get_param("~camera/fx", 0.0)),
            fy=float(rospy.get_param("~camera/fy", 0.0)),
            cx=float(rospy.get_param("~camera/cx", 0.0)),
            cy=float(rospy.get_param("~camera/cy", 0.0)),
            rotation=tuple(rospy.get_param("~camera/rotation", [0.0] * 9)),
            translation=tuple(rospy.get_param("~camera/translation", [0.0] * 3)),
            distortion=tuple(rospy.get_param("~camera/distortion", [0.0] * 5)),
        )
        self.projector: Optional[BucketProjector] = None
        if camera.configured():
            self.projector = BucketProjector(
                self.link,
                self.bucket,
                camera,
                max_opening_angle_deg=float(
                    rospy.get_param("~max_opening_angle_deg", 60.0)
                ),
                min_depth_m=float(rospy.get_param("~min_depth_m", 0.3)),
            )
        else:
            rospy.logerr(
                "Camera model is not calibrated; fill status stays invalid "
                "until camera/fx and camera/rotation are configured"
            )

        self.estimator = FillRatioEstimator(
            EstimatorConfig(
                min_confidence=float(rospy.get_param("~min_confidence", 0.65)),
                min_rim_ratio=float(rospy.get_param("~min_rim_ratio", 0.01)),
                min_opening_area_px=float(
                    rospy.get_param("~min_opening_area_px", 120.0)
                ),
                min_bucket_iou=float(rospy.get_param("~min_bucket_iou", 0.5)),
                min_image_std=float(rospy.get_param("~min_image_std", 5.0)),
                min_image_mean=float(rospy.get_param("~min_image_mean", 8.0)),
                max_image_mean=float(rospy.get_param("~max_image_mean", 247.0)),
                material_weight=float(rospy.get_param("~material_weight", 0.9)),
                heap_weight=float(rospy.get_param("~heap_weight", 0.5)),
                level_thresholds=tuple(
                    rospy.get_param("~level_thresholds", [0.15, 0.40, 0.70, 0.95])
                ),
            )
        )
        self.fusion = CycleFusion(
            FusionConfig(
                jump_threshold=float(rospy.get_param("~jump_threshold", 0.4)),
                confirm_tolerance=float(rospy.get_param("~confirm_tolerance", 0.1)),
                level_thresholds=tuple(
                    rospy.get_param("~level_thresholds", [0.15, 0.40, 0.70, 0.95])
                ),
            )
        )

        # ---- 关节角 / 回转 / 齿尖反馈 ----
        self.joints_lock = threading.Lock()
        self.joints: Optional[Tuple[float, float, float]] = None
        self.joints_wall = 0.0
        self.swing_deg = 0.0
        self.swing_wall = 0.0
        self.tooth_feedback: Optional[np.ndarray] = None
        self.tooth_wall = 0.0
        self.joints_timeout_sec = float(rospy.get_param("~joints_timeout_sec", 0.5))
        self.fk_crosscheck_enable = bool(
            rospy.get_param("~fk_crosscheck_enable", True)
        )
        self.fk_tolerance_m = float(rospy.get_param("~fk_tolerance_m", 0.2))
        self.fk_mismatch_confirm_frames = int(
            rospy.get_param("~fk_mismatch_confirm_frames", 3)
        )
        self.fk_mismatch_count = 0
        self.dig_stage_value = float(rospy.get_param("~dig_stage_value", 3.0))

        self.session = None
        self.input_name = None
        self._load_model()

        rospy.Subscriber("/Sys_SeqAction", Float64, self._seq_callback, queue_size=1)
        rospy.Subscriber("/joints_angle", Quaternion, self._joints_callback, queue_size=1)
        rospy.Subscriber("/Swing_topic", Point, self._swing_callback, queue_size=1)
        rospy.Subscriber("/RealBktPosXYZ", Point, self._tooth_callback, queue_size=1)
        if self.source_mode == "image_topic":
            rospy.Subscriber(
                self.image_topic, Image, self._image_callback, queue_size=1
            )
        elif self.source_mode != "gstreamer":
            raise ValueError("source_mode must be gstreamer or image_topic")

        self.inference_thread = threading.Thread(
            target=self._inference_loop, name="bucket_fill_inference", daemon=True
        )
        self.inference_thread.start()
        if self.source_mode == "gstreamer":
            self.capture_thread = threading.Thread(
                target=self._capture_loop, name="bucket_fill_capture", daemon=True
            )
            self.capture_thread.start()
        if self.record_enable and self.record_dir:
            os.makedirs(self.record_dir, exist_ok=True)
            self.record_thread = threading.Thread(
                target=self._record_loop, name="bucket_fill_recorder", daemon=True
            )
            self.record_thread.start()
        self.watchdog_timer = rospy.Timer(
            rospy.Duration(0.1), self._watchdog_callback
        )
        rospy.on_shutdown(self.shutdown.set)

    # ================= 参数与模型 =================

    def _default_shm_pipeline(self) -> str:
        return (
            "shmsrc socket-path={} is-live=true do-timestamp=true "
            "! video/x-raw,format=RGB,width={},height={} "
            "! videoconvert ! video/x-raw,format=BGR "
            "! appsink drop=true max-buffers=1 sync=false"
        ).format(self.shm_socket_path, self.shm_width, self.shm_height)

    def _load_model(self):
        if ort is None:
            rospy.logerr("onnxruntime is unavailable; fill status stays invalid")
            return
        if not self.model_path or not os.path.isfile(self.model_path):
            rospy.logerr("Segmentation model_path is missing or not a file")
            return
        available = ort.get_available_providers()
        providers = []
        if (
            bool(rospy.get_param("~use_tensorrt", True))
            and "TensorrtExecutionProvider" in available
        ):
            providers.append("TensorrtExecutionProvider")
        if (
            bool(rospy.get_param("~use_cuda", True))
            and "CUDAExecutionProvider" in available
        ):
            providers.append("CUDAExecutionProvider")
        providers.append("CPUExecutionProvider")
        try:
            options = ort.SessionOptions()
            options.intra_op_num_threads = int(
                rospy.get_param("~intra_op_num_threads", 2)
            )
            self.session = ort.InferenceSession(
                self.model_path, sess_options=options, providers=providers
            )
            self.input_name = self.session.get_inputs()[0].name
            rospy.loginfo(
                "Loaded bucket segmentation model with providers: %s",
                self.session.get_providers(),
            )
        except Exception as exc:
            rospy.logerr("Failed to load segmentation model: %s", exc)
            self.session = None

    # ================= ROS 回调 =================

    def _seq_callback(self, msg):
        active = abs(float(msg.data) - self.dig_stage_value) < 1.0e-6
        if active != self.dig_active:
            self.fusion.reset()
            rospy.loginfo(
                "Dig stage %s; fill cycle fusion reset",
                "entered" if active else "left",
            )
        self.dig_active = active

    def _joints_callback(self, msg):
        values = (float(msg.x), float(msg.y), float(msg.z))
        if not all(np.isfinite(values)):
            rospy.logwarn_throttle(2.0, "Ignoring non-finite joint angles")
            return
        with self.joints_lock:
            self.joints = values
            self.joints_wall = time.monotonic()

    def _swing_callback(self, msg):
        if np.isfinite(msg.x):
            self.swing_deg = float(msg.x)
            self.swing_wall = time.monotonic()

    def _tooth_callback(self, msg):
        values = np.array([msg.x, msg.y, msg.z], dtype=np.float64)
        if np.all(np.isfinite(values)):
            self.tooth_feedback = values
            self.tooth_wall = time.monotonic()

    def _image_callback(self, msg):
        if self.bridge is None or cv2 is None:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            self._put_latest(self.frame_queue, (frame, msg.header.stamp.to_sec()))
        except Exception as exc:
            rospy.logerr_throttle(2.0, "Image conversion failed: %s", exc)

    @staticmethod
    def _put_latest(target_queue, item) -> None:
        try:
            target_queue.put_nowait(item)
        except queue.Full:
            try:
                target_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                target_queue.put_nowait(item)
            except queue.Full:
                pass

    # ================= 图像采集 =================

    def _capture_loop(self):
        if cv2 is None:
            rospy.logerr("OpenCV is unavailable; cannot open GStreamer pipeline")
            return
        pipeline = self.gstreamer_pipeline or self._default_shm_pipeline()
        while not self.shutdown.is_set() and not rospy.is_shutdown():
            capture = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
            if not capture.isOpened():
                rospy.logerr_throttle(
                    5.0, "Unable to open vision pipeline: %s", pipeline
                )
                capture.release()
                time.sleep(self.camera_reconnect_sec)
                continue
            rospy.loginfo("Vision image source connected")
            while not self.shutdown.is_set() and not rospy.is_shutdown():
                ok, frame = capture.read()
                if not ok or frame is None:
                    break
                self._put_latest(
                    self.frame_queue, (frame, rospy.Time.now().to_sec())
                )
            capture.release()
            if not self.shutdown.is_set():
                rospy.logwarn("Vision image source disconnected; reconnecting")
                time.sleep(self.camera_reconnect_sec)

    # ================= 推理主流程 =================

    def _inference_loop(self):
        while not self.shutdown.is_set() and not rospy.is_shutdown():
            try:
                frame, stamp = self.frame_queue.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                self._process_frame(frame, stamp)
            except Exception as exc:
                rospy.logerr_throttle(1.0, "Fill recognition failed: %s", exc)
                self._publish_invalid(FillStatus.MODEL_ERROR, stamp)

    def _publish_invalid(self, status: FillStatus, stamp: float):
        estimate = self.estimator.invalid(status)
        fused = self.fusion.update(estimate, stamp)
        self._publish(fused, estimate)

    def _process_frame(self, frame, stamp):
        self.last_frame_wall = time.monotonic()
        if self.session is None or cv2 is None:
            self._publish_invalid(FillStatus.MODEL_ERROR, stamp)
            return
        if self.projector is None:
            self._publish_invalid(FillStatus.PROJECTION_MISMATCH, stamp)
            return
        with self.joints_lock:
            joints = self.joints
            joints_age = time.monotonic() - self.joints_wall
        if joints is None or joints_age > self.joints_timeout_sec:
            self._publish_invalid(FillStatus.JOINTS_STALE, stamp)
            return
        boom, arm, bucket = joints

        if self._fk_crosscheck_failed(boom, arm, bucket):
            self._publish_invalid(FillStatus.PROJECTION_MISMATCH, stamp)
            return

        projection = self.projector.project(boom, arm, bucket)
        if not projection.ok:
            self._publish_invalid(FillStatus.PROJECTION_MISMATCH, stamp)
            return
        if not projection.opening_visible:
            # 斗口背对相机：不推理、不更新，保持周期内已有估计。
            self._publish_invalid(FillStatus.OPENING_OCCLUDED, stamp)
            return

        crop_result = self._crop_roi(frame, projection.roi)
        if crop_result is None:
            self._publish_invalid(FillStatus.OPENING_OCCLUDED, stamp)
            return
        crop, origin_x, origin_y = crop_result
        crop_h, crop_w = crop.shape[:2]
        # 裁剪坐标 -> 模型输入坐标（与图像同步拉伸，比例关系保持）。
        scale_x = self.input_width / float(crop_w)
        scale_y = self.input_height / float(crop_h)

        def to_crop(points):
            points = np.asarray(points, dtype=np.float64)
            return (points - [origin_x, origin_y]) * [scale_x, scale_y]

        opening_crop = to_crop(projection.opening_poly)
        keypoints = np.stack(list(projection.keypoints_px.values()), axis=0)
        box_min = keypoints.min(axis=0)
        box_max = keypoints.max(axis=0)
        box_crop = tuple(to_crop(np.stack([box_min, box_max], axis=0)).flatten())

        resized = cv2.resize(
            crop, (self.input_width, self.input_height),
            interpolation=cv2.INTER_LINEAR,
        )
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        tensor = (rgb - self.input_mean) / self.input_std
        tensor = np.transpose(tensor, (2, 0, 1))[None, ...].astype(np.float32)
        logits = self.session.run(None, {self.input_name: tensor})[0]
        segmentation, confidence = self._logits_to_mask(logits)
        gray = cv2.cvtColor(resized, cv2.COLOR_BGR2GRAY)

        estimate = self.estimator.update(
            segmentation,
            confidence,
            opening_crop,
            box_crop,
            projection.meters_per_px,
            self.bucket.depth,
            image_mean=float(np.mean(gray)),
            image_std=float(np.std(gray)),
        )
        fused = self.fusion.update(estimate, stamp)
        self._publish(fused, estimate)
        if self.debug_pub.get_num_connections() > 0:
            self._publish_debug(resized, segmentation, opening_crop, box_crop, fused)
        if (
            self.record_enable
            and self.record_dir
            and (self.dig_active or not self.record_only_dig)
        ):
            self._put_latest(self.record_queue, (frame.copy(), time.time()))

    def _fk_crosscheck_failed(self, boom, arm, bucket) -> bool:
        if not self.fk_crosscheck_enable:
            return False
        now = time.monotonic()
        if (
            self.tooth_feedback is None
            or now - self.tooth_wall > self.joints_timeout_sec
            or now - self.swing_wall > self.joints_timeout_sec
        ):
            # 齿尖/回转反馈缺失时不做交叉校验，不阻断识别。
            return False
        predicted = tooth_tip_base(self.link, boom, arm, bucket, self.swing_deg)
        error = float(np.linalg.norm(predicted - self.tooth_feedback))
        if error > self.fk_tolerance_m:
            self.fk_mismatch_count += 1
        else:
            self.fk_mismatch_count = 0
        if self.fk_mismatch_count >= self.fk_mismatch_confirm_frames:
            rospy.logwarn_throttle(
                5.0,
                "FK/tooth feedback mismatch %.3f m; projection distrusted",
                error,
            )
            return True
        return False

    def _crop_roi(self, frame, roi):
        height, width = frame.shape[:2]
        x0 = max(0, int(np.floor(roi[0])))
        y0 = max(0, int(np.floor(roi[1])))
        x1 = min(width, int(np.ceil(roi[2])))
        y1 = min(height, int(np.ceil(roi[3])))
        if x1 - x0 < 16 or y1 - y0 < 16:
            return None
        return frame[y0:y1, x0:x1], float(x0), float(y0)

    @staticmethod
    def _logits_to_mask(logits):
        logits = np.asarray(logits)
        if logits.ndim != 4 or logits.shape[0] != 1:
            raise ValueError("Expected segmentation output [1,C,H,W] or [1,H,W,C]")
        if logits.shape[1] == 4:
            class_axis = 1
        elif logits.shape[-1] == 4:
            class_axis = 3
        else:
            raise ValueError("Segmentation model must output exactly four classes")
        logits = logits[0]
        class_axis -= 1
        stable = logits - np.max(logits, axis=class_axis, keepdims=True)
        exponent = np.exp(stable)
        probabilities = exponent / np.sum(
            exponent, axis=class_axis, keepdims=True
        )
        return (
            np.argmax(probabilities, axis=class_axis).astype(np.uint8),
            np.max(probabilities, axis=class_axis).astype(np.float32),
        )

    # ================= 发布 =================

    def _publish(self, fused, estimate: FillEstimate):
        msg = BucketFillStatus()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "front_camera"
        msg.fill_ratio = float(fused.fill_ratio)
        msg.raw_fill_ratio = float(estimate.raw_fill_ratio)
        msg.fill_rate_per_s = float(fused.fill_rate_per_s)
        msg.confidence = float(estimate.confidence)
        msg.valid = bool(fused.valid)
        msg.status = int(fused.status)
        msg.fill_level = int(fused.fill_level)
        with self.status_lock:
            if fused.status != FillStatus.FRAME_STALE:
                self.frame_seq += 1
            msg.frame_seq = self.frame_seq
        self.status_pub.publish(msg)

    def _publish_debug(self, frame, segmentation, opening_poly, bucket_box, fused):
        if self.bridge is None:
            return
        colors = np.asarray(
            [[0, 0, 0], [255, 160, 60], [40, 40, 220], [40, 200, 220]],
            dtype=np.uint8,
        )
        overlay = colors[segmentation]
        debug = cv2.addWeighted(frame, 0.55, overlay, 0.45, 0.0)
        poly = np.round(opening_poly).astype(np.int32)
        cv2.polylines(debug, [poly], True, (0, 255, 0), 1)
        x0, y0, x1, y1 = np.round(bucket_box).astype(np.int32)
        cv2.rectangle(debug, (x0, y0), (x1, y1), (255, 255, 0), 1)
        text = "r={:.2f} lvl={} valid={} st={}".format(
            fused.fill_ratio, int(fused.fill_level), fused.valid, int(fused.status)
        )
        cv2.putText(
            debug, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1
        )
        msg = self.bridge.cv2_to_imgmsg(debug, encoding="bgr8")
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "front_camera"
        self.debug_pub.publish(msg)

    def _record_loop(self):
        while not self.shutdown.is_set() and not rospy.is_shutdown():
            try:
                frame, stamp = self.record_queue.get(timeout=0.2)
            except queue.Empty:
                continue
            path = os.path.join(self.record_dir, "front_{:.3f}.jpg".format(stamp))
            try:
                cv2.imwrite(path, frame)
            except Exception as exc:
                rospy.logwarn_throttle(2.0, "Async image recording failed: %s", exc)

    def _watchdog_callback(self, _event):
        if time.monotonic() - self.started_wall < self.startup_grace_sec:
            return
        if self.session is None:
            return
        if time.monotonic() - self.last_frame_wall > self.frame_timeout_sec:
            self._publish_invalid(FillStatus.FRAME_STALE, rospy.Time.now().to_sec())


def main():
    rospy.init_node("bucket_fill_vision")
    BucketFillVisionNode()
    rospy.spin()


if __name__ == "__main__":
    main()