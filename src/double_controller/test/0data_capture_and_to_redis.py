#!/usr/bin/env python
# -*- coding: utf-8 -*-

'''
项目                   修改人     修改日期       改动
无人挖机——数采节点      wuql17     2025/08/29    开发基于按键信号的激光雷达点云、两个相机图像、挖掘机状态数据的数采节点
无人挖机——数采节点      wuql17     2025/09/01    修改按键信号的处理逻辑:0(关闭); 1(状态检测通过,开始采集数据); 2(状态检测不通过,不开始采集数据,并给出提示)；添加摄像头状态检测
无人挖机——数采节点      wuql17     2025/09/05    修改U盘路径检测逻辑，在按键面板按下按键后，再检测U盘路径，不在刚启动时检测U盘路径
无人挖机——数采节点      wuql17     2025/09/09    将检测到的U盘路径通过ros发送给其他节点
无人挖机——数采节点      wuql17     2025/11/11    将拉流的摄像头数据及时间戳实时发送给redis，作为ACT的数据输入【已测试】 
无人挖机——数采节点      wuql17     2025/11/11pm  将状态数据及时间戳实时发送给redis，作为ACT的数据输入【已测试】  
无人挖机——数采节点      wuql17     2025/11/14    将灰度图resize之后实时发送给redis，作为ACT的数据输入【已测试,硬盘写入+发送到redis】
无人挖机——数采节点      wuql17     2026/01/09    本机测试：将灰度图、两个静态图片、状态数据发送给redis
无人挖机——数采节点      wuql17     2026/02/05    本机测试：新增三个高度和前向灰度图发送到redis


  




'''

import rospy
import subprocess
import signal
import os
import datetime
import time
import pytz
import cv2
from std_msgs.msg import Int8
from multiprocessing import Process, Event, Queue 
import base64
import json
import redis
import numpy as np  
import threading

from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import Image as RosImage

# 追加接口消息类型导入
from std_msgs.msg import Float32
try:
    from interfaces.msg import JointAngles, rtk_cgi610
except ImportError:
    # 若接口包名不同可在此调整
    rospy.logwarn("无法导入 interfaces.msg (JointAngles, rtk_cgi610)，请确认消息包已编译。")

# 订阅 GridMap
from grid_map_msgs.msg import GridMap as GridMapMsg  # 延迟导入以避免未安装时报错

# --- 新增：状态数据相关的全局变量 ---
stream_redis = None
redis_list_stream = None
redis_stream_trim_len = 20
frame_counter_stream = 0
last_joints_angles_msg = None
last_swivel_angle_msg = None
last_rtk_stamp = None
last_redis_reconnect_ts = 0.0

# /bucket_terrain_delta_position 缓存
last_bucket_terrain_delta_msg = None

# --- 新增：/gray_range_image -> Redis ---
range_redis = None
redis_list_range = None
redis_range_trim_len = 20
_last_range_redis_reconnect_ts = 0.0
# --- 新增：灰度图到 Redis ---
gray_redis = None
redis_list_graymap = None
redis_gray_trim_len = 20
_last_gray_redis_reconnect_ts = 0.0

# --- 全局变量 ---
STORAGE_BASE_DIR = None

LIST_CAM0  = "excavator_data_camera0"
LIST_CAM1  = "excavator_data_camera1"
LIST_GRAY  = "excavator_data_graymap"
LIST_RANGE = "excavator_data_range"
LIST_STATE = "excavator_data_stream"

# 固定图片路径（作为 camera0 / camera1 的数据源）
IMG_MAIN_PATH = "/home/engineer/project/VLA/smolVLA/lerobot/src/data/data_inference/1700601537889_main.jpg"
IMG_SECOND_PATH = "/home/engineer/project/VLA/smolVLA/lerobot/src/data/data_inference/1700601537889_second.jpg"

# active_processes = {
#     "rosbag": None, "camera_0": None, "camera_1": None
# }
# camera_pause_events = {
#     "camera_0": None, "camera_1": None
# }
# # 新增：用于在主进程和摄像头子进程之间传递会话路径的队列
# camera_path_queues = {
#     "camera_0": None, "camera_1": None
# }
# capture_state = 'stopped'

def round5(val):
    try:
        return round(float(val), 5)
    except Exception:
        return val

def connect_stream_redis(host, port, db):
    global stream_redis
    try:
        client = redis.Redis(host=host, port=port, db=db, socket_timeout=1.5)
        client.ping()
        rospy.loginfo(f"[stream] 已连接 Redis {host}:{port} db={db}")
        stream_redis = client
    except Exception as e:
        stream_redis = None
        rospy.logwarn(f"[stream] 连接 Redis 失败: {e}")

def connect_gray_redis(host, port, db):
    global gray_redis
    try:
        client = redis.Redis(host=host, port=port, db=db, socket_timeout=1.5)
        client.ping()
        rospy.loginfo(f"[graymap] 已连接 Redis {host}:{port} db={db}")
        gray_redis = client
    except Exception as e:
        gray_redis = None
        rospy.logwarn(f"[graymap] 连接 Redis 失败: {e}")


def connect_range_redis(host, port, db):
    global range_redis
    try:
        client = redis.Redis(host=host, port=port, db=db, socket_timeout=1.5)
        client.ping()
        rospy.loginfo(f"[range] 已连接 Redis {host}:{port} db={db}")
        range_redis = client
    except Exception as e:
        range_redis = None
        rospy.logwarn(f"[range] 连接 Redis 失败: {e}")


# 状态话题回调
def joints_angles_callback(msg):
    global last_joints_angles_msg
    last_joints_angles_msg = msg

def swivel_angle_callback(msg):
    global last_swivel_angle_msg
    last_swivel_angle_msg = msg


def bucket_terrain_delta_callback(msg):
    global last_bucket_terrain_delta_msg
    last_bucket_terrain_delta_msg = msg

def rtk_callback(msg):
    global frame_counter_stream, stream_redis, last_joints_angles_msg, last_swivel_angle_msg
    global redis_list_stream, redis_stream_trim_len, last_redis_reconnect_ts, last_rtk_stamp
    global last_bucket_terrain_delta_msg
    last_rtk_stamp = msg.header.stamp.to_sec()

    # 尝试重连
    now = time.time()
    if stream_redis is None and (now - last_redis_reconnect_ts) > 2.0:
        last_redis_reconnect_ts = now
        # 使用已解析的 redis_host/redis_port/redis_db 全局参数（在 controller_node 中设置）
        connect_stream_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)

    if stream_redis is None:
        return  # 未连接 Redis 时直接返回

    # 组装 JSON（参考 C++：frameN, timestamp 作为键；这里简化只保留需要的三个话题数据）
    frame_key = f"frame{frame_counter_stream}, {last_rtk_stamp}"
    payload = {}

    if last_joints_angles_msg:
        payload["joints_angles"] = {
            "boom": round5(last_joints_angles_msg.joint_boom),
            "arm": round5(last_joints_angles_msg.joint_arm),
            "bucket": round5(last_joints_angles_msg.joint_bucket)
        }
    else:
        payload["joints_angles"] = None

    if last_swivel_angle_msg:
        payload["swivel_angle"] = {"data": round5(last_swivel_angle_msg.data)}
    else:
        payload["swivel_angle"] = None

    # bucket_terrain_delta_position: geometry_msgs/PointStamped
    if last_bucket_terrain_delta_msg is not None:
        try:
            payload["bucket_terrain_delta_position"] = {
                "x": round5(last_bucket_terrain_delta_msg.point.x),
                "y": round5(last_bucket_terrain_delta_msg.point.y),
                "z": round5(last_bucket_terrain_delta_msg.point.z),
                "stamp_ms": int(last_bucket_terrain_delta_msg.header.stamp.to_sec() * 1000),
            }
        except Exception:
            payload["bucket_terrain_delta_position"] = None
    else:
        payload["bucket_terrain_delta_position"] = None

    # 可选：附带 RTK 原始时间戳（毫秒）
    payload["rtk_stamp_ms"] = int(msg.header.stamp.to_sec() * 1000)

    # 若 rtk 消息包含经纬度等字段，可尝试添加（防止属性不存在）
    for attr in ["lat", "lon", "height"]:
        if hasattr(msg, attr):
            payload.setdefault("rtk", {})[attr] = round5(getattr(msg, attr))

    frame_obj = {frame_key: payload}

    try:
        stream_redis.rpush(redis_list_stream, json.dumps(frame_obj))
        stream_redis.ltrim(redis_list_stream, -redis_stream_trim_len, -1)
        frame_counter_stream += 1
        if frame_counter_stream % 100 == 0:
            rospy.loginfo(f"[stream] 已推送 {frame_counter_stream} 帧到 Redis {redis_list_stream}")
    except Exception as e:
        rospy.logwarn_throttle(5.0, f"[stream] 推送状态数据失败: {e}")
        stream_redis = None


def _ros_image_to_gray_u8(img_msg):
    """将 sensor_msgs/Image 尽量转换为 uint8 灰度图(HxW)。"""
    h = int(img_msg.height)
    w = int(img_msg.width)
    if h <= 0 or w <= 0:
        return None

    enc = str(getattr(img_msg, "encoding", ""))
    step = int(getattr(img_msg, "step", 0))
    data = img_msg.data

    if enc in ["mono8", "8UC1", "8SC1"]:
        dtype = np.uint8
        bytes_per_px = 1
    elif enc in ["mono16", "16UC1", "16SC1"]:
        dtype = np.uint16
        bytes_per_px = 2
    elif enc in ["32FC1"]:
        dtype = np.float32
        bytes_per_px = 4
    else:
        dtype = np.uint8
        bytes_per_px = 1

    try:
        raw = np.frombuffer(data, dtype=dtype)
    except Exception:
        return None

    if step > 0:
        row_elems = step // bytes_per_px
        needed = h * row_elems
        if raw.size < needed:
            return None
        raw2d = raw[:needed].reshape((h, row_elems))
        raw2d = raw2d[:, :w]
    else:
        needed = h * w
        if raw.size < needed:
            return None
        raw2d = raw[:needed].reshape((h, w))

    if raw2d.dtype == np.uint8:
        return raw2d

    try:
        return cv2.normalize(raw2d, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
    except Exception:
        return None


def gray_range_image_callback(msg):
    """订阅 /gray_range_image：宽=512 等比缩放，padding 到 360x640，JPEG+base64 后发 Redis。"""
    global range_redis, _last_range_redis_reconnect_ts
    global redis_list_range, redis_range_trim_len

    gray = _ros_image_to_gray_u8(msg)
    if gray is None:
        rospy.logwarn_throttle(5.0, "[range] 解析 /gray_range_image 失败")
        return

    src_h, src_w = gray.shape[:2]
    if src_h <= 0 or src_w <= 0:
        return

    target_canvas_h, target_canvas_w = 360, 640
    target_inner_w = 512

    # 先按宽=512 等比缩放；若高度超过 360，则退化按高=360 缩放。
    try:
        scale_w = float(target_inner_w) / float(src_w)
        new_w = target_inner_w
        new_h = int(round(src_h * scale_w))
        if new_h > target_canvas_h:
            scale_h = float(target_canvas_h) / float(src_h)
            new_h = target_canvas_h
            new_w = int(round(src_w * scale_h))

        new_w = max(1, min(new_w, target_canvas_w))
        new_h = max(1, min(new_h, target_canvas_h))

        resized = cv2.resize(gray, (new_w, new_h), interpolation=cv2.INTER_NEAREST)

        canvas = np.zeros((target_canvas_h, target_canvas_w), dtype=np.uint8)
        x0 = (target_canvas_w - new_w) // 2
        y0 = (target_canvas_h - new_h) // 2
        canvas[y0:y0 + new_h, x0:x0 + new_w] = resized
    except Exception as e:
        rospy.logwarn_throttle(5.0, f"[range] resize/pad 失败: {e}")
        return

    # 编码
    try:
        ok, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        if not ok:
            rospy.logwarn_throttle(5.0, "[range] JPEG 编码失败")
            return
        b64 = base64.b64encode(buf).decode("ascii")
        ts_ms = int(msg.header.stamp.to_sec() * 1000)
        payload = {"ts": ts_ms, "w": target_canvas_w, "h": target_canvas_h, "format": "jpeg_base64", "data": b64}
    except Exception as e:
        rospy.logwarn_throttle(5.0, f"[range] JPEG/base64 失败: {e}")
        return

    # Redis 自动重连
    now = time.time()
    if range_redis is None and (now - _last_range_redis_reconnect_ts) > 2.0:
        _last_range_redis_reconnect_ts = now
        connect_range_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)
    if range_redis is None:
        return

    try:
        range_redis.rpush(redis_list_range, json.dumps(payload))
        range_redis.ltrim(redis_list_range, -redis_range_trim_len, -1)
    except Exception as e:
        rospy.logwarn_throttle(5.0, f"[range] Redis 推送失败: {e}")
        range_redis = None


def gridmap_to_gray_and_send(msg):
    """
    从 GridMap 消息里取 'grayscale' 层，生成 640x360 灰度图并推送 Redis。
    兼容两种 data 形式：
      A) 扁平 float32 数组（标准 grid_map_msgs/GridMap）
      B) 每层一个 Float32MultiArray（非标准发布方式）
    """
    global gray_redis, _last_gray_redis_reconnect_ts

    # 读取基础尺寸 (根据 length 与 resolution 推算列行；GridMap 行列顺序：size.x() = cols, size.y() = rows)
    try:
        res = float(msg.info.resolution)
        length_x = float(msg.info.length_x)
        length_y = float(msg.info.length_y)
        cols_est = int(round(length_x / res))
        rows_est = int(round(length_y / res))
    except Exception:
        rospy.logwarn_throttle(5.0, "[graymap] 解析 info 失败。")
        return
    if rows_est <= 0 or cols_est <= 0:
        return

    # 找 grayscale 层索引
    try:
        layer_idx = msg.layers.index("grayscale")
    except ValueError:
        rospy.logwarn_throttle(5.0, "[graymap] 未找到 grayscale 层。")
        return

    # 判断 data 结构
    is_multi_array_layers = False
    if len(msg.data) > 0 and hasattr(msg.data[0], "data"):
        # 每个元素看起来是 std_msgs/Float32MultiArray
        is_multi_array_layers = True

    # 提取该层数据
    layer_data = None
    if is_multi_array_layers:
        # 情况 B：msg.data 是多个 Float32MultiArray —— 直接按层索引取
        if layer_idx >= len(msg.data):
            rospy.logwarn_throttle(5.0, "[graymap] Float32MultiArray 数量与 layers 不匹配。")
            return
        try:
            layer_data_raw = msg.data[layer_idx].data
            layer_data = list(layer_data_raw)
            length = len(layer_data)
        except Exception as e:
            rospy.logwarn_throttle(5.0, f"[graymap] 读取 Float32MultiArray 层失败: {e}")
            return
    else:
        # 情况 A：扁平数组，需要 dataSizes 做切片
        if hasattr(msg, "dataSizes"):
            data_sizes = list(msg.dataSizes)
        elif hasattr(msg, "data_sizes"):
            data_sizes = list(msg.data_sizes)
        else:
            data_sizes = None
        if data_sizes is None:
            # 尝试均分
            if len(msg.layers) == 0 or len(msg.data) % len(msg.layers) != 0:
                rospy.logwarn_throttle(5.0, "[graymap] 无 dataSizes 且无法均分。")
                return
            each = len(msg.data) // len(msg.layers)
            data_sizes = [each] * len(msg.layers)
        if layer_idx >= len(data_sizes):
            rospy.logwarn_throttle(5.0, "[graymap] dataSizes 与 layers 不匹配。")
            return
        length = int(data_sizes[layer_idx])
        offset = int(sum(data_sizes[:layer_idx]))
        layer_data = msg.data[offset:offset + length]

    # 尺寸一致性检查与容错
    rows, cols = rows_est, cols_est
    if rows * cols != length:
        # 尝试平方/整除修正
        s = int(round(np.sqrt(length)))
        if s * s == length:
            rows, cols = s, s
        elif cols > 0 and length % cols == 0:
            rows = length // cols
        else:
            # 退化：强制以 length 构造单行
            rospy.logwarn_throttle(5.0, f"[graymap] 尺寸不匹配 rows*cols={rows*cols}, length={length}，使用单行显示。")
            rows, cols = 1, length

    # 构造矩阵
    try:
        arr = np.array(layer_data, dtype=np.float32)
        arr = np.nan_to_num(arr, nan=0.0, posinf=255.0, neginf=0.0)
        arr = np.clip(arr, 0.0, 255.0)
        # GridMap 按列主存储（F-order）
        gray = arr.reshape((rows, cols), order='F').astype(np.uint8)
    except Exception as e:
        rospy.logwarn_throttle(5.0, f"[graymap] 重建灰度矩阵失败(类型={type(layer_data[0]) if layer_data else 'None'}): {e}")
        return

    # 缩放到 360x360，贴到 640x360
    try:
        gray360 = cv2.resize(gray, (360, 360), interpolation=cv2.INTER_NEAREST)
    except Exception as e:
        rospy.logwarn_throttle(5.0, f"[graymap] resize 失败: {e}")
        return
    canvas = np.zeros((360, 640), dtype=np.uint8)
    x0 = (640 - 360) // 2
    canvas[:, x0:x0 + 360] = gray360

    # 编码
    try:
        ok, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        if not ok:
            rospy.logwarn_throttle(5.0, "[graymap] JPEG 编码失败。")
            return
        b64 = base64.b64encode(buf).decode("ascii")
        ts_ms = int(msg.info.header.stamp.to_sec() * 1000)
        payload = {"ts": ts_ms, "w": 640, "h": 360, "format": "jpeg_base64", "data": b64}
    except Exception as e:
        rospy.logwarn_throttle(5.0, f"[graymap] JPEG/base64 失败: {e}")
        return

    # Redis 自动重连
    now = time.time()
    if gray_redis is None and (now - _last_gray_redis_reconnect_ts) > 2.0:
        _last_gray_redis_reconnect_ts = now
        connect_gray_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)
    if gray_redis is None:
        return
    try:
        gray_redis.rpush(redis_list_graymap, json.dumps(payload))
        gray_redis.ltrim(redis_list_graymap, -redis_gray_trim_len, -1)
    except Exception as e:
        rospy.logwarn_throttle(5.0, f"[graymap] Redis 推送失败: {e}")
        gray_redis = None


def gridmap_msg_callback(msg):
    try:
        gridmap_to_gray_and_send(msg)
    except Exception as e:
        rospy.logwarn_throttle(5.0, f"[graymap] 回调异常: {e}")


def _make_camera_payload_from_file(path: str, target_size=(640, 360)) -> dict | None:
    """
    从本地图片生成与原 camera Redis 数据一致的 payload：
    {"ts","w","h","format":"jpeg_base64","data": "..."}
    """
    if not os.path.exists(path):
        rospy.logerr(f"[camera-static] 图片不存在: {path}")
        return None
    img = cv2.imread(path, cv2.IMREAD_COLOR)
    if img is None:
        rospy.logerr(f"[camera-static] 无法读取图片: {path}")
        return None

    try:
        img_resized = cv2.resize(img, target_size)
    except Exception as e:
        rospy.logerr(f"[camera-static] resize 失败 {path}: {e}")
        return None

    ok, buf = cv2.imencode(".jpg", img_resized, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
    if not ok:
        rospy.logerr(f"[camera-static] JPEG 编码失败: {path}")
        return None

    b64 = base64.b64encode(buf.tobytes()).decode("ascii")
    ts_ms = int(time.time() * 1000)
    h, w = img_resized.shape[:2]
    payload = {
        "ts": ts_ms,
        "w": w,
        "h": h,
        "format": "jpeg_base64",
        "data": b64,
    }
    return payload

def push_static_images_to_redis(
    redis_host: str,
    redis_port: int,
    redis_db: int,
    list_cam0: str,
    list_cam1: str,
    trim_len: int,
) -> None:
    """
    后台循环：以 10Hz 频率，把两张固定图片推到 camera0 / camera1 的 Redis 列表。
    每次都会更新 ts 字段，保持时间戳新鲜。
    """
    r = None
    last_reconnect_ts = 0.0
    rate = rospy.Rate(10)  # 10 Hz

    while not rospy.is_shutdown():
        # 如有需要，自动重连 Redis
        now = time.time()
        if r is None and (now - last_reconnect_ts) > 2.0:
            last_reconnect_ts = now
            try:
                r = redis.Redis(
                    host=redis_host,
                    port=redis_port,
                    db=redis_db,
                    socket_timeout=1.5,
                )
                r.ping()
                rospy.loginfo(
                    f"[camera-static] 已连接 Redis {redis_host}:{redis_port}, "
                    f"lists=({list_cam0}, {list_cam1})"
                )
            except Exception as e:
                r = None
                rospy.logwarn(f"[camera-static] 连接 Redis 失败: {e}")

        if r is not None:
            try:
                # # main.jpg -> camera0
                # payload0 = _make_camera_payload_from_file(IMG_MAIN_PATH)
                # # second.jpg -> camera1
                # payload1 = _make_camera_payload_from_file(IMG_SECOND_PATH)
                # main.jpg -> camera1
                payload1 = _make_camera_payload_from_file(IMG_MAIN_PATH)
                # second.jpg -> camera0
                payload0 = _make_camera_payload_from_file(IMG_SECOND_PATH)

                if payload0 is not None:
                    r.rpush(list_cam0, json.dumps(payload0))
                    r.ltrim(list_cam0, -trim_len, -1)

                if payload1 is not None:
                    r.rpush(list_cam1, json.dumps(payload1))
                    r.ltrim(list_cam1, -trim_len, -1)

            except Exception as e:
                rospy.logwarn(f"[camera-static] 推送固定图片到 Redis 失败: {e}")
                r = None  # 下次循环重连

        rate.sleep()


# def push_static_images_to_redis(
#     redis_host: str,
#     redis_port: int,
#     redis_db: int,
#     list_cam0: str,
#     list_cam1: str,
#     trim_len: int,
# ) -> None:
#     """
#     后台循环：以 10Hz 频率，把两张固定图片推到 camera0 / camera1 的 Redis 列表。
#     每次都会更新 ts 字段，保持时间戳新鲜。
#     """
#     try:
#         r = redis.Redis(host=redis_host, port=redis_port, db=redis_db, socket_timeout=1.5)
#         r.ping()
#     except Exception as e:
#         rospy.logerr(f"[camera-static] 连接 Redis 失败，无法推送固定图片: {e}")
#         return

#     # payload0 = _make_camera_payload_from_file(IMG_MAIN_PATH)
#     # payload1 = _make_camera_payload_from_file(IMG_SECOND_PATH)
#     payload1 = _make_camera_payload_from_file(IMG_MAIN_PATH)
#     payload0 = _make_camera_payload_from_file(IMG_SECOND_PATH)

#     try:
#         if payload0 is not None:
#             r.rpush(list_cam0, json.dumps(payload0))
#             r.ltrim(list_cam0, -trim_len, -1)
#             rospy.loginfo(f"[camera-static] 已将 {IMG_MAIN_PATH} 推送到 {list_cam0}")

#         if payload1 is not None:
#             r.rpush(list_cam1, json.dumps(payload1))
#             r.ltrim(list_cam1, -trim_len, -1)
#             rospy.loginfo(f"[camera-static] 已将 {IMG_SECOND_PATH} 推送到 {list_cam1}")
#     except Exception as e:
#         rospy.logerr(f"[camera-static] 推送固定图片到 Redis 失败: {e}")


# def get_storage_base_dir():
#     """
#     确定数据存储的根目录。必须找到U盘，否则失败。
#     """
#     usb_drive_path = None
#     username = os.getlogin() 
#     # username = "nvidia"

#     possible_media_paths = [f"/media/{username}", "/media", "/mnt"]
    
    
#     for path in possible_media_paths:
#         if os.path.isdir(path):
#             try:
#                 drives = [d for d in os.listdir(path) if os.path.isdir(os.path.join(path, d)) and not d.startswith('.')]
#                 if drives:
#                     usb_drive_path = os.path.join(path, drives[0])
#                     rospy.loginfo(f"检测到U盘路径: {usb_drive_path}")
#                     break
#             except OSError:
#                 continue
    
#     if not usb_drive_path:
#         rospy.logfatal("未检测到U盘！请插入U盘后重试。采集任务已中止。")
#         return None
    
#     base_dir = usb_drive_path
#     today_str = datetime.datetime.now().strftime("%Y%m%d")
#     storage_dir = os.path.join(base_dir, f"excavator_data_{today_str}")
    
#     try:
#         os.makedirs(storage_dir, exist_ok=True)
#         rospy.loginfo(f"数据将保存到: {storage_dir}")
#         rospy.set_param('/excavator_data_path', storage_dir)
#         rospy.loginfo(f"已将存储路径发布到ROS参数 '/excavator_data_path'")
#         return storage_dir
#     except OSError as e:
#         rospy.logfatal(f"在U盘上创建目录 '{storage_dir}' 失败: {e}。请检查U盘权限或剩余空间。采集任务已中止。")
#         return None


# --- 摄像头采集函数 ---


def controller_node():
    """初始化 ROS 节点与订阅者，仅负责：
       - 状态数据 -> excavator_data_stream
       - 灰度图 -> excavator_data_graymap
       - 启动时推送固定图片到 excavator_data_camera0 / camera1
    """
    rospy.init_node('data_capture_controller', anonymous=True)

    # --- 读取 Redis 参数（兼容 tcp://host:port 形式） ---
    redis_host_param = rospy.get_param("~redis_host", "tcp://127.0.0.1:6379")
    redis_port_param = int(rospy.get_param("~redis_port", 6379))
    redis_db   = int(rospy.get_param("~redis_db", 0))
    redis_list_camera0 = rospy.get_param("~redis_list_camera0", "excavator_data_camera0")
    redis_list_camera1 = rospy.get_param("~redis_list_camera1", "excavator_data_camera1")
    redis_trim_len = int(rospy.get_param("~redis_trim_len", 20))

    global redis_list_stream, redis_stream_trim_len
    global redis_list_graymap, redis_gray_trim_len
    global redis_list_range, redis_range_trim_len
    redis_list_stream = rospy.get_param("~redis_list_stream", "excavator_data_stream")
    redis_stream_trim_len = int(rospy.get_param("~redis_stream_trim_len", 20))
    redis_list_graymap = rospy.get_param("~redis_list_graymap", "excavator_data_graymap")
    redis_gray_trim_len = int(rospy.get_param("~redis_gray_trim_len", 20))
    redis_list_range = rospy.get_param("~redis_list_range", "excavator_data_range")
    redis_range_trim_len = int(rospy.get_param("~redis_range_trim_len", 20))

    # 解析 tcp://host:port 或直接 host
    if isinstance(redis_host_param, str) and redis_host_param.startswith("tcp://"):
        _hp = redis_host_param[len("tcp://"):]
        if ":" in _hp:
            _h, _p = _hp.split(":", 1)
            redis_host = _h
            try:
                redis_port = int(_p)
            except ValueError:
                redis_port = redis_port_param
        else:
            redis_host = _hp
            redis_port = redis_port_param
    else:
        redis_host = str(redis_host_param)
        redis_port = redis_port_param

    # 保留解析结果供回调重连使用
    global _parsed_redis_host, _parsed_redis_port, _parsed_redis_db
    _parsed_redis_host = redis_host
    _parsed_redis_port = redis_port
    _parsed_redis_db   = redis_db

    # 初始化状态/灰度 Redis 连接
    connect_stream_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)
    connect_gray_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)
    connect_range_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)

    # # 启动时推一次固定图片到 camera0 / camera1 的 Redis 列表
    # push_static_images_to_redis(redis_host, redis_port, redis_db,
    #                             redis_list_camera0, redis_list_camera1, redis_trim_len)
    # 启动一个后台线程，以 10Hz 将两张固定图片推送到 camera0 / camera1 的 Redis 列表
    t = threading.Thread(
        target=push_static_images_to_redis,
        args=(
            redis_host,
            redis_port,
            redis_db,
            redis_list_camera0,
            redis_list_camera1,
            redis_trim_len,
        ),
        daemon=True,
    )
    t.start()

    # 注册状态与灰度订阅
    rospy.Subscriber("/joints_angles", JointAngles, joints_angles_callback, queue_size=10)
    rospy.Subscriber("/swivel_angle", Float32, swivel_angle_callback, queue_size=10)
    rospy.Subscriber("/rtk_can_msg", rtk_cgi610, rtk_callback, queue_size=50)
    rospy.Subscriber("/bucket_terrain_delta_position", PointStamped, bucket_terrain_delta_callback, queue_size=10)
    rospy.Subscriber("/gray_range_image", RosImage, gray_range_image_callback, queue_size=3)
    rospy.Subscriber("/excavation_gridmap", GridMapMsg, gridmap_msg_callback, queue_size=3)
    rospy.loginfo("已订阅 joints_angles / swivel_angle / rtk_can_msg / bucket_terrain_delta_position / gray_range_image / excavation_gridmap 并推送到 Redis。")

    rospy.spin()

if __name__ == '__main__':
    try:
        controller_node()
    except rospy.ROSInterruptException:
        rospy.loginfo("ROS 中断，程序退出。")