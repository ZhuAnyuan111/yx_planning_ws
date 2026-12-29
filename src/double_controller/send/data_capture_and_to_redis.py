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
无人挖机——数采节点      wuql17     2025/11/14    将灰度图resize之后实时发送给redis，作为ACT的数据输入【已测试】  
无人挖机——数采节点      wuql17     2026/02/02    添加cam0、cam1的心跳检测  【已测试】
无人挖机——数采节点      wuql17     2026/02/05    添加range picture，三个高度信息发送到redis 【已测试】
无人挖机——数采节点      wuql17     2026/04/01    修复摄像头卡死之后redis数据不更新的问题【已修改，已测试】







'''

import rospy
import subprocess
import signal
import os
import datetime
import time
import pytz
import cv2
import threading
from std_msgs.msg import Int8, Int32
from multiprocessing import Process, Event, Queue, Value
import base64
import json
import redis
import numpy as np  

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
# --- 新增：灰度图到 Redis ---
gray_redis = None
redis_list_graymap = None
redis_gray_trim_len = 20
_last_gray_redis_reconnect_ts = 0.0

# --- 新增：range picture(/gray_range_image) 到 Redis ---
range_redis = None
redis_list_range = None
redis_range_trim_len = 20
_last_range_redis_reconnect_ts = 0.0

# --- 新增：bucket_terrain_delta_position 缓存 ---
last_bucket_terrain_delta_msg = None

# --- 全局变量 ---
STORAGE_BASE_DIR = None

active_processes = {
    "rosbag": None, "camera_0": None, "camera_1": None
}
camera_pause_events = {
    "camera_0": None, "camera_1": None
}
# 新增：用于在主进程和摄像头子进程之间传递会话路径的队列
camera_path_queues = {
    "camera_0": None, "camera_1": None
}
capture_state = 'stopped'

# --- 新增：摄像头心跳 ---
# 要求：定义 std_msgs/Int32 数据类型的两个变量
heartbeat_cam0 = Int32()
heartbeat_cam1 = Int32()

# 子进程上报的“拉流是否正常”共享状态（0=正常，1=异常）
camera_stream_status = {
    "camera_0": None,
    "camera_1": None,
}

# 10Hz 心跳计数器（0-255 循环），放在 16-31 位
_hb_counter_cam0 = 0
_hb_counter_cam1 = 0

_pub_camera0_safety = None
_pub_camera1_safety = None


def _pack_heartbeat(status01, counter0_255):
    """将低 16 位状态 + 高 16 位计数合并为 Int32 值。"""
    status_part = int(status01) & 0xFFFF
    counter_part = int(counter0_255) & 0xFF
    return (counter_part << 16) | status_part


def _heartbeat_timer_cb(_event):
    """10Hz 发布 /camera0Safety_topic 与 /camera1Safety_topic。"""
    global _hb_counter_cam0, _hb_counter_cam1
    global heartbeat_cam0, heartbeat_cam1
    global _pub_camera0_safety, _pub_camera1_safety

    if _pub_camera0_safety is None or _pub_camera1_safety is None:
        return

    # 低 16 位：0=正常拉流，1=异常
    st0 = 1
    st1 = 1
    try:
        if camera_stream_status.get("camera_0") is not None:
            st0 = int(camera_stream_status["camera_0"].value)
        if camera_stream_status.get("camera_1") is not None:
            st1 = int(camera_stream_status["camera_1"].value)
    except Exception:
        # 若共享变量读取异常，按“异常”上报
        st0, st1 = 1, 1
        
    rospy.loginfo_throttle(1.0, f"camera0 status: {st0} ; heartbeat: {_hb_counter_cam0}")
    rospy.loginfo_throttle(1.0, f"camera1 status: {st1} ; heartbeat: {_hb_counter_cam1}")

    heartbeat_cam0.data = _pack_heartbeat(st0, _hb_counter_cam0)
    heartbeat_cam1.data = _pack_heartbeat(st1, _hb_counter_cam1)

    _pub_camera0_safety.publish(heartbeat_cam0)
    _pub_camera1_safety.publish(heartbeat_cam1)

    _hb_counter_cam0 = (_hb_counter_cam0 + 1) % 256
    _hb_counter_cam1 = (_hb_counter_cam1 + 1) % 256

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
                "stamp_ms": int(last_bucket_terrain_delta_msg.header.stamp.to_sec() * 1000)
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

    # 选择 dtype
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
        # 兜底按 mono8 解析
        dtype = np.uint8
        bytes_per_px = 1

    try:
        raw = np.frombuffer(data, dtype=dtype)
    except Exception:
        return None

    # 按 step 重建每行（避免含 padding 的情况）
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

    # 转为 uint8
    if raw2d.dtype == np.uint8:
        gray_u8 = raw2d
    else:
        try:
            gray_u8 = cv2.normalize(raw2d, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        except Exception:
            return None

    return gray_u8


def gray_range_image_callback(msg):
    """订阅 /gray_range_image，将图像处理为 360x640 后 JPEG+base64 推送 Redis(excavator_data_range)。"""
    global range_redis, _last_range_redis_reconnect_ts
    global redis_list_range, redis_range_trim_len

    gray = _ros_image_to_gray_u8(msg)
    if gray is None:
        rospy.logwarn_throttle(5.0, "[range] 解析 /gray_range_image 失败")
        return

    target_h, target_w = 360, 640
    h, w = gray.shape[:2]
    if h <= 0 or w <= 0:
        return

    # 先尝试按“高度=360”等比缩放；若宽度超出 640，则改为按“宽度=640”等比缩放，再上下 padding。
    try:
        scale = float(target_h) / float(h)
        new_w = int(round(w * scale))
        if new_w <= target_w:
            resized = cv2.resize(gray, (new_w, target_h), interpolation=cv2.INTER_NEAREST)
            canvas = np.zeros((target_h, target_w), dtype=np.uint8)
            x0 = (target_w - new_w) // 2
            canvas[:, x0:x0 + new_w] = resized
        else:
            new_h = int(round(h * (float(target_w) / float(w))))
            new_h = max(1, min(new_h, target_h))
            resized = cv2.resize(gray, (target_w, new_h), interpolation=cv2.INTER_NEAREST)
            canvas = np.zeros((target_h, target_w), dtype=np.uint8)
            y0 = (target_h - new_h) // 2
            canvas[y0:y0 + new_h, :] = resized
    except Exception as e:
        rospy.logwarn_throttle(5.0, f"[range] resize/pad 失败: {e}")
        return

    # JPEG + base64
    try:
        ok, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        if not ok:
            rospy.logwarn_throttle(5.0, "[range] JPEG 编码失败")
            return
        b64 = base64.b64encode(buf).decode("ascii")
        ts_ms = int(msg.header.stamp.to_sec() * 1000)
        payload = {"ts": ts_ms, "w": target_w, "h": target_h, "format": "jpeg_base64", "data": b64}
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


def get_storage_base_dir():
    """
    确定数据存储的根目录。必须找到U盘，否则失败。
    """
    usb_drive_path = None
    username = os.getlogin() 
    # username = "nvidia"

    possible_media_paths = [f"/media/{username}", "/media", "/mnt"]
    
    
    for path in possible_media_paths:
        if os.path.isdir(path):
            try:
                drives = [d for d in os.listdir(path) if os.path.isdir(os.path.join(path, d)) and not d.startswith('.')]
                if drives:
                    usb_drive_path = os.path.join(path, drives[0])
                    rospy.loginfo(f"检测到U盘路径: {usb_drive_path}")
                    break
            except OSError:
                continue
    
    if not usb_drive_path:
        rospy.logfatal("未检测到U盘！请插入U盘后重试。采集任务已中止。")
        return None
    
    base_dir = usb_drive_path
    today_str = datetime.datetime.now().strftime("%Y%m%d")
    storage_dir = os.path.join(base_dir, f"excavator_data_{today_str}")
    
    try:
        os.makedirs(storage_dir, exist_ok=True)
        rospy.loginfo(f"数据将保存到: {storage_dir}")
        rospy.set_param('/excavator_data_path', storage_dir)
        rospy.loginfo(f"已将存储路径发布到ROS参数 '/excavator_data_path'")
        return storage_dir
    except OSError as e:
        rospy.logfatal(f"在U盘上创建目录 '{storage_dir}' 失败: {e}。请检查U盘权限或剩余空间。采集任务已中止。")
        return None


# --- 摄像头采集函数 ---

# def camer_only(camera_index, pause_event, path_queue):
def camer_only(camera_index, pause_event, path_queue,
               redis_host, redis_port, redis_db, redis_list_key, redis_trim_len,
               stream_status_value):
    """
    负责单个摄像头的图像采集。现在从队列接收保存路径。
    """
    session_path = None # 当前会话的保存路径
    # --- 初始化摄像头 ---
    beijing_tz = pytz.timezone('Asia/Shanghai')
    # 优先使用 V4L2 后端（Linux）
    try:
        cap = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)
    except Exception:
        cap = cv2.VideoCapture(camera_index)

    if not cap.isOpened():
        rospy.logerr(f"错误: 无法打开摄像头 {camera_index}")
        try:
            if stream_status_value is not None:
                stream_status_value.value = 1
        except Exception:
            pass
        return

    # --- 建立 Redis 连接（子进程各自维护），失败时定期重连 ---  
    r = None
    last_reconnect_ts = 0.0
    def connect_redis():
        try:
            client = redis.Redis(host=redis_host, port=redis_port, db=redis_db, socket_timeout=1.5)
            client.ping()
            rospy.loginfo(f"[Camera {camera_index}] 已连接 Redis {redis_host}:{redis_port}, list={redis_list_key}")
            return client
        except Exception as e:
            rospy.logwarn(f"[Camera {camera_index}] 连接 Redis 失败: {e}")
            return None
    r = connect_redis()
    last_reconnect_ts = time.time()

    rospy.loginfo(f"摄像头 {camera_index} 已打开，进入拉流循环。")

    dev_path = f"/dev/video{int(camera_index)}"

    # --- 关键：watchdog 机制 ---
    # 某些相机/驱动在拔掉后可能导致 cap.read() 阻塞或仍返回缓存帧，
    # 仅靠 ret 判断会出现 st 仍为 0 的误判。
    watchdog_timeout_s = 0.6
    reconnect_cooldown_s = 0.8
    last_ok_ts = 0.0
    last_reopen_ts = 0.0
    latest_frame = None
    latest_lock = threading.Lock()
    cap_lock = threading.Lock()
    stop_reader = threading.Event()
    reader_thread = None
    reader_gen = 0

    def _reader_loop(gen_id, stop_evt):
        nonlocal cap, last_ok_ts, latest_frame, reader_gen
        while (not rospy.is_shutdown()) and (not stop_evt.is_set()):
            try:
                with cap_lock:
                    local_cap = cap
                ret, frame = local_cap.read()
                if ret and frame is not None and getattr(frame, "size", 0) > 0:
                    # 旧线程（重连前创建）即使后来解除阻塞，也不再写入共享帧
                    if gen_id != reader_gen:
                        continue
                    with latest_lock:
                        latest_frame = frame
                    last_ok_ts = time.time()
            except Exception:
                # 不在这里重连，交给主循环统一处理
                pass

    def _start_reader():
        nonlocal reader_thread, stop_reader, reader_gen
        reader_gen += 1
        stop_reader = threading.Event()
        reader_thread = threading.Thread(
            target=_reader_loop,
            args=(reader_gen, stop_reader),
            name=f"cam{camera_index}_reader_g{reader_gen}",
            daemon=True
        )
        reader_thread.start()

    _start_reader()

    while not rospy.is_shutdown():
        try:
            now = time.time()

            # 判定异常：设备节点消失 或 超过 watchdog_timeout 没拿到新帧
            dev_missing = (not os.path.exists(dev_path))
            stale = (last_ok_ts <= 0.0) or ((now - last_ok_ts) > watchdog_timeout_s)

            if dev_missing or stale:
                try:
                    if stream_status_value is not None:
                        stream_status_value.value = 1
                except Exception:
                    pass

                if dev_missing:
                    rospy.logwarn_throttle(2.0, f"[Camera {camera_index}] 设备节点不存在: {dev_path}，判定拉流异常。")
                else:
                    rospy.logwarn_throttle(2.0, f"[Camera {camera_index}] 超过 {watchdog_timeout_s}s 未获取新帧，判定拉流异常。")

                # 周期性尝试重连（避免疯狂 reopen）
                if (now - last_reopen_ts) > reconnect_cooldown_s:
                    last_reopen_ts = now

                    # 先停止当前 reader（若其在 read() 阻塞，join 超时后也不阻塞主循环）
                    try:
                        stop_reader.set()
                        if reader_thread is not None:
                            reader_thread.join(timeout=0.2)
                    except Exception:
                        pass

                    with cap_lock:
                        try:
                            cap.release()
                        except Exception:
                            pass
                        try:
                            cap = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)
                        except Exception:
                            cap = cv2.VideoCapture(camera_index)

                    # 关键：重连后必须重启 reader。否则旧 reader 卡死时永远不会读取新 cap。
                    try:
                        with latest_lock:
                            latest_frame = None
                        last_ok_ts = 0.0
                        _start_reader()
                    except Exception as e:
                        rospy.logwarn(f"[Camera {camera_index}] 重启 reader 失败: {e}")
                time.sleep(0.02)
                continue

            # 拉流正常
            try:
                if stream_status_value is not None:
                    stream_status_value.value = 0
            except Exception:
                pass

            # 读取最新帧（由 reader thread 更新）
            with latest_lock:
                frame = latest_frame
            if frame is None:
                # 极短窗口内可能为空，下一轮再取
                time.sleep(0.002)
                continue

            # --- 将当前帧发送到 Redis（与落盘逻辑解耦，不改变原有保存流程） ---
            try:
                now = time.time()
                if r is None and (now - last_reconnect_ts) > 2.0:
                    r = connect_redis()
                    last_reconnect_ts = now
                if r is not None:
                    # 为降低带宽，统一缩放到 640x360，并以 JPEG 压缩
                    frame_redis = cv2.resize(frame, (640, 360))
                    ok, buf = cv2.imencode(".jpg", frame_redis, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
                    if ok:
                        b64 = base64.b64encode(buf.tobytes()).decode("ascii")
                        payload = {
                            "ts": int(now * 1000),
                            "w": 640,
                            "h": 360,
                            "format": "jpeg_base64",
                            "data": b64
                        }
                        r.rpush(redis_list_key, json.dumps(payload))
                        r.ltrim(redis_list_key, -redis_trim_len, -1)
            except Exception as e:
                # 发送失败不影响原有功能，置空连接以便下次重连
                rospy.logwarn(f"[Camera {camera_index}] 发送到 Redis 失败: {e}")
                r = None


            # 检查是否处于“保存”状态
            if pause_event.is_set():
                # 如果是“保存”状态，但还没有会话路径，就从队列里取一个
                # get() 方法会阻塞，直到队列中有可用的项
                if session_path is None:
                    try:
                        # 设置一个超时，避免在主进程出问题时无限期阻塞
                        session_path = path_queue.get(timeout=5)
                        rospy.loginfo(f"[Camera {camera_index}] 已获取新会话路径: {session_path}")
                    except Exception:
                        rospy.logerr(f"[Camera {camera_index}] 等待会话路径超时，将跳过此轮保存。")
                        # 清除暂停事件，等待下一轮指令
                        pause_event.clear()
                        continue
                
                # 有了会话路径，开始保存
                beijing_now = datetime.datetime.now(beijing_tz)
                # frame = cv2.resize(frame, (1920, 1080))
                # frame = cv2.resize(frame, (640, 480))
                frame = cv2.resize(frame, (640, 360))                
                timestamp_text = "beijing_timestamp: " + beijing_now.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
                # cv2.putText(frame, timestamp_text, (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2) #timestamp
                
                unix_timestamp_ms = int(beijing_now.timestamp() * 1000)
                image_filename = f"{unix_timestamp_ms}.jpg"
                frame_path = os.path.join(session_path, image_filename)
                cv2.imwrite(frame_path, frame)
            else:
                # 如果是“暂停”状态，重置会话路径，以便下次开始时能获取新的路径
                if session_path is not None:
                    rospy.loginfo(f"[Camera {camera_index}] 暂停保存，会话 {session_path} 已结束。")
                    session_path = None
                time.sleep(0.01)

        except Exception as e:
            rospy.logerr(f"摄像头 {camera_index} 发生错误: {e}")
            try:
                if stream_status_value is not None:
                    stream_status_value.value = 1
            except Exception:
                pass
            break
            
    # 停止 reader thread
    try:
        stop_reader.set()
        if reader_thread is not None:
            reader_thread.join(timeout=0.2)
    except Exception:
        pass

    cap.release()
    cv2.destroyAllWindows()
    rospy.loginfo(f"摄像头 {camera_index} 进程已终止。")

# --- 主控制函数 ---

def start_capture():
    """启动或恢复数据采集，并创建所有需要的目录。"""
    global capture_state, active_processes, STORAGE_BASE_DIR
    
    rospy.loginfo("正在启动数据采集...")

     # --- 在节点启动时，确定并创建数据存储根目录 ---
    STORAGE_BASE_DIR = get_storage_base_dir()
    if not STORAGE_BASE_DIR:
        rospy.logfatal("无法确定或创建数据存储目录，节点将退出。")
        capture_state = 'stopped' # 重置状态以允许新指令
        return

    # --- 1. 创建并分发摄像头会话目录 ---
    rospy.loginfo("正在创建摄像头会话目录...")
    base_camera_dir = os.path.join(STORAGE_BASE_DIR, "camera_data")
    for i in range(2):
        cam_name = f"camera_{i}"
        session_name = datetime.datetime.now().strftime("%Y%m%d%H%M%S") + f"_{cam_name}"
        session_path = os.path.join(base_camera_dir, session_name)
        os.makedirs(session_path, exist_ok=True)
        
        # 将新创建的路径放入对应的队列
        path_queue = camera_path_queues.get(cam_name)
        if path_queue:
            path_queue.put(session_path)
            rospy.loginfo(f"已为 {cam_name} 分配路径: {session_path}")

    # --- 2. 启动 Rosbag 录制 ---
    bag_dir = os.path.join(STORAGE_BASE_DIR, "bag")
    os.makedirs(bag_dir, exist_ok=True)
    
    bag_filename = os.path.join(bag_dir, datetime.datetime.now().strftime("%Y%m%d-%H%M%S") + ".bag")
    # topics_to_record = "/imu_topic_boom /imu_topic_arm /imu_topic_bucket /imu_topic_vehicle /rtk_can_msg /excavator_fusion_msg /bucket_local_position /bucket_rotation_local_position /joints_angles /loadTraj_maxZ /loadTraj_maxBoom /digPointXYZ /excavator_state /excavator_state_flag /angular_velocity /swivel_angle"
    topics_to_record = "/rslidar_points /imu_topic_boom /imu_topic_arm /imu_topic_bucket /imu_topic_vehicle /rtk_can_msg /joints_velocity /evcavator_joystick_topic /bucket_local_position /bucket_rotation_local_position /joints_angles /terrain_pointcloud /excavation_gridmap /excavation_gridmap1 /angular_velocity /swivel_angle /bucket_terrain_delta_position /gray_range_image"

    rosbag_command = f"rosbag record -o '{bag_filename}' {topics_to_record}"
    
    rospy.loginfo(f"执行 Rosbag 命令: {rosbag_command}")
    active_processes["rosbag"] = subprocess.Popen(rosbag_command, shell=True, preexec_fn=os.setsid)

    # --- 3. 恢复摄像头帧保存 ---
    rospy.loginfo("正在恢复摄像头帧保存...")
    for cam_event in camera_pause_events.values():
        if cam_event:
            cam_event.set()

    # --- 4. 更新状态 ---
    time.sleep(2)
    rosbag_ok = active_processes["rosbag"] and active_processes["rosbag"].poll() is None
    camera0_ok = active_processes["camera_0"] and active_processes["camera_0"].is_alive()
    camera1_ok = active_processes["camera_1"] and active_processes["camera_1"].is_alive()

    if rosbag_ok and camera0_ok and camera1_ok:
        rospy.loginfo("确认所有采集任务已启动/恢复。")
        capture_state = 'running'
    else:
        rospy.logwarn("一个或多个采集进程未能成功启动。正在执行清理...")
        if not rosbag_ok: rospy.logerr("失败：Rosbag 进程未运行。")
        if not camera0_ok: rospy.logerr("失败：摄像头 0 进程未运行。")
        if not camera1_ok: rospy.logerr("失败：摄像头 1 进程未运行。")
        stop_capture()
        capture_state = 'stopped'


def stop_capture():
    """停止或暂停数据采集"""
    global capture_state, active_processes
    rospy.loginfo("正在暂停数据采集...")
    # --- 1. 暂停摄像头帧保存 ---
    rospy.loginfo("正在暂停摄像头帧保存...")
    for cam_event in camera_pause_events.values():
        if cam_event:
            cam_event.clear()
    # --- 2. 停止 Rosbag 录制 ---
    rosbag_process = active_processes.get("rosbag")
    if rosbag_process and rosbag_process.poll() is None:
        rospy.loginfo(f"正在向 Rosbag 进程 (PID: {rosbag_process.pid}) 发送 SIGINT 信号...")
        try:
            os.killpg(os.getpgid(rosbag_process.pid), signal.SIGINT)
            rospy.loginfo("已成功发送停止信号至 Rosbag 进程。")
        except (OSError, ProcessLookupError) as e:
            rospy.logerr(f"停止 Rosbag 进程失败: {e}")
    active_processes["rosbag"] = None
    
    rospy.loginfo("所有采集任务已暂停。")
    capture_state = 'stopped'

def cleanup_on_shutdown():
    """在ROS节点关闭时被调用，确保所有子进程都被终止"""
    rospy.loginfo("ROS 节点关闭，执行最终清理...")    
    if capture_state == 'running':
        stop_capture()
    for cam_name, process in active_processes.items():
        if "camera" in cam_name and process and process.is_alive():
            rospy.loginfo(f"正在终止 {cam_name} 进程...")
            process.terminate()
            process.join(timeout=2)
            if process.is_alive():
                rospy.logwarn(f"{cam_name} 未能在2秒内终止，将强制终止。")
                process.kill()
            rospy.loginfo(f"{cam_name} 已终止。")
    
    rospy.loginfo("清理完成。")


def switch_callback(msg):
    """/data_capture_switch 话题的回调函数"""
    global capture_state
    # 1. 状态锁：如果正在启动或停止过程中，忽略任何新指令
    if capture_state in ['starting', 'stopping']:
        rospy.logwarn(f"正在 '{capture_state}'，请稍后。忽略指令 {msg.data}。")
        return
    # 2. 根据接收到的消息数据执行不同逻辑
    if msg.data == 1:
        if capture_state == 'running':
            rospy.loginfo("当前已在 'running' 状态，忽略启动指令。")
            return
        
        rospy.loginfo(f"接收到启动指令: {msg.data}，当前状态: '{capture_state}'。准备执行操作。")
        capture_state = 'starting' 
        try:
            start_capture()
        except Exception as e:
            rospy.logerr(f"启动采集时发生严重错误: {e}")
            capture_state = 'stopped'

    elif msg.data == 0:
        if capture_state == 'stopped':
            rospy.loginfo("当前已在 'stopped' 状态，忽略停止指令。")
            return
            
        rospy.loginfo(f"接收到停止指令: {msg.data}，当前状态: '{capture_state}'。准备执行操作。")
        capture_state = 'stopping'
        try:
            stop_capture()
        except Exception as e:
            rospy.logerr(f"停止采集时发生严重错误: {e}")
            capture_state = 'stopped'

    elif msg.data == 2:  # 新增逻辑：接收到状态检查失败的信号
        rospy.logerr("状态检查不通过，不开始采集。请检查U盘是否插入，以及需要采集的topic是否正常发出。")
        # 此消息只用于提示，不改变当前采集状态
    else: # 处理所有其他无效指令
        rospy.logwarn(f"接收到无效指令: {msg.data}。有效指令为 0, 1, 2。")


def controller_node():
    """初始化 ROS 节点、摄像头进程和订阅者"""
    # global active_processes, camera_pause_events, STORAGE_BASE_DIR, camera_path_queues
    global active_processes, camera_pause_events, camera_path_queues

    rospy.init_node('data_capture_controller', anonymous=True)

    # --- 新增：心跳安全话题发布（10Hz） ---
    global _pub_camera0_safety, _pub_camera1_safety
    _pub_camera0_safety = rospy.Publisher('/camera0Safety_topic', Int32, queue_size=10)
    _pub_camera1_safety = rospy.Publisher('/camera1Safety_topic', Int32, queue_size=10)

    # --- 读取 Redis 参数（兼容 C++ 节点使用的 tcp://host:port 形式） ---
    redis_host_param = rospy.get_param("~redis_host", "tcp://127.0.0.1:6379")
    redis_port_param = int(rospy.get_param("~redis_port", 6379))
    redis_db   = int(rospy.get_param("~redis_db", 0))
    redis_list_camera0 = rospy.get_param("~redis_list_camera0", "excavator_data_camera0")
    redis_list_camera1 = rospy.get_param("~redis_list_camera1", "excavator_data_camera1")
    redis_trim_len = int(rospy.get_param("~redis_trim_len", 20))
    # 新增：状态数据列表与裁剪长度
    global redis_list_stream, redis_stream_trim_len
    global redis_list_graymap, redis_gray_trim_len  # 新增
    global redis_list_range, redis_range_trim_len
    redis_list_stream = rospy.get_param("~redis_list_stream", "excavator_data_stream")
    redis_stream_trim_len = int(rospy.get_param("~redis_stream_trim_len", 20))
    # 新增：灰度图列表与裁剪长度
    redis_list_graymap = rospy.get_param("~redis_list_graymap", "excavator_data_graymap")
    redis_gray_trim_len = int(rospy.get_param("~redis_gray_trim_len", 20))
    # 新增：range picture 列表与裁剪长度
    redis_list_range = rospy.get_param("~redis_list_range", "excavator_data_range")
    redis_range_trim_len = int(rospy.get_param("~redis_range_trim_len", 20))

    
    # 解析 tcp://host:port 或直接 host 形式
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

    # 初始化状态数据 Redis 连接
    connect_stream_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)
    connect_gray_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)
    connect_range_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)

    # 注册状态话题订阅（不影响原有摄像头与开关逻辑）
    rospy.Subscriber("/joints_angles", JointAngles, joints_angles_callback, queue_size=10)
    rospy.Subscriber("/swivel_angle", Float32, swivel_angle_callback, queue_size=10)
    rospy.Subscriber("/rtk_can_msg", rtk_cgi610, rtk_callback, queue_size=50)

    rospy.Subscriber("/bucket_terrain_delta_position", PointStamped, bucket_terrain_delta_callback, queue_size=10)
    rospy.loginfo("已订阅 /bucket_terrain_delta_position，将 x/y/z 合并到 stream 并推送 Redis。")

    rospy.Subscriber("/gray_range_image", RosImage, gray_range_image_callback, queue_size=3)
    rospy.loginfo("已订阅 /gray_range_image，处理为 360x640 后推送 Redis(excavator_data_range)。")
    
    rospy.Subscriber("/excavation_gridmap", GridMapMsg, gridmap_msg_callback, queue_size=3)
    rospy.loginfo("已订阅 /excavation_gridmap 用于 grayscale->640x360 并推送 Redis。")

    # --- 创建并启动所有摄像头进程 ---
    rospy.loginfo("正在初始化并启动摄像头进程 (初始为暂停状态)...")
    for i in range(2):
        cam_name = f"camera_{i}"
        pause_event = Event()
        path_queue = Queue() # 为每个进程创建一个队列        
        camera_pause_events[cam_name] = pause_event
        camera_path_queues[cam_name] = path_queue # 保存队列句柄

        # 共享状态：0=正常拉流，1=异常（默认先按异常，直到读到第一帧）
        status_value = Value('i', 1)
        camera_stream_status[cam_name] = status_value
        
        # 将队列作为参数传递给子进程
        # process = Process(target=camer_only, args=(i, pause_event, path_queue))
        list_key = redis_list_camera0 if i == 0 else redis_list_camera1
        process = Process(target=camer_only,
                          args=(i, pause_event, path_queue,
                          redis_host, redis_port, redis_db, list_key, redis_trim_len,
                          status_value))

        active_processes[cam_name] = process
        process.start()
    # --- 增加启动后的健康检查 ---
    rospy.loginfo("等待摄像头进程初始化...")
    time.sleep(3)
    all_cameras_ok = True
    for cam_name, process in active_processes.items():
        if "camera" in cam_name:
            if not process.is_alive():
                rospy.logfatal(f"启动失败：{cam_name} 进程未能成功启动或已意外退出。")
                all_cameras_ok = False    
    if not all_cameras_ok:
        rospy.logfatal("一个或多个摄像头进程启动失败，正在执行清理并关闭节点。")
        cleanup_on_shutdown() # 清理掉任何可能已经启动的进程
        return # 终止节点

    rospy.loginfo("所有摄像头进程已在后台启动并等待指令。")

    # 10Hz 心跳定时器：只要节点运行就发布 0-255 循环计数
    rospy.Timer(rospy.Duration(0.1), _heartbeat_timer_cb)

    rospy.Subscriber('/data_capture_switch', Int8, switch_callback, queue_size=1)
    rospy.loginfo("数据采集控制器节点已就绪，正在监听 /data_capture_switch 话题。")
    rospy.on_shutdown(cleanup_on_shutdown)
    rospy.spin()

if __name__ == '__main__':
    try:
        controller_node()
    except rospy.ROSInterruptException:
        rospy.loginfo("ROS 中断，程序退出。")