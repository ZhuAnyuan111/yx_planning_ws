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
无人挖机——数采节点      wuql17     2025/11/14    将灰度图resize之后实时发送给redis，作为ACT的数据输入【已测试,4数据硬盘写入 + 4数据发送到 redis】
无人挖机——数采节点      wuql17     2025/11/20    删除根据信号进行硬盘保存，将两个摄像头数据实时发送给NAS；最后通过event清理进程【已测试,2cam发送到NAS + 4数据发送到 redis】
无人挖机——数采节点      wuql17     2025/11/25    修复摄像头数据发送到NAS丢帧问题【已测试】
无人挖机——双域控通信    wuql17     2026/01/06    基于data_to_NAS_and_redis.py，将输入数据发送到大脑域控，大脑域控将数据存到redis,实现双域控通信
无人挖机——双域控通信    wuql17     2026/01/14    将ubuntu22.04的推理返回结果发布到rostopic ,增加smolVLA推理结果的心跳检测【已测试】
无人挖机——双域控通信    wuql17     2026/01/15    除了将相机、状态、灰度图发送给ubuntu22.04，增加：还将这些数据发送到本机的redis给redis做推理【已测试】
无人挖机——双域控通信    wuql17     2026/02/05    增加三个高度信息与前向灰度图同步发送到ubuntu22.04和本机redis  【已修改，待测试】
无人挖机——双域控通信    wuql17     2026/04/01    将数据发送到192.168.1.120改为异步发送，就算通信不上也不影响本地redis数据的发送  【已修改，已测试】








  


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
from multiprocessing import Process, Event, Queue, Value 
import base64
import json
import redis
import numpy as np 
import requests 
import threading
from collections import deque
from geometry_msgs.msg import Pose  # 新增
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
gray_redis = None
range_redis = None
redis_list_stream = None
redis_stream_trim_len = 20
frame_counter_stream = 0
last_joints_angles_msg = None
last_swivel_angle_msg = None
last_rtk_stamp = None
last_stream_reconnect_ts = 0.0

# /bucket_terrain_delta_position 缓存
last_bucket_terrain_delta_msg = None

redis_list_graymap = None
redis_gray_trim_len = 20
_last_gray_redis_reconnect_ts = 0.0

# /gray_range_image -> Redis + NAS
redis_list_range = None
redis_range_trim_len = 20
_last_range_redis_reconnect_ts = 0.0
# smolVLA 推理动作发布器
_pred_action_pub = None
# smolVLA 推理链路状态发布器 & 状态标志
_smolvla_status_pub = None
_status_state_ok = False       # rtk_callback
_status_gridmap_ok = False     # gridmap_to_gray_and_send
_status_range_ok = False       # gray_range_image_callback
_cam0_status_val = None        # 由 camera0 子进程写入 (multiprocessing.Value)
_cam1_status_val = None        # 由 camera1 子进程写入

# 解析后的 Redis 基本参数
_parsed_redis_host = None
_parsed_redis_port = None
_parsed_redis_db = None

# NAS 异步发送（主进程：state / graymap / range）
_nas_post_queue = deque()
_nas_post_cv = threading.Condition()
_nas_post_stop = False
_nas_post_thread = None
_nas_post_queue_max = 200

# 新增：统一退出事件
shutdown_event = Event()
# STATE_NAS_URL   = "http://192.168.1.240:8082/state_data"
# GRIDMAP_NAS_URL = "http://192.168.1.240:8082/gridmap_data"
STATE_NAS_URL   = "http://192.168.1.120:8082/state_data"
GRIDMAP_NAS_URL = "http://192.168.1.120:8082/gridmap_data"
RANGE_NAS_URL  = "http://192.168.1.120:8082/range_data"


def _enqueue_nas_post(kind, url, body, timeout=0.8):
    """将 NAS 发送任务入队。
    策略：同 kind 只保留最新一条，避免 NAS 发送历史积压数据导致与本地 Redis 时序严重偏离。
    """
    with _nas_post_cv:
        # 去掉队列中同类型旧任务，仅保留最新
        if _nas_post_queue:
            kept = [item for item in _nas_post_queue if item[0] != kind]
            _nas_post_queue.clear()
            _nas_post_queue.extend(kept)

        if len(_nas_post_queue) >= _nas_post_queue_max:
            _nas_post_queue.popleft()
        _nas_post_queue.append((kind, url, body, timeout))
        _nas_post_cv.notify()


def _nas_post_worker():
    """后台线程：异步发送到 NAS，不阻塞 ROS 回调中的本机 Redis 写入。"""
    global _nas_post_stop
    global _status_state_ok, _status_gridmap_ok, _status_range_ok

    session = requests.Session()
    session.headers.update({"Content-Type": "application/json"})

    while True:
        with _nas_post_cv:
            while (not _nas_post_queue) and (not _nas_post_stop):
                _nas_post_cv.wait(timeout=0.5)
            if _nas_post_stop and (not _nas_post_queue):
                break
            kind, url, body, timeout = _nas_post_queue.popleft()

        ok = False
        resp = None
        try:
            resp = session.post(url, data=body, timeout=timeout)
            ok = (resp.status_code == 200)
            rospy.loginfo_throttle(1.0, f"[{kind}] NAS 返回: code={resp.status_code}, body={resp.text}")
        except Exception as e:
            rospy.logwarn_throttle(5.0, f"[{kind}] 发送到 NAS 失败: {e}")

        if kind == "state":
            _status_state_ok = ok
        elif kind == "range":
            _status_range_ok = ok
        elif kind == "gridmap":
            _status_gridmap_ok = ok

            # gridmap 成功时尝试解析 action 并发布
            if ok and resp is not None:
                resp_json = None
                try:
                    resp_json = resp.json()
                except ValueError:
                    resp_json = None

                if isinstance(resp_json, dict):
                    action_obj = resp_json.get("action", None)
                    if action_obj is not None:
                        _publish_pred_action_as_pose(action_obj)
                    else:
                        rospy.logwarn_throttle(5.0, "[graymap] 返回 JSON 中未找到 'action' 字段")

        _compute_and_publish_status()

    try:
        session.close()
    except Exception:
        pass


def _start_nas_post_worker():
    global _nas_post_thread, _nas_post_stop
    _nas_post_stop = False
    _nas_post_thread = threading.Thread(target=_nas_post_worker, name="nas-post-worker", daemon=True)
    _nas_post_thread.start()


def _stop_nas_post_worker():
    global _nas_post_stop, _nas_post_thread
    with _nas_post_cv:
        _nas_post_stop = True
        _nas_post_cv.notify_all()
    if _nas_post_thread is not None:
        _nas_post_thread.join(timeout=2.0)
        _nas_post_thread = None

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

def _compute_and_publish_status():
    """
    汇总 rtk / gridmap / range / camera0 / camera1 的最近一次 HTTP 状态码，
    全部为 200 时发布 1，否则发布 0。
    """
    global _smolvla_status_pub, _status_state_ok, _status_gridmap_ok, _status_range_ok
    global _cam0_status_val, _cam1_status_val

    if _smolvla_status_pub is None:
        return

    cam0_ok = bool(_cam0_status_val.value) if _cam0_status_val is not None else False
    cam1_ok = bool(_cam1_status_val.value) if _cam1_status_val is not None else False

    overall_ok = _status_state_ok and _status_gridmap_ok and _status_range_ok and cam0_ok and cam1_ok

    msg = Int8()
    msg.data = 1 if overall_ok else 0
    _smolvla_status_pub.publish(msg)

    rospy.loginfo_throttle(
        1.0,
        f"[smolVLA] 状态汇总: state={int(_status_state_ok)}, "
        f"gridmap={int(_status_gridmap_ok)}, "
        f"range={int(_status_range_ok)}, "
        f"cam0={int(cam0_ok)}, cam1={int(cam1_ok)}, "
        f"status={msg.data}"
    )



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
    global frame_counter_stream, last_joints_angles_msg, last_swivel_angle_msg
    global last_rtk_stamp, _status_state_ok
    global stream_redis, last_stream_reconnect_ts
    global redis_list_stream, redis_stream_trim_len
    global _parsed_redis_host, _parsed_redis_port, _parsed_redis_db
    global last_bucket_terrain_delta_msg
    last_rtk_stamp = msg.header.stamp.to_sec()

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

    payload["rtk_stamp_ms"] = int(msg.header.stamp.to_sec() * 1000)
    for attr in ["lat", "lon", "height"]:
        if hasattr(msg, attr):
            payload.setdefault("rtk", {})[attr] = round5(getattr(msg, attr))

    frame_obj = {frame_key: payload}
    # --- 写状态到 Redis（本机） ---
    now = time.time()
    if (stream_redis is None) and (now - last_stream_reconnect_ts > 2.0) and (_parsed_redis_host is not None):
        connect_stream_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)
        last_stream_reconnect_ts = now

    if stream_redis is not None and redis_list_stream:
        try:
            pipe = stream_redis.pipeline(transaction=False)
            pipe.rpush(redis_list_stream, json.dumps(frame_obj))
            pipe.ltrim(redis_list_stream, -redis_stream_trim_len, -1)
            pipe.execute()
        except Exception as e:
            rospy.logwarn_throttle(5.0, f"[state] 写 Redis 失败，断开连接等待重连: {e}")
            stream_redis = None

    # NAS 改为异步发送，避免阻塞本地 Redis 实时写入
    _enqueue_nas_post("state", STATE_NAS_URL, json.dumps(frame_obj), timeout=0.8)
    frame_counter_stream += 1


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
    """订阅 /gray_range_image：宽=512 等比缩放，padding 到 360x640，JPEG+base64 后发 Redis+NAS。"""
    global range_redis, _last_range_redis_reconnect_ts
    global redis_list_range, redis_range_trim_len
    global _parsed_redis_host, _parsed_redis_port, _parsed_redis_db
    global _status_range_ok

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

    # --- 写 range 到 Redis（本机） ---
    now = time.time()
    if (range_redis is None) and (now - _last_range_redis_reconnect_ts > 2.0) and (_parsed_redis_host is not None):
        connect_range_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)
        _last_range_redis_reconnect_ts = now

    if range_redis is not None and redis_list_range:
        try:
            pipe = range_redis.pipeline(transaction=False)
            pipe.rpush(redis_list_range, json.dumps(payload))
            pipe.ltrim(redis_list_range, -redis_range_trim_len, -1)
            pipe.execute()
        except Exception as e:
            rospy.logwarn_throttle(5.0, f"[range] 写 Redis 失败，断开连接等待重连: {e}")
            range_redis = None

    # NAS 改为异步发送，避免阻塞本地 Redis 实时写入
    _enqueue_nas_post("range", RANGE_NAS_URL, json.dumps(payload), timeout=0.8)

def gridmap_to_gray_and_send(msg):
    """
    从 GridMap 消息里取 'grayscale' 层，生成 640x360 灰度图并推送 Redis。
    兼容两种 data 形式：
      A) 扁平 float32 数组（标准 grid_map_msgs/GridMap）
      B) 每层一个 Float32MultiArray（非标准发布方式）
    """
    global gray_redis, _last_gray_redis_reconnect_ts, _status_gridmap_ok
    global redis_list_graymap, redis_gray_trim_len
    global _parsed_redis_host, _parsed_redis_port, _parsed_redis_db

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
    
     # --- 写灰度图到 Redis（本机） ---
    now = time.time()
    if (gray_redis is None) and (now - _last_gray_redis_reconnect_ts > 2.0) and (_parsed_redis_host is not None):
        connect_gray_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)
        _last_gray_redis_reconnect_ts = now

    if gray_redis is not None and redis_list_graymap:
        try:
            pipe = gray_redis.pipeline(transaction=False)
            pipe.rpush(redis_list_graymap, json.dumps(payload))
            pipe.ltrim(redis_list_graymap, -redis_gray_trim_len, -1)
            pipe.execute()
        except Exception as e:
            rospy.logwarn_throttle(5.0, f"[graymap] 写 Redis 失败，断开连接等待重连: {e}")
            gray_redis = None
    
    # # 发送到 NAS
    # try:
    #     r = requests.post(
    #         GRIDMAP_NAS_URL,
    #         data=json.dumps(payload),
    #         headers={"Content-Type": "application/json"},
    #         timeout=0.8,
    #     )
    #     if r.status_code != 200:
    #         rospy.logwarn_throttle(5.0, f"[graymap] NAS 返回码 {r.status_code}")
    # except Exception as e:
    #     rospy.logwarn_throttle(5.0, f"[graymap] 发送灰度图到 NAS 失败: {e}")

    # NAS 改为异步发送，避免阻塞本地 Redis 实时写入
    _enqueue_nas_post("gridmap", GRIDMAP_NAS_URL, json.dumps(payload), timeout=0.8)


def gridmap_msg_callback(msg):
    try:
        gridmap_to_gray_and_send(msg)
    except Exception as e:
        rospy.logwarn_throttle(5.0, f"[graymap] 回调异常: {e}")


def _publish_pred_action_as_pose(action_obj):
    """
    将从 ubuntu2204_receive_data 返回的 action 对象解析为 4 个数，
    并以 geometry_msgs/Pose 的 orientation 形式发布：
      orientation.x <- 第4个数
      orientation.y <- 第1个数
      orientation.z <- 第2个数
      orientation.w <- 第3个数
    """
    global _pred_action_pub
    if _pred_action_pub is None:
        return
    if action_obj is None:
        return

    # 1) 先尽量拿到一个 list[float]
    arr = None

    # 直接是 list/tuple 的情况
    if isinstance(action_obj, (list, tuple)):
        arr = list(action_obj)
    elif isinstance(action_obj, dict):
        # 常见几种包装方式做一下适配
        if "action" in action_obj and isinstance(action_obj["action"], (list, tuple)):
            arr = list(action_obj["action"])
        elif "data" in action_obj and isinstance(action_obj["data"], (list, tuple)):
            arr = list(action_obj["data"])
        else:
            # 尝试按 "0","1","2","3"... 的键顺序取
            keys = sorted(
                [k for k in action_obj.keys() if str(k).isdigit()],
                key=lambda x: int(x)
            )
            if keys:
                arr = [action_obj[k] for k in keys]

    if not arr or len(arr) < 4:
        rospy.logwarn_throttle(5.0, f"[action] 无法从返回值中解析出 4 个元素, 原始: {action_obj}")
        return

    try:
        a1 = float(arr[0])
        a2 = float(arr[1])
        a3 = float(arr[2])
        a4 = float(arr[3])
    except Exception as e:
        rospy.logwarn_throttle(5.0, f"[action] 转换为 float 失败: {e}, 原始: {arr}")
        return

    pose = Pose()
    pose.orientation.x = a4  # 第4个
    pose.orientation.y = a1  # 第1个
    pose.orientation.z = a2  # 第2个
    pose.orientation.w = a3  # 第3个

    _pred_action_pub.publish(pose)
    rospy.loginfo_throttle(
        1.0,
        f"[action] 发布 Pose: "
        f"ox={pose.orientation.x:.4f}, "
        f"oy={pose.orientation.y:.4f}, "
        f"oz={pose.orientation.z:.4f}, "
        f"ow={pose.orientation.w:.4f}"
    )



# 摄像头进程：内部双线程
def camera_process(cam_index,
                   redis_host, redis_port, redis_db,
                   redis_list_key, redis_trim_len,
                   nas_url,
                   jpeg_quality=90,
                   resize=(640, 360),
                   http_timeout=0.8,
                   queue_max=200,
                   exit_event=None,
                   status_value=None):
    q_redis = deque()
    q_nas = deque()
    q_lock_redis = threading.Lock()
    q_lock_nas = threading.Lock()
    q_cv_redis = threading.Condition(q_lock_redis)
    q_cv_nas = threading.Condition(q_lock_nas)
    stop_flag = False

    session = requests.Session()
    session.headers.update({"Content-Type": "application/json"})
    redis_client = None
    last_redis_reconnect = 0.0

    def reconnect_redis():
        nonlocal redis_client, last_redis_reconnect
        try:
            c = redis.Redis(host=redis_host, port=redis_port, db=redis_db, socket_timeout=0.8)
            c.ping()
            redis_client = c
            print(f"[Camera {cam_index}] Redis 已连接 {redis_host}:{redis_port} db={redis_db}", flush=True)
        except Exception as e:
            print(f"[Camera {cam_index}] Redis 连接失败: {e}", flush=True)
            redis_client = None
        last_redis_reconnect = time.time()

    reconnect_redis()

    cap_lock = threading.Lock()
    cap = cv2.VideoCapture(cam_index)
    if not cap.isOpened():
        print(f"[Camera {cam_index}] 打开失败，退出。", flush=True)
        return

    # 读帧 watchdog：防止 cap.read() 阻塞后无法恢复
    dev_path = f"/dev/video{int(cam_index)}"
    watchdog_timeout_s = 0.8
    reconnect_cooldown_s = 1.0
    last_ok_ts = 0.0
    last_reopen_ts = 0.0
    latest_frame = None
    latest_lock = threading.Lock()
    reader_stop_evt = threading.Event()
    reader_thread = None
    reader_gen = 0

    def _reader_loop(gen_id, stop_evt):
        nonlocal cap, last_ok_ts, latest_frame, reader_gen
        while (not stop_flag) and (exit_event is None or not exit_event.is_set()) and (not stop_evt.is_set()):
            try:
                with cap_lock:
                    local_cap = cap
                ret, frame = local_cap.read()
                if ret and frame is not None and getattr(frame, "size", 0) > 0:
                    if gen_id != reader_gen:
                        continue
                    with latest_lock:
                        latest_frame = frame
                    last_ok_ts = time.time()
            except Exception:
                pass

    def _start_reader():
        nonlocal reader_stop_evt, reader_thread, reader_gen
        reader_gen += 1
        reader_stop_evt = threading.Event()
        reader_thread = threading.Thread(
            target=_reader_loop,
            args=(reader_gen, reader_stop_evt),
            name=f"cam{cam_index}-reader-g{reader_gen}",
            daemon=True
        )
        reader_thread.start()

    _start_reader()
    # print(f"[Camera {cam_index}] 进程启动 -> Redis:{redis_list_key} NAS:{nas_url}", flush=True)
    print(f"[Camera {cam_index}] 进程启动 -> NAS:{nas_url}", flush=True)


    def capture_loop():
        print(f"[Camera {cam_index}] capture thread started", flush=True)
        backoff = 0.05
        nonlocal cap, last_reopen_ts, last_ok_ts, latest_frame
        while not stop_flag and (exit_event is None or not exit_event.is_set()):
            now = time.time()
            dev_missing = (not os.path.exists(dev_path))
            stale = (last_ok_ts <= 0.0) or ((now - last_ok_ts) > watchdog_timeout_s)

            if dev_missing or stale:
                if (now - last_reopen_ts) > reconnect_cooldown_s:
                    last_reopen_ts = now
                    try:
                        reader_stop_evt.set()
                        if reader_thread is not None:
                            reader_thread.join(timeout=0.2)
                    except Exception:
                        pass

                    with cap_lock:
                        try:
                            cap.release()
                        except Exception:
                            pass
                        cap = cv2.VideoCapture(cam_index)

                    with latest_lock:
                        latest_frame = None
                    last_ok_ts = 0.0
                    _start_reader()

                time.sleep(backoff)
                backoff = min(backoff * 1.5, 0.5)
                continue

            backoff = 0.02

            with latest_lock:
                frame = None if latest_frame is None else latest_frame.copy()
            if frame is None:
                time.sleep(0.002)
                continue

            if resize:
                try:
                    frame = cv2.resize(frame, resize)
                except Exception:
                    pass
            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)])
            if not ok:
                time.sleep(0.005)
                continue
            ts_ms_int = int(time.time() * 1000)
            ts_ms_str = str(ts_ms_int)
            h, w = frame.shape[:2]
            b64 = base64.b64encode(buf).decode("ascii")
            # 构造 Redis 与 NAS payload（Redis 预先序列化，NAS body JSON）
            redis_payload = json.dumps({
                "ts": ts_ms_int,
                "w": w,
                "h": h,
                "format": "jpeg_base64",
                "data": b64
            })
            nas_body = json.dumps({
                ts_ms_str: {
                    "format": "jpg",
                    "channels": 3,
                    "width": w,
                    "height": h,
                    "data_base64": b64
                }
            }, ensure_ascii=False)

            with q_cv_redis:
                if len(q_redis) >= queue_max:
                    q_redis.popleft()  # 丢最旧
                q_redis.append(redis_payload)
                q_cv_redis.notify()

            with q_cv_nas:
                # NAS 只保留“最新帧”，避免网络抖动时发送历史帧
                if q_nas:
                    q_nas.clear()
                q_nas.append(nas_body)
                q_cv_nas.notify()
            # 无额外 sleep，最大化采集频率
        print(f"[Camera {cam_index}] capture thread stopped", flush=True)

    def sender_redis_loop():
        print(f"[Camera {cam_index}] redis sender thread started", flush=True)
        nonlocal redis_client
        while not stop_flag and (exit_event is None or not exit_event.is_set()):
            with q_cv_redis:
                if not q_redis:
                    q_cv_redis.wait(timeout=0.3)
                    if not q_redis or stop_flag or (exit_event and exit_event.is_set()):
                        continue
                redis_payload = q_redis.popleft()

            now = time.time()
            if (redis_client is None) and (now - last_redis_reconnect > 2.0):
                reconnect_redis()

            if redis_client is not None:
                try:
                    pipe = redis_client.pipeline(transaction=False)
                    pipe.rpush(redis_list_key, redis_payload)
                    pipe.ltrim(redis_list_key, -redis_trim_len, -1)
                    pipe.execute()
                except Exception as e:
                    print(f"[Camera {cam_index}] 写 Redis 失败，断开连接等待重连: {e}", flush=True)
                    redis_client = None
            time.sleep(0.005)
        print(f"[Camera {cam_index}] redis sender thread stopped", flush=True)

    def sender_nas_loop():
        print(f"[Camera {cam_index}] nas sender thread started", flush=True)
        while not stop_flag and (exit_event is None or not exit_event.is_set()):
            with q_cv_nas:
                if not q_nas:
                    q_cv_nas.wait(timeout=0.3)
                    if not q_nas or stop_flag or (exit_event and exit_event.is_set()):
                        continue
                nas_body = q_nas.popleft()

            nas_ok = False
            try:
                r = session.post(nas_url, data=nas_body, timeout=http_timeout)
                print(f"[Camera {cam_index}] NAS 返回: code={r.status_code}, body={r.text}", flush=True)
                nas_ok = (r.status_code == 200)
            except requests.RequestException as e:
                print(f"[Camera {cam_index}] NAS异常: {e}", flush=True)

            if status_value is not None:
                status_value.value = 1 if nas_ok else 0

            time.sleep(0.005)
        print(f"[Camera {cam_index}] nas sender thread stopped", flush=True)

    cap_th = threading.Thread(target=capture_loop, name=f"cam{cam_index}-cap", daemon=True)
    send_redis_th = threading.Thread(target=sender_redis_loop, name=f"cam{cam_index}-redis", daemon=True)
    send_nas_th = threading.Thread(target=sender_nas_loop, name=f"cam{cam_index}-nas", daemon=True)
    cap_th.start()
    send_redis_th.start()
    send_nas_th.start()

    # 等待退出事件
    while exit_event is None or not exit_event.is_set():
        time.sleep(0.2)

    # 停止
    stop_flag = True
    try:
        reader_stop_evt.set()
        if reader_thread is not None:
            reader_thread.join(timeout=0.2)
    except Exception:
        pass
    with q_cv_redis:
        q_cv_redis.notify_all()
    with q_cv_nas:
        q_cv_nas.notify_all()
    cap_th.join(timeout=2)
    send_redis_th.join(timeout=2)
    send_nas_th.join(timeout=2)
    try:
        with cap_lock:
            cap.release()
    except Exception:
        pass
    try:
        session.close()
    except Exception:
        pass
    print(f"[Camera {cam_index}] process exit", flush=True)


# ---- 主节点 ----
def main():
    rospy.init_node("data_capture_to_Ubuntu.04", anonymous=True)
    # 注册 SIGINT，用 Ctrl+C 触发退出
    def _sigint_handler(signum, frame):
        rospy.loginfo("收到 SIGINT，开始退出...")
        shutdown_event.set()
        rospy.signal_shutdown("Ctrl+C")
    signal.signal(signal.SIGINT, _sigint_handler)

    # 参数
    redis_host_param = rospy.get_param("~redis_host", "tcp://127.0.0.1:6379")
    redis_port_param = int(rospy.get_param("~redis_port", 6379))
    redis_db = int(rospy.get_param("~redis_db", 0))
    cam0_list = rospy.get_param("~redis_list_camera0", "excavator_data_camera0")
    cam1_list = rospy.get_param("~redis_list_camera1", "excavator_data_camera1")
    cam_trim = int(rospy.get_param("~redis_trim_len", 20))
    # 队列长度 + 编码质量 + HTTP 超时
    cam_queue_len = int(rospy.get_param("~redis_cam_queue_len", 200))
    jpeg_quality = int(rospy.get_param("~jpeg_quality", 90))
    http_timeout = float(rospy.get_param("~http_timeout", 0.8))
    global redis_list_stream, redis_stream_trim_len, redis_list_graymap, redis_gray_trim_len
    global redis_list_range, redis_range_trim_len
    redis_list_stream = rospy.get_param("~redis_list_stream", "excavator_data_stream")
    redis_stream_trim_len = int(rospy.get_param("~redis_stream_trim_len", 20))
    redis_list_graymap = rospy.get_param("~redis_list_graymap", "excavator_data_graymap")
    redis_gray_trim_len = int(rospy.get_param("~redis_gray_trim_len", 20))
    redis_list_range = rospy.get_param("~redis_list_range", "excavator_data_range")
    redis_range_trim_len = int(rospy.get_param("~redis_range_trim_len", 20))

    # 解析 host
    if isinstance(redis_host_param, str) and redis_host_param.startswith("tcp://"):
        host_port = redis_host_param[len("tcp://"):]
        if ":" in host_port:
            h, p = host_port.split(":", 1)
            redis_host = h
            try:
                redis_port = int(p)
            except ValueError:
                redis_port = redis_port_param
        else:
            redis_host = host_port
            redis_port = redis_port_param
    else:
        redis_host = str(redis_host_param)
        redis_port = redis_port_param

    global _parsed_redis_host, _parsed_redis_port, _parsed_redis_db
    _parsed_redis_host = redis_host
    _parsed_redis_port = redis_port
    _parsed_redis_db = redis_db

    # 初始化发布器：将 excavator_pred_action 以 Pose 形式发出
    global _pred_action_pub, _smolvla_status_pub
    global _cam0_status_val, _cam1_status_val
    _pred_action_pub = rospy.Publisher("/smolVLA_output_angle", Pose, queue_size=10)
    # 推理链路状态：1=全部 200, 0=任一失败
    _smolvla_status_pub = rospy.Publisher("/smolVLA_status_check", Int8, queue_size=10)
    # camera0 / camera1 状态共享变量（0=失败/未知, 1=成功）
    _cam0_status_val = Value('b', 0)
    _cam1_status_val = Value('b', 0)
    # 周期性汇总一次状态，避免只在回调里才更新
    rospy.Timer(rospy.Duration(0.5), lambda event: _compute_and_publish_status())
    _start_nas_post_worker()
    # 连接状态/灰度/range Redis
    connect_stream_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)
    connect_gray_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)
    connect_range_redis(_parsed_redis_host, _parsed_redis_port, _parsed_redis_db)

    # 订阅状态与灰度
    rospy.Subscriber("/joints_angles", JointAngles, joints_angles_callback, queue_size=10)
    rospy.Subscriber("/swivel_angle", Float32, swivel_angle_callback, queue_size=10)
    rospy.Subscriber("/rtk_can_msg", rtk_cgi610, rtk_callback, queue_size=50)
    rospy.Subscriber("/bucket_terrain_delta_position", PointStamped, bucket_terrain_delta_callback, queue_size=10)
    rospy.Subscriber("/gray_range_image", RosImage, gray_range_image_callback, queue_size=3)
    rospy.Subscriber("/excavation_gridmap", GridMapMsg, gridmap_msg_callback, queue_size=3)

    # 启动两个摄像头子进程
    # nas_cam0 = "http://192.168.1.240:8082/camera0_data"
    # nas_cam1 = "http://192.168.1.240:8082/camera1_data"
    nas_cam0 = "http://192.168.1.120:8082/camera0_data"
    nas_cam1 = "http://192.168.1.120:8082/camera1_data"
    
    # p0 = Process(target=camera_process,
    #              args=(0, redis_host, redis_port, redis_db,
    #                    cam0_list, cam_trim,
    #                    nas_cam0, jpeg_quality, (640, 360),
    #                    http_timeout, cam_queue_len, shutdown_event))
    # p1 = Process(target=camera_process,
    #              args=(1, redis_host, redis_port, redis_db,
    #                    cam1_list, cam_trim,
    #                    nas_cam1, jpeg_quality, (640, 360),
    #                    http_timeout, cam_queue_len, shutdown_event))
    p0 = Process(target=camera_process,
                 args=(0, redis_host, redis_port, redis_db,
                       cam0_list, cam_trim,
                       nas_cam0, jpeg_quality, (640, 360),
                       http_timeout, cam_queue_len, shutdown_event, _cam0_status_val))
    p1 = Process(target=camera_process,
                 args=(1, redis_host, redis_port, redis_db,
                       cam1_list, cam_trim,
                       nas_cam1, jpeg_quality, (640, 360),
                       http_timeout, cam_queue_len, shutdown_event, _cam1_status_val))
    p0.start()
    p1.start()
    rospy.loginfo("摄像头进程已启动（无U盘/无开关/实时发送到ubuntu22.04域控）。")


    def _shutdown():
        rospy.loginfo("主进程开始关闭，通知子进程退出...")
        shutdown_event.set()
        _stop_nas_post_worker()
        for p in (p0, p1):
            try:
                p.join(timeout=2)
                if p.is_alive():
                    rospy.logwarn(f"进程 {p.pid} 未及时退出，执行 terminate()")
                    p.terminate()
                    p.join(timeout=1)
                if p.is_alive():
                    rospy.logwarn(f"进程 {p.pid} 仍存活，执行 kill()")
                    p.kill()
            except Exception:
                pass
        rospy.loginfo("清理完成。")

    rospy.on_shutdown(_shutdown)
    rospy.spin()

if __name__ == "__main__":
    main()