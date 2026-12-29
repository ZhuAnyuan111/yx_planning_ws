#!/usr/bin/env python
# -*- coding: utf-8 -*-

'''
项目                   修改人     修改日期       改动
无人挖机——数采节点      wuql17     2025/08/29    开发基于按键信号的激光雷达点云、两个相机图像、挖掘机状态数据的数采节点
无人挖机——数采节点      wuql17     2025/09/01    修改按键信号的处理逻辑
无人挖机——数采节点      wuql17     2025/09/05    修改U盘路径检测逻辑
无人挖机——数采节点      wuql17     2025/09/09    将检测到的U盘路径通过ros发送给其他节点
无人挖机——数采节点      wuql17     2025/11/11    将拉流的摄像头数据及时间戳实时发送给redis
无人挖机——数采节点      wuql17     2025/11/11pm  将状态数据及时间戳实时发送给redis
无人挖机——数采节点      wuql17     2025/11/14    将灰度图resize之后实时发送给redis
无人挖机——数采节点      wuql17     2026/01/09    本机测试：将灰度图、两个静态图片、状态数据发送给redis
无人挖机——数采节点      wuql17     2026/02/05    本机测试：新增三个高度和前向灰度图发送到redis
无人挖机——数采节点      wuql17     2026/03/03    本机测试：去除ROS依赖，纯Python运行
'''

import os
import time
import cv2
import base64
import json
import redis
import numpy as np
import threading
import signal
import logging

logging.basicConfig(
    level=logging.INFO,
    format='[%(asctime)s] %(levelname)s: %(message)s',
    datefmt='%Y-%m-%d %H:%M:%S',
)
logger = logging.getLogger(__name__)

# --- Redis 配置 ---
REDIS_HOST = "127.0.0.1"
REDIS_PORT = 6379
REDIS_DB = 0
REDIS_TRIM_LEN = 20

# --- Redis 列表名 ---
LIST_CAM0  = "excavator_data_camera0"
LIST_CAM1  = "excavator_data_camera1"
LIST_GRAY  = "excavator_data_graymap"
LIST_RANGE = "excavator_data_range"
LIST_STATE = "excavator_data_stream"

# 固定图片路径（作为 camera0 / camera1 / graymap / range 的数据源）
IMG_MAIN_PATH = "/home/engineer/project/NAS/double_controller/test/data_inference/1700601537889_main.jpg"
IMG_SECOND_PATH = "/home/engineer/project/NAS/double_controller/test/data_inference/1700601537889_second.jpg"
IMG_ELEVATION_PATH = "/home/engineer/project/NAS/double_controller/test/data_inference/1700601537889_elevation.png"
IMG_RANGE_PATH = "/home/engineer/project/NAS/double_controller/test/data_inference/1700608048257.png"

# 状态数据 JSON 文件路径
JSON_STREAM_PATH = "/home/engineer/project/NAS/double_controller/test/data_inference/0.json"

# 全局停止事件
_shutdown_event = threading.Event()


def round5(val):
    try:
        return round(float(val), 5)
    except Exception:
        return val


def _make_camera_payload_from_file(path: str, target_size=(640, 360)) -> dict | None:
    """
    从本地图片生成与原 camera Redis 数据一致的 payload：
    {"ts","w","h","format":"jpeg_base64","data": "..."}
    """
    if not os.path.exists(path):
        logger.error(f"[camera-static] 图片不存在: {path}")
        return None
    img = cv2.imread(path, cv2.IMREAD_COLOR)
    if img is None:
        logger.error(f"[camera-static] 无法读取图片: {path}")
        return None

    try:
        img_resized = cv2.resize(img, target_size)
    except Exception as e:
        logger.error(f"[camera-static] resize 失败 {path}: {e}")
        return None

    ok, buf = cv2.imencode(".jpg", img_resized, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
    if not ok:
        logger.error(f"[camera-static] JPEG 编码失败: {path}")
        return None

    b64 = base64.b64encode(buf.tobytes()).decode("ascii")
    ts_ms = int(time.time() * 1000)
    h, w = img_resized.shape[:2]
    return {
        "ts": ts_ms,
        "w": w,
        "h": h,
        "format": "jpeg_base64",
        "data": b64,
    }


def push_static_images_to_redis(
    redis_host: str,
    redis_port: int,
    redis_db: int,
    list_cam0: str,
    list_cam1: str,
    list_graymap: str,
    list_range: str,
    trim_len: int,
) -> None:
    """
    后台循环：以 10Hz 频率，把四张固定图片推到 camera0/camera1/graymap/range 的 Redis 列表。
    每次都会更新 ts 字段，保持时间戳新鲜。
    """
    r = None
    last_reconnect_ts = 0.0

    while not _shutdown_event.is_set():
        now = time.time()
        if r is None and (now - last_reconnect_ts) > 2.0:
            last_reconnect_ts = now
            try:
                r = redis.Redis(
                    host=redis_host, port=redis_port, db=redis_db, socket_timeout=1.5,
                )
                r.ping()
                logger.info(
                    f"[camera-static] 已连接 Redis {redis_host}:{redis_port}, "
                    f"lists=({list_cam0}, {list_cam1}, {list_graymap}, {list_range})"
                )
            except Exception as e:
                r = None
                logger.warning(f"[camera-static] 连接 Redis 失败: {e}")

        if r is not None:
            try:
                payload1 = _make_camera_payload_from_file(IMG_MAIN_PATH)
                payload0 = _make_camera_payload_from_file(IMG_SECOND_PATH)
                payload_gray = _make_camera_payload_from_file(IMG_ELEVATION_PATH)
                payload_range = _make_camera_payload_from_file(IMG_RANGE_PATH)

                if payload0 is not None:
                    r.rpush(list_cam0, json.dumps(payload0))
                    r.ltrim(list_cam0, -trim_len, -1)
                if payload1 is not None:
                    r.rpush(list_cam1, json.dumps(payload1))
                    r.ltrim(list_cam1, -trim_len, -1)
                if payload_gray is not None:
                    r.rpush(list_graymap, json.dumps(payload_gray))
                    r.ltrim(list_graymap, -trim_len, -1)
                if payload_range is not None:
                    r.rpush(list_range, json.dumps(payload_range))
                    r.ltrim(list_range, -trim_len, -1)

            except Exception as e:
                logger.warning(f"[camera-static] 推送固定图片到 Redis 失败: {e}")
                r = None

        time.sleep(0.1)  # 10 Hz


def push_json_stream_to_redis(
    redis_host: str,
    redis_port: int,
    redis_db: int,
    list_stream: str,
    trim_len: int,
) -> None:
    """
    后台循环：以 10Hz 频率，从 0.json 逐帧读取数据并推送到 Redis。
    到达末尾后自动从头循环。
    """
    frames = []
    try:
        with open(JSON_STREAM_PATH, 'r') as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                frames.append(json.loads(line))
        logger.info(f"[stream-json] 已加载 {len(frames)} 帧数据自 {JSON_STREAM_PATH}")
    except Exception as e:
        logger.error(f"[stream-json] 无法读取 {JSON_STREAM_PATH}: {e}")
        return

    if not frames:
        logger.warning("[stream-json] 未加载到任何帧数据")
        return

    r = None
    last_reconnect_ts = 0.0
    idx = 0

    while not _shutdown_event.is_set():
        now = time.time()
        if r is None and (now - last_reconnect_ts) > 2.0:
            last_reconnect_ts = now
            try:
                r = redis.Redis(
                    host=redis_host, port=redis_port, db=redis_db, socket_timeout=1.5,
                )
                r.ping()
                logger.info(f"[stream-json] 已连接 Redis {redis_host}:{redis_port}, list={list_stream}")
            except Exception as e:
                r = None
                logger.warning(f"[stream-json] 连接 Redis 失败: {e}")

        if r is not None:
            try:
                raw_frame = frames[idx]
                frame_key = list(raw_frame.keys())[0]
                frame_val = raw_frame[frame_key]

                parts = frame_key.split(', ')
                ts = float(parts[1]) if len(parts) > 1 else time.time()
                stamp_ms = int(ts * 1000)

                payload = {}

                if 'joints_angles' in frame_val:
                    ja = frame_val['joints_angles']
                    payload['joints_angles'] = {
                        'boom': round5(ja.get('boom', 0)),
                        'arm': round5(ja.get('arm', 0)),
                        'bucket': round5(ja.get('bucket', 0)),
                    }

                if 'swivel_angle' in frame_val:
                    payload['swivel_angle'] = {
                        'data': round5(frame_val['swivel_angle'].get('data', 0))
                    }

                if 'bucket_terrain_delta_position' in frame_val:
                    btd = frame_val['bucket_terrain_delta_position']
                    payload['bucket_terrain_delta_position'] = {
                        'x': round5(btd.get('x', 0)),
                        'y': round5(btd.get('y', 0)),
                        'z': round5(btd.get('z', 0)),
                        'stamp_ms': stamp_ms,
                    }

                payload['rtk_stamp_ms'] = stamp_ms

                result = {frame_key: payload}
                r.rpush(list_stream, json.dumps(result))
                r.ltrim(list_stream, -trim_len, -1)

                idx = (idx + 1) % len(frames)
                if idx == 0:
                    logger.info(f"[stream-json] 已循环推送完一轮 {len(frames)} 帧数据到 {list_stream}")

            except Exception as e:
                logger.warning(f"[stream-json] 推送状态数据失败: {e}")
                r = None

        time.sleep(0.1)  # 10 Hz


def main():
    """启动图片推送线程和状态数据推送线程。"""
    logger.info("启动数据推送到 Redis ...")

    def signal_handler(signum, frame):
        logger.info("收到退出信号，正在停止...")
        _shutdown_event.set()

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    t_images = threading.Thread(
        target=push_static_images_to_redis,
        args=(
            REDIS_HOST, REDIS_PORT, REDIS_DB,
            LIST_CAM0, LIST_CAM1, LIST_GRAY, LIST_RANGE,
            REDIS_TRIM_LEN,
        ),
        daemon=True,
    )
    t_images.start()

    t_stream = threading.Thread(
        target=push_json_stream_to_redis,
        args=(
            REDIS_HOST, REDIS_PORT, REDIS_DB,
            LIST_STATE, REDIS_TRIM_LEN,
        ),
        daemon=True,
    )
    t_stream.start()

    logger.info("所有推送线程已启动，按 Ctrl+C 退出。")

    while not _shutdown_event.is_set():
        time.sleep(1.0)

    logger.info("程序已退出。")


if __name__ == '__main__':
    main()
