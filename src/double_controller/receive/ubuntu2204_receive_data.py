#!/usr/bin/env python
# -*- coding: utf-8 -*-

'''
项目                   修改人     修改日期       改动
无人挖机——双域控通信    wuql17     2026/01/07    ubuntu22.04的域控端接收Ubuntu20.04发送过来的数据，并发送到redis【已测试】
无人挖机——双域控通信    wuql17     2026/01/13    增加：从redis里面的key:excavator_pred_action拿出模型推理之后的动作结果，并在gridmap的返回值里面发送给ubuntu20.04
无人挖机——双域控通信    wuql17     2026/01/14    修复excavator_pred_action在gridmap的返回值里面发送给ubuntu20.04的bug【已测试】
无人挖机——双域控通信    wuql17     2026/01/15    gridmap的返回值,当excavator_pred_action没有值的时候返回300【已测试】
无人挖机——双域控通信    wuql17     2026/02/05    添加接收三个高度值及前向灰度图推送到redis,并且在redis里面拿预测数据时将7维度剪切为4维度【已修改，待测试】
无人挖机——双域控通信    wuql17     2026/07/03    新增将大脑域控上redis的手柄信号发送到小脑








'''

from flask import Flask, request, jsonify
import redis
import json
import time

# ===== Redis 配置 =====
REDIS_HOST = "127.0.0.1"
REDIS_PORT = 6379
REDIS_DB   = 0

LIST_CAM0  = "excavator_data_camera0"
LIST_CAM1  = "excavator_data_camera1"
LIST_GRAY  = "excavator_data_graymap"
LIST_STATE = "excavator_data_stream"
LIST_RANGE = "excavator_data_range"
KEY_JOYSTICK = "excavator_data_joystick"

TRIM_LEN   = 20  # 保留最近 20 条，可按需调整

r = redis.Redis(host=REDIS_HOST, port=REDIS_PORT, db=REDIS_DB,
                socket_timeout=1.0)

app = Flask(__name__)


def push_list(key: str, obj) -> None:
    """把对象序列化后推入 Redis 列表，并裁剪长度。"""
    try:
        s = json.dumps(obj, ensure_ascii=False)
        pipe = r.pipeline(transaction=False)
        pipe.rpush(key, s)
        pipe.ltrim(key, -TRIM_LEN, -1)
        pipe.execute()
    except Exception as e:
        print(f"[Redis] push to {key} failed: {e}")


def read_joystick_from_redis():
    """读取 data_capture_pkg 写入 Redis 的最新手柄信号。"""
    try:
        raw = r.get(KEY_JOYSTICK)
        if raw is None:
            return None
        if isinstance(raw, bytes):
            raw = raw.decode("utf-8")
        return json.loads(raw)
    except Exception as e:
        print(f"[Redis] read {KEY_JOYSTICK} failed: {e}")
        return None


# ===== 挖机状态流 /state_data =====
# data_to_ubuntu2204.py 中 rtk_callback 发送的是：
#   frame_obj = { "frameN, ts": { ...payload... } }
@app.route("/state_data", methods=["POST"])
def handle_state_data():
    data = request.get_json(silent=True)
    if data is None or not isinstance(data, dict) or not data:
        return jsonify({"error": "invalid json"}), 400

    # 直接整体推到 excavator_data_stream，结构保持与原来写 Redis 一致
    push_list(LIST_STATE, data)
    joystick_info = read_joystick_from_redis()
    return jsonify({
        "status": "OK",
        "excavator_data_joystick": joystick_info
    }), 200
# def handle_state_data():
#     data = request.get_json(silent=True)
#     if data is None or not isinstance(data, dict) or not data:
#         return jsonify({"error": "invalid json"}), 400

#     # 兼容 2026/02/05 增加的 bucket_terrain_delta_position 字段：
#     #   {"bucket_terrain_delta_position": {"x":..,"y":..,"z":..,"stamp_ms":..}}
#     # 这里做轻量归一化，避免前端/算法侧取值时报类型错误。
#     try:
#         for _, payload in data.items():
#             if not isinstance(payload, dict):
#                 continue
#             btd = payload.get("bucket_terrain_delta_position")
#             if btd is None:
#                 continue
#             if not isinstance(btd, dict):
#                 payload["bucket_terrain_delta_position"] = None
#                 continue

#             norm = {}
#             for axis in ("x", "y", "z"):
#                 try:
#                     norm[axis] = float(btd.get(axis))
#                 except Exception:
#                     norm[axis] = None
#             try:
#                 norm["stamp_ms"] = int(btd.get("stamp_ms")) if btd.get("stamp_ms") is not None else None
#             except Exception:
#                 norm["stamp_ms"] = None

#             payload["bucket_terrain_delta_position"] = norm
#     except Exception as e:
#         print(f"[state_data] normalize bucket_terrain_delta_position failed: {e}")

#     # 直接整体推到 excavator_data_stream，结构保持与原来写 Redis 一致
#     push_list(LIST_STATE, data)
#     return "OK", 200


# ===== RangeImage 前向灰度图 /range_data =====
# data_to_ubuntu2204.py 中 gray_range_image_callback 发送的是：
#   payload = {"ts","w","h","format":"jpeg_base64","data": base64}
@app.route("/range_data", methods=["POST"])
def handle_range_data():
    payload = request.get_json(silent=True)
    if payload is None or not isinstance(payload, dict) or not payload:
        return jsonify({"error": "invalid json"}), 400

    push_list(LIST_RANGE, payload)
    return "OK", 200


# ===== GridMap 灰度图 /gridmap_data =====
# data_to_ubuntu2204.py 中 gridmap_to_gray_and_send 发送的是：
#   payload = {"ts","w","h","format":"jpeg_base64","data": base64}

# @app.route("/gridmap_data", methods=["POST"])
# def handle_gridmap_data():
#     payload = request.get_json(silent=True)
#     if payload is None or not isinstance(payload, dict) or not payload:
#         return jsonify({"error": "invalid json"}), 400

#     # 直接存入 excavator_data_graymap，结构与原来写 Redis 一致
#     push_list(LIST_GRAY, payload)
#     return "OK", 200


@app.route("/gridmap_data", methods=["POST"])
def handle_gridmap_data():
    payload = request.get_json(silent=True)
    if payload is None or not isinstance(payload, dict) or not payload:
        return jsonify({"error": "invalid json"}), 400

    push_list(LIST_GRAY, payload)

    action_info = None
    try:
        # raw = r.get("excavator_pred_action")
        raw = r.lindex("excavator_pred_action", -1)

        if raw is not None:
            if isinstance(raw, bytes):
                raw = raw.decode("utf-8")
            action_info = json.loads(raw)
    except Exception as e:
        print(f"[Redis] read excavator_pred_action failed: {e}")
    
    if action_info == None:
        return jsonify({"error": "no smolVLA action"}), 300
    
    return jsonify({"status": "OK", "action": action_info}), 200

# ===== 相机通用处理 /camera0_data /camera1_data =====
# data_to_ubuntu2204.py 相机进程发出的 body 形如：
# {
#   "<ts_ms_str>": {
#       "format": "jpg",
#       "channels": 3,
#       "width":  W,
#       "height": H,
#       "data_base64": "..."
#   },
#   ...
# }
# 这里按帧展开，并转换成原来 Redis 里的格式：
#   {"ts": ts_ms, "w": w, "h": h, "format": "jpeg_base64", "data": b64}
def handle_camera_batch(data, list_name: str) -> bool:
    if data is None or not isinstance(data, dict) or not data:
        return False

    for ts_str, meta in data.items():
        if not isinstance(meta, dict):
            continue
        try:
            ts_ms = int(ts_str)
        except Exception:
            # 如果 key 不是纯数字，则回退到 meta["ts"] 或当前时间
            try:
                ts_ms = int(meta.get("ts", int(time.time() * 1000)))
            except Exception:
                ts_ms = int(time.time() * 1000)

        w = meta.get("width")
        h = meta.get("height")
        b64 = meta.get("data_base64")

        cam_payload = {
            "ts": ts_ms,
            "w": w,
            "h": h,
            "format": "jpeg_base64",  # 与原 Redis 结构保持一致
            "data": b64,
        }
        push_list(list_name, cam_payload)

    return True


@app.route("/camera0_data", methods=["POST"])
def handle_camera0_data():
    data = request.get_json(silent=True)
    ok = handle_camera_batch(data, LIST_CAM0)
    if not ok:
        return jsonify({"error": "invalid json"}), 400
    return "OK", 200


@app.route("/camera1_data", methods=["POST"])
def handle_camera1_data():
    data = request.get_json(silent=True)
    ok = handle_camera_batch(data, LIST_CAM1)
    if not ok:
        return jsonify({"error": "invalid json"}), 400
    return "OK", 200


@app.route("/", methods=["GET"])
def hello():
    return "Ubuntu2204 Redis bridge for excavator data"


if __name__ == "__main__":
    # 与 data_to_ubuntu2204.py 中的目标地址端口一致
    app.run(host="0.0.0.0", port=8082, threaded=True)
