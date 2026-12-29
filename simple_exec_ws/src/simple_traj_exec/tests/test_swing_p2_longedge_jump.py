#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""内部仿真测试用例: 复现 phase2 绕大圈(长边遍历)时回转手柄 ±1000 来回跳变 / 直接归零.

用户实机现象: 让回转绕大圈, phase2 手柄信号在 +1000/-1000 间来回跳, 有时直接变 0.

方法(复用 probe_swing_infinite_rotation 的 AST 原样抽取, 非重新实现控制器):
  - 抽取 live 节点 SWingfeedforwardpdcontroller(P2) + helper + interpolate/randomnumber/积分.
  - 闭环对象: u -> 一阶惯性(tau)+纯延迟(delay) -> 速度 -> 积分角度(mod360).
  - **保真频率**: 控制 50Hz(DT=0.02), cur/vel 反馈 10Hz 零阶保持(每5帧采样一次),
    与实机一致(realcond 同口径); 参考 wxref 与方向 flag 恒定(隔离恒 flag 工况).
  - randomnumber() ±1.5° 抖动按种子固定, 多种子扫描.

几何(绕大圈): target=100, start=350, flag=True(顺时针=角度减小).
  最短误差 e_raw=+110°(应逆时针增), 但 flag 要求顺时针减 → 走长边 arc=-250°,
  即从 350° 一路减小绕 250° 到 100°. 这是典型的"绕大圈".

检测:
  J1 相邻帧 |u|>800 且异号  -> ±1000 来回跳变
  J2 |u_prev|>800 且 |u_now|<50 -> 大幅值直接归零
  J3 单帧 |Δu| 最大值
  机制指纹: 跳变帧的 long_lock/terminal_lock/arc/e_dir, 以及
    fallback(恒flag非restart下 long_lock True→False) / restart / terminal 切换.

用法: python3 test_swing_p2_longedge_jump.py   (需 ROS 环境: . /opt/ros/noetic/setup.sh)
门禁: J1/J2 均未复现 → exit 0(2/2 PASS); 任一复现 → exit 1. 修复后应恒 PASS.
"""
import math
import os
import random
import sys
from collections import deque

import probe_swing_infinite_rotation as P

DT = 0.02          # 控制 50Hz
FB_DIV = 5         # 反馈 10Hz
P2 = 'SWingfeedforwardpdcontroller'
NODE_SRC = P.NODE_SRC


def short(d):
    return (d + 180.0) % 360.0 - 180.0


def build_funcs():
    funcs, ns, nodes = P.extract_controller_funcs(NODE_SRC)
    util_funcs, _, util_nodes = P.extract_funcs(P.UTIL_SRC, ['angle_diff2normal_area'])
    funcs.update(util_funcs)
    nodes.update(util_nodes)
    ns['angle_diff2normal_area'] = util_funcs['angle_diff2normal_area']
    for fn in funcs.values():
        fn.__globals__.update(ns)
    attrs = P.collect_self_attrs(nodes)
    return funcs, attrs


def run_longedge(funcs, attrs, target=100.0, start=350.0, flag=True,
                 vmax=25.0, tau=0.6, delay=0.2, dur=40.0, seed=0,
                 cur_noise=0.0, flag_flip_t=None, retarget_t=None, retarget_to=None):
    random.seed(seed)
    stub = P.make_stub(funcs, attrs)
    ctrl = funcs[P2]
    stub.swing_clockwise_switch = flag
    stub.swing_flag_debounced_ = flag       # 恒 flag(去抖值==原始)
    stub.swing_dir_flag_prev_ = flag        # 避免首帧伪 flag_changed
    stub.wxref_swing_angle = target
    stub.record_2_wxref_swing_angle = target
    stub.record_2_current_angle_swing_end = start
    stub.seqactionmode = 2
    stub.current_angle_boom_ = 30.0
    stub.current_angle_arm_ = 0.0
    stub.wxref_arm_angle = 0.0
    stub.calculate_swing_speed_fast_slow_ = 0.0   # 首帧 restart

    q = start % 360.0
    v = 0.0
    n_delay = max(1, int(round(delay / DT)))
    pipe = deque([0.0] * n_delay)
    cur_meas = q
    vel_meas = 0.0
    hist = []
    steps = int(dur / DT)
    prev_long = False
    cur_flag = flag
    for i in range(steps):
        t = i * DT
        # 扰动: flag 中途翻转(去抖N=2, 连续2次同值才采纳)
        if flag_flip_t is not None and t >= flag_flip_t:
            cur_flag = not flag
        stub.swing_clockwise_switch = cur_flag
        stub.swing_flag_debounced_ = cur_flag
        # 扰动: 目标跳变(retarget)
        if retarget_t is not None and t >= retarget_t and retarget_to is not None:
            stub.wxref_swing_angle = retarget_to
        if i % FB_DIV == 0:                 # 10Hz 反馈采样(零阶保持)
            noise = random.uniform(-cur_noise, cur_noise) if cur_noise > 0 else 0.0
            cur_meas = (q + noise) % 360.0
            vel_meas = -v                   # 镜像实机 /Swing_topic.y
        stub.current_angle_swing_ = cur_meas
        stub.current_velovity_swing_ = vel_meas
        ctrl(stub)
        u = max(-1000.0, min(1000.0, stub.u_swing_fused_))
        e_dir = stub.dif_swing_angleadd
        arc = stub.swing_arc_
        long_lock = stub.swing_long_lock_
        term = stub.swing_terminal_lock_
        restart = stub.calculate_swing_speed_fast_slow_ < 1
        # fallback 指纹: 恒flag非restart下 long_lock True→False
        fallback = (prev_long and not long_lock and not restart)
        prev_long = long_lock
        pipe.append(u)
        u_d = pipe.popleft()
        v_tgt = u_d / 1000.0 * vmax
        v += (v_tgt - v) * DT / tau
        q = (q + v * DT) % 360.0
        hist.append(dict(t=t, u=u, e=e_dir, arc=arc, long=long_lock,
                         term=term, restart=restart, fallback=fallback, q=q, v=v))
    return hist


def detect(hist):
    j1, j2 = [], []
    maxdu = 0.0
    for k in range(len(hist) - 1):
        a, b = hist[k]['u'], hist[k + 1]['u']
        maxdu = max(maxdu, abs(b - a))
        if abs(a) > 800 and abs(b) > 800 and (a < 0) != (b < 0):
            j1.append(k + 1)
        if abs(a) > 800 and abs(b) < 50:
            j2.append(k + 1)
    return j1, j2, maxdu


def summarize(hist):
    j1, j2, maxdu = detect(hist)
    fb = sum(1 for h in hist if h['fallback'])
    return j1, j2, maxdu, fb


def print_detail(hist, j1, j2, maxdu, fb, title):
    print('\n--- %s ---' % title)
    print('  J1(±1000来回跳)=%d次 J2(大幅值→0)=%d次 最大单帧Δu=%.0f fallback事件=%d'
          % (len(j1), len(j2), maxdu, fb))
    idxs = sorted(set(j1 + j2))[:5]
    for k in idxs:
        for j in range(max(0, k - 2), min(len(hist), k + 2)):
            h = hist[j]
            mark = ' <==' if j == k else ''
            print('   t=%5.2f u=%+7.1f e_dir=%+8.2f arc=%+8.2f long=%d term=%d restart=%d fallback=%d q=%6.1f%s'
                  % (h['t'], h['u'], h['e'], h['arc'], h['long'], h['term'], h['restart'], h['fallback'], h['q'], mark))


def main():
    funcs, attrs = build_funcs()
    print('=' * 100)
    print('phase2 绕大圈 ±1000 跳变复现 (live节点原样抽取, 50Hz控制+10Hz反馈ZOH, target=100 start=350 flag=True arc=-250)')
    print('=' * 100)
    any_j1 = any_j2 = False
    detail_shown = False
    detail_j2_shown = False
    base_plant = dict(vmax=30.0, tau=1.2, delay=0.3)

    # A 组: 恒目标恒flag, 回转角测量噪声扫描(长边起步 |e_long|≈|arc|, 噪声可触发L141兜底翻号)
    print('\n[A组] 恒目标恒flag + 回转角测量噪声扫描 (对象 vmax=30 tau=1.2 delay=0.3)')
    for noise in [0.0, 1.5, 3.0, 5.0]:
        t1 = t2 = tfb = 0
        hit = []
        for sd in range(12):
            hist = run_longedge(funcs, attrs, seed=sd, cur_noise=noise, **base_plant)
            j1, j2, maxdu, fb = summarize(hist)
            t1 += len(j1); t2 += len(j2); tfb += fb
            if j1 or j2:
                hit.append(sd)
                if not detail_shown:
                    detail_shown = True
                    print_detail(hist, j1, j2, maxdu, fb, 'A组 noise=%.1f seed=%d' % (noise, sd))
        any_j1 = any_j1 or t1 > 0
        any_j2 = any_j2 or t2 > 0
        print('  noise=%4.1f° | 12种子: J1=%d J2=%d fallback=%d | 命中种子%s' % (noise, t1, t2, tfb, hit))

    # B 组: flag 中途翻转(趋近段方向重判, 应有限速; 看是否仍大幅值跳)
    print('\n[B组] flag 中途翻转 (t=3s 翻转, 对象同上, noise=1.5°)')
    for sd in range(8):
        hist = run_longedge(funcs, attrs, seed=sd, cur_noise=1.5, flag_flip_t=3.0, **base_plant)
        j1, j2, maxdu, fb = summarize(hist)
        any_j1 = any_j1 or len(j1) > 0
        any_j2 = any_j2 or len(j2) > 0
        if j1 or j2:
            if not detail_shown:
                detail_shown = True
                print_detail(hist, j1, j2, maxdu, fb, 'B组 flag翻转 seed=%d' % sd)
            print('  seed=%d J1=%d J2=%d maxΔu=%.0f fallback=%d' % (sd, len(j1), len(j2), maxdu, fb))
    print('  (B组未打印的种子均无>800跳变)')

    # C 组: 目标跳变 retarget(>10°)到对侧 (restart 绕过限速)
    print('\n[C组] 目标跳变 retarget (t=3s 从100跳到280, 对象同上, noise=1.5°)')
    for sd in range(8):
        hist = run_longedge(funcs, attrs, seed=sd, cur_noise=1.5, retarget_t=3.0, retarget_to=280.0, **base_plant)
        j1, j2, maxdu, fb = summarize(hist)
        any_j1 = any_j1 or len(j1) > 0
        any_j2 = any_j2 or len(j2) > 0
        if j1 or j2:
            if not detail_shown:
                detail_shown = True
                print_detail(hist, j1, j2, maxdu, fb, 'C组 retarget seed=%d' % sd)
            if j2 and not detail_j2_shown:
                detail_j2_shown = True
                print_detail(hist, j1, j2, maxdu, fb, 'C组 retarget seed=%d (大幅值→0 细节)' % sd)
            print('  seed=%d J1=%d J2=%d maxΔu=%.0f fallback=%d' % (sd, len(j1), len(j2), maxdu, fb))
    print('  (C组未打印的种子均无>800跳变)')

    print('-' * 100)
    # 门禁判定: 修复后 J1(±1000来回跳)与 J2(大幅值归零)均应**未复现**; 任一复现即 FAIL.
    n_ok = (0 if any_j1 else 1) + (0 if any_j2 else 1)
    print('绕大圈±1000跳变门禁合计: %d/2 PASS (J1未复现=%s, J2未复现=%s)'
          % (n_ok, not any_j1, not any_j2))
    print('=' * 100)
    return 0 if n_ok == 2 else 1


if __name__ == '__main__':
    raise SystemExit(main())