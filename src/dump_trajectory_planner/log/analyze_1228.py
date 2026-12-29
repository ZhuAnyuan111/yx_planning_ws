#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""分析 dump_reset_clean_test.bag：dump 段指令 vs 实际跟踪、完成时刻铲斗角、标志时序"""
import rosbag
import math

BAG = '/home/zhuay/yx_planning_ws/src/dump_trajectory_planner/rosbag/dump_reset_clean_test.bag'

def wrap(a):
    while a > 180.0: a -= 360.0
    while a < -180.0: a += 360.0
    return a

seq = []          # (t, val) Sys_SeqAction
finish = []       # (t, val)
planfin = []      # (t, val)
traj = []         # (t, sw, bm, am, bk, px)
joints = []       # (t, bm, am, bk)
swing = []        # (t, deg) heading2swing
bucketnum = []    # (t, val)
endangle = []     # (t, sw,bm,am,bk)

with rosbag.Bag(BAG) as b:
    for topic, msg, t in b.read_messages():
        ts = t.to_sec()
        if topic == '/Sys_SeqAction':
            seq.append((ts, msg.data))
        elif topic == '/Sys_RUn_FlagUnloadExcuteFinish':
            finish.append((ts, msg.data))
        elif topic == '/Sys_unloadPlanFinish':
            planfin.append((ts, msg.data))
        elif topic == '/RefDeviceTraj_Unload':
            o = msg.orientation
            traj.append((ts, o.x, o.y, o.z, o.w, msg.position.x))
        elif topic == '/joints_angle':
            joints.append((ts, msg.x, msg.y, msg.z))
        elif topic == '/heading2swing_topic':
            swing.append((ts, msg.data))
        elif topic == '/Sys_SUn_BucketNumber':
            bucketnum.append((ts, msg.data))
        elif topic == '/Sys_RUn_UnloadEndAngle':
            o = msg.orientation
            endangle.append((ts, o.x, o.y, o.z, o.w))

def nearest(series, ts):
    best = min(series, key=lambda r: abs(r[0]-ts))
    return best

print('=== Sys_SeqAction 变化 ===')
last = None
for ts, v in seq:
    if v != last:
        print('  t=%.3f  seq=%.1f' % (ts, v))
        last = v

print('=== FinishFlag 全部消息 ===')
for ts, v in finish:
    print('  t=%.3f  finish=%.1f' % (ts, v))

print('=== unloadPlanFinish 统计 ===')
n0 = sum(1 for _, v in planfin if v == 0)
n1 = sum(1 for _, v in planfin if v == 1)
print('  0:%d 次, 1:%d 次' % (n0, n1))
for ts, v in planfin:
    print('  t=%.3f  planfin=%.0f' % (ts, v))

print('=== BucketNumber 变化 ===')
last = None
for ts, v in bucketnum:
    if v != last:
        print('  t=%.3f  bucket#=%.0f' % (ts, v))
        last = v

print('=== EndAngle 发布 ===')
for r in endangle:
    print('  t=%.3f  sw=%.2f bm=%.2f am=%.2f bk=%.2f' % r)

# dump 执行窗口：position.x==1 的连续段
windows = []
cur = None
for r in traj:
    if r[5] == 1.0:
        if cur is None:
            cur = [r[0], r[0]]
        else:
            cur[1] = r[0]
    else:
        if cur is not None:
            windows.append(tuple(cur)); cur = None
if cur: windows.append(tuple(cur))
print('=== dump 执行窗口(position.x=1) ===')
for w in windows:
    print('  %.3f -> %.3f  (%.2fs)' % (w[0], w[1], w[1]-w[0]))

# 每个窗口内的跟踪误差与终点状态
for i, (t0, t1) in enumerate(windows):
    print('--- 窗口%d: %.3f~%.3f ---' % (i+1, t0, t1))
    seg = [r for r in traj if t0-0.05 <= r[0] <= t1+3.0]
    maxerr = [0.0]*4
    lastcmd = None
    for r in seg:
        ts, sw, bm, am, bk, px = r
        j = nearest(joints, ts)
        s = nearest(swing, ts)
        if abs(j[0]-ts) > 0.3 or abs(s[0]-ts) > 0.3:
            continue
        errs = [abs(wrap(sw - s[1])), abs(bm-j[1]), abs(am-j[2]), abs(bk-j[3])]
        for k in range(4):
            maxerr[k] = max(maxerr[k], errs[k])
        lastcmd = r
    print('  跟踪最大误差 sw/bm/am/bk = %.2f / %.2f / %.2f / %.2f deg' % tuple(maxerr))
    if lastcmd:
        te = t1 + 2.0
        j = nearest(joints, te); s = nearest(swing, te)
        print('  结束+2s 实际: sw=%.2f bm=%.2f am=%.2f bk=%.2f' % (s[1], j[1], j[2], j[3]))
        print('  结束+2s 指令: sw=%.2f bm=%.2f am=%.2f bk=%.2f' % (lastcmd[1], lastcmd[2], lastcmd[3], lastcmd[4]))
    # 窗口末尾 5 秒逐秒采样
    for k in range(6):
        ts = t1 - 4.0 + k
        j = nearest(joints, ts); s = nearest(swing, ts)
        c = nearest(traj, ts)
        print('  t=%.1f cmd(sw=%.1f bm=%.1f am=%.1f bk=%.1f px=%.0f) act(sw=%.1f bm=%.1f am=%.1f bk=%.1f)' %
              (ts, c[1], c[2], c[3], c[4], c[5], s[1], j[1], j[2], j[3]))