#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[批III M1] swing_slow.bag 离线收益核算(只读, 不发布指令, 不修改节点)。

做三件事:
  1) 模型保真: 用实机诊断量复现**旧**快慢判据, 逐帧算出预测输出, 与实机 u 对照。
     巡航帧(|e|>=40, O1/O2 不介入)上若逐位吻合, 说明模型可信。
  2) 修复收益: 同一实机轨迹(同样的 cur/ref/vel 序列)下, **新**判据会选哪张表、给多大幅值。
  3) 汇总: 快表帧占比、|u| 中位、幅值提升百分比、被慢表吃掉的幅值累计。

建模要点(全部按节点真实语义, 不用"每段单一弧长"近似):
  - 逐帧推进 restart/arc/long_lock: restart = 段首 或 |wrap180(ref-prev_ref)|>10°。
    实机 phase4 上游参考是**连续推进轨迹**(270→298, 约10°/s)后跳变到 389.47,
    段内会发生重判, 单一弧长近似会把 arc 错锁成段首长边值 310.9°。
  - /truck_swive_angle 必须 %360 后再参与 min/max(节点入口 L982 已归一化):
    实机 379.473 → 19.473; 用原始值会把 phase4 旧中点算成 352.9(错), 正确是 160.45。
  - 新判据 = |e| > (1-frac)*|arc|; 长边帧查表输入是 |e_long|, 进入20°一次性解除。
  - 对照基准是**实机部署版(批II 后)**而非 pre_batchI: 长边分支已在批II T3 改为 arc 式,
    故长边帧两版同值, 本次收益全部来自最短路径帧(实机 phase4 有 170 长边帧)。
  - snap: P4 直接用诊断 .y(=record_current_angle_swing_4 真实状态);
          P2 未发布, 用段首 amendment(节点就是计数器首帧锁定, 重判时不更新)。
  - amendment 直接用诊断 .x(实机真值), 不重新建模守卫。

⚠ 诊断语义适用边界(批III B2 后必读):
  本脚本只适用于 **B2 之前录制的 bag**。B2 把 amendment 整体退场, 并把
  /test_fused_controller_joystick_topic 的 .x/.y 改为"当前阶段带符号误差 e_dir"
  与"本次转动弧长 arc"; 而本脚本把 .x 当 amendment、.y 当 P4 入口快照使用.
  对新 bag 直接跑本脚本会得到错的"旧公式复现"(模型保真率会崩).
  新 bag 无需旧公式反证(M1 已修), 如需核算应另写一份基于 e_dir/arc 的脚本.
  快速自检: 旧语义 .x 应≈cur±360k(与 /heading2swing_topic 同量级);
            新语义 .x 是误差(到位时≈0), 两者值域特征明显不同.

用法: python3 replay_swing_slow_batchIII.py <bag>
"""
import sys
import bisect
from collections import defaultdict

import rosbag

P2_IN = [0, 1, 3, 5, 25, 30, 45, 90, 180, 360]
P2_FAST = [0, 0, 150, 400, 600, 800, 850, 1000, 1000, 1000]
P2_SLOW = [0, 0, 100, 400, 500, 500, 600, 600, 600, 600]
P4_FAST = [0, 0, 200, 450, 600, 750, 900, 1000, 1000, 1000]
P4_SLOW_IN = [0, 1, 3, 5, 15, 30, 35, 45, 90, 180, 360]
P4_SLOW = [0, 0, 100, 300, 400, 400, 500, 550, 600, 700, 700]
PCT_IN = [0, 30, 45, 65, 80, 100, 140, 180, 360]
PCT_OUT = [0.55, 0.55, 0.55, 0.55, 0.52, 0.52, 0.52, 0.55, 0.55]
FRAC = 0.65
LOCK_DEG = 20.0
RETARGET_DEG = 10.0
ARC_TOL = 3.0


def itp(x, xs, ys):
    if len(xs) != len(ys) or not xs:
        return 0.0
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    i = 0
    while i < len(xs) - 1 and xs[i + 1] <= x:
        i += 1
    return ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i])


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


class Ser:
    def __init__(self):
        self.t, self.v = [], []

    def add(self, t, v):
        self.t.append(t)
        self.v.append(v)

    def at(self, t):
        i = bisect.bisect_right(self.t, t) - 1
        return self.v[i] if i >= 0 else None


def med(v):
    if not v:
        return float('nan')
    s = sorted(v)
    return s[len(s) // 2]


def load(path):
    K = ('phase', 'ref', 'cur', 'u', 'amend', 'snap4', 'tgt4', 'int4',
         'swive', 'vel', 'flag')
    S = {k: Ser() for k in K}
    t0 = None
    with rosbag.Bag(path) as b:
        for tp, m, t in b.read_messages():
            ts = t.to_sec()
            if t0 is None:
                t0 = ts
            tt = ts - t0
            if tp == '/Sys_SeqAction':
                S['phase'].add(tt, m.data)
            elif tp == '/Sys_SCo_Traj':
                S['ref'].add(tt, m.orientation.x)
            elif tp == '/heading2swing_topic':
                S['cur'].add(tt, m.data)
            elif tp == '/Swing_topic':
                S['vel'].add(tt, m.y)
            elif tp == '/swing_clockwise_flag':
                S['flag'].add(tt, bool(m.data))
            elif tp == '/fused_controller_joystick_topic':
                S['u'].add(tt, m.x)
            elif tp == '/test_fused_controller_joystick_topic':
                S['amend'].add(tt, m.x)
                S['snap4'].add(tt, m.y)
                S['tgt4'].add(tt, m.z)
                S['int4'].add(tt, m.w)
            elif tp == '/truck_swive_angle':
                S['swive'].add(tt, m.data)
    return S


def segments(S):
    segs, cur = [], None
    for t in S['u'].t:
        ph = S['phase'].at(t)
        if ph not in (2.0, 4.0):
            cur = None
            continue
        if cur is None or cur['ph'] != ph:
            cur = dict(ph=ph, ts=[])
            segs.append(cur)
        cur['ts'].append(t)
    return [s for s in segs if len(s['ts']) >= 10]


def main():
    S = load(sys.argv[1])
    segs = segments(S)
    agg = defaultdict(lambda: dict(nseg=0, dur=0.0, n=0, cruise=0,
                                   old_fast=0, new_fast=0, match=0,
                                   resid=[], old_mag=[], new_mag=[],
                                   gain=[], loss=0.0, ae=[],
                                   retarget=0, long_frames=0, bail=0,
                                   cruise_s=0, match_s=0, resid_s=[],
                                   cruise_l=0, match_l=0, resid_l=[]))
    print('=' * 100)
    print('[批III M1] 实机 bag 离线收益核算 (只读, 逐帧推进 restart/arc/lock)')
    print('=' * 100)

    for si, sg in enumerate(segs):
        ph, ts = int(sg['ph']), sg['ts']
        a = agg[ph]
        a['nseg'] += 1
        a['dur'] += ts[-1] - ts[0]
        arc, lock, prev_ref, snap = 0.0, False, None, None
        n_rt = n_long = n_bail = 0
        rows = []
        for k, t in enumerate(ts):
            amd = S['amend'].at(t)
            rr = S['ref'].at(t)
            cu = S['cur'].at(t)
            uu = S['u'].at(t)
            vy = S['vel'].at(t)
            fl = S['flag'].at(t)
            sw = S['swive'].at(t)
            sn4 = S['snap4'].at(t)
            i4 = S['int4'].at(t) or 0.0
            if None in (amd, rr, cu, uu, vy, fl):
                continue
            rf = rr % 360.0
            cu %= 360.0
            if ph == 4 and sn4 is not None:
                snap = sn4                      # 诊断 .y 就是真实快照状态
            elif snap is None:
                snap = amd                      # P2: 段首 amendment
            restart = (k == 0 or prev_ref is None
                       or abs(wrap180(rf - prev_ref)) > RETARGET_DEG)
            prev_ref = rf
            e_raw = wrap180(rf - cu)
            if restart:
                n_rt += 1
                if abs(e_raw) > LOCK_DEG and ((e_raw < 0) != bool(fl)):
                    arc = e_raw - 360.0 if e_raw > 0.0 else e_raw + 360.0
                    lock = True
                else:
                    arc, lock = e_raw, False
            e = e_raw
            if lock:
                if arc < 0.0 < e_raw:
                    e = e_raw - 360.0
                elif arc > 0.0 > e_raw:
                    e = e_raw + 360.0
                if abs(e_raw) <= LOCK_DEG:
                    lock, e = False, e_raw
                elif not restart and abs(e) > abs(arc) + ARC_TOL:
                    lock, e = False, e_raw      # 粗大跳变兜底取消长边
                    n_bail += 1
            if lock:
                n_long += 1
            ae = abs(e)
            vel_signed = -vy
            brake_th = max(15.0, 0.9 * abs(vel_signed))
            brake_w = min(1.0, max(0.0, brake_th - ae))
            o1 = 0.5 if ae < 10.0 else 1.0
            frac = FRAC if ph == 2 else itp(abs(arc), PCT_IN, PCT_OUT)
            if ph == 2:
                tf, tl = itp(ae, P2_IN, P2_FAST), itp(ae, P2_IN, P2_SLOW)
                if e < 0:
                    of = amd > (snap - (snap - rf) * FRAC)
                else:
                    of = amd < (snap + (rf - snap) * FRAC)
                base_f = -tf * o1 if e < 0 else tf * o1
                base_s = -tl * o1 if e < 0 else tl * o1
                extra = 0.0                     # P2 积分未发布; 巡航帧实测为 0
            else:
                tf, tl = itp(ae, P2_IN, P4_FAST), itp(ae, P4_SLOW_IN, P4_SLOW)
                if sw is None or snap is None:
                    continue
                comp = min(rf, sw % 360.0) if e < 0 else max(rf, sw % 360.0)
                pc = itp(abs(snap - comp), PCT_IN, PCT_OUT)
                high = snap + (comp - snap) * pc
                of = (amd > high) if e < 0 else (amd < high)
                # 臂差前馈项恒 0(输入6/输出10 长度校验失败); 负向另有 -100 偏置
                base_f = (-(tf * o1) - 100.0) if e < 0 else tf * o1
                base_s = (-(tl * o1) - 100.0) if e < 0 else tl * o1
                extra = i4
            nf = ae > (1.0 - frac) * abs(arc)
            # 对照基准 = **实机部署版(批II 后)**: 长边分支在批II T3 已改为 arc 式,
            # 只有最短路径分支仍是旧中点式 → 本次批III M1 的收益全部来自最短路径帧.
            of = nf if lock else of
            pred_old = (base_f if of else base_s) - 24.0 * vel_signed * brake_w + extra
            pred_new = (base_f if nf else base_s) - 24.0 * vel_signed * brake_w + extra

            a['n'] += 1
            a['ae'].append(ae)
            a['old_fast'] += int(of)
            a['new_fast'] += int(nf)
            if nf and not of:
                a['loss'] += abs(base_f - base_s)
            if ae >= 40.0 and brake_w == 0.0:
                a['cruise'] += 1
                a['resid'].append(abs(pred_old - uu))
                a['match'] += int(abs(pred_old - uu) < 1.0)
                a['old_mag'].append(abs(uu))
                a['new_mag'].append(abs(pred_new))
                a['gain'].append(abs(pred_new) - abs(uu))
                if lock:
                    a['cruise_l'] += 1
                    a['resid_l'].append(abs(pred_old - uu))
                    a['match_l'] += int(abs(pred_old - uu) < 1.0)
                else:
                    a['cruise_s'] += 1
                    a['resid_s'].append(abs(pred_old - uu))
                    a['match_s'] += int(abs(pred_old - uu) < 1.0)
            rows.append((t, ae, of, nf, uu, pred_old, pred_new, arc, lock))

        a['retarget'] += n_rt
        a['long_frames'] += n_long
        a['bail'] += n_bail
        if si < 8:
            print('\n段%-2d phase%d 时长%5.1fs 帧%-5d 重判%d次 长边帧%d 兜底取消%d'
                  % (si, ph, ts[-1] - ts[0], len(ts), n_rt, n_long, n_bail))
            cr = [r for r in rows if r[1] >= 40.0]
            if cr:
                t, ae, of, nf, uu, po, pn, ac, lk = cr[len(cr) // 2]
                print('   巡航中位帧 t=%.2f: |e|=%6.2f arc=%8.2f 长边=%s | 实机u=%8.2f 旧预测=%8.2f 新预测=%8.2f'
                      % (t, ae, ac, lk, uu, po, pn))
                nm = med([abs(r[6]) for r in cr])
                om = med([abs(r[4]) for r in cr])
                print('   巡航帧=%d  实机|u|中位=%.1f  新判据|u|中位=%.1f' % (len(cr), om, nm))

    print('\n' + '=' * 100)
    print('【汇总】')
    for ph in (2, 4):
        a = agg[ph]
        if not a['n']:
            continue
        n = a['n']
        print('\nphase %d: 段数=%d 总时长=%.1fs 总帧=%d 巡航帧(|e|>=40且O2不介入)=%d'
              % (ph, a['nseg'], a['dur'], n, a['cruise']))
        print('  [上游重判] restart=%d次  长边帧=%d  粗大跳变兜底取消=%d次'
              % (a['retarget'], a['long_frames'], a['bail']))
        print('  [模型保真] 部署版预测 vs 实机u: 逐位吻合(<1码值)=%.1f%%  残差中位=%.2f 最大=%.2f'
              % (100.0 * a['match'] / max(1, a['cruise']), med(a['resid']),
                 max(a['resid']) if a['resid'] else float('nan')))
        print('             其中 最短路径巡航帧=%d 吻合=%.1f%% 残差中位=%.2f | 长边巡航帧=%d 吻合=%.1f%%'
              % (a['cruise_s'], 100.0 * a['match_s'] / max(1, a['cruise_s']),
                 med(a['resid_s']), a['cruise_l'],
                 100.0 * a['match_l'] / max(1, a['cruise_l'])))
        print('  [快表占比] 部署版(批II后)=%.1f%%  修复后=%.1f%%  (全部帧)'
              % (100.0 * a['old_fast'] / n, 100.0 * a['new_fast'] / n))
        print('  [巡航幅值] 实机|u|中位=%.1f  修复后|u|中位=%.1f  提升中位=%.1f (%.0f%%)'
              % (med(a['old_mag']), med(a['new_mag']), med(a['gain']),
                 100.0 * med(a['gain']) / max(1.0, med(a['old_mag']))))
        print('  [平均绝对误差] %.1f°   [被慢表吃掉的幅值累计] %.0f 码值·帧'
              % (sum(a['ae']) / n, a['loss']))
    print('\n注: 开环核算(喂实机状态), 量化的是"同一状态下输出幅值提升";')
    print('    闭环到位时间收益见 test_swing_batchIII.py TC-M04(实机几何 11.4s vs 14.8s 等)。')
    print('    未发布任何指令, 未修改节点。')


if __name__ == '__main__':
    main()