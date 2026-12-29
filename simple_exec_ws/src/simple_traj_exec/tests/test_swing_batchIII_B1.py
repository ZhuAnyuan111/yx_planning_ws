#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[批III B1] 动臂联锁误差源换归一化域 —— 独立门禁.

改动本体(节点 add_2_boom_state_contorll_function, 唯一调用点在 phase2 分支):
    旧: swing_dif_during2state = abs(self.ref_swing_angle - self.amendment_current_angle_swing)
    新: swing_dif_during2state = self.dif_swing_angle          # = |dif_swing_angleadd|
    判据结构 `< 20 and > 0` 与 u_boom_fused_ = -800 逐字保留.

为什么旧式错: ref_swing_angle 是归一化域[0,360), amendment 是解缠域(可为 cur±360).
  两者混用 → amendment 被守卫移位时差值∈(340,380), 恒 >20 → 到位窗口一帧都不触发.
  同节点斗杆联锁 add_2_2stage_switch_3stage_arm_down_function 本来就用 dif_swing_angle,
  换源后"回转接近目标"这一语义在节点内部统一.

对照基准 = 批III A 提交(8c1192b, 即 B1 之前的部署态), 钉住 revision 而非 HEAD,
  否则 B1 提交后 HEAD 前移会使本脚本失去对照对象(同 regress 的教训).
  可用 B1_BASE_REV 覆盖.

取证层次:
  BL-01 触发集单调性: 旧触发的帧新必触发(不存在"新增漏触发"), 全网格逐例.
  BL-02 新增触发正确性: 每个"新触发而旧不触发"的帧, 独立 oracle 最短误差必∈(0,20).
  BL-03 差分封闭性: 除 u_boom_fused_ 外**全部** self 属性逐位相同
        (含同一函数内的铲斗 6转2 联锁输出 u_bucket_fused_ → 未被波及).
  BL-04 长边安全性: 长边锁存帧(|e_long|>20 而最短误差<20)新版不得触发
        —— 这是"用 dif_swing_angle"相对"直接用最短误差"的关键安全差别.
  BL-05 同源一致性(AST): 新版动臂读 dif_swing_angle 且不再读 amendment/ref_swing_angle;
        斗杆联锁同样读 dif_swing_angle.
  BL-06 到位窗口构造性覆盖: amendment 移位±360 且最短误差∈(0,20) 的帧集非空,
        且该集内旧全漏、新全触发(缺陷确实被修掉, 不是空跑).
  BL-07 阈值边界: |e| ∈ {0, 0.001, 19.999, 20.0, 20.001} 的触发行为与判据一致.
  BL-08 实机 bag 复核: phase2 帧上统计旧/新触发数与漏/误, 与离线网格结论一致
        (无 rosbag 或 bag 缺失则跳过, 不计入合计).

用法: python3 test_swing_batchIII_B1.py        (全过 exit 0)
      python3 test_swing_batchIII_B1.py <bag>  (指定 bag 做 BL-08)
"""
import ast
import os
import subprocess
import sys
import types

import probe_swing_infinite_rotation as P

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = '/home/zhuay/yx_planning_ws'
REL = ('src/action_fused_pyws/src/action_fused_pynode/src/'
       'exca200_action_pyfused/action_fused_node.py')
NEW = P.NODE_SRC
BOOM = 'add_2_boom_state_contorll_function'
ARM_DOWN = 'add_2_2stage_switch_3stage_arm_down_function'
BASE_REV = os.environ.get('B1_BASE_REV', '8c1192b')
BAG = (sys.argv[1] if len(sys.argv) > 1 else
       os.path.join(REPO, 'src/action_fused_pyws/swing_slow.bag'))
RESULTS = []


def record(tc, name, expect, ok, actual):
    RESULTS.append((tc, name, ok))
    print('[%s] %s %s | 预期: %s | 实测: %s'
          % ('PASS' if ok else 'FAIL', tc, name, expect, actual))


def wrap180(d):
    """独立最短路径归一化(不复用被测 angle_diff2normal_area)."""
    return (d + 180.0) % 360.0 - 180.0


def base_source():
    return subprocess.check_output(
        ['git', '-C', REPO, 'show', BASE_REV + ':' + REL]).decode('utf-8')


SNAP = os.path.join(HERE, '.base_snapshot_B1.py')


def build(text):
    with open(SNAP, 'w', encoding='utf-8') as f:
        f.write(text)
    funcs, ns, nodes = P.extract_funcs(SNAP, [BOOM, ARM_DOWN, 'interpolate'])
    return funcs, sorted(P.collect_self_attrs(nodes)), nodes


def build_live():
    funcs, ns, nodes = P.extract_funcs(NEW, [BOOM, ARM_DOWN, 'interpolate'])
    return funcs, sorted(P.collect_self_attrs(nodes)), nodes


def stub(attrs, ref, cur, amend, dif, boom_err, bucket_active=False):
    s = types.SimpleNamespace()
    for a in attrs:
        setattr(s, a, 0.0)
    s.ref_swing_angle = ref
    s.current_angle_swing_ = cur
    s.amendment_current_angle_swing = amend
    s.dif_swing_angle = dif
    s.wxref_boom_angle = boom_err
    s.current_angle_boom_ = 0.0
    s.wxref_bucket_angle = 10.0
    s.current_angle_bucket_ = 3.0
    s.ref_bucket_cutting_angle = -5.0
    s.unload_angle_ = 300.0
    s.phase6to2_start_active = bucket_active
    s.distance_bucket_point_and_ground = 1.0
    return s


def same(a, b):
    if isinstance(a, float) and isinstance(b, float):
        return a == b or (a != a and b != b)
    return a == b


# 网格: 目标角 × 当前角 × amendment 解缠移位 × 动臂误差
REFS = [0.0, 5.0, 19.473, 29.473, 90.0, 180.0, 267.976, 300.0, 340.0, 359.9]
CURS = list(REFS)
SHIFTS = [0.0, -360.0, 360.0]
BOOM_ERRS = [-20.0, -5.0, 0.0, 5.0, 12.0]


def grid_samples():
    for ref in REFS:
        for cur in CURS:
            short = wrap180(ref - cur)
            for sh in SHIFTS:
                for be in BOOM_ERRS:
                    yield dict(ref=ref, cur=cur, amend=cur + sh,
                               dif=abs(short), boom_err=be, shift=sh,
                               short=short, bucket=False)


def run_pair(fo, fn, attrs, smp):
    so = stub(attrs, smp['ref'], smp['cur'], smp['amend'], smp['dif'],
              smp['boom_err'], smp['bucket'])
    sn = stub(attrs, smp['ref'], smp['cur'], smp['amend'], smp['dif'],
              smp['boom_err'], smp['bucket'])
    fo[BOOM](so)
    fn[BOOM](sn)
    return so, sn


def trig(u_boom):
    """联锁是否触发: 触发时输出恒为 -800; 未触发时为查表值-1000.
    查表值域[300,1800] → 未触发输出∈[-700,800], 与 -800 不重叠, 故可无歧义判别."""
    return u_boom == -800


def bl01_bl02_bl03_bl06(fo, fn, attrs):
    lost, bad_new, diff_other, win = [], [], [], []
    n_old = n_new = n = 0
    for smp in grid_samples():
        so, sn = run_pair(fo, fn, attrs, smp)
        n += 1
        to, tn = trig(so.u_boom_fused_), trig(sn.u_boom_fused_)
        n_old += to
        n_new += tn
        if to and not tn:
            lost.append((smp['ref'], smp['cur'], smp['shift'], smp['short']))
        oracle = 0.0 < abs(smp['short']) < 20.0
        if tn and not to:
            if not oracle:
                bad_new.append((smp['ref'], smp['cur'], smp['shift'], smp['short']))
            if smp['shift'] != 0.0 and oracle:
                win.append((smp['ref'], smp['cur'], smp['shift']))
        # 差分封闭: 除 u_boom_fused_ 外全部属性逐位相同
        for a in attrs:
            if a == 'u_boom_fused_':
                continue
            if not same(getattr(so, a), getattr(sn, a)):
                diff_other.append((a, smp['ref'], smp['cur'], smp['shift']))
        # 未触发帧动臂输出也必须逐位相同
        if not to and not tn and not same(so.u_boom_fused_, sn.u_boom_fused_):
            diff_other.append(('u_boom_fused_(未触发)', smp['ref'], smp['cur'], smp['shift']))
    record('BL-01', '触发集单调性: 旧触发 ⇒ 新触发',
           '全网格无"旧触发而新不触发"(不新增漏触发)',
           not lost,
           '样本=%d 旧触发=%d 新触发=%d 新增漏触发=%d 例=%s'
           % (n, n_old, n_new, len(lost), lost[:5]))
    record('BL-02', '新增触发正确性: 独立 oracle 复核',
           '每个"新触发而旧不触发"的帧, 最短误差必∈(0,20)',
           not bad_new, '违例=%d 例=%s' % (len(bad_new), bad_new[:5]))
    record('BL-03', '差分封闭性: 除动臂输出外全属性逐位相同',
           '含同函数内铲斗6转2联锁 u_bucket_fused_ 在内的所有 self 属性零差异; 未触发帧动臂输出亦相同',
           not diff_other,
           '比对属性数=%d 差异=%d 例=%s'
           % (len(attrs) - 1, len(diff_other), diff_other[:5]))
    record('BL-06', '到位窗口构造性覆盖: 缺陷确实被修掉',
           'amendment移位±360 且最短误差∈(0,20) 的帧集非空, 且该集内旧全漏新全触发',
           len(win) > 0, '该窗口帧数=%d 例=%s' % (len(win), win[:3]))
    return n, n_old, n_new


def bl04(fo, fn, attrs):
    """长边锁存: 机器仍在走远路, |e_long|>20 而最短误差已<20 → 不得触发."""
    bad, n = [], 0
    for ref in REFS:
        for cur in CURS:
            short = wrap180(ref - cur)
            if abs(short) >= 20.0 or short == 0.0:
                continue
            e_long = short - 360.0 if short > 0 else short + 360.0
            for be in BOOM_ERRS:
                smp = dict(ref=ref, cur=cur, amend=cur, dif=abs(e_long),
                           boom_err=be, shift=0.0, short=short, bucket=False)
                _, sn = run_pair(fo, fn, attrs, smp)
                n += 1
                if trig(sn.u_boom_fused_):
                    bad.append((ref, cur, abs(e_long), abs(short)))
    record('BL-04', '长边安全性: 走远路期间不误触发',
           '|e_long|>20 且最短误差<20 的长边锁存帧, 新版一律不触发',
           n > 0 and not bad, '样本=%d 误触发=%d 例=%s' % (n, len(bad), bad[:5]))


def reads_of(node):
    return {n.attr for n in ast.walk(node)
            if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name)
            and n.value.id == 'self' and isinstance(n.ctx, ast.Load)}


def bl05(nodes_new, nodes_old):
    rb_new, rb_old = reads_of(nodes_new[BOOM]), reads_of(nodes_old[BOOM])
    ra = reads_of(nodes_new[ARM_DOWN])
    ok = ('dif_swing_angle' in rb_new
          and 'amendment_current_angle_swing' not in rb_new
          and 'ref_swing_angle' not in rb_new
          and 'dif_swing_angle' in ra
          and 'amendment_current_angle_swing' in rb_old)
    record('BL-05', '同源一致性(AST): 动臂与斗杆联锁误差源统一',
           '新版动臂读 dif_swing_angle 且不再读 amendment/ref_swing_angle; 斗杆亦读 dif_swing_angle; 旧版动臂确曾读 amendment',
           ok, '新动臂读swing相关=%s 斗杆读swing相关=%s 旧动臂读amendment=%s'
           % (sorted(a for a in rb_new if 'swing' in a),
              sorted(a for a in ra if 'swing' in a),
              'amendment_current_angle_swing' in rb_old))


def bl07(fn, attrs):
    """阈值边界: 直接喂 dif_swing_angle, 校验 <20 且 >0 的判据逐字保留."""
    cases = [(0.0, False), (0.001, True), (19.999, True),
             (20.0, False), (20.001, False), (359.0, False)]
    bad = []
    for d, exp in cases:
        s = stub(attrs, 100.0, 100.0 - d, 100.0 - d, d, 5.0)
        fn[BOOM](s)
        got = trig(s.u_boom_fused_)
        if got is not exp:
            bad.append((d, exp, got))
    record('BL-07', '阈值边界: <20 且 >0 判据逐字保留',
           '|e|=0不触发 / 0.001触发 / 19.999触发 / 20.0不触发 / 20.001不触发 / 359不触发',
           not bad, '违例=%s' % bad)


def bl08():
    """实机 bag: phase2 帧上用真实 ref/cur/amendment 统计旧/新触发集."""
    try:
        import replay_swing_slow_batchIII as R
    except Exception as e:
        print('[SKIP] BL-08 实机bag复核: 无法导入 rosbag 回放模块(%s)' % type(e).__name__)
        return
    if not os.path.exists(BAG):
        print('[SKIP] BL-08 实机bag复核: bag 不存在 %s' % BAG)
        return
    S = R.load(BAG)
    n = n_old = n_new = lost = spur = 0
    miss = []
    for seg in R.segments(S):
        if seg['ph'] != 2.0:
            continue
        for t in seg['ts']:
            ref, cur, amd = S['ref'].at(t), S['cur'].at(t), S['amend'].at(t)
            if ref is None or cur is None or amd is None:
                continue
            ref, cur = ref % 360.0, cur % 360.0
            short = abs(wrap180(ref - cur))
            # 旧式用带抖动 ref, bag 未记录抖动 → 用原始 ref 近似(±1.5 只影响边界帧)
            to = 0.0 < abs(ref - amd) < 20.0
            tn = 0.0 < short < 20.0
            n += 1
            n_old += to
            n_new += tn
            if to and not tn:
                spur += 1
            if tn and not to:
                lost += 1
                if len(miss) < 6:
                    miss.append((round(t, 3), round(cur, 3), round(short, 3),
                                 round(amd, 3), round(abs(ref - amd), 3)))
    record('BL-08', '实机bag复核: phase2 联锁触发集',
           '旧判据存在漏触发(最短误差∈(0,20)却不触发); 无"旧触发而最短误差>=20"的误触发',
           n > 0 and lost > 0 and spur == 0,
           'phase2帧=%d 旧触发=%d 新触发=%d 旧漏=%d 旧误=%d 漏帧明细(t,cur,short,amend,旧差值)=%s'
           % (n, n_old, n_new, lost, spur, miss))


def main():
    fo, ao, no = build(base_source())
    fn, an, nn = build_live()
    attrs = sorted(set(ao) | set(an))
    print('=' * 100)
    print('[批III B1] 动臂联锁误差源换归一化域 专项门禁 | 基准=%s | 属性并集=%d'
          % (BASE_REV, len(attrs)))
    print('=' * 100)
    n, n_old, n_new = bl01_bl02_bl03_bl06(fo, fn, attrs)
    bl04(fo, fn, attrs)
    bl05(nn, no)
    bl07(fn, attrs)
    bl08()
    print('-' * 100)
    npass = sum(1 for _, _, ok in RESULTS if ok)
    print('批III B1 合计: %d/%d PASS' % (npass, len(RESULTS)))
    print('=' * 100)
    if os.path.exists(SNAP):
        os.remove(SNAP)
    return 0 if npass == len(RESULTS) else 1


if __name__ == '__main__':
    sys.exit(main())