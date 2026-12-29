#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[批V] 回转方向时机优化专属门禁.

背景: 批II T2 仅在 restart 单帧采样上游 flag 并不可逆锁存 → 首帧丢帧/误发/上一阶段
  残值会被永久锁成错误长边(实机出现过一次). 批V 改为:
    趋近段(|e_raw|>20° 且未进过终点阈值): 实时跟随上游 flag(去抖后), 仅 flag 改变才重判;
      恒定 flag 不重判 → 与批II T2 逐位一致(长边越过对跖点 e_raw 符号翻转不误切换).
    终点段: 首次 |e_raw|<=20° 置 terminal_lock=True 一律最短, 超调回>20° 也绝不回长边.
    新转动(restart): terminal_lock 重置 False.
    去抖: 方向改变需连续 SWING_FLAG_DEBOUNCE_N=2 次同值回调才采纳(首帧立即采纳).

本门禁独立取证(不复用被测 helper 作 oracle):
  TC-V01 恒 flag 闭环零回归: live vs ab206e4(批V 前) u/q 逐位全等(长边/最短多几何×flag×种子)
  TC-V02 随机序列交叉验证: live helper vs 独立参考状态机(含 flag 改变/超调/restart/retarget)
  TC-V03 进20°一次性锁最短 + 超调回>20° 绝不回长边(抗整圈, 保 T2)
  TC-V04 restart 重置 terminal_lock 并重判
  TC-V05 去抖 N=2: 单帧毛刺不采纳, 连续 2 次同值才切换(真实回调)
  TC-V06 首帧立即采纳(不延迟起始方向)
  TC-V07 晚到正确 flag: 首帧误发锁错长边 → 正确 flag 一到(flag_changed)即纠正
  TC-V08 超调不整圈闭环(慢对象): 行程<=1.05 圈
  TC-V09 毛刺不改方向(控制器用去抖值): raw 抖动而 debounced 稳 → arc/lock 不变
  TC-V10 静态契约: helper 10 参/1 默认/4 元组; 去抖常量; init 状态; 回调去抖; P2/P4 传 flag_changed
  TC-V11 意图反向限速Δu有界: 中途翻 flag → slew 激活且 live max|Δu|<=400; 消融(SLEW=1e9)阶跃>1000
  TC-V12 恒 flag 限速永不激活: slew 全 False 且 u 与消融版逐位全等(限速惰性, 零回归)
  TC-V13 反向闭环收敛: final_err<3° 且行程<=1.05 圈(限速不引入振荡/整圈)
  TC-V14 限速解除: 追上目标后 slew 释放(非永久锁存), 激活帧数有限
  TC-V15 限速静态契约: SLEW=400/THRESH=300/COLLAPSE=100; init 4 状态; cause-agnostic 激活(上帧>THRESH 且 翻号或塌缩)×P2/P4; copysign 钳位×2

绕大圈 ±1000 跳变修复(本次): ① helper 长边兜底由"回最短翻号"改为"钳幅值保方向"(治本 J1,
  恒 flag 噪声不再单帧 ±1000 猛甩/不可逆丢长边); ② 限速激活由"仅意图反向(_flag_changed and
  not _restart)"扩为 cause-agnostic"上帧|u|>THRESH 且(过零翻号 或 骤降<COLLAPSE)", 堵住兜底翻号
  与 retarget 塌缩(J2)绕过限速的后门. TC-V02 oracle 与 TC-V15 静态契约同步到新规格(非弱化).
  专属复现门禁见 test_swing_p2_longedge_jump.py(J1/J2 应均未复现).

用法: python3 test_swing_batchV.py  (全过 exit 0). 仅离线, 不发布指令, 不修改节点.
"""
import ast
import math
import os
import random
import subprocess
import types
from collections import deque

import probe_swing_infinite_rotation as P
import test_swing_batchII as T

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = '/home/zhuay/yx_planning_ws'
REL = ('src/action_fused_pyws/src/action_fused_pynode/src/'
       'exca200_action_pyfused/action_fused_node.py')
BASE_REV = os.environ.get('BV_BASE_REV', 'ab206e4')   # 批V 前(批IV 抗积分饱和)
F = T.F
SHORT = T.SHORT
LOCK = T.LOCK_DEG          # 20
RETARGET = T.RETARGET_DEG  # 10
TOL = T.ARC_TOL            # 3
DT = T.DT
RESULTS = []


def rec(tc, name, expect, ok, actual):
    RESULTS.append((tc, ok))
    print('[%s] %s %s | 预期: %s | 实测: %s'
          % ('PASS' if ok else 'FAIL', tc, name, expect, actual))


def base_snapshot():
    src = subprocess.check_output(
        ['git', '-C', REPO, 'show', BASE_REV + ':' + REL]).decode('utf-8')
    path = os.path.join(HERE, '.bv_base_snapshot.py')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(src)
    return path


# ---------------------------------------------------------------- 独立参考状态机
class RefOracle:
    """独立实现批V 规格(不复用 live helper): 自持 arc/lock/term/prev_flag/prev_ref."""

    def __init__(self):
        self.arc = 0.0
        self.lock = False
        self.term = False
        self.prev_flag = None
        self.prev_ref = None

    def step(self, ref, cur, flag, ref_raw, counter_before, allow_long=True):
        es = SHORT((ref % 360.0) - (cur % 360.0))
        restart = (counter_before < 1
                   or (self.prev_ref is not None
                       and abs(SHORT(ref_raw - self.prev_ref)) > RETARGET))
        self.prev_ref = ref_raw
        fc = (bool(flag) != self.prev_flag)
        self.prev_flag = bool(flag)
        if not allow_long:
            self.lock, self.arc, self.term = False, es, False
            return es, False, es, False
        er = SHORT((ref_raw % 360.0) - (cur % 360.0))
        if restart:
            self.term = False
            wl = abs(er) > LOCK and ((er < 0) != bool(flag))
            self.arc = (er - 360.0 if er > 0.0 else er + 360.0) if wl else er
            self.lock = wl
        if abs(er) <= LOCK:
            self.term = True
        if self.term:
            self.lock = False
            return es, False, self.arc, True
        if fc:
            wl = (er < 0) != bool(flag)
            if wl != self.lock:
                self.arc = (er - 360.0 if er > 0.0 else er + 360.0) if wl else er
                self.lock = wl
        if self.lock:
            el = es
            if self.arc < 0.0 and es > 0.0:
                el = es - 360.0
            elif self.arc > 0.0 and es < 0.0:
                el = es + 360.0
            # 粗大跳变/噪声兜底: 只钳幅值、保持长边方向(绝不回最短翻号).
            # 旧规格回 es(与 arc 反号)会单帧 ±1000 猛甩且不可逆丢长边(绕大圈实测缺陷),
            # 现规格钳到 |arc| 保方向; live helper 已同步, 本 oracle 独立镜像同一规格.
            if not restart and abs(el) > abs(self.arc) + TOL:
                el = math.copysign(abs(self.arc), el)
            return el, True, self.arc, self.term
        return es, False, self.arc, self.term


def drive_live(seq):
    """用外部状态跟踪驱动 live helper(状态less), 返回逐帧 (e,lock,arc,term).
    seq: list of (ref, cur, flag, ref_raw, counter_before, allow_long)."""
    arc, lock, term = 0.0, False, False
    prev_flag, prev_ref = None, None
    out = []
    for ref, cur, flag, ref_raw, cnt, al in seq:
        restart = (cnt < 1 or (prev_ref is not None
                               and abs(SHORT(ref_raw - prev_ref)) > RETARGET))
        fc = (bool(flag) != prev_flag)
        prev_flag, prev_ref = bool(flag), ref_raw
        e, lock, arc, term = F(ref, cur, flag, ref_raw, arc, lock, restart, term, fc, al)
        out.append((e, lock, arc, term))
    return out


def feq(a, b, tol=1e-9):
    if isinstance(a, float) and isinstance(b, float):
        if math.isnan(a) and math.isnan(b):
            return True
        return abs(a - b) <= tol
    return a == b


def seq_eq(x, y):
    return (feq(x[0], y[0]) and bool(x[1]) == bool(y[1])
            and feq(x[2], y[2]) and bool(x[3]) == bool(y[3]))


def loop_flagflip(funcs, attrs, ctrl_name, target, start, flag0, flip_frame, flag1,
                  vmax=15.0, tau=0.15, delay=0.1, dur=60.0, seed=0):
    """闭环 + 中途 flag 翻转(模拟去抖后方向意图改变). 记录 u/slew_active/lock/Δu."""
    random.seed(seed)
    s = P.make_stub(funcs, attrs)
    s.swing_flag_debounced_ = flag0
    s.swing_dir_flag_prev_ = flag0
    s.swing_dir_flag_prev_4 = flag0
    s.swing_terminal_lock_ = False
    s.swing_terminal_lock_4 = False
    s.wxref_swing_angle = target
    s.record_4_wxref_swing_angle = target
    s.record_2_wxref_swing_angle = target
    s.record_4_current_angle_swing_end = start
    s.record_2_current_angle_swing_end = start
    s.truck_swive_data_angle = target
    s.amendment_current_angle_swing = start
    s.wxref_arm_angle = 0.0
    s.current_angle_arm_ = 0.0
    s.current_angle_boom_ = 30.0
    s.seqactionmode = 4 if ctrl_name.startswith('dzh') else 2
    ctrl = funcs[ctrl_name]
    q, v, travel = start % 360.0, 0.0, 0.0
    pipe = deque([0.0] * max(1, int(round(delay / DT))))
    hu, hq, hslew, hlock = [], [], [], []
    lk = 'swing_long_lock_4' if ctrl_name == T.P4 else 'swing_long_lock_'
    sk = 'swing_slew_active_4' if ctrl_name == T.P4 else 'swing_slew_active_'
    for k in range(int(dur / DT)):
        flag = flag0 if k < flip_frame else flag1
        s.swing_clockwise_switch = flag
        s.swing_flag_debounced_ = flag
        s.current_angle_swing_ = q
        s.current_velovity_swing_ = -v
        ctrl(s)
        u = max(-1000.0, min(1000.0, s.u_swing_fused_))
        pipe.append(u)
        v += (pipe.popleft() / 1000.0 * vmax - v) * DT / tau
        dq = v * DT
        travel += dq
        q = (q + dq) % 360.0
        hu.append(u)
        hq.append(q)
        hslew.append(bool(getattr(s, sk, False)))
        hlock.append(bool(getattr(s, lk, False)))
    err = [abs(SHORT(target - x)) for x in hq]
    du = [abs(hu[i] - hu[i - 1]) for i in range(1, len(hu))]
    return {'u': hu, 'q': hq, 'slew': hslew, 'lock': hlock, 'err': err,
            'final_err': err[-1], 'max_tail_err': max(err[-int(2.0 / DT):]),
            'turns': abs(travel) / 360.0, 'max_du': max(du) if du else 0.0, 'du': du}


# ---------------------------------------------------------------- 回调去抖工具
def make_callback():
    fns, _, _ = P.extract_funcs(T.NEW, ['swing_clockwise_flag_TopicCallback'])
    cb = fns['swing_clockwise_flag_TopicCallback']
    s = types.SimpleNamespace()
    return s, types.MethodType(cb, s)


def msg(v):
    return types.SimpleNamespace(data=v)


def main():
    bp = base_snapshot()
    FB, _, _, AB = T.build(bp)

    # ---------------- TC-V01 恒 flag 闭环零回归 (vs ab206e4) ----------------
    geos = [(T.P2, 130.0, 100.0), (T.P2, 30.0, 300.0), (T.P2, 293.83, 39.60),
            (T.P4, 130.0, 100.0), (T.P4, 39.25, 297.49), (T.P4, 340.0, 10.0)]
    bad01, n01 = [], 0
    for ctrl, tgt, st in geos:
        for flag in (False, True):
            for seed in (0, 1):
                n01 += 1
                rn = T.loop(T.FN, T.AN, ctrl, tgt, flag, st, dur=60.0, seed=seed)
                ro = T.loop(FB, AB, ctrl, tgt, flag, st, dur=60.0, seed=seed)
                if rn['u'] != ro['u'] or rn['q'] != ro['q']:
                    nd = sum(1 for a, b in zip(rn['u'], ro['u']) if a != b)
                    bad01.append((ctrl[:3], tgt, st, flag, seed, nd))
    rec('TC-V01', '恒 flag 闭环零回归(vs ab206e4)',
        '%d 组(6几何×2flag×2种子): 恒 flag 下 u/q 逐位全等(批V 不改动恒 flag 行为)' % n01,
        not bad01, '组数=%d 不符=%d 例=%s' % (n01, len(bad01), bad01[:3]))

    # ---------------- TC-V02 随机序列交叉验证 (live vs 独立 oracle) ----------------
    rng = random.Random(20261124)
    bad02, n02 = [], 0
    for trial in range(300):
        seq = []
        ref_raw = rng.uniform(0, 360)
        cur = rng.uniform(0, 360)
        flag = rng.choice([False, True])
        cnt = 0
        for k in range(40):
            # 物理运动: 沿某方向步进, 偶发 flag 改变/目标跳变/计数器重置
            if rng.random() < 0.12:
                flag = not flag
            if rng.random() < 0.08:
                ref_raw = (ref_raw + rng.uniform(-40, 40)) % 360
            if rng.random() < 0.06:
                cnt = 0
            cur = (cur + rng.uniform(-6, 6)) % 360
            ref = (ref_raw + rng.uniform(-1.5, 1.5)) % 360
            al = rng.random() > 0.1
            seq.append((ref, cur, flag, ref_raw, cnt, al))
            cnt += 1
        live = drive_live(seq)
        orc = RefOracle()
        ref_out = [orc.step(*s) for s in seq]
        n02 += 1
        for k, (a, b) in enumerate(zip(live, ref_out)):
            if not seq_eq(a, b):
                bad02.append((trial, k, a, b))
                break
    rec('TC-V02', '随机序列交叉验证(vs 独立参考状态机)',
        '300 序列×40 帧(含 flag 改变/超调/restart/retarget/phase5): 逐帧 e/lock/arc/term 全等',
        not bad02, '序列=%d 违例=%d 例=%s' % (n02, len(bad02), bad02[:2]))

    # ---------------- TC-V03 进20°锁最短 + 超调不回长边 ----------------
    # cur=100 ref_raw=130 e_raw=+30; flag=True → 长边 arc=-330
    e1, l1, a1, t1 = F(130.0, 100.0, True, 130.0, 0.0, False, True, False, True)
    # cur=115 e_raw=+15<=20 → terminal
    e2, l2, a2, t2 = F(130.0, 115.0, True, 130.0, a1, l1, False, t1, False)
    # cur=135 e_raw=-5 超调小 → terminal 保持
    e3, l3, a3, t3 = F(130.0, 135.0, True, 130.0, a2, l2, False, t2, False)
    # cur=160 e_raw=-30 超调回>20 → 仍 terminal, 绝不回长边
    e4, l4, a4, t4 = F(130.0, 160.0, True, 130.0, a3, l3, False, t3, False)
    ok03 = (l1 and feq(a1, -330.0) and feq(e1, -330.0) and not t1
            and t2 and not l2 and feq(e2, 15.0)
            and t3 and not l3 and feq(e3, -5.0)
            and t4 and not l4 and feq(e4, -30.0))   # e4=-30(最短) 而非 +330(长边)
    rec('TC-V03', '进20°一次性锁最短+超调不回长边',
        '长边起始→进20°锁最短→超调回>20°仍最短(e=-30 非+330), 抗整圈',
        ok03, '起始(e=%.0f,l=%s,arc=%.0f) 进20(e=%.0f,t=%s) 超调>20(e=%.0f,l=%s,t=%s)'
        % (e1, l1, a1, e2, t2, e4, l4, t4))

    # ---------------- TC-V04 restart 重置 terminal ----------------
    e5, l5, a5, t5 = F(130.0, 160.0, True, 130.0, a4, l4, True, t4, True)
    ok04 = (not t5 and not l5 and feq(a5, -30.0) and feq(e5, -30.0))
    rec('TC-V04', 'restart 重置 terminal_lock 并重判',
        'terminal=True 后 restart → term=False, 按当前 flag 重判(e_raw=-30,flag=True→最短 arc=-30)',
        ok04, 'term=%s lock=%s arc=%.0f e=%.0f' % (t5, l5, a5, e5))

    # ---------------- TC-V05 去抖 N=2 (真实回调) ----------------
    s, cb = make_callback()
    feed = [False, True, True, False, True, False, False]
    deb = []
    raws = []
    for v in feed:
        cb(msg(v))
        deb.append(s.swing_flag_debounced_)
        raws.append(s.swing_clockwise_switch)
    exp_deb = [False, False, True, True, True, True, False]
    ok05 = (deb == exp_deb and raws == feed)
    rec('TC-V05', '去抖 N=2: 单帧毛刺不采纳, 连续 2 次同值才切换',
        'debounced=%s; raw 逐帧立即透传' % exp_deb,
        ok05, 'debounced=%s raw=%s' % (deb, raws))

    # ---------------- TC-V06 首帧立即采纳 ----------------
    s6, cb6 = make_callback()
    cb6(msg(True))
    ok06 = (s6.swing_flag_debounced_ is True and s6.swing_clockwise_switch is True)
    rec('TC-V06', '首帧立即采纳(不延迟起始方向)',
        '全新回调首帧 True → debounced 立即 True(无需 N 次)',
        ok06, 'debounced=%s' % s6.swing_flag_debounced_)

    # ---------------- TC-V07 晚到正确 flag 纠正 ----------------
    # e_raw=+30(cur=100 ref=130): 正确 flag=False→最短; 首帧误发 flag=True→错长边
    w1, wl1, wa1, wt1 = F(130.0, 100.0, True, 130.0, 0.0, False, True, False, True)
    # 正确 flag=False 到达(flag_changed=True) → 纠正为最短
    w2, wl2, wa2, wt2 = F(130.0, 100.0, False, 130.0, wa1, wl1, False, wt1, True)
    ok07 = (wl1 and feq(wa1, -330.0) and not wl2 and feq(wa2, 30.0) and feq(w2, 30.0))
    rec('TC-V07', '晚到正确 flag 自动纠正',
        '首帧误发 flag=True 锁错长边(arc=-330) → 正确 flag=False 一到即纠正最短(arc=+30)',
        ok07, '误发(arc=%.0f,l=%s) 纠正(arc=%.0f,l=%s,e=%.0f)' % (wa1, wl1, wa2, wl2, w2))

    # ---------------- TC-V08 超调不整圈闭环 (慢对象) ----------------
    SLOW = dict(vmax=24.9, tau=1.67, delay=0.3)
    geos08 = [(T.P4, 39.25, 297.49, False), (T.P2, 293.83, 39.60, True),
              (T.P4, 39.25, 289.26, False), (T.P2, 284.33, 40.26, True)]
    bad08, det08 = [], []
    for ctrl, tgt, st, flag in geos08:
        r = T.loop(T.FN, T.AN, ctrl, tgt, flag, st, dur=90.0, seed=0, **SLOW)
        det08.append((ctrl[:3], tgt, round(r['turns'], 3), round(r['max_tail_err'], 2)))
        if r['turns'] > 1.05:
            bad08.append((ctrl[:3], tgt, round(r['turns'], 3)))
    rec('TC-V08', '超调不整圈闭环(慢对象)',
        '4 组实机几何: 行程<=1.05 圈(超调不命令整圈)',
        not bad08, '整圈违例=%s 明细(控制器,目标,圈,尾err)=%s' % (bad08, det08))

    # ---------------- TC-V09 毛刺不改方向 (控制器用去抖值) ----------------
    # 构造长边趋近帧, debounced 稳=True, raw(swing_clockwise_switch) 毛刺=False
    s9 = T.setup(T.FN, T.AN, 2, 130.0, True, 100.0, counter=5, lock=True, arc=-330.0)
    s9.swing_flag_debounced_ = True       # 去抖值稳定
    s9.swing_dir_flag_prev_ = True
    s9.swing_clockwise_switch = False     # raw 毛刺(控制器应忽略, 用 debounced)
    T.FN[T.P2](s9)
    arc_after = s9.swing_arc_
    lock_after = s9.swing_long_lock_
    ok09 = (lock_after and feq(arc_after, -330.0))
    rec('TC-V09', '毛刺不改方向(控制器用去抖值)',
        'debounced 稳=True 时 raw 毛刺=False → 长边保持(arc=-330,lock=True), 不重判',
        ok09, 'arc=%.0f lock=%s' % (arc_after, lock_after))

    # ---------------- TC-V10 静态契约 ----------------
    tree = ast.parse(open(T.NEW, encoding='utf-8').read())
    hdef = next(n for n in ast.walk(tree)
                if isinstance(n, ast.FunctionDef) and n.name == 'swing_error_by_direction')
    nargs = len(hdef.args.args)
    ndef = len(hdef.args.defaults)
    ret_tuple = next((n for n in ast.walk(hdef)
                      if isinstance(n, ast.Return) and isinstance(n.value, ast.Tuple)), None)
    nret = len(ret_tuple.value.elts) if ret_tuple is not None else 0
    src = open(T.NEW, encoding='utf-8').read()
    const_ok = 'SWING_FLAG_DEBOUNCE_N = 2' in src
    init_ok = all(k in src for k in
                  ('self.swing_terminal_lock_ = False', 'self.swing_terminal_lock_4 = False',
                   'self.swing_dir_flag_prev_ = None', 'self.swing_dir_flag_prev_4 = None'))
    cb_ok = ('swing_flag_debounced_' in src and 'swing_flag_cand_n_' in src
             and '>= SWING_FLAG_DEBOUNCE_N' in src)
    callers = [n for n in ast.walk(tree)
               if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
               and n.func.id == 'swing_error_by_direction']
    call_args = sorted(len(c.args) for c in callers)
    fc_ok = ('_flag_changed' in src and '_flag_changed4' in src)
    ok10 = (nargs == 10 and ndef == 1 and nret == 4 and const_ok and init_ok
            and cb_ok and call_args == [9, 10] and fc_ok)
    rec('TC-V10', '静态契约',
        'helper 10 参/1 默认/返回 4 元组; 去抖常量=2; init 4 状态; 回调去抖; 调用实参[9,10]; flag_changed',
        ok10, '形参=%d 默认=%d 返回元组=%d 常量=%s init=%s 回调=%s 调用=%s fc=%s'
        % (nargs, ndef, nret, const_ok, init_ok, cb_ok, call_args, fc_ok))

    # ---------------- TC-V11~V14 换向限速闭环 (live vs 消融 SLEW=1e9) ----------------
    # 消融: build 把模块常量注入 ns 且 ns 即函数 __globals__ → 覆盖即禁用限速.
    FA, NA, _, AA = T.build(T.NEW)
    NA['SWING_REVERSAL_SLEW'] = 1e9
    SLEW = 400.0
    flips = [(T.P2, 130.0, 100.0, True, False), (T.P2, 30.0, 300.0, False, True),
             (T.P4, 130.0, 100.0, True, False), (T.P4, 30.0, 300.0, False, True)]
    bad11, bad12, bad13, bad14, det11 = [], [], [], [], []
    for ctrl, tgt, st, f0, f1 in flips:
        rl = loop_flagflip(T.FN, T.AN, ctrl, tgt, st, f0, 5, f1)
        ra = loop_flagflip(FA, AA, ctrl, tgt, st, f0, 5, f1)
        sf = [k for k, b in enumerate(rl['slew']) if b]
        det11.append((ctrl[:3], tgt, round(rl['max_du'], 1), round(ra['max_du'], 1),
                      round(rl['final_err'], 3), round(rl['turns'], 3)))
        # V11: 反向确实激活 slew; live 全程 max|Δu|<=SLEW; 消融版出现 >1000 阶跃(实测 1802~1992)
        if not (sf and rl['max_du'] <= SLEW + 1e-6 and ra['max_du'] > 1000.0):
            bad11.append((ctrl[:3], tgt, rl['max_du'], ra['max_du'], sf[:3]))
        # V13: 限速不破坏收敛
        if not (rl['final_err'] < 3.0 and rl['turns'] <= 1.05):
            bad13.append((ctrl[:3], tgt, rl['final_err'], rl['turns']))
        # V14: slew 有限激活且末帧已解除(非永久锁存)
        if not (sf and not rl['slew'][-1] and len(sf) < len(rl['slew']) // 2):
            bad14.append((ctrl[:3], tgt, len(sf), rl['slew'][-1]))
        # V12: 恒 flag(f0==f1) → slew 永不激活, u 与消融逐位全等
        rc = loop_flagflip(T.FN, T.AN, ctrl, tgt, st, f0, 5, f0)
        rca = loop_flagflip(FA, AA, ctrl, tgt, st, f0, 5, f0)
        if any(rc['slew']) or rc['u'] != rca['u']:
            bad12.append((ctrl[:3], tgt, any(rc['slew']),
                          sum(1 for a, b in zip(rc['u'], rca['u']) if a != b)))
    rec('TC-V11', '意图反向限速Δu有界(vs 消融 SLEW=1e9)',
        '4 组(P2/P4×2几何)中途翻 flag: slew 激活且 live max|Δu|<=400; 消融阶跃>1000',
        not bad11, '违例=%s 明细(控制器,目标,liveΔu,消融Δu,err,圈)=%s' % (bad11, det11))
    rec('TC-V12', '恒 flag 限速永不激活(惰性零回归)',
        '4 组恒 flag: slew 全 False 且 u 与消融版逐位全等',
        not bad12, '违例=%s' % bad12)
    rec('TC-V13', '反向闭环收敛',
        '4 组反向: final_err<3° 且行程<=1.05 圈',
        not bad13, '违例=%s 明细=%s' % (bad13, det11))
    rec('TC-V14', '限速解除(非永久锁存)',
        '4 组反向: slew 有限激活(<半程)且末帧已释放',
        not bad14, '违例=%s' % bad14)

    # ---------------- TC-V15 限速静态契约 ----------------
    slew_const_ok = ('SWING_REVERSAL_SLEW = 400.0' in src
                     and 'SWING_REVERSAL_THRESH = 300.0' in src
                     and 'SWING_COLLAPSE_THRESH = 100.0' in src)
    slew_init_ok = all(k in src for k in
                       ('self.swing_u_prev_ = 0.0', 'self.swing_u_prev_4 = 0.0',
                        'self.swing_slew_active_ = False', 'self.swing_slew_active_4 = False'))
    # cause-agnostic 激活: 上帧 |u|>THRESH 且(过零翻号 或 骤降<COLLAPSE), P2/P4 同构.
    # (旧版钉 _flag_changed and not _restart 已废: 兜底翻号/retarget 塌缩从硬排除后门绕过致 ±1000 猛甩)
    rev_ok = ('_reversal = (abs(self.swing_u_prev_) > SWING_REVERSAL_THRESH' in src
              and '_reversal4 = (abs(self.swing_u_prev_4) > SWING_REVERSAL_THRESH' in src
              and 'self.swing_u_prev_ * self.u_swing_fused_ < 0.0' in src
              and 'self.swing_u_prev_4 * self.u_swing_fused_ < 0.0' in src
              and src.count('abs(self.u_swing_fused_) < SWING_COLLAPSE_THRESH') == 2)
    clamp_n = src.count('math.copysign(SWING_REVERSAL_SLEW')
    ok15 = slew_const_ok and slew_init_ok and rev_ok and clamp_n == 2
    rec('TC-V15', '限速静态契约',
        '常量 SLEW=400/THRESH=300/COLLAPSE=100; init 4 状态; cause-agnostic 激活(上帧>THRESH 且 翻号或塌缩)×P2/P4; copysign 钳位×2',
        ok15, '常量=%s init=%s 反向识别=%s 钳位数=%d'
        % (slew_const_ok, slew_init_ok, rev_ok, clamp_n))

    print('-' * 100)
    npass = sum(1 for _, ok in RESULTS if ok)
    print('批V 回转方向时机门禁合计: %d/%d PASS' % (npass, len(RESULTS)))
    for tc, ok in RESULTS:
        if not ok:
            print('  FAIL: %s' % tc)
    return 0 if npass == len(RESULTS) else 1


if __name__ == '__main__':
    raise SystemExit(main())