#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""真实工况内部验证 (批III M1/A/B1/B2 落地后) —— 实机数据驱动闭环, 三版对照.

与既有门禁的分工:
  - test_swing_batchII/III/B1/regress: 合成网格 + 单元/契约/差分, 覆盖"逻辑正确性";
  - 本脚本: **真实工况**, 覆盖"实机几何 + 实机上游时间线 + 实机辨识对象"下的端到端行为。
    专治"合成矩阵全绿但实机边界组合没覆盖"的盲区。

真实性来源(全部取自实机 bag, 未编造工况):
  1) 工况几何: 每段的起点机器角 cur0、上游参考 ref(t) 逐帧时间线、回转方向 flag(t)、
     卡车回转角 truck_swive、上一阶段残值 record_4_wxref(诊断 .z 实机真值)。
     ref 含实机越界值(389.47 / -92.02), 正好检验入口归一化。
  2) 液压对象: 由实机 /fused_controller_joystick_topic.x -> -/Swing_topic.y 辨识
     一阶+纯延迟模型 v[k+1] = a*v[k] + b*u[k-d] (最小二乘, d 网格搜索, 10Hz 采样),
     再换算为连续参数 tau=-0.1/ln(a), K=b/(1-a), delay=d*0.1s 供 50Hz 仿真积分。
     **对象是估计模型**, 结论对"版本间相对比较"稳健, 绝对到位时间仅供量级参考。
  3) **控制/反馈频率如实**: 控制器主循环 50Hz(action_fused_node_main.py L34 rospy.Rate(50)),
     而 cur(/heading2swing_topic) / vel(/Swing_topic) / ref(/Sys_SCo_Traj) / flag 均为 10Hz,
     故仿真按 **50Hz 控制 + 10Hz 反馈零阶保持** 运行(每 5 帧采样一次输入)。
     注: 既有 probe/batchII 闭环用 DT=0.1 是简化(控制与反馈同频), 本脚本不同。
  4) 上游时间线在 recorded 段结束后**保持终值**(实机相位切换依赖真实机器进度,
     仿真里机器更快/更慢, 故延长时域让其收敛; 这是与实机唯一的有意差异, 已声明)。

三版对照:
  NEW  = 工作区 live(批III M1+A+B1+B2 后)
  BASE = 3c32bc8 实机部署版(批II 后, 所有既有门禁的对照基准)
  OLD  = backup/action_fused_node_pre_batchI_20261124.py(批I 前)
  入口归一化按版本如实处理: NEW/BASE 有批II T1 的 %360, OLD 没有 → 喂原始值,
  否则会把 OLD 的归一化缺口缺陷人为抹掉(失去鉴别力)。

用例(分两组, 分开计分, 避免把既有缺陷与本次回归混读):
  [REG] 本次改动零回归/收益组 —— 必须全绿
  [ABS] 绝对验收组 —— 期望达到"到位静置", 既有缺陷会在此暴露(如实 FAIL, 不弱化)

  RC-01 [REG] 对象辨识可信度(R^2 / 极点 / 稳态增益物理范围)
  RC-02 [REG] 工况鉴别力: OLD 版必须在真实工况上复现缺陷(否则本轮验证无意义)
  RC-03 [REG] NEW 无无限回转(行程 < 1.05 圈)
  RC-04 [ABS] NEW 无 360 度错停(末误差 <= 3 度)
  RC-05 [ABS] NEW 收敛(末 2s 误差 <= 3 度 且 |v| < 0.5 度/s)
  RC-06 [REG] NEW 持续到位时间不劣化于 BASE(逐段 <= BASE + 1s)
  RC-07 [REG] M1 收益: 跨零段到位更快(至少 1 段严格更快, 且总到位时间下降)
  RC-08 [REG] B1 联锁: 逐段触发帧数 >= BASE, 且长边锁存期间零误触发
  RC-09 [ABS] 测量抖动鲁棒(3 种子 x ±1.5 度): RC-03/04/05 结论不变
  RC-10 [REG] 诊断纯粹性(真实工况): 污染 DIAG 属性后 u / u_boom 逐位不变
  RC-11 [REG] 输出契约: |u| <= 1000 且全程有限
  RC-12 [REG] 收敛性零回归: BASE 能静置的段, NEW 必须也能静置(不许新增极限环)
  RC-13 [REG] 极限环包络不劣化: 末 20s 最大误差 NEW <= BASE + 1 度
  RC-14 [REG] 首次到达不劣化: 首进 2 度时刻 NEW <= BASE + 1s(M1 直接收益指标)
  RC-15 [ABS] 联锁静置期持续触发: 到位静置后仍逐帧压动臂 -800 的帧数(判据结构风险量化)

用法: python3 test_swing_realcond.py [bag ...]   (需 ROS 环境: . /opt/ros/noetic/setup.sh)
"""
import bisect
import math
import os
import random
import subprocess
import sys

import probe_swing_infinite_rotation as P

DT = 0.02          # 控制器 50Hz (action_fused_node_main.py: rospy.Rate(50))
FB_DIV = 5         # 反馈话题 10Hz → 每 5 个控制帧采样一次(零阶保持)
DT_ID = 0.1        # 辨识用的反馈采样周期
REPO = '/home/zhuay/yx_planning_ws'
REL = ('src/action_fused_pyws/src/action_fused_pynode/src/'
       'exca200_action_pyfused/action_fused_node.py')
ROOT = REPO + '/src/action_fused_pyws/'
OLD = ROOT + 'backup/action_fused_node_pre_batchI_20261124.py'
BASE_REV = os.environ.get('RC_BASE_REV', '3c32bc8')
HERE = os.path.dirname(os.path.abspath(__file__))
BASE_SNAP = os.path.join(HERE, '.rc_base_snapshot.py')
DEFAULT_BAGS = ['swing_slow.bag', 'swing_1209_1622.bag', 'swing_fix_1209_1707.bag']
P2 = 'SWingfeedforwardpdcontroller'
P4 = 'dzh_add_4_swing_state_contorll_function'
BOOM = 'add_2_boom_state_contorll_function'
DIAG = ('swing_err_signed_diag', 'swing_arc_diag')
RESULTS = []


def record(tc, name, expect, ok, actual, grp='REG'):
    RESULTS.append((tc, ok, grp))
    print('[%s][%s] %s %s | 预期: %s | 实测: %s'
          % ('PASS' if ok else 'FAIL', grp, tc, name, expect, actual))


def seq_eq(a, b):
    """NaN 感知逐位比较: 两侧同为 NaN 视为相等.
    (phase4/5 不调用动臂函数 → u_boom 序列全 NaN, 直接用 != 会因 NaN!=NaN 产生伪差异)"""
    if len(a) != len(b):
        return False
    for x, y in zip(a, b):
        if isinstance(x, float) and isinstance(y, float) and math.isnan(x) and math.isnan(y):
            continue
        if x != y:
            return False
    return True


def short(d):
    return (d + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------- bag 读取
class Ser:
    def __init__(self):
        self.t, self.v = [], []

    def add(self, t, v):
        self.t.append(t)
        self.v.append(v)

    def at(self, t, default=None):
        i = bisect.bisect_right(self.t, t) - 1
        return self.v[i] if i >= 0 else default


def load(path):
    import rosbag
    K = ('phase', 'ref', 'cur', 'u', 'vel', 'flag', 'swive', 'tgt4')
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
                S['tgt4'].add(tt, m.z)
            elif tp == '/truck_swive_angle':
                S['swive'].add(tt, m.data)
    return S


def segments(S):
    """按实机相位切段(2/4/5), 保留每段真实时间线."""
    out, cur = [], None
    for t in S['phase'].t:
        ph = S['phase'].at(t)
        if ph not in (2.0, 4.0, 5.0):
            cur = None
            continue
        if cur is None or cur['ph'] != ph:
            cur = dict(ph=int(ph), ts=[])
            out.append(cur)
        cur['ts'].append(t)
    return [s for s in out if len(s['ts']) >= 10]


def identify(S):
    """v[k+1] = a*v[k] + b*u[k-d]; v = -/Swing_topic.y (实机 y 与角度增量反向)."""
    rows = []
    for t in S['vel'].t:
        u, v = S['u'].at(t), S['vel'].at(t)
        if u is None or v is None:
            continue
        rows.append((t, u, -v))
    best = None
    for d in range(0, 7):
        X, Y = [], []
        for i in range(d, len(rows) - 1):
            if not (0.05 < rows[i + 1][0] - rows[i][0] < 0.15):
                continue
            X.append((rows[i][2], rows[i - d][1]))
            Y.append(rows[i + 1][2])
        if len(X) < 50:
            continue
        s11 = sum(x[0] * x[0] for x in X)
        s12 = sum(x[0] * x[1] for x in X)
        s22 = sum(x[1] * x[1] for x in X)
        sy1 = sum(x[0] * y for x, y in zip(X, Y))
        sy2 = sum(x[1] * y for x, y in zip(X, Y))
        det = s11 * s22 - s12 * s12
        if abs(det) < 1e-9:
            continue
        a = (sy1 * s22 - sy2 * s12) / det
        b = (s11 * sy2 - s12 * sy1) / det
        res = [y - (a * x[0] + b * x[1]) for x, y in zip(X, Y)]
        sse = sum(r * r for r in res)
        ym = sum(Y) / len(Y)
        sst = sum((y - ym) ** 2 for y in Y)
        cand = dict(d=d, a=a, b=b, n=len(X),
                    rms=math.sqrt(sse / len(X)),
                    r2=(1.0 - sse / sst) if sst > 0 else 0.0,
                    tau=(-DT_ID / math.log(a)) if 0 < a < 1 else float('nan'),
                    vmax1000=(1000.0 * b / (1 - a)) if abs(1 - a) > 1e-9 else float('nan'),
                    K=(b / (1 - a)) if abs(1 - a) > 1e-9 else float('nan'),
                    delay_s=d * DT_ID)
        if best is None or cand['rms'] < best['rms']:
            best = cand
    return best


# ---------------------------------------------------------------- 被测版本
def build(path):
    funcs, ns, nodes = P.extract_controller_funcs(path)
    extra = [BOOM]
    have = set()
    import ast
    with open(path, 'r', encoding='utf-8') as f:
        tree = ast.parse(f.read())
    for cls in tree.body:
        if isinstance(cls, ast.ClassDef):
            have |= {m.name for m in cls.body if isinstance(m, ast.FunctionDef)}
    extra = [e for e in extra if e in have]
    if extra:
        ef, _, en = P.extract_funcs(path, extra)
        funcs.update(ef)
        nodes.update(en)
    uf, _, un = P.extract_funcs(P.UTIL_SRC, ['angle_diff2normal_area'])
    funcs.update(uf)
    nodes.update(un)
    ns['angle_diff2normal_area'] = uf['angle_diff2normal_area']
    for fn in funcs.values():
        fn.__globals__.update(ns)
    return funcs, P.collect_self_attrs(nodes)


def base_snapshot():
    src = subprocess.check_output(
        ['git', '-C', REPO, 'show', BASE_REV + ':' + REL]).decode('utf-8')
    with open(BASE_SNAP, 'w', encoding='utf-8') as f:
        f.write(src)
    return BASE_SNAP


# ---------------------------------------------------------------- 闭环
def simulate(V, sg, S, plant, jitter=0.0, seed=0, corrupt_diag=False):
    """真实工况闭环: 实机 ref/flag 时间线 + 实机起点 + 辨识对象.

    V: dict(funcs, attrs, norm, has_boom, name)
    jitter: 喂给控制器的机器角测量抖动幅度(度), 对象内部真值不受影响
    corrupt_diag: 每帧控制器返回后把 DIAG 属性写成异常值, 检验其不参与控制
    """
    funcs, attrs = V['funcs'], V['attrs']
    ctrl_name = P2 if sg['ph'] == 2 else P4
    ctrl = funcs[ctrl_name]
    boom = funcs.get(BOOM) if sg['ph'] == 2 else None
    random.seed(seed)
    ts = sg['ts']
    t0, t1 = ts[0], ts[-1]
    ref_end = S['ref'].at(t1, 0.0)
    flag_end = S['flag'].at(t1, False)
    cur0 = S['cur'].at(t0, 0.0)
    sw = S['swive'].at(t0)
    sw = ref_end if sw is None else sw
    rec4 = S['tgt4'].at(t0, ref_end)
    rec2 = sg.get('rec2', ref_end)
    norm = V['norm']

    def nz(x):
        return x % 360.0 if norm else x

    s = P.make_stub(funcs, attrs)
    s.swing_clockwise_switch = flag_end
    s.record_4_wxref_swing_angle = nz(rec4)
    s.record_2_wxref_swing_angle = nz(rec2)
    s.record_4_current_angle_swing_end = nz(cur0)
    s.record_2_current_angle_swing_end = nz(cur0)
    s.truck_swive_data_angle = nz(sw)
    s.wxref_arm_angle = 0.0
    s.current_angle_arm_ = 0.0
    s.current_angle_boom_ = 30.0
    s.wxref_boom_angle = 30.0          # 动臂差=0 → 查表基线 u_boom=0, 隔离非回转因素
    s.current_angle_bucket_ = 0.0
    s.wxref_bucket_angle = 0.0
    s.ref_bucket_cutting_angle = 0.0   # 铲斗差=0
    s.unload_angle_ = 0.0
    s.phase6to2_start_active = False   # 铲斗 6转2 联锁不在本轮范围, 固定关闭
    s.seqactionmode = sg['ph']
    if 'amendment_current_angle_swing' in attrs:
        s.amendment_current_angle_swing = cur0

    q, v, travel = cur0 % 360.0, 0.0, 0.0
    # 对象: 连续一阶 + 纯延迟(由 10Hz 实机数据辨识后换算), 按 50Hz 积分
    tau, K = plant['tau'], plant['K']
    nd = max(1, int(round(plant['delay_s'] / DT)))
    pipe = [0.0] * nd
    horizon = min(240.0, max(90.0, 4.0 * (t1 - t0)))
    n = int(horizon / DT)
    hq, hu, hb, he, hl, hdiag, hv = [], [], [], [], [], [], []
    tgt_final = ref_end % 360.0
    q_fb, v_fb = q, 0.0     # 10Hz 反馈采样保持值
    for k in range(n):
        t = t0 + k * DT
        if k % FB_DIV == 0:
            # 反馈/上游话题 10Hz: 采样一次, 其余控制帧零阶保持
            ref = S['ref'].at(t, ref_end) if t <= t1 else ref_end
            fl = S['flag'].at(t, flag_end) if t <= t1 else flag_end
            s.wxref_swing_angle = nz(ref)
            s.swing_clockwise_switch = bool(fl)
            q_fb = (q + random.uniform(-jitter, jitter)) % 360.0 if jitter else q
            v_fb = v
            s.current_angle_swing_ = nz(q_fb)
            s.current_velovity_swing_ = -v_fb
        ctrl(s)
        u = s.u_swing_fused_
        u = max(-1000.0, min(1000.0, u)) if math.isfinite(u) else float('nan')
        if corrupt_diag:
            for at in DIAG:
                if hasattr(s, at):
                    setattr(s, at, 1e9)
        ub = float('nan')
        if boom is not None:
            boom(s)
            ub = s.u_boom_fused_
        pipe.append(u)
        ud = pipe.pop(0)
        v += (K * ud - v) * DT / tau
        dq = v * DT
        travel += dq
        q = (q + dq) % 360.0
        hq.append(q)
        hu.append(u)
        hb.append(ub)
        he.append(abs(short(tgt_final - q)))
        hl.append(bool(getattr(s, 'swing_long_lock_' if ctrl_name == P2
                              else 'swing_long_lock_4', False)))
        hdiag.append(abs(getattr(s, 'dif_swing_angle', float('nan'))))
        hv.append(v)
    # 到位时间: 首次进入 2 度且此后 2s 内保持 < 2 度
    hold = int(2.0 / DT)
    t_set = float('nan')
    for i in range(len(he) - hold):
        if max(he[i:i + hold]) < 2.0:
            t_set = i * DT
            break
    tail = int(2.0 / DT)
    cruise = [abs(hu[i]) for i in range(len(he)) if he[i] >= 40.0]
    trig = [i for i in range(len(hb)) if hb[i] == -800]
    mism = [i for i in trig if hl[i] and hdiag[i] > 20.0]
    # 到位静置期仍逐帧触发联锁的帧数(判据只要求 0<|e|<20, 死区残差不为 0 就会持续命中)
    static_trig = [i for i in trig if he[i] < 2.0]
    jump = max((abs(hb[i] - hb[i - 1]) for i in range(1, len(hb))
                if math.isfinite(hb[i]) and math.isfinite(hb[i - 1])), default=0.0)
    i0 = next((i for i in range(len(he)) if he[i] < 2.0), None)
    t_first = i0 * DT if i0 is not None else float('nan')
    over = max(he[i0:]) if i0 is not None else float('nan')
    v_first = abs(hv[i0]) if i0 is not None else float('nan')
    tail20 = max(he[-int(20.0 / DT):])
    settled = (max(he[-tail:]) < 2.0) and abs(v) < 0.5
    return dict(name=V['name'], ph=sg['ph'], t_set=t_set, turns=abs(travel) / 360.0,
                final_err=he[-1], max_tail_err=max(he[-tail:]), v_end=abs(v),
                t_first=t_first, over_after=over, tail20=tail20, settled=settled,
                v_first=v_first,
                n_static_trig=len(static_trig),
                u_tail=(sum(abs(x) for x in hu[-int(5.0 / DT):]) / int(5.0 / DT)),
                cruise_u=(sum(cruise) / len(cruise)) if cruise else 0.0,
                n_trig=len(trig), n_mis=len(mism), boom_jump=jump,
                u=hu, boom=hb, q=hq, err=he, n=n,
                u_max=max(abs(x) for x in hu if math.isfinite(x)),
                all_finite=all(math.isfinite(x) for x in hu),
                cross0=sg['cross0'], dur=t1 - t0, cur0=cur0, tgt=tgt_final)


def main():
    bags = sys.argv[1:] or [ROOT + b for b in DEFAULT_BAGS]
    print('=' * 104)
    print('真实工况内部验证: 实机 bag 几何 + 实机上游时间线 + 实机辨识对象, NEW/BASE/OLD 三版对照')
    print('NEW=%s  BASE=%s  OLD=%s' % ('live(批III 后)', BASE_REV, 'pre_batchI'))
    print('=' * 104)
    bp = base_snapshot()
    try:
        VN = dict(name='NEW', norm=True)
        VB = dict(name='BASE', norm=True)
        VO = dict(name='OLD', norm=False)
        for V, path in ((VN, P.NODE_SRC), (VB, bp), (VO, OLD)):
            V['funcs'], V['attrs'] = build(path)
        allr = {'NEW': [], 'BASE': [], 'OLD': []}
        idbad, plants = [], {}
        for path in bags:
            S = load(path)
            pl = identify(S)
            nm = os.path.basename(path)
            plants[nm] = pl
            if pl is None:
                idbad.append((nm, 'None'))
                continue
            print('-' * 104)
            print('%s 辨识: d=%d帧 a=%.4f b=%.6f tau=%.2fs vmax(u=1000)=%.1f°/s '
                  'R²=%.4f RMS=%.2f°/s n=%d'
                  % (nm, pl['d'], pl['a'], pl['b'], pl['tau'], pl['vmax1000'],
                     pl['r2'], pl['rms'], pl['n']))
            if not (pl['r2'] >= 0.90 and 0.0 < pl['a'] < 1.0
                    and 3.0 <= pl['vmax1000'] <= 60.0):
                idbad.append((nm, 'r2=%.3f a=%.3f vmax=%.1f'
                              % (pl['r2'], pl['a'], pl['vmax1000'])))
            ss = segments(S)
            prev2_end = None
            for i, sg in enumerate(ss):
                ts = sg['ts']
                refs = [S['ref'].at(t) for t in ts if S['ref'].at(t) is not None]
                curs = [S['cur'].at(t) for t in ts if S['cur'].at(t) is not None]
                # 跨零判定: 参考或机器角在段内越过 0/360 缝(归一化域)
                seq = [x % 360.0 for x in refs + curs]
                sg['cross0'] = any(abs(seq[j] - seq[j - 1]) > 180.0
                                   for j in range(1, len(seq)))
                sg['rec2'] = prev2_end if prev2_end is not None else refs[-1]
                if sg['ph'] == 2:
                    prev2_end = refs[-1]
                for V in (VN, VB, VO):
                    r = simulate(V, sg, S, pl)
                    r['bag'], r['seg'] = nm, i
                    allr[V['name']].append(r)
                rn, rb, ro = allr['NEW'][-1], allr['BASE'][-1], allr['OLD'][-1]
                print('  seg%-2d ph=%d 时长%5.1fs cur0=%7.2f→目标%7.2f 跨零=%-5s | '
                      '首进2°(s) NEW=%6.2f BASE=%6.2f OLD=%6.2f | 持续到位 NEW=%6.2f BASE=%6.2f | '
                      '圈数 %.2f/%.2f/%.2f | 末误差 %.2f/%.2f/%.2f | 末20s包络 %.2f/%.2f | '
                      '联锁帧 %d/%d | NEW巡航|u|=%.0f BASE=%.0f'
                      % (i, sg['ph'], rn['dur'], rn['cur0'], rn['tgt'], rn['cross0'],
                         rn['t_first'], rb['t_first'], ro['t_first'],
                         rn['t_set'], rb['t_set'],
                         rn['turns'], rb['turns'], ro['turns'],
                         rn['final_err'], rb['final_err'], ro['final_err'],
                         rn['tail20'], rb['tail20'],
                         rn['n_trig'], rb['n_trig'], rn['cruise_u'], rb['cruise_u']))
        print('=' * 104)
        N, B, O = allr['NEW'], allr['BASE'], allr['OLD']
        print('到位动力学机理证据(首进2°时速度 / 首进后最大误差 = 超调):')
        for r, b in zip(N, B):
            print('  %-26s seg%-2d ph=%d | v_first NEW=%5.2f BASE=%5.2f°/s | '
                  '超调 NEW=%5.2f BASE=%5.2f° | 静置 NEW=%-5s BASE=%-5s'
                  % (r['bag'], r['seg'], r['ph'], r['v_first'], b['v_first'],
                     r['over_after'], b['over_after'], r['settled'], b['settled']))
        print('=' * 104)
        record('RC-01', '对象辨识可信', 'R²>=0.90 且 0<a<1 且稳态增益∈[3,60]°/s',
               not idbad, '不合格=%s' % idbad)
        o_bad = [r for r in O if r['turns'] > 1.0 or r['final_err'] > 5.0]
        record('RC-02', '工况鉴别力(OLD 必复现缺陷)', 'OLD 至少 1 段 圈数>1 或末误差>5°',
               len(o_bad) >= 1, 'OLD 异常段=%d/%d 例=%s'
               % (len(o_bad), len(O), [(r['seg'], round(r['turns'], 2),
                                       round(r['final_err'], 2)) for r in o_bad[:4]]))
        inf = [(r['bag'], r['seg'], round(r['turns'], 2)) for r in N if r['turns'] > 1.05]
        record('RC-03', 'NEW 无无限回转', '所有段行程<=1.05圈', not inf,
               '段数=%d 违例=%s' % (len(N), inf))
        ws = [(r['seg'], round(r['final_err'], 2)) for r in N if r['final_err'] > 3.0]
        record('RC-04', 'NEW 无360°错停', '所有段末误差<=3°(含死区残差1.178)', not ws,
               '违例=%s 最大末误差=%.3f' % (ws, max(r['final_err'] for r in N)), 'ABS')
        nc = [(r['seg'], round(r['max_tail_err'], 2), round(r['v_end'], 2))
              for r in N if r['max_tail_err'] > 3.0 or r['v_end'] >= 0.5]
        record('RC-05', 'NEW 收敛', '末2s误差<=3° 且 |v|<0.5°/s', not nc,
               '违例=%s' % nc, 'ABS')
        worse = [(r['seg'], round(r['t_set'], 2), round(b['t_set'], 2))
                 for r, b in zip(N, B)
                 if math.isfinite(b['t_set']) and
                 (not math.isfinite(r['t_set']) or r['t_set'] > b['t_set'] + 1.0)]
        record('RC-06', 'NEW 不劣化于实机部署版', '逐段到位时间<=BASE+1s', not worse,
               '劣化段=%s' % worse)
        cn = [(r, b) for r, b in zip(N, B) if r['cross0']]
        faster = [(r['seg'], round(b['t_set'] - r['t_set'], 2)) for r, b in cn
                  if math.isfinite(r['t_set']) and math.isfinite(b['t_set'])
                  and r['t_set'] < b['t_set'] - 0.1]
        sn = sum(r['t_set'] for r in N if math.isfinite(r['t_set']))
        sb = sum(b['t_set'] for b in B if math.isfinite(b['t_set']))
        record('RC-07', 'M1 跨零收益', '跨零段至少1段严格更快 且总到位时间下降',
               len(faster) >= 1 and sn < sb,
               '跨零段=%d 更快段=%s 总到位 NEW=%.1fs BASE=%.1fs' % (len(cn), faster, sn, sb))
        lt = [(r['seg'], r['n_trig'], b['n_trig']) for r, b in zip(N, B)
              if r['n_trig'] < b['n_trig']]
        mis = [(r['seg'], r['n_mis']) for r in N if r['n_mis']]
        record('RC-08', 'B1 联锁触发不减少且长边零误触发',
               '逐段触发帧>=BASE 且 锁存期间(|e|>20)触发=0', not lt and not mis,
               '减少段=%s 误触发=%s 总触发 NEW=%d BASE=%d 最大单帧u_boom跳变=%.0f'
               % (lt, mis, sum(r['n_trig'] for r in N), sum(b['n_trig'] for b in B),
                  max(r['boom_jump'] for r in N)))
        jb = []
        for sd in (1, 2, 3):
            for path in bags:
                S = load(path)
                pl = plants[os.path.basename(path)]
                if pl is None:
                    continue
                ss = segments(S)
                prev2_end = None
                for i, sg in enumerate(ss):
                    ts = sg['ts']
                    refs = [S['ref'].at(t) for t in ts if S['ref'].at(t) is not None]
                    curs = [S['cur'].at(t) for t in ts if S['cur'].at(t) is not None]
                    seq = [x % 360.0 for x in refs + curs]
                    sg['cross0'] = any(abs(seq[j] - seq[j - 1]) > 180.0
                                       for j in range(1, len(seq)))
                    sg['rec2'] = prev2_end if prev2_end is not None else refs[-1]
                    if sg['ph'] == 2:
                        prev2_end = refs[-1]
                    r = simulate(VN, sg, S, pl, jitter=1.5, seed=sd)
                    if r['turns'] > 1.05 or r['final_err'] > 3.0 or r['max_tail_err'] > 3.0:
                        jb.append((sd, i, round(r['turns'], 2), round(r['final_err'], 2)))
        record('RC-09', '测量抖动鲁棒(±1.5°, 3种子)', 'RC-03/04/05 结论不变',
               not jb, '违例=%s' % jb[:6], 'ABS')
        cb = []
        for path in bags:
            S = load(path)
            pl = plants[os.path.basename(path)]
            if pl is None:
                continue
            ss = segments(S)
            prev2_end = None
            for i, sg in enumerate(ss):
                ts = sg['ts']
                refs = [S['ref'].at(t) for t in ts if S['ref'].at(t) is not None]
                sg['cross0'] = False
                sg['rec2'] = prev2_end if prev2_end is not None else refs[-1]
                if sg['ph'] == 2:
                    prev2_end = refs[-1]
                r0 = simulate(VN, sg, S, pl)
                r1 = simulate(VN, sg, S, pl, corrupt_diag=True)
                if not seq_eq(r0['u'], r1['u']) or not seq_eq(r0['boom'], r1['boom']):
                    cb.append((os.path.basename(path), i))
        record('RC-10', '诊断纯粹性(真实工况逐位)', '污染DIAG后 u/u_boom 逐位相同',
               not cb, '差异段=%s' % cb)
        ov = [(r['seg'], r['u_max']) for r in N if r['u_max'] > 1000.0 or not r['all_finite']]
        record('RC-11', '输出契约', '|u|<=1000 且全程有限', not ov, '违例=%s' % ov)
        newlc = [(r['bag'], r['seg'], round(r['tail20'], 2))
                 for r, b in zip(N, B) if b['settled'] and not r['settled']]
        record('RC-12', '收敛性零回归(不许新增极限环)', 'BASE 静置的段 NEW 必静置',
               not newlc, 'BASE静置段=%d 新增不静置=%s'
               % (sum(1 for b in B if b['settled']), newlc))
        envb = [(r['bag'], r['seg'], round(r['tail20'], 2), round(b['tail20'], 2))
                for r, b in zip(N, B) if r['tail20'] > b['tail20'] + 1.0]
        record('RC-13', '极限环包络不劣化', '末20s最大误差 NEW<=BASE+1°',
               not envb, '劣化段=%s' % envb)
        latef = [(r['bag'], r['seg'], round(r['t_first'], 2), round(b['t_first'], 2))
                 for r, b in zip(N, B)
                 if math.isfinite(b['t_first']) and
                 (not math.isfinite(r['t_first']) or r['t_first'] > b['t_first'] + 1.0)]
        record('RC-14', '首次到达不劣化', '首进2°时刻 NEW<=BASE+1s', not latef,
               '劣化段=%s 总首达 NEW=%.1fs BASE=%.1fs'
               % (latef, sum(r['t_first'] for r in N if math.isfinite(r['t_first'])),
                  sum(b['t_first'] for b in B if math.isfinite(b['t_first']))))
        st = [(r['bag'], r['seg'], r['n_static_trig']) for r in N if r['n_static_trig'] > 0]
        stb = sum(b['n_static_trig'] for b in B)
        record('RC-15', '联锁静置期持续触发(判据结构风险)', '到位静置后不应逐帧压动臂-800',
               not st, 'NEW静置期触发帧=%d(BASE=%d) 涉及段=%s'
               % (sum(x[2] for x in st), stb, st[:6]), 'ABS')
    finally:
        if os.path.exists(BASE_SNAP):
            os.remove(BASE_SNAP)
    nreg = [(tc, ok) for tc, ok, g in RESULTS if g == 'REG']
    nabs = [(tc, ok) for tc, ok, g in RESULTS if g == 'ABS']
    print('-' * 104)
    print('[REG] 本次改动零回归/收益组: %d/%d PASS'
          % (sum(1 for _, ok in nreg if ok), len(nreg)))
    print('[ABS] 绝对验收组(含既有缺陷): %d/%d PASS  未达项=%s'
          % (sum(1 for _, ok in nabs if ok), len(nabs),
             [tc for tc, ok in nabs if not ok]))
    print('真实工况验证合计: %d/%d PASS'
          % (sum(1 for _, ok, _ in RESULTS if ok), len(RESULTS)))
    print('=' * 104)
    return 0 if all(ok for _, ok, _ in RESULTS) else 1


if __name__ == '__main__':
    raise SystemExit(main())