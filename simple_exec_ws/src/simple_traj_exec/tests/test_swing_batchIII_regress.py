#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[批III M1] 独立回归验证: 证明改动影响面被严格封闭, 其他方面零回归.

对照基准 = **实机部署版**(批II 后, commit 3c32bc8), 不是 pre_batchI 备份。
基准必须**钉住 revision**而非用 HEAD: 批III 分 M1(修复)/A(死变量清理) 两个 commit 落地,
一旦 M1 提交, HEAD 就前移, 本脚本的"M1+A 合并影响面"预期集就会失配(不是回归).
可用环境变量 REGRESS_BASE_REV 覆盖(例如设为 HEAD 可单独验证 A 的零行为变更:
此时 RG-03 差异键应为空集, RG-05 列联表应全在对角线).
方法上不依赖已有用例, 而是从"范围/状态/判定/方向/闭环"五个层面独立取证:

  RG-01 范围证明: 逐函数 AST 比对 基准 vs 工作区(含模块级语句/类体),
        断言变更集合 == {P2, P4, _init_variables, run, add_2_boom}, 删除集 ==
        {swing_amendment_equiv, swing_ref_end_norm}, 无新增函数
        → 其他关节/其他函数逐字未动。
  RG-02 状态契约: 新版 self 写集合⊆旧版(仅允许新增纯诊断属性), 差集==预期死变量集;
        self 读取集合 新版⊆旧版; 死变量全文件 Load=0;
        纯诊断属性唯一读取点在 run() 发布处且 P2/P4 各写一次(不参与控制);
        High_Slow_Switch_Values* 全文件只写不读(无下游消费者)。
  RG-03 全状态差分: 同输入喂两版, 比对**全部** self 属性(不只是 u),
        断言差异键 ⊆ 预期白名单; 长边帧/phase5 帧必须**逐位全等**。
  RG-04 判定正确性: 新版快慢判定 vs 独立 oracle(不复用被测代码) 全网格一致。
  RG-05 方向性: 旧/新快慢 2x2 列联表; 对"新版更慢"的案例逐一用 oracle 复核,
        证明那是"旧版误判快"被纠正, 而非新版引入的减速。
  RG-06 闭环回归矩阵: 多几何×两控制器×两版本, 到位/圈数/尾段静置/非跨零逐位全等。

用法: python3 test_swing_batchIII_regress.py   (全过 exit 0)
      REGRESS_BASE_REV=HEAD python3 test_swing_batchIII_regress.py  (仅验 A)
      [批IV 后] 工作区已含积分修复(超出批III 范围), 验批III 自身封闭须钉 NEW 端:
      REGRESS_NEW_REV=8ed6c0d python3 test_swing_batchIII_regress.py  (批III 9/9)
      积分修复(批IV)的专属验收见 test_swing_batchIV_antiwindup.py.
"""
import ast
import math
import os
import random
import subprocess
import sys
import types

import probe_swing_infinite_rotation as P
import test_swing_batchII as T

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = '/home/zhuay/yx_planning_ws'
REL = ('src/action_fused_pyws/src/action_fused_pynode/src/'
       'exca200_action_pyfused/action_fused_node.py')
NEW = P.NODE_SRC
# [批IV] 允许把 NEW 端也钉到 revision: 使本套件可作为"批III 历史封闭证明"复跑.
#   REGRESS_NEW_REV=8ed6c0d → NEW=批III 提交(BASE=3c32bc8) → 验证批III 自身封闭,
#   不含批IV 积分修复; 默认 live 工作区. RG-01~RG-09 行为断言一字未动.
NEW_REV = os.environ.get('REGRESS_NEW_REV', '')
if NEW_REV:
    _new_src = subprocess.check_output(
        ['git', '-C', REPO, 'show', NEW_REV + ':' + REL]).decode('utf-8')
    NEW = os.path.join(HERE, '.new_snapshot_regress.py')
    with open(NEW, 'w', encoding='utf-8') as _f:
        _f.write(_new_src)
P2, P4 = T.P2, T.P4
FRAC = 0.65
PCT_IN = [0, 30, 45, 65, 80, 100, 140, 180, 360]
PCT_OUT = [0.55, 0.55, 0.55, 0.55, 0.52, 0.52, 0.52, 0.55, 0.55]
SHORT = T.SHORT
RESULTS = []

# [批III A] 已删死变量(全文件只写不读, 已逐处核实): 差分比较须排除,
#   否则"新版根本不存在该属性"会被误计为行为差异(并污染封闭帧全等断言).
# [批III B2] amendment 整体退场 → 追加 amendment 本体与 P4 入口快照.
DEAD = {
    P2: {'record_current_angle_swing_', 'High_Slow_Switch_Values',
         'amendment_current_angle_swing'},
    P4: {'High_Slow_Switch_Values_4', 'amendment_current_angle_swing',
         'record_current_angle_swing_4'},
}
DEAD_ALL = (DEAD[P2] | DEAD[P4]) | {'High_Slow_Switch_Values_4_5'}
# [批III B2] 新增的**纯诊断**属性(替代 amendment 供诊断话题 .x/.y):
#   允许出现在写集合新增侧, 但必须证明"唯一读取点在 run() 发布处"(不参与控制);
#   差分比较也须排除(旧版无此属性, 不属行为差异).
DIAG = {'swing_err_signed_diag', 'swing_arc_diag'}
# 差分白名单: 只允许这些 self 属性出现差异(均为"快慢表选择"的直接产物)
ALLOW = {
    P2: {'swing_pilot_fused_data_temp', 'swing_pilot_fused_data_temp2',
         'u_swing_fused_'},
    P4: {'u_swing_fused_'},
}
PROBE_ATTR = '_probe_fast'
# 对照基准 revision: 钉在实机部署版(批II 后), 见模块 docstring 说明.
BASE_REV = os.environ.get('REGRESS_BASE_REV', '3c32bc8')


def record(tc, name, expect, ok, actual):
    RESULTS.append((tc, name, ok))
    print('[%s] %s %s | 预期: %s | 实测: %s'
          % ('PASS' if ok else 'FAIL', tc, name, expect, actual))


def itp(x, xs, ys):
    """独立线性插值(不复用被测 interpolate)."""
    if x <= xs[0]:
        return float(ys[0])
    if x >= xs[-1]:
        return float(ys[-1])
    for i in range(len(xs) - 1):
        if xs[i] <= x <= xs[i + 1]:
            w = (x - xs[i]) / float(xs[i + 1] - xs[i])
            return ys[i] + w * (ys[i + 1] - ys[i])
    return float(ys[-1])


def head_source():
    return subprocess.check_output(
        ['git', '-C', REPO, 'show', BASE_REV + ':' + REL]).decode('utf-8')


# ---------------------------------------------------------------- 探针变换
def instrument(node):
    """把快慢表型镜像到 self._probe_fast, 以便直接读到判定(仅探针, 不落地修改节点).
    两条路径必须都覆盖, 否则部署版的最短路径分支会被漏测(假象"恒慢"):
      a) 局部变量赋值 use_fast_swing / use_fast_4 (长边分支与新统一式);
      b) 表选择三元式 X = high if <cond> else slow (部署版最短路径分支直接写在这里),
         限定 body/orelse 均为 Name → 自动排除 phase5 的 `0 if boom<12 else slow`."""
    tgt = {'use_fast_swing', 'use_fast_4'}

    def mirror(src_node, test_expr):
        mir = ast.Assign(
            targets=[ast.Attribute(value=ast.Name(id='self', ctx=ast.Load()),
                                   attr=PROBE_ATTR, ctx=ast.Store())],
            value=test_expr)
        return ast.copy_location(mir, src_node)

    def walk_body(body):
        out = []
        for st in body:
            for f in ('body', 'orelse', 'finalbody'):
                if hasattr(st, f) and isinstance(getattr(st, f), list):
                    setattr(st, f, walk_body(getattr(st, f)))
            out.append(st)
            if isinstance(st, ast.Assign) and len(st.targets) == 1:
                t0 = st.targets[0]
                if isinstance(t0, ast.Name) and t0.id in tgt:
                    out.append(mirror(st, ast.Name(id=t0.id, ctx=ast.Load())))
                elif (isinstance(st.value, ast.IfExp)
                      and isinstance(st.value.body, ast.Name)
                      and isinstance(st.value.orelse, ast.Name)):
                    out.append(mirror(st, st.value.test))
        return out

    node.body = walk_body(node.body)
    ast.fix_missing_locations(node)


def build(path, transform=None):
    funcs, ns, nodes = P.extract_controller_funcs(path, transform=transform)
    uf, _, un = P.extract_funcs(P.UTIL_SRC, ['angle_diff2normal_area'])
    funcs.update(uf)
    nodes.update(un)
    ns['angle_diff2normal_area'] = uf['angle_diff2normal_area']
    for fn in funcs.values():
        fn.__globals__.update(ns)
    return funcs, nodes, P.collect_self_attrs(nodes)


def writes(nodes, name):
    return {n.attr for n in ast.walk(nodes[name])
            if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name)
            and n.value.id == 'self' and isinstance(n.ctx, ast.Store)}


def reads(nodes, name):
    return {n.attr for n in ast.walk(nodes[name])
            if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name)
            and n.value.id == 'self' and isinstance(n.ctx, ast.Load)}


def same(a, b):
    if isinstance(a, float) and isinstance(b, float):
        if math.isnan(a) and math.isnan(b):
            return True
    return type(a) is type(b) and a == b


# ---------------------------------------------------------------- RG-01/02
def func_map(text):
    tree = ast.parse(text)
    fm, other = {}, []
    for n in tree.body:
        if isinstance(n, ast.FunctionDef):
            fm['module::' + n.name] = ast.dump(n)
        elif isinstance(n, ast.ClassDef):
            for m in n.body:
                if isinstance(m, ast.FunctionDef):
                    fm[n.name + '::' + m.name] = ast.dump(m)
                else:
                    other.append(n.name + ':body:' + ast.dump(m))
        else:
            other.append(ast.dump(n))
    return fm, other


def func_nodes(text):
    tree = ast.parse(text)
    out = {}
    for n in tree.body:
        if isinstance(n, ast.FunctionDef):
            out['module::' + n.name] = n
        elif isinstance(n, ast.ClassDef):
            for m in n.body:
                if isinstance(m, ast.FunctionDef):
                    out[n.name + '::' + m.name] = m
    return out


def strip_doc(node):
    """去掉 docstring 后再比对: 断言"仅 docstring 变更, 执行语义逐字未动".
    Python 3.8 无 ast.unparse → 直接 deepcopy 后摘除首行字符串表达."""
    import copy
    n = copy.deepcopy(node)
    for x in ast.walk(n):
        if isinstance(x, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef, ast.Module)):
            b = x.body
            if (b and isinstance(b[0], ast.Expr)
                    and isinstance(b[0].value, ast.Constant)
                    and isinstance(b[0].value.value, str)):
                x.body = b[1:] or [ast.Pass()]
    ast.fix_missing_locations(n)
    return ast.dump(n)


def rg01_rg02(head_text):
    fh, oh = func_map(head_text)
    fn, on = func_map(open(NEW, encoding='utf-8').read())
    added = sorted(set(fn) - set(fh))
    removed = sorted(set(fh) - set(fn))
    changed = sorted(k for k in set(fh) & set(fn) if fh[k] != fn[k])
    # 预期: P2/P4 执行语义变更(批III M1); _init_variables/run 删死变量(批III A);
    #   add_2_boom_state_contorll_function 联锁误差源换归一化域(批III B1);
    #   另两个 helper 仅 docstring 据实更正(执行语义必须逐字不变)
    code_exp = sorted(k for k in fh
                      if k.endswith('::' + P2) or k.endswith('::' + P4)
                      or k.endswith('::_init_variables') or k.endswith('::run')
                      or k.endswith('::add_2_boom_state_contorll_function'))
    # [批III B2] amendment 退场: 两个模块级纯函数被删(预期删除集);
    #   swing_ref_end_norm 随之消失, 故仅 docstring 变更的 helper 只剩一个.
    removed_exp = ['module::swing_amendment_equiv', 'module::swing_ref_end_norm']
    doc_exp = sorted(k for k in fh
                     if k.endswith('::swing_error_by_direction'))
    th = func_nodes(head_text)
    tn = func_nodes(open(NEW, encoding='utf-8').read())
    doc_only = [k for k in doc_exp if strip_doc(th[k]) == strip_doc(tn[k])]
    ok = (not added and removed == removed_exp
          and changed == sorted(code_exp + doc_exp)
          and len(doc_only) == len(doc_exp) and oh == on)
    record('RG-01', '范围证明: 逐函数 AST 比对 基准 vs 工作区',
           '执行语义变更集合=={P2,P4,_init_variables,run,add_2_boom}; helper swing_error_by_direction 仅docstring; 删除集=={swing_amendment_equiv,swing_ref_end_norm}; 无新增函数; 模块级/类体逐字相同',
           ok, '函数总数=%d 语义变更=%s 仅docstring=%s 新增=%s 删除=%s 模块级/类体差异=%d'
           % (len(fn), [c.split('::')[-1] for c in changed],
              [c.split('::')[-1] for c in doc_only], added,
              [c.split('::')[-1] for c in removed],
              sum(1 for a, b in zip(oh, on) if a != b) + abs(len(oh) - len(on))))

    _, nh, _ = build_snapshot(head_text)
    _, nn, _ = build(NEW)
    detail, ok2 = [], True
    for nm in (P2, P4):
        wh, wn = writes(nh, nm), writes(nn, nm)
        rh, rn = reads(nh, nm), reads(nn, nm)
        # [批III A] 写集合不再要求"相同": 允许删死变量, 但必须⊆旧 且 差集==预期删除集
        # [批III B2] 允许新增侧仅限纯诊断属性 DIAG(另行证明其不参与控制)
        w_sub, w_del = ((wn - DIAG) <= wh), (wh - wn == DEAD[nm])
        w_add_ok = (wn - wh) <= DIAG
        r_sub = (rn <= rh)
        ok2 = ok2 and w_sub and w_del and w_add_ok and r_sub
        detail.append((nm[:6], '写⊆旧(除DIAG)=%s' % w_sub, '删除集==预期=%s' % w_del,
                       '新增⊆DIAG=%s' % w_add_ok,
                       '读集合⊆旧=%s' % r_sub, '读减少=%s' % sorted(rh - rn)))
    src = open(NEW, encoding='utf-8').read()
    n_comp = src.count('truck_swive_data_angle_comp')
    # 消费者审查: 死变量全文件无任何 Load; High_Slow_* 无读取; 诊断 .y 来源必须保留
    tree = ast.parse(src)
    consumers, dead_load, all_load = set(), set(), set()
    for n in ast.walk(tree):
        if (isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name)
                and n.value.id == 'self' and isinstance(n.ctx, ast.Load)):
            all_load.add(n.attr)
            if n.attr.startswith('High_Slow_Switch_Values'):
                consumers.add(n.attr)
            if n.attr in DEAD_ALL:
                dead_load.add(n.attr)
    # [批III B2] 诊断契约(比原".y 来源保留"更严): 两个纯诊断属性必须
    #   ① P2/P4 各写一次; ② 全文件**唯一读取点在 run()**(发布处) → 不参与任何控制.
    diag_load_fn = {}
    for cls in tree.body:
        if isinstance(cls, ast.ClassDef):
            for m in cls.body:
                if isinstance(m, ast.FunctionDef):
                    for x in ast.walk(m):
                        if (isinstance(x, ast.Attribute) and isinstance(x.value, ast.Name)
                                and x.value.id == 'self' and isinstance(x.ctx, ast.Load)
                                and x.attr in DIAG):
                            diag_load_fn.setdefault(x.attr, []).append(m.name)
    diag_pure = all(diag_load_fn.get(a) == ['run'] for a in sorted(DIAG))
    diag_written = all(a in writes(nn, P2) and a in writes(nn, P4)
                       for a in sorted(DIAG))
    ok2 = (ok2 and n_comp == 0 and not consumers and not dead_load
           and diag_pure and diag_written)
    record('RG-02', '状态契约: 零新增控制状态 + 死变量删除安全 + 诊断纯粹',
           '新版写集合⊆旧(除纯DIAG) 且 差集==预期死变量集; 新增⊆DIAG; 读集合⊆旧; 死变量全文件Load=0; DIAG 仅run()读且P2/P4各写; comp引用=0',
           ok2, '明细=%s comp引用=%d High_Slow读取者=%s 死变量残留读取=%s DIAG读取点=%s DIAG双阶段写入=%s'
           % (detail, n_comp, sorted(consumers), sorted(dead_load),
              {k: v for k, v in sorted(diag_load_fn.items())}, diag_written))


SNAP = os.path.join(HERE, '.head_snapshot_regress.py')


def build_snapshot(text, transform=None):
    with open(SNAP, 'w', encoding='utf-8') as f:
        f.write(text)
    return build(SNAP, transform=transform)


# ---------------------------------------------------------------- RG-03/04/05
REFS = [0.0, 5.0, 19.473, 29.473, 30.0, 90.0, 100.0, 130.0, 180.0,
        200.0, 267.976, 300.0, 340.0, 359.9]
CURS = [0.0, 1.0, 19.473, 20.0, 29.716, 30.0, 90.0, 170.0, 180.0,
        200.0, 270.0, 320.526, 340.0, 359.9]
ARCS = [-310.9, -121.75, -68.95, -50.0, -5.0, 0.0, 5.0, 50.0, 68.95, 121.75, 310.9]


def gen_case(rng, ctrl):
    ref = rng.choice(REFS) + rng.uniform(-1.5, 1.5)
    cur = rng.choice(CURS) + rng.uniform(-1.5, 1.5)
    v = dict(
        wxref_swing_angle=ref, ref_swing_angle=ref,
        current_angle_swing_=cur,
        amendment_current_angle_swing=cur + rng.choice([0.0, 0.0, -360.0, 360.0, 720.0]),
        swing_clockwise_switch=rng.choice([True, False]),
        record_4_swing_clockwise_switch=rng.choice([True, False]),
        record_4_wxref_swing_angle=rng.choice(REFS),
        record_2_wxref_swing_angle=rng.choice(REFS),
        record_4_current_angle_swing_end=rng.choice(CURS),
        record_2_current_angle_swing_end=rng.choice(CURS),
        truck_swive_data_angle=rng.choice(REFS),
        swing_long_lock_=False, swing_long_lock_4=False,
        swing_arc_=0.0, swing_arc_4=0.0,
        swing_ref_prev_=ref, swing_ref_prev_4=ref,
        record_current_angle_swing_=rng.choice(CURS),
        record_current_angle_swing_4=rng.choice(CURS),
        calculate_swing_speed_fast_slow_=rng.choice([0, 1, 5]),
        calculate_swing_speed_fast_slow_4=rng.choice([0, 1, 5]),
        current_velovity_swing_=rng.choice([0.0, 0.0, -5.0, 5.0, -15.0, 15.0]),
        current_angle_boom_=rng.choice([0.0, 11.9, 12.0, 30.0]),
        wxref_arm_angle=0.0, current_angle_arm_=0.0,
        seqactionmode=(4 if ctrl == P4 else 2),
        integral_swing_error=rng.choice([0.0, 0.0, 3.0, -3.0]),
    )
    lock = rng.choice([True, False])
    arc = rng.choice(ARCS)
    prev = ref + rng.choice([0.0, 0.5, 5.0, 11.0, 100.0])
    v['swing_long_lock_'] = v['swing_long_lock_4'] = lock
    v['swing_arc_'] = v['swing_arc_4'] = arc
    v['swing_ref_prev_'] = v['swing_ref_prev_4'] = prev
    if ctrl == P4 and rng.random() < 0.15:
        v['seqactionmode'] = 5
    return v


def mk(funcs, attrs, vals):
    s = P.make_stub(funcs, attrs)
    for a in attrs:
        setattr(s, a, vals.get(a, 0.0))
    # self.<方法> 也在 attrs 里(以 Load 出现), 会被上面覆盖成浮点 → 必须重新绑定
    for a in attrs:
        if a in funcs and callable(funcs[a]):
            setattr(s, a, types.MethodType(funcs[a], s))
    setattr(s, PROBE_ATTR, None)
    return s


def oracle_fast(ctrl, v, sn):
    """独立 oracle: 用 T.dir_oracle(独立实现)推 e/lock/arc, 再按需求语义算快慢.
    调用点契约(已核实节点 L1279-1284 / L2012-2018):
      restart = counter<1 或 |wrap180(wxref - prev)|>10;  ref_raw = wxref(无抖动);
      P2 传 ref=self.ref_swing_angle(带±1.5 抖动), P4 传 ref=wxref;
      P4 allow_long = (seqactionmode != 5).
    故 ref 取调用后 stub 里实际喂给 helper 的值(抖动由同种子保证两版一致)."""
    k = '4' if ctrl == P4 else ''
    ref = sn.ref_swing_angle if ctrl == P2 else sn.wxref_swing_angle
    raw = v['wxref_swing_angle']
    cur = v['current_angle_swing_']
    restart = (v['calculate_swing_speed_fast_slow_' + k] < 1
               or abs(SHORT(raw - v['swing_ref_prev_' + k])) > T.RETARGET_DEG)
    allow = (v['seqactionmode'] != 5) if ctrl == P4 else True
    e, lock, arc = T.dir_oracle(ref, cur, v['swing_clockwise_switch'], raw,
                                v['swing_arc_' + k], v['swing_long_lock_' + k],
                                restart, allow)
    frac = FRAC if ctrl == P2 else itp(abs(arc), PCT_IN, PCT_OUT)
    return abs(e) > (1.0 - frac) * abs(arc)


def rg03_rg04_rg05(fh, ah, fn, an, n=4000):
    attrs = sorted((set(ah) | set(an)) - {PROBE_ATTR})
    # 绑定方法对象两版必然不同一(函数对象不同), 不属状态 → 排除
    attrs = [a for a in attrs if not callable(getattr(P.make_stub(fn, attrs), a, None))]
    # [批III A] 构造 stub 仍用全集(旧版需读 record_current_angle_swing_ 等),
    #   但差分比较排除已删死变量 —— 它们新版不存在, 不属行为差异.
    # [批III B2] 同理排除新增纯诊断属性(旧版不写它们, 永远为初值).
    cmp_attrs = [a for a in attrs if a not in DEAD_ALL and a not in DIAG]
    dead_gone = not (DEAD_ALL & set(an))
    rng = random.Random(20261124)
    bad_keys, bad_closed, mism = {}, [], []
    tab = {(False, False): 0, (False, True): 0, (True, False): 0, (True, True): 0}
    slower, nonfinite_ok, nonfinite_bad = [], 0, []
    tot = {P2: 0, P4: 0}
    for ctrl in (P2, P4):
        for i in range(n):
            v = gen_case(rng, ctrl)
            sh = mk(fh, attrs, v)
            sn = mk(fn, attrs, v)
            random.seed(90000 + i)      # 两版喂完全相同的 ±1.5 抖动序列
            fh[ctrl](sh)
            random.seed(90000 + i)
            fn[ctrl](sn)
            tot[ctrl] += 1
            diffs = [a for a in cmp_attrs if not same(getattr(sh, a), getattr(sn, a))]
            for a in diffs:
                bad_keys[a] = bad_keys.get(a, 0) + 1
            # 封闭帧定义必须用**调用后**锁存: helper 可在帧内解除长边(进入20°/兜底),
            # 解除帧已走最短路径分支 → 属预期差异区, 不能算作封闭帧.
            lk = 'swing_long_lock_4' if ctrl == P4 else 'swing_long_lock_'
            closed = ((bool(getattr(sh, lk)) and bool(getattr(sn, lk)))
                      or v['seqactionmode'] == 5)
            if closed and diffs:
                bad_closed.append((ctrl[:6], v['seqactionmode'],
                                   bool(getattr(sn, lk)), diffs))
            of, nf = getattr(sh, PROBE_ATTR), getattr(sn, PROBE_ATTR)
            if v['seqactionmode'] == 5:
                continue
            want = oracle_fast(ctrl, v, sn)
            if of is not None and nf is not None:
                tab[(bool(of), bool(nf))] += 1
                if of and not nf:
                    slower.append((ctrl, v, abs(sh.u_swing_fused_),
                                   abs(sn.u_swing_fused_), want))
            if nf is not None and bool(nf) != want:
                mism.append((ctrl[:6], round(v['wxref_swing_angle'], 2),
                             round(v['current_angle_swing_'], 2), nf, want))
    unexpected = sorted(set(bad_keys) - (ALLOW[P2] | ALLOW[P4]))
    record('RG-03', '全状态差分: 同输入下比对全部 self 属性',
           '差异键 ⊆ 快慢表白名单; 长边帧/phase5 帧逐位全等(0 差异); 已删死变量在新版属性集中消失',
           not unexpected and not bad_closed and dead_gone,
           '样本=%d(P2/P4各%d) 比对属性数=%d(排除死变量%d) 差异键计数=%s 越界键=%s 封闭帧差异=%d 死变量已消失=%s'
           % (sum(tot.values()), n, len(cmp_attrs), len(attrs) - len(cmp_attrs),
              bad_keys, unexpected, len(bad_closed), dead_gone))

    record('RG-04', '判定正确性: 新版快慢 vs 独立 oracle',
           '全网格 %d 例(含长边/最短/跨零/抖动)判定 100%% 一致' % sum(tot.values()),
           not mism, '违例=%d 例=%s' % (len(mism), mism[:5]))

    # "新版更慢"的案例: 逐一用 oracle 复核, 必须是旧版误判快
    wrong_old = [s for s in slower if not s[4]]
    record('RG-05', '方向性: 新版更慢的案例必为"旧版误判快"被纠正',
           '旧快新慢的每一例, 独立 oracle 均判慢(即新版正确, 非新增减速)',
           len(wrong_old) == len(slower),
           '列联表(旧快?,新快?)=%s 旧快新慢=%d 其中oracle判慢=%d'
           % ({'%s/%s' % k: c for k, c in tab.items()}, len(slower), len(wrong_old)))
    return slower


def rg03_nonfinite(fh, ah, fn, an):
    attrs = sorted((set(ah) | set(an)) - {PROBE_ATTR})
    bad = []
    for ctrl in (P2, P4):
        for bad_v in (float('inf'), float('-inf'), float('nan')):
            for field in ('wxref_swing_angle', 'current_angle_swing_'):
                v = gen_case(random.Random(7), ctrl)
                v[field] = bad_v
                if field == 'wxref_swing_angle':
                    v['ref_swing_angle'] = bad_v
                sh, sn = mk(fh, attrs, v), mk(fn, attrs, v)
                try:
                    fh[ctrl](sh)
                    fn[ctrl](sn)
                except Exception as ex:
                    bad.append((ctrl[:6], field, bad_v, 'EXC:%s' % ex))
                    continue
                u = sn.u_swing_fused_
                if math.isfinite(u) and abs(u) > 1000.0:
                    bad.append((ctrl[:6], field, bad_v, 'u=%s' % u))
    record('RG-06', '非有限值端到端: 不抛异常且输出不超钳位',
           'inf/-inf/nan × 2 字段 × P2/P4 共 12 组: 无异常, 有限输出 |u|<=1000',
           not bad, '违例=%s' % bad[:5])


# ---------------------------------------------------------------- RG-07
def rg07(fh, ah, fn, an):
    """闭环回归矩阵: 到位质量/圈数/尾段静置, 并统计非跨零几何的逐位全等率."""
    geos = []
    for tgt in (0.0, 30.0, 100.0, 180.0, 267.976, 300.0, 359.0):
        for st in (10.0, 90.0, 170.0, 200.0, 280.0, 350.0):
            if abs(SHORT(tgt - st)) < 3.0:
                continue
            geos.append((tgt, st))
    viol, ident = [], 0
    elig = {P2: [0, 0], P4: [0, 0]}     # [组数, 逐位全等数]
    p2_bad, p4_bad, p2_detail = [], [], []
    excl = {'长边锁存': 0, 'amendment跨圈': 0, '路径跨零': 0}
    worst = []
    for ctrl in (P2, P4):
        for tgt, st in geos:
            for flag in (False, True):
                rn = T.loop(fn, an, ctrl, tgt, flag, st, dur=60.0, seed=0)
                ro = T.loop(fh, ah, ctrl, tgt, flag, st, dur=60.0, seed=0)
                tail = int(2.0 / T.DT)
                tmax = max(abs(x) for x in rn['u'][-tail:])
                ok = (rn['max_tail_err'] <= 2.5 and rn['turns'] <= 1.05
                      and tmax <= 60.0)
                if not ok:
                    viol.append((ctrl[:6], tgt, st, flag,
                                 round(rn['max_tail_err'], 3),
                                 round(rn['turns'], 3), round(tmax, 1)))
                eq = rn['u'] == ro['u'] and rn['q'] == ro['q']
                ident += 1 if eq else 0
                # 新旧公式数学等价的充要条件(已推导): 无长边锁存 + amendment 与 cur 同圈
                #   + 行程不跨零(即 arc 与 ref-snap 同值). 三者均满足时必须逐位全等.
                qpre = [st % 360.0] + rn['q'][:-1]
                shift = max(abs(a - b) for a, b in zip(rn['amend'], qpre))
                cross = not (0.0 <= (st % 360.0) + SHORT(tgt - st) < 360.0)
                if rn['lock_frames'] > 0:
                    excl['长边锁存'] += 1
                elif shift > 1e-6:
                    excl['amendment跨圈'] += 1
                elif cross:
                    excl['路径跨零'] += 1
                else:
                    elig[ctrl][0] += 1
                    elig[ctrl][1] += 1 if eq else 0
                    if not eq:
                        nd = sum(1 for a, b in zip(rn['u'], ro['u']) if a != b)
                        # 机制核实: P2 旧中点用**带±1.5抖动**的 ref_swing_angle(阈值抖±0.975),
                        #   新判据 |e| 也带抖动但 arc 无抖动(阈值抖±1.5) → 分界带内可差几帧.
                        #   一旦首帧不同, 闭环轨迹就发散(后续帧状态已不同),
                        #   故只能对**首个差异帧**查分界距离, 其后用到位质量指标兑底.
                        k = next(i for i, (a, b) in enumerate(zip(rn['u'], ro['u']))
                                 if a != b)
                        band0 = abs(abs(rn['e'][k]) - (1.0 - FRAC) * abs(rn['arc'][k]))
                        dfe = abs(rn['final_err'] - ro['final_err'])
                        dtn = abs(rn['turns'] - ro['turns'])
                        p2_detail.append((ctrl[:6], tgt, st, flag, k, nd,
                                          round(band0, 2), round(dfe, 3),
                                          round(dtn, 4)))
                        if ctrl == P4:
                            p4_bad.append((tgt, st, flag, nd))
                        elif band0 > 3.0 or dfe > 0.5 or dtn > 0.05:
                            p2_bad.append((tgt, st, flag, k, round(band0, 2),
                                           round(dfe, 3), round(dtn, 4)))
                worst.append((rn['max_tail_err'], ro['max_tail_err'],
                              rn['turns'], ctrl[:6], tgt, st, flag))
    worst.sort(reverse=True)
    record('RG-07', '闭环回归矩阵: 到位/圈数/尾段静置',
           '每例 尾段2s最大误差<=2.5° 且 行程<=1.05圈 且 尾段|u|max<=60',
           not viol, '组数=%d 违例=%d 例=%s'
           % (len(geos) * 4, len(viol), viol[:5]))
    record('RG-08', '等价条件组(P4 无抖动): 闭环 u/q 轨迹逐位全等',
           '无长边锁存+amendment同圈+不跨零 的 P4 组, u/q 逐位相同',
           elig[P4][0] > 0 and elig[P4][1] == elig[P4][0] and not p4_bad,
           'P4 等价组=%d 全等=%d 违例=%s | 排除明细=%s'
           % (elig[P4][0], elig[P4][1], p4_bad[:5], excl))
    record('RG-09', '等价条件组(P2 带±1.5抖动): 首差异必在分界带且到位不劣化',
           'P2 等价组: 首个差异帧的分界距离<=3° 且 Δfinal_err<=0.5° 且 Δ圈数<=0.05',
           elig[P2][0] > 0 and not p2_bad,
           'P2 等价组=%d 全等=%d 非全等=%d 违例=%d'
           % (elig[P2][0], elig[P2][1], len(p2_detail), len(p2_bad)))
    print('    P2 非全等明细(控制器,目标,起点,flag,首异帧,差异帧数,首异分界距离,Δerr,Δ圈数):')
    for d in p2_detail:
        print('      %s' % (d,))
    print('    尾段误差 Top5 (新, 旧, 圈数, 控制器, 目标, 起点, flag): %s'
          % [(round(a, 3), round(b, 3), round(c, 3), d, e, f, g)
             for a, b, c, d, e, f, g in worst[:5]])


def main():
    head_text = head_source()
    try:
        rg01_rg02(head_text)
        fh, _, ah = build_snapshot(head_text, transform=instrument)
        fn, _, an = build(NEW, transform=instrument)
        rg03_rg04_rg05(fh, ah, fn, an)
        rg03_nonfinite(fh, ah, fn, an)
        rg07(fh, ah, fn, an)
    finally:
        if os.path.exists(SNAP):
            os.remove(SNAP)
    npass = sum(1 for _, _, ok in RESULTS if ok)
    print('-' * 100)
    print('批III 回归验证合计: %d/%d PASS' % (npass, len(RESULTS)))
    print('=' * 100)
    return 0 if npass == len(RESULTS) else 1


if __name__ == '__main__':
    sys.exit(main())