#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""内部仿真测试用例: 分别验证回转**绕小圈(最短路径)**、**绕大圈(长边遍历)** 以及
**RTK 回转角测量噪声**工况下控制器的正确性与鲁棒性.

与 test_swing_p2_longedge_jump.py 的区别:
  后者只盯"绕大圈是否出现 ±1000 跳变/归零"(缺陷复现门禁); 本文件是**功能正确性**测试,
  既验证小圈/大圈各自走对了路径(弧长行程、长边锁存、方向), 也验证噪声下路径类型不被误改、
  仍能收敛、无跳变. 两者互补.

方法(复用 longedge 复现测试的 live 节点 AST 原样抽取 + 闭环驱动, 非重新实现控制器):
  - 控制 50Hz(DT=0.02), cur/vel 反馈 10Hz 零阶保持(每5帧采样), 与实机一致.
  - 闭环对象: u -> 一阶惯性(tau)+纯延迟(delay) -> 速度 -> 积分角度(mod360).
  - 对象取**代表性正常动态** vmax=30°/s tau=0.3s delay=0.1s: 无噪声时短/长圈均干净停稳
    (末误差≈0.5°, O3 到位锁存生效). 注: 复现测试用的慢对象(tau=1.2 delay=0.3)是故意逼
    ±1000 跳变的应力工况, 其到位自激抖振属另一类已知缺陷(probe/realcond 已覆盖), 不在本测试范围.
  - RTK 噪声: 在 10Hz 反馈采样处给当前回转角叠加 uniform(-noise, noise)(模拟航向抖动).
  - randomnumber() ±1.5° 参考抖动按种子固定, 多种子扫描保证统计稳健.

几何与方向意图(helper: want_long = |e_raw|>20 且 (e_raw<0)!=flag):
  G1 挖350→卸100: e_raw=+110. flag=False(逆时针增)→小圈 arc=+110; flag=True(顺时针减)→大圈 arc=-250.
  G2 挖30→卸280:  e_raw=-110. flag=True(顺时针减)→小圈 arc=-110; flag=False(逆时针增)→大圈 arc=+250.
  两几何覆盖正/负弧长两种符号, 验证方向逻辑对称正确.

判据(每用例多种子, 全部种子须满足):
  路径类型: 小圈趋近段 long_lock 占比≈0; 大圈趋近段 long_lock 占比>0.9 且 arc 符号全程一致.
  弧长行程: 净转角 travel ≈ 期望 arc(小圈≈±110, 大圈≈±250), 容差±20°内.
  收敛:     末2s **位置误差包络** < 2.0+0.6×noise (无噪声<2°; 噪声下测量抖动直接扰动位置估计,
            抖振幅值随 noise 增长属正常, 故按噪声带放宽; 用包络而非瞬时末误差, 兼容极限环).
  无跳变:   J1(相邻帧|u|>800异号)=0, J2(|u_prev|>800且|u_now|<50)=0.
  大圈抗噪: 噪声下长边兜底只钳幅值保方向, **巡航段**(term=False)fallback(长边True→False)=0.
            注: 进20°终点锁正常切最短(long True→False 且 term=True)是健康过渡, 不计入 fallback.

用法: python3 test_swing_short_long_noise.py   (需 ROS 环境: . /opt/ros/noetic/setup.sh)
门禁: 全部用例 PASS → exit 0; 任一 FAIL → exit 1.
"""
import test_swing_p2_longedge_jump as J

PLANT = dict(vmax=30.0, tau=0.3, delay=0.1, dur=40.0)
NOISE_LEVELS = [1.5, 3.0, 5.0]
SEEDS_CLEAN = range(6)
SEEDS_NOISE = range(8)

# 两几何: (名称, 目标, 起点, 小圈flag, 大圈flag, 小圈arc, 大圈arc)
GEOMS = [
    ('G1 挖350→卸100', 100.0, 350.0, False, True, +110.0, -250.0),
    ('G2 挖30→卸280', 280.0, 30.0, True, False, -110.0, +250.0),
]


def analyze(hist, target, expect_arc):
    """从闭环历史提取功能正确性指标."""
    q = [h['q'] for h in hist]
    # 净 signed 行程: 逐帧最短增量累加(去 mod360 跳变), 区分小圈±110 / 大圈±250
    travel = sum(J.short(q[k + 1] - q[k]) for k in range(len(q) - 1))
    final_err = abs(J.short(target - q[-1]))
    tail = int(2.0 / J.DT)
    # 末2s 位置误差包络(兼容噪声抖振/极限环, 不苛求瞬时末误差或 v→0)
    env = max(abs(J.short(target - x)) for x in q[-tail:])
    tail_v = max(abs(h['v']) for h in hist[-tail:])
    # 趋近段 = terminal_lock 尚未置位(首次进20°前)的帧; 长边占比据此统计
    approach = [h for h in hist if not h['term']]
    long_frac = (sum(1 for h in approach if h['long']) / len(approach)) if approach else 0.0
    # 趋近段 arc 符号一致性(大圈方向不应中途翻转)
    sign_ok = all((h['arc'] < 0) == (expect_arc < 0) for h in approach if abs(h['arc']) > 1e-6)
    # 巡航段 fallback: 长边 True→False 且仍在趋近段(term=False) = 不可逆丢长边(J1 根因).
    #   进20°终点锁切最短(term=True)是健康过渡, 排除在外.
    cruise_fallback = sum(1 for h in hist if h['fallback'] and not h['term'])
    j1, j2, maxdu = J.detect(hist)
    return dict(travel=travel, final_err=final_err, env=env, tail_v=tail_v,
                long_frac=long_frac, sign_ok=sign_ok, cruise_fallback=cruise_fallback,
                j1=len(j1), j2=len(j2), maxdu=maxdu)


def check(a, mode, expect_arc, noise):
    """按小圈/大圈模式给出断言列表 [(是否通过, 描述)]."""
    res = []
    if mode == 'short':
        res.append((a['long_frac'] < 0.05, '小圈趋近段长边占比≈0 (实际%.2f)' % a['long_frac']))
    else:
        res.append((a['long_frac'] > 0.9, '大圈趋近段长边占比>0.9 (实际%.2f)' % a['long_frac']))
        res.append((a['cruise_fallback'] == 0, '大圈巡航段无不可逆丢长边 (实际%d)' % a['cruise_fallback']))
    res.append((a['sign_ok'], '趋近段arc符号与期望一致(%+.0f)' % expect_arc))
    res.append((abs(a['travel'] - expect_arc) < 20.0,
                '净行程≈期望arc (实际%+.1f 期望%+.1f)' % (a['travel'], expect_arc)))
    env_tol = 2.0 + 0.6 * noise
    res.append((a['env'] < env_tol,
                '收敛:末2s误差包络%.2f°<%.2f° (末|v|%.2f)' % (a['env'], env_tol, a['tail_v'])))
    res.append((a['j1'] == 0 and a['j2'] == 0, '无±1000跳变/归零 (J1=%d J2=%d)' % (a['j1'], a['j2'])))
    return res


def run_case(funcs, attrs, name, target, start, flag, expect_arc, mode,
             noise, seeds):
    """跑一组(几何×模式×噪声×多种子), 全种子断言须全过. 返回(是否PASS, 汇总行)."""
    all_ok = True
    worst = None
    fail_desc = []
    for sd in seeds:
        hist = J.run_longedge(funcs, attrs, target=target, start=start, flag=flag,
                              seed=sd, cur_noise=noise, **PLANT)
        a = analyze(hist, target, expect_arc)
        for ok, desc in check(a, mode, expect_arc, noise):
            if not ok:
                all_ok = False
                fail_desc.append('seed%d:%s' % (sd, desc))
        if worst is None or a['env'] > worst['env']:
            worst = a
    tag = 'PASS' if all_ok else 'FAIL'
    summary = ('[%s] %-22s %s noise=%4.1f° %d种子 | 行程%+.1f 长边占比%.2f 末包络%.2f° 巡航fallback=%d J1=%d J2=%d'
               % (tag, name, mode, noise, len(list(seeds)), worst['travel'], worst['long_frac'],
                  worst['env'], worst['cruise_fallback'], worst['j1'], worst['j2']))
    return all_ok, summary, fail_desc


def main():
    funcs, attrs = J.build_funcs()
    print('=' * 110)
    print('回转功能正确性测试: 绕小圈 / 绕大圈 / RTK回转噪声 (live节点原样抽取, 50Hz控制+10Hz反馈ZOH)')
    print('对象 vmax=30°/s tau=0.3s delay=0.1s dur=40s; 噪声=反馈当前角uniform抖动; 判据见模块docstring')
    print('=' * 110)
    results = []
    for gname, target, start, sflag, lflag, sarc, larc in GEOMS:
        print('\n--- %s (target=%.0f start=%.0f) ---' % (gname, target, start))
        # 1) 绕小圈 无噪声
        ok, s, fd = run_case(funcs, attrs, gname, target, start, sflag, sarc, 'short', 0.0, SEEDS_CLEAN)
        results.append(ok); print(s); [print('      ✗ ' + d) for d in fd]
        # 2) 绕大圈 无噪声
        ok, s, fd = run_case(funcs, attrs, gname, target, start, lflag, larc, 'long', 0.0, SEEDS_CLEAN)
        results.append(ok); print(s); [print('      ✗ ' + d) for d in fd]
        # 3) 绕小圈 + RTK噪声扫描
        for noise in NOISE_LEVELS:
            ok, s, fd = run_case(funcs, attrs, gname, target, start, sflag, sarc, 'short', noise, SEEDS_NOISE)
            results.append(ok); print(s); [print('      ✗ ' + d) for d in fd]
        # 4) 绕大圈 + RTK噪声扫描
        for noise in NOISE_LEVELS:
            ok, s, fd = run_case(funcs, attrs, gname, target, start, lflag, larc, 'long', noise, SEEDS_NOISE)
            results.append(ok); print(s); [print('      ✗ ' + d) for d in fd]
    print('-' * 110)
    n_ok = sum(1 for r in results if r)
    print('回转小圈/大圈/噪声门禁合计: %d/%d PASS' % (n_ok, len(results)))
    print('=' * 110)
    return 0 if n_ok == len(results) else 1


if __name__ == '__main__':
    raise SystemExit(main())