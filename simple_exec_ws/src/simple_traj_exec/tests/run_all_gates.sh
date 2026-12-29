#!/bin/bash
# ============================================================================
# 回转门禁一键汇总 (批V 提速方案 B)
# 用法:
#   ./run_all_gates.sh            # 全部必需门禁(并行) + realcond(已知缺陷项)
#   ./run_all_gates.sh --with-replay   # 追加 replay(批III 债暂缓项, 预期 FAIL)
# 输出: 每项 [OK]/[FAIL]/[KNOWN] + 汇总行 + 耗时; 日志在 ./.gate_logs_<pid>/
# 约定(提速方案 A/C): 开发中只跑受影响门禁; 本脚本仅提交前跑一次; 只读汇总与 FAIL 明细.
# 钉版: batchIV NEW=ab206e4(批IV 封闭), regress NEW=8ed6c0d(批III 封闭),
#       无限回转用 baseline 副本. realcond ABS RC-04/05/15 为既有缺陷(预期 12/15).
# ============================================================================
cd "$(dirname "$0")" || exit 1
. /opt/ros/noetic/setup.sh
LOGD=./.gate_logs_$$
mkdir -p "$LOGD"
export B4_NEW_REV=ab206e4 REGRESS_NEW_REV=8ed6c0d

run() {  # run <名称> <命令...>
    local name=$1; shift
    local t0 t1 rc
    t0=$(date +%s.%N)
    "$@" >"$LOGD/$name.log" 2>&1
    rc=$?
    t1=$(date +%s.%N)
    printf '%s %s %.1f\n' "$name" "$rc" "$(echo "$t1 - $t0" | bc)" >>"$LOGD/results"
}

run batchII      python3 test_swing_batchII.py &
run batchIII     python3 test_swing_batchIII.py &
run B1           python3 test_swing_batchIII_B1.py &
run defectA      python3 test_swing_defectA_fix.py &
run risk_probe   python3 risk_probe_batchII.py &
run batchIV      python3 test_swing_batchIV_antiwindup.py &
run regress      python3 test_swing_batchIII_regress.py &
run batchV       python3 test_swing_batchV.py &
run longedge     python3 test_swing_p2_longedge_jump.py &
run infinite     env PROBE_NODE_SRC=baseline/action_fused_node_prefix.py \
                 python3 test_swing_infinite_rotation.py &
run realcond     python3 test_swing_realcond.py &
if [ "$1" = "--with-replay" ]; then
    run replay   python3 replay_swing_bag_batchII.py &
fi
wait

# ---------------- 汇总 ----------------
echo "======================================================================"
nfail=0
while read -r name rc secs; do
    summary=$(grep -E '合计: [0-9]+/[0-9]+' "$LOGD/$name.log" | tail -1)
    [ -z "$summary" ] && summary=$(tail -1 "$LOGD/$name.log")
    case "$name" in
        realcond)
            # 既有缺陷: RC-04/05/15(ABS) 预期 FAIL, REG 11/11 必须全过 → 12/15
            if echo "$summary" | grep -q '12/15'; then
                printf '[KNOWN] %-11s %5ss  %s (RC-04/05/15 既有缺陷)\n' "$name" "$secs" "$summary"
            else
                printf '[FAIL]  %-11s %5ss  %s (偏离已知 12/15, 需查明)\n' "$name" "$secs" "$summary"
                nfail=$((nfail + 1))
            fi ;;
        replay)
            printf '[KNOWN] %-11s %5ss  批III 债暂缓项(判据 A/D 预期 FAIL)\n' "$name" "$secs" ;;
        *)
            if [ "$rc" -eq 0 ]; then
                printf '[OK]    %-11s %5ss  %s\n' "$name" "$secs" "$summary"
            else
                printf '[FAIL]  %-11s %5ss  rc=%s  %s\n' "$name" "$secs" "$rc" "$summary"
                nfail=$((nfail + 1))
            fi ;;
    esac
done < <(sort "$LOGD/results")
echo "----------------------------------------------------------------------"
if [ "$nfail" -eq 0 ]; then
    echo "门禁汇总: 全部通过 (已知项除外). 日志: $LOGD"
else
    echo "门禁汇总: $nfail 项 FAIL. 日志: $LOGD"
fi
exit "$nfail"