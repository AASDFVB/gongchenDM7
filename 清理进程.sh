#!/bin/bash
# reBot 进程清理脚本
echo "=== 清理 reBot 相关进程 ==="
for pat in FakeReBotArmDriver "fake_bringup.launch" "bringup.launch" reBotArmController robot_state_publisher rviz2; do
    if pgrep -f "$pat" >/dev/null 2>&1; then
        pkill -9 -f "$pat" 2>/dev/null && echo "  已清理: $pat"
    fi
done
sleep 1
echo
echo "=== 残留检查 ==="
N=$(ps aux 2>/dev/null | grep -E "FakeReBotArmDriver|reBotArmController|robot_state_publisher|rviz2" | grep -v grep | grep -v "清理进程.sh" | wc -l)
echo "残留进程数: $N"
[ "$N" -eq 0 ] && echo "✅ 清理干净" || ps aux | grep -E "FakeReBotArmDriver|reBotArmController" | grep -v grep
