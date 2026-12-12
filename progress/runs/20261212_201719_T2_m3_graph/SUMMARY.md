# T2 中间回归记录

保留两次不同的失败。最终验收见[后续独立运行](../20261212_201935_T2_m3_verified/SUMMARY.md)。

1. [修复前的运行结果](before_fix.json)来自本机未提交的 M3 草稿。在独立工作树执行 `python scripts/run_offline_cpp_tests.py --tare-dir ../work/xytheta-exploration/src/tare_planner --no-bootstrap --out-dir ../work/xytheta-m3-review/unmodified`，退出码 1。原版基线与旧版诊断通过，弯道第 6 项断言失败。插入逐候选日志后确认，Q 与 C 实际都命中 `EXPANSION_LIMIT`，未正确区分缺测与封闭。旧断言中的文字未包含真实终止码。
2. [本目录运行结果](test_report.json)和[日志](stdout.log)来自改进后的 M3，执行 `python scripts/run_offline_cpp_tests.py --no-bootstrap --tare-dir ../work/xytheta-exploration/src/tare_planner --out-dir progress/runs/20261212_201719_T2_m3_graph`。三套独立 C++17 测试全部通过，但初版脚本按文件名前缀额外选中了依赖 ROS 2 的 `xytheta_follower_test.cpp`。本机缺少 `rclcpp/rclcpp.hpp`，该测试编译失败，未运行，脚本总退出码为 1。修正了独立套件的选择范围，保留跟踪器原源码和 ament 测试入口，留待 Linux / ROS 2 联编。

两次记录均已省略本机绝对路径。测试属于离线构造数据，不涉及设备。
