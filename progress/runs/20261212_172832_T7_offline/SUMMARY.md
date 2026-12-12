# T7 九类多帧场景与历史快照回归

在 Windows x64 上，以协作仓 `5c93c36` 和独立源码工作树 `codex/xytheta-exploration @ b97d0fa` 为基线。新增纯 C++17 离线回放程序和 Python 标准库报告，未修改已有规划器、执行门禁、实车配置或上游契约。

## 复现与查看

从协作仓根目录运行以下命令。首次需要读取两个仓库，使用已有的 C++17 编译器或由脚本准备 Zig。

```bash
python scripts/bootstrap.py
```

该命令在 `build/handoff/` 生成同名文件。已有开发改动时用 `python scripts/bootstrap.py --verify`。只重建图表可对上述输出目录运行 `python scripts/report_t7.py build/handoff`。

| 证据 | 可复查内容 |
|---|---|
| [四组对照与消融](analysis.md) | 选点变化、适用边界、[决策矩阵](choices.svg)和[耗时分布](latency.svg) |
| [逐帧数据](offline_regression_results.json) | 构造操作、位姿、候选点集、各组预期与实际、拒止原因、退路复核和选中轨迹 |
| [逐项明细](decisions.csv) · [策略汇总](strategy_summary.csv) | 耗时、候选数、退路诊断和实际筛除数、超时、补扫和得分 |
| [契约](tare_contract.json) · [编译与运行](test_report.json) · [输出](stdout.log) | 参考函数、测试源码哈希、编译器、命令、退出码与历史输入 SHA-256 |

## 验收过程

正式执行 `python scripts/bootstrap.py --finish T7` 退出 0。Zig C++（Clang 18.1.6）以 C++17、`-O2 -Wall -Wextra` 编译，8 套测试编译和运行退出码全为 0，无编译警告。6 个契约函数全部匹配。按 SHA-256 复核 21 个导出文件，其中原有 20 个与 T6 逐字节一致。两轮完整回放除单次决策耗时外，全部输入、评分、轨迹和拒止原因一致。

正式回执中方向组 20 次决策的中位数为 12.03 ms，P95 为 68.12 ms，最慢为单朝向受阻帧的 701.98 ms。该帧在前一次验证耗时 1,409.91 ms，两次均超过 350 ms。应将这一帧纳入后续耗时优化与目标机复测，不能用离线中位数推断实时性。

- 首次在干净协作仓执行 `python scripts/bootstrap.py`，导入 20 个增量文件，T6 的七套独立测试和 6 个 TARE 函数契约检查通过，退出 0。
- 在独立工作树执行 `git sparse-checkout add /docs/fixes/fixtures/mixed_turn_stop.txt /docs/fixes/fixtures/mixed_turn_stop.json` 取得历史输入。数据 SHA-256 为 `353b2dc5de952073fa29d97be7fb7e1106075f4263c16dab95f23e477adf251e`。另验证文件缺失时从固定提交读取的内容相同，替换为损坏文件时拒绝运行。快照原始文件不重复提交。
- 首轮执行 `python scripts/run_offline_cpp_tests.py --tare-dir <独立工作树>/src/tare_planner --out-dir build/t7-dev --suite xytheta_offline_regression_test`，退出 1。[首轮编译、逐帧输出与失败记录](first_attempt.json)保留了 16 条不符项。报告生成器拒绝该结果。
- 中断的一次验证只生成了契约文件，未计入通过次数。另起目录执行 `python scripts/bootstrap.py --verify --out-dir build/t7-recheck` 退出 0，8 套独立测试通过。随后以该输出单独运行报告生成器，复核分数和同帧正式路网，两者均一致。
- `python scripts/test_bootstrap.py -v` 在宿主临时目录执行 15 项交接测试，退出 0。首次在沙箱内运行时，本地临时裸仓克隆退出 128。另将成功回执的副本分别改成缺帧、缺策略、错误数据来源、不同正式路网、错误评分、不同首帧、错误消融标志、错误 T6 输出，8 份反例均被报告检查拒绝。

导出时还发现 Windows 的文本写入会把未变的 T6 补丁整份转成 CRLF。改用 UTF-8 字节写入保留 LF 后，重新导出与 T6 的补丁逐字节一致。再次执行 `python scripts/bootstrap.py --prepare-only`，校验 21 个文件，复制 0 个，识别下一项为 T8，15 项交接测试复跑通过。

## 首轮失败后的修正

1. 初版将补扫点限定为已有候选 102。实际获胜的是环带自动采样的 900000，其视线与往返均通过独立校验。现区分已有 B、环带 B 和兼作补扫的历史出口，并检查环带查询、补扫收益、位置和可往返轨迹。东侧已存在绕路时，面积组仍按缺测面积补扫，保留这一基线局限。
2. 初版在弯口仅改变东北向分数后，两条 Q 路线都耗尽了 12,000 次扩展。将所有弯道对照的离线上限统一提高到 30,000 次，要求两条路线均给出明确的已知朝向阻断。保留预算仅为两次扩展的独立超时用例。没有把超时计作已知障碍。

本次只验证给定输入下的离线判断。历史停车快照缺少原始占据、高程及真实候选集，使用范围见[分析说明](analysis.md)。未重跑 ROS 2 联编，未启动仿真、实车或硬件。
