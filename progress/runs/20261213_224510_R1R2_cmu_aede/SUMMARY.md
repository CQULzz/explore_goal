# R1、R2 研究试验回执

[研究报告](../../../research/r1r2/README.md) · [命令及复核边界](../../../research/r1r2/REPRODUCE.md) · [采集来源和哈希](../../../research/r1r2/r1out/provenance.json)

- R1 的 Tunnel 和 Indoor 自主闭环在隔离域 93 完成，两组都为 7 个直接进程退出 0 和 5 个仿真子进程正常退出。266 次窗内决策中，19 帧可比较，零首选差异。Tunnel 后段连续停车，未宣称完成整图探索。
- R2 在域 92 下通过 Gazebo 原生雷达采集 2,052 帧，域 91 离线运行 CuPy 和真实 HT。8 个动作、两批雷达噪声、16 对原始和删除回波的重放完成。仅检查地图往返变化。两处起点有意挑选，不能给出独立地形统计或控制器闭环胜率。首批居中负对照未通过，已保留原检查并另做世界坐标配准负对照。详见[审计](../../../research/r1r2/sensor/audit.md)。
- 复核命令为 `python3 -B research/r1r2/validate.py`，退出 0，见 [输出](validate.log)。它只复查随仓库提供的轻量记录。研究程序不进入正式地图、路网和控制器。未使用实车或硬件。
- 在现有独立工作树执行 `python3 -B scripts/bootstrap.py --verify --worktree "$T" --out-dir "$T/build/r1r2a/verify"`，退出 0。上游契约 6/6，C++ 套件 8/8，离线 20 帧、100 次决策和 T8 的 15 项进程内检查通过。[日志](offline.log) · [测试报告](test_report.json)。此回归针对包含原有未交付调整的本机工作树，研究闭环使用 O5 的诊断副本。未执行 O6 导出，不代表 O6 专项验收。
- 原始数据保留在独立工作树的 `build/r1r2a/`。T8 的 80 轮计划、正式 60 秒后续策略分支和 600 秒新旧方法整程对照均未执行。
