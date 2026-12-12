# 基于 XYθ 可通过性地图的未知环境自主探索｜多智能体协作总仓（`explore_goal`）

本仓库是 **基于八方向可通过性地图 $T(x, y, \theta)$ 的无人车未知环境自主探索** 课题的**多 Agent 跨会话协作中枢**，统一管理课题设计、模块化任务拆分（`T0`～`T8`）、已完成进度、架构决策、每次运行的验证回执，以及相对主源码仓 [`CQULzz/HT_Explo`](https://github.com/CQULzz/HT_Explo)（基线 `real/scout-helios32 @ b97d0fa`）的增量代码快照与补丁。

> **给接手本仓库的任意 Agent（Codex / Antigravity / Claude Code / Cursor）**：
> 动手前请**先完整阅读 [`AGENTS.md`](AGENTS.md) → [`progress/STATUS.md`](progress/STATUS.md) → [`progress/DECISIONS.md`](progress/DECISIONS.md) → [`tasks/TASK_BREAKDOWN.md`](tasks/TASK_BREAKDOWN.md)**，严格按当前第一个未完成子任务接力推进，完成后同步回本仓库并推送。

---

## 一、课题核心：我们要干什么？

![XYθ探索模块框架图](design/XYθ探索模块框架图.png)

保留原有八方向网络 $T(x, y, \theta)$（M1）、TARE 前沿/视点提取（M2）以及底层局部跟踪控制（M6），把全部研发精力聚焦在 **M3 → M4 → M5** 三步决策闭环上：

![山沟弯道选点示意](design/山沟弯道选点示意.png)

- **核心科学问题**：当无人车位于当前已验证安全节点 `P` 时，面前既有能直接扫到大片新地面的开阔地普通点 `A`，也有一处虽然自身直接收益较小、但能绕开土丘看清弯道缺测区 `K`（从而判断能否安全进入后续高收益视点 `Q`）的侧方补观测点 `B`——**什么时候值得先去 `B` 补看一眼？**
- **三个核心开发模块**：
  1. **M3 稀疏路网与往返检查**：构建局部 `(x, y, θ)` 节点与真实运动轨迹边（前进/倒车/转向均按实际车头朝向查 `T(x, y, θ)`），验证去程可达且能从**实际到达位姿**退回 `P` 并衔接旧路朝向；同时在不改动原 `motionSupport` 门禁的前提下做只读足迹诊断，严格区分“已知受阻”与“因真实遮挡缺测 `K` 暂缓”。
  2. **M4 主动补观测评估**：在只读路网副本中一次仅假设单个缺测区 `K` 可通行（保留全部已观测障碍与转弯中间朝向约束），计算放开 `K` 后新增可往返视点带来的去重潜在新增收益 `N`（若弯道入口必经朝向已知不通则 `N` 自动归零）；在已验证可往返区内采样 `B` 并结合三维地形遮挡估算可见比例 `r ∈ [0, 1]`，抑制死循环无效重扫。
  3. **M5 统一选点决策**：将普通探索点 `A` 与补观测点 `B` 纳入同一单位时间收益公式：
     $$\text{Score} = \frac{G + \lambda \cdot r \cdot N}{t_{\text{go}} + t_{\text{return}} + t_{\text{obs}}}$$
     通过默认关闭的独立策略开关接入 `tare_planner`，并防止 TARE 下游步骤覆盖所选目标。

---

## 二、当前干了什么？（实时进度速览）

详细实时状态见 [`progress/STATUS.md`](progress/STATUS.md)。

| 任务编号 | 模块名称 | 当前状态 | 核心交付物 / 验收摘要 |
|---|---|---|---|
| **T0** | 现场基线核查、独立工作树建立、6 项源码盲区补齐与模块化拆分 | **已完成** | 核对 `HT_Explo@b97d0fa` 调用链；校验 `tare_original.cpp` 6 函数 SHA-256（见 [`upstream_tare_contract.json`](progress/runs/20261212_T0_baseline_audit/upstream_tare_contract.json)）；补齐 6 项工程盲区；预置 M3 两个纯 C++17 核心头文件初稿 |
| **T1** | 纯 C++17 独立编译与 M3a 只读诊断 | **已验证** | [基线 15,241 项、诊断 8,301 项通过，OpenCV 比对 117,342 格零差异](progress/runs/20261212_200607_T1_m3_diagnostics/SUMMARY.md) |
| **T2** | M3b 稀疏路网与退路复核 | **已验证** | [96 项通过，静态筛除 0、朝向不兼容筛除 1](progress/runs/20261212_201935_T2_m3_verified/SUMMARY.md) · [弯道图](progress/runs/20261212_201935_T2_m3_verified/m3_gully_sparse_graph.png) |
| **T3** | M4a 缺测区 `K` 聚类与只读副本反事实解锁收益 `N` | **下一步待执行** | 单/多 `K` 反事实连通性、单朝向受阻 `N=0` 自动归零、八方向取最大值消融开关 |
| **T4** | M4b 补观测点 `B` 采样、三维遮挡可见率 `r` 与防重复补扫 | 待做 | 两级受限 `B` 采样（自身过 M3）、三维高程射线投射求 `r`、零真值泄漏与重复补扫冷却 |
| **T5** | M5 统一评价函数、目标防抖与两大硬性算例验收 | 待做 | 10s 算例（`A=6.0` vs `B=7.6` / `N=0` 改选 `A`）+ 弯道入口单朝向受阻端到端自动改选 |
| **T6** | TARE 真实工程调用链集成与下游防覆盖开关 | 待做 | `ht_xytheta_exploration_enabled`（默认 `false`）接入，防 `ConcatenateTarePath` / `RouteTareWaypoint` 截断或覆盖 |
| **T7** | 九大场景离线回归、四组方案对照与消融报告 | 待做 | 一键离线跑完 9 类场景 + 实测快照，输出四组对照与方向消融图表及耗时报告 |
| **T8** | 总交付终审与待授权闭环仿真准备包 | 待做（仿真待授权） | 四档状态交付总表 + 待明确授权后执行的 600s 闭环仿真配置（未授权绝不启动仿真/实车） |

---

## 三、仓库目录说明

```text
explore_goal/
├── AGENTS.md                 # 多 Agent 协作铁律（必读：认领、同步、禁令、交接格式）
├── README.md                 # 项目总览与导航（本文件）
├── tasks/
│   ├── TASK_BREAKDOWN.md     # T0～T8 模块化任务书、6 项补齐盲区与逐项验收标准
│   └── ORIGINAL_TASK_SPEC.md # 原始长期开发任务书全文存档
├── design/
│   ├── FRAMEWORK_SUMMARY.md  # 总体设计与实施清单纯文本摘要（方便 CLI Agent 直接读取）
│   ├── XYθ探索模块框架图.png
│   ├── 山沟弯道选点示意.png
│   ├── XYθ未知环境探索模块框架与实施清单.docx
│   └── 基于XYθ可通过性地图的无人车自主探索总体设计.docx
├── research/
│   ├── 研究与实验笔记.md      # 八方向模型训练标签与倒车查图语义溯源
│   ├── check_headings.py     # 纯 NumPy 离线复算 15 组坡面八方向分数脚本
│   └── slope_scores.csv      # 坡面八方向分类分数基准表
├── progress/
│   ├── STATUS.md             # 当前阶段、已完成与待办、待确认项、下一条可执行命令
│   ├── DECISIONS.md          # 已拍板的架构决策、源码隐患对策与反例记录
│   └── runs/                 # 历次任务/测试运行编号目录（输入、命令、退出码、日志、图表）
├── code_overlay/             # 相对 HT_Explo@b97d0fa 的新增/修改源码镜像与 git patch
│   └── src/tare_planner/include/ht_cost/
│       ├── ht_motion_diagnostics.h
│       └── xytheta_sparse_graph.h
└── scripts/
    ├── run_offline_cpp_tests.py  # C++17 离线回归，支持 --tare-dir 和 --no-bootstrap
    ├── check_m3_footprints.py    # 可选 OpenCV 逐格复算
    ├── plot_m3_gully_case.py    # 根据 C++ 输出绘制离线路网图
    └── sync_overlay.py       # 本地 HT_Explo 开发工作树 <-> explore_goal/code_overlay 双向同步脚本
```

---

## 四、新 Agent 接力三步曲

1. **拉取最新状态**：
   ```bash
   git pull --rebase origin main
   ```
   阅读 `AGENTS.md`、`progress/STATUS.md` 和 `tasks/TASK_BREAKDOWN.md`，确认当前排在第一位的未完成任务。
2. **同步代码到独立开发工作树**：
   确保主源码仓 `HT_Explo`（本地目录名常为 `8dNav`）原实车分支 `real/scout-helios32` 不被修改，在独立开发工作树（分支 `codex/xytheta-exploration`）上应用当前最新增量代码：
   ```bash
   python scripts/sync_overlay.py --to-worktree <path/to/xytheta-exploration-worktree>
   python scripts/run_offline_cpp_tests.py --tare-dir <path/to/xytheta-exploration-worktree>/src/tare_planner --out-dir build/regression
   ```
3. **完成单个模块验收并回传 GitHub**：
   完成该子任务全部验收测试后，将改动源码与补丁同步回 `code_overlay/`，把运行日志写入 `progress/runs/<run_id>/`，更新 `progress/STATUS.md` 与 `progress/DECISIONS.md`，提交并推送到 `CQULzz/explore_goal`：
   ```bash
   python scripts/sync_overlay.py --from-worktree <path/to/xytheta-exploration-worktree>
   git add -A
   git commit -m "T1: <简明中文说明已完成的模块与测试结果>"
   git push origin main
   ```
