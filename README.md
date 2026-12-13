# 基于 XYθ 可通过性地图的未知环境自主探索｜多智能体协作总仓（`explore_goal`）

本仓库是 **基于八方向可通过性地图 $T(x, y, \theta)$ 的无人车未知环境自主探索** 课题的**多 Agent 跨会话协作中枢**，统一管理课题设计、模块化任务拆分（`T0`～`T8`）、已完成进度、架构决策、每次运行的验证回执，以及相对主源码仓 [`CQULzz/HT_Explo`](https://github.com/CQULzz/HT_Explo)（基线 `real/scout-helios32 @ b97d0fa`）的增量代码快照与补丁。

> **给接手本仓库的任意 Agent（Codex / Antigravity / Claude Code / Cursor）**：
> 动手前请**先完整阅读 [`AGENTS.md`](AGENTS.md) → [`progress/STATUS.md`](progress/STATUS.md) → [`progress/DECISIONS.md`](progress/DECISIONS.md) → [`tasks/TASK_BREAKDOWN.md`](tasks/TASK_BREAKDOWN.md)**，严格按当前第一个未完成子任务接力推进，完成后同步回本仓库并推送。

**新电脑接力**  克隆本仓后，在根目录运行 `python scripts/bootstrap.py`。脚本自动拉取离线开发所需的固定版本源码并执行基线测试。无需复制原电脑的 `8dNav` 或 `workspace`。[初始化与交接说明](#handoff) · [验收记录](progress/runs/20261212_205050_T0_handoff/SUMMARY.md)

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

**T0～T8 离线交付已完成，新策略默认关闭。** [总交付报告](progress/DELIVERY_REPORT.md) · [当前状态](progress/STATUS.md) · [T8 实验指南](research/T8_SIMULATION.md)

**[O5 首次平移专项通过](progress/runs/20261213_194257_O5_cmu_aede/SUMMARY.md)。** CMU AEDE 相邻对照从 1,976.11 ms 降到 4.17 ms，代价是建图就绪增加约 3 秒。600 秒自主闭环首次平移 5.66 ms，第 469 秒后仍停车。下一项见 [O6～O8](tasks/OPTIMIZATION_PLAN.md#cmu-aede)。

**[整改 S1～S11](tasks/REPAIR_PLAN.md) 已逐项通过离线验收。** [逐项回执](progress/STATUS.md) · [最终回归](progress/runs/20261213_104305_S11_offline/SUMMARY.md)。S9 复用 TARE 全局路线和边界视点，局部探索优先，暂不增加 M7。

[弯道规划耗时优化 O1～O4](tasks/OPTIMIZATION_PLAN.md) 的同机百轮对照见[验收报告与逐帧图](progress/runs/20261213_112748_O4_offline/SUMMARY.md)。完整判定中位数从 548.0 ms 降至 135.7 ms，P95 为 164.8 ms。默认参数下仍保留 8,000 次扩展上限。

| 任务编号 | 模块名称 | 当前状态 | 核心交付物 / 验收摘要 |
|---|---|---|---|
| **T0** | 现场基线核查、独立工作树建立、6 项源码盲区补齐与模块化拆分 | **已完成** | 核对 `HT_Explo@b97d0fa` 调用链；校验 `tare_original.cpp` 6 函数 SHA-256（见 [`upstream_tare_contract.json`](progress/runs/20261212_T0_baseline_audit/upstream_tare_contract.json)）；补齐 6 项工程盲区；预置 M3 两个纯 C++17 核心头文件初稿 |
| **T1** | 纯 C++17 独立编译与 M3a 只读诊断 | **已验证** | [基线 15,241 项、诊断 8,301 项通过，OpenCV 比对 117,342 格零差异](progress/runs/20261212_200607_T1_m3_diagnostics/SUMMARY.md) |
| **T2** | M3b 稀疏路网与退路复核 | **已验证** | [96 项通过，静态筛除 0、朝向不兼容筛除 1](progress/runs/20261212_201935_T2_m3_verified/SUMMARY.md) · [弯道图](progress/runs/20261212_201935_T2_m3_verified/m3_gully_sparse_graph.png) |
| **T3** | M4a 缺测区 `K` 聚类与只读副本反事实解锁收益 `N` | **已验证** | [64 项通过：山沟去重 `N=166`、单朝向阻断归零 `N=0` vs 消融 `166`、51×51 恢复 `W=0->0`/`W=25->80`](progress/runs/20261212_212103_T3_offline/SUMMARY.md) |
| **T4** | M4b 补观测点 `B` 采样、三维遮挡可见率 `r` 与防重复补扫 | **已验证** | [初验 82 项，复测 93 项通过，土丘正面 `r=0`/侧方 `r=1.0`、零真值泄漏、持续遮挡抑制重复补扫](progress/runs/20261212_214826_T4_offline/SUMMARY.md) |
| **T5** | M5 统一评价函数、目标防抖与两大硬性算例验收 | **已验证** | [初验 51 项，复测 63 项通过，10s 算例 `6.0 vs 7.6/2.0`、端到端单朝向受阻自动由 `B` 切回 `A` 及四组对照](progress/runs/20261212_215754_T5_offline/SUMMARY.md) |
| **T6** | TARE 真实工程调用链集成与下游防覆盖开关 | **已通过离线验收** | [默认关闭，独立集成 33 项、ROS 2 联编和所选 9 个 CTest 目标通过](progress/runs/20261213_003336_T6_offline/SUMMARY.md) |
| **T7** | 九类场景、历史快照、四组方案对照与方向消融 | **已通过离线验收** | [20 帧、100 次决策，逐项比较与耗时分析](progress/runs/20261212_172832_T7_offline/analysis.md) · [验收记录](progress/runs/20261212_172832_T7_offline/SUMMARY.md) |
| **T8** | 总交付终审与待授权闭环仿真准备包 | **已通过离线验收** | [验收记录](progress/runs/20261213_025355_T8_offline/SUMMARY.md) · [四组 600 s 对照、三组弯道与同坡验证计划](progress/runs/20261213_025355_T8_offline/t8_plan.json)。12 项进程内检查通过，实际仿真待授权 |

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
│   ├── T8_SIMULATION.md     # 仿真前置条件、配对方法、指标与独立验证
│   ├── 研究与实验笔记.md      # 八方向模型训练标签与倒车查图语义溯源
│   ├── check_headings.py     # 纯 NumPy 离线复算 15 组坡面八方向分数脚本
│   └── slope_scores.csv      # 坡面八方向分类分数基准表
├── progress/
│   ├── DELIVERY_REPORT.md   # T0～T8 总交付报告、案例及限制
│   ├── STATUS.md             # 当前阶段、已完成与待办、待确认项、下一条可执行命令
│   ├── DECISIONS.md          # 已拍板的架构决策、源码隐患对策与反例记录
│   └── runs/                 # 历次任务/测试运行编号目录（输入、命令、退出码、日志、图表）
├── code_overlay/             # 相对 HT_Explo@b97d0fa 的新增/修改源码镜像与 git patch
│   ├── tools/xytheta_experiments/  # 生成配置与地形、运行适配器、同坡验证和离线测试
│   └── src/tare_planner/include/ht_cost/
│       ├── ht_motion_diagnostics.h
│       └── xytheta_sparse_graph.h
└── scripts/
    ├── bootstrap.py              # 准备工作树、导入增量、验收及导出
    ├── test_bootstrap.py         # 交接保护逻辑的离线单测
    ├── run_offline_cpp_tests.py  # C++17 离线回归，支持 --tare-dir 和 --no-bootstrap
    ├── report_t7.py              # 同帧核验、逐项 CSV、选点与耗时图、中文分析
    ├── check_m3_footprints.py    # 可选 OpenCV 逐格复算
    ├── plot_m3_gully_case.py    # 根据 C++ 输出绘制离线路网图
    └── sync_overlay.py       # 本地 HT_Explo 开发工作树 <-> explore_goal/code_overlay 双向同步脚本
```

---

<a id="handoff"></a>

## 四、新电脑初始化与交接

接力时先核对进度和完整离线回归。

> 拉取 CQULzz/explore_goal，阅读 AGENTS.md、progress/STATUS.md 和 progress/DELIVERY_REPORT.md，复核 O5 回执，继续第一个未完成的优化项。按已确认范围逐步完成 CMU AEDE 仿真验收，每步通过后同步到协作仓，禁止连接实车。

前提为 Git 支持工作树和稀疏检出、Python 3.9+、能读取两个仓库并有权推送协作仓。未配置身份或凭据时，需在当地完成 GitHub 登录与 Git 提交身份配置。不要在提示词中粘贴令牌。

```bash
git clone --branch main https://github.com/CQULzz/explore_goal.git
cd explore_goal
python scripts/bootstrap.py
```

已有本仓时先检查本地改动，再用 `git pull --rebase origin main` 更新。首次运行会建立独立的 `codex/xytheta-exploration` 工作树，拉取 TARE 源码、契约参考文件和支撑规则，按 SHA-256 校验并同步增量。未找到本地编译器时，脚本通过 pip 将 Zig 0.13.0 安装到用户缓存。传 `--no-bootstrap` 可禁用编译器下载。输出目录默认为 `build/handoff/`。

**测试范围**　默认回归要求完整的 8 套 C++17 测试，缺任一套即退出。单独排查可运行 `python scripts/run_offline_cpp_tests.py --tare-dir <独立工作树>/src/tare_planner --suite xytheta_integration_test --out-dir build/special`。显式指定套件的回执标记为 `scope=partial`，只说明本次所选测试是否通过。交接和导出还要求 `scope=full`、`full_passed=true`、完整套件清单和当前源码哈希一致。

**一键复现 T7 和 T8**  上面的 `python scripts/bootstrap.py` 同时生成 `build/handoff/analysis.md`、决策明细、汇总表、两张 SVG 图和各帧输入输出。还会执行 T8 进程内检查并生成 `t8_checks.log` 和 `t8_plan.json`。`Next task: none` 表示当前已无待办模块。旧工作树中缺少历史快照时，从固定 Git 提交读取并校验，首次可能需要联网。已有导出的结果可用 `python scripts/report_t7.py <回执目录>` 重新核对并生成图表，使用 Python 标准库。

| 时机 | 命令 | 结果 |
|---|---|---|
| 首次或接手新提交 | `python scripts/bootstrap.py` | 打印工作树和下一个模块，准备源码并跑回归 |
| 仅准备源码 | `python scripts/bootstrap.py --prepare-only` | 不编译，不视为验收 |
| 本地开发中 | `python scripts/bootstrap.py --verify` | 只测本地改动，不导入或导出 |
| 模块完成时 | `python scripts/bootstrap.py --finish T3` | 按实际任务号执行，复测并检查必需套件后导出，生成独立回执目录 |

已有合法开发工作树可在每一步附加 `--worktree <路径>`。默认目录按协作仓路径隔离。新机初始化覆盖当前离线开发范围，未安装 ROS 2 或仿真器。其他阶段如需未检出的历史快照，可在开发工作树按需使用 `git sparse-checkout add`。脚本不会启动仿真、接入硬件、编辑进度或自动推送。当前 Agent 仍须逐项完成任务书验收、更新文档、审阅并仅向协作仓提交和推送，再核对远端提交号。
