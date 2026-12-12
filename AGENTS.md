# 多智能体 GitHub 协作协议（AGENTS.md）

本仓库（`https://github.com/CQULzz/explore_goal`）用于协调不同 AI Agent（Codex、Antigravity、Claude Code、Cursor 等）跨会话、跨机器接力完成 **基于 XYθ 地图的未知环境自主探索** 开发任务。所有参与协作的 Agent **必须无例外遵守以下规则**。

---

## 1. 双仓库职责边界（严禁越界）

1. **主源码仓 `HT_Explo`（本地路径常为 `8dNav`）**：
   - 原工作树位于专用实车分支 `real/scout-helios32`（基线提交 `b97d0fad5d15c0c7c37cec0499312f74afe6dd1d`）。
   - **绝对禁止**在 `real/scout-helios32` 分支直接修改文件、`git reset --hard`、`git clean`、覆盖标定外参/模型权重，或未经用户当轮明确指令直接向 `HT_Explo` 远端实车分支推送。
   - 所有源码开发与编译测试**必须在独立 Git Worktree**（分支名固定为 `codex/xytheta-exploration`）中进行。
2. **协作中枢仓 `CQULzz/explore_goal`（本仓库）**：
   - 用户已明确授权所有协作 Agent 通过本仓库共享**“要干什么（任务书/设计/待办）”**与**“干了什么（代码增量快照、git 补丁、测试运行日志、架构决策与当前进度）”**。
   - 每完成一个子任务（或需要在会话额度耗尽前保存断点），必须把最新源码同步到本仓 `code_overlay/`，更新 `progress/STATUS.md` 与 `progress/DECISIONS.md`，提交并 `git push` 到 `CQULzz/explore_goal`。

---

## 2. 当前阶段安全与授权红线

- **只允许**：本地代码开发、编译、静态检查、单元测试、离线构造地图测试与既有离线数据分析，以及向本协作仓 `CQULzz/explore_goal` 同步文档/代码增量/轻量测试报告。
- **严禁**：启动仿真器（Gazebo / CMU Sim 等）、连接或控制实车、启动激光雷达/底盘 CAN/硬件驱动、发布速度或运动指令、删除历史实验数据，或向 Git 历史提交大体积二进制文件（`*.mcap`、`*.bag`、`*.pth`、`build*/`、`*.exe` 等均由 `.gitignore` 拦截）。
- 闭环仿真阶段（`T8` 之后）只有在用户**另行明确授权仿真**后方可启动。

---

## 3. 每次会话的标准接力流程

### 第一步：开工前对齐现场（不盲猜、不重造轮子）
1. 在本仓库执行 `git pull --rebase origin main` 获取上一位 Agent 的最新提交。
2. 依次阅读：
   - `progress/STATUS.md`（确认当前已完成到哪个 `T_k`、有无阻塞或待用户确认项、下一条可运行命令）；
   - `progress/DECISIONS.md`（确认用户已拍板的决策与已否决方案，不得推翻已确认约束）；
   - `tasks/TASK_BREAKDOWN.md`（查看当前子任务的输入、改动文件范围与逐项验收标准）。
3. 若本机尚无 `codex/xytheta-exploration` 开发工作树，从本地 `8dNav` 建立独立工作树（若仓库启用了 `partialclonefilter=blob:none` 与 `sparse-checkout`，使用 `git --no-lazy-fetch worktree add --no-checkout -b codex/xytheta-exploration <worktree_path> b97d0fa` 并复用 `sparse-checkout` 检出），然后运行：
   ```bash
   python scripts/sync_overlay.py --to-worktree <worktree_path>
   ```
   将 `code_overlay/` 中已有的最新源码覆盖同步到开发工作树，核对 `git status` 与最新测试。

### 第二步：单模块闭环开发（控制单次额度）
1. 每次会话聚焦当前排在第一位的 **1 个子任务**（若额度充裕再推进下一个相邻子任务），遵循 **「定位问题 → 最小改动 → 针对性单测 → 基线回归 → 记录留档」** 循环。
2. **不可妥协的算法约束**：
   - 保持现有 8 方向输出 `T(x, y, θ)`，不改 16 通道、不重训模型；`θ` 始终为实际车头朝向（含倒车与转弯中间姿态）；
   - 不篡改 `src/tare_planner/src/*/tare_original.cpp` 中的 6 个上游函数体，不修改 `scripts/check_tare_waypoint_contract.py` 的断言掩盖问题；
   - 不改动原有碰撞、物理支撑与 `motionSupport` 执行门禁，M4 反事实假设边**绝不进入**正式路网或可执行路径；
   - 诚实统计并报告 M3 往返检查实际筛除的候选数（静态可逆条件下若筛除数为 `0` 必须如实报告，严禁为制造优势禁用倒车、硬造单向边或调低 `0.5` 概率阈值）；
   - 新策略通过默认关闭的独立参数开关接入（默认 `false`），无合法可往返候选时不输出新运动路径并给出明确原因。

### 第三步：验收留痕与推送交接
1. 将本次子任务的运行输入、实际命令、退出码、标准输出日志、JSON 结果及可视化图片保存到：
   `progress/runs/<YYYYMMDD_HHMMSS>_T<k>_<short_name>/`（保留历史运行目录，绝不覆盖旧目录）。
2. 运行同步脚本将开发工作树中的所有新增/修改源码及 `git diff` 补丁导出到 `code_overlay/`：
   ```bash
   python scripts/sync_overlay.py --from-worktree <worktree_path>
   ```
3. 更新 `progress/STATUS.md`（勾选已完成项、填入最新测试结果、写明下一位 Agent 直接可跑的命令）与 `progress/DECISIONS.md`（如有新设计取舍或失败反例）。
4. 提交并推送至 `CQULzz/explore_goal`：
   ```bash
   git status
   git add -A
   git commit -m "T<k>: <简明中文总结本次完成的模块与验收结果>"
   git push origin main
   ```
5. 用简体中文向用户简明汇报：完成了哪个模块、哪些属于「已实现且验证」/「已实现但未验证」/「待授权」，以及下一个会话直接发哪句话即可继续。
