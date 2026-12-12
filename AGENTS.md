# 多智能体 GitHub 协作协议（AGENTS.md）

本仓库（`https://github.com/CQULzz/explore_goal`）用于协调不同 AI Agent（Codex、Antigravity、Claude Code、Cursor 等）跨会话、跨机器接力完成 **基于 XYθ 地图的未知环境自主探索** 开发任务。所有参与协作的 Agent **必须无例外遵守以下规则**。

**新电脑入口**  在本仓根目录读完进度、决策与任务书后运行 `python scripts/bootstrap.py`。无需预先克隆 `HT_Explo` 或寻找 `8dNav`。脚本打印 `Worktree` 和 `Next task`，完成源码准备与离线回归后，由当前 Agent 在打印的工作树中继续实现首个未完成模块。初始化通过本身不能勾选新任务。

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
1. 首次接手时执行 `git clone --branch main https://github.com/CQULzz/explore_goal.git` 并进入克隆目录。已有本仓时先检查 `git status -sb`，确认在 main 后执行 `git pull --rebase origin main`。有未提交工作时先保留现场，不覆盖他人草稿。
2. 依次阅读：
   - `progress/STATUS.md`（确认当前已完成到哪个 `T_k`、有无阻塞或待用户确认项、下一条可运行命令）；
   - `progress/DECISIONS.md`（确认用户已拍板的决策与已否决方案，不得推翻已确认约束）；
   - `tasks/TASK_BREAKDOWN.md`（查看当前子任务的输入、改动文件范围与逐项验收标准）。
3. 在协作仓运行下列命令。Windows 可换用 `py -3`，Linux / macOS 可换用 `python3`。如有可用的 `uv` 而没有系统 Python，可用 `uv run --no-project --with pip python scripts/bootstrap.py`。
   ```bash
   python scripts/bootstrap.py
   ```
   - 脚本从 GitHub 按固定提交分批获取源码，首次为该协作仓建立专用裸仓和独立工作树。默认路径为 `~/.codex/worktrees/explore-goal-<目录摘要>/HT_Explo`。若工作树已有尚未导出的开发内容，直接使用 `--verify` 测试，避免重新导入。原开发机也可在每一步显式传入 `--worktree <已有独立工作树>`。
   - 需要 Git、Python 3.9+、两个仓库的读取权限和协作仓的推送权限。编译器优先使用 `CXX`、g++、clang++ 或 Zig，缺少时通过 pip 安装用户缓存版 Zig。首次联网或写入工作树时遵守宿主工具的授权流程。
   - 检查 6 个上游函数和现有离线测试。根据首个未完成任务继续开发，保持原测试断言不变。仅准备源文件的 `--prepare-only` 不构成验收。若该阶段需要额外数据或 ROS 2 依赖，按实际可用条件记录，不能视为已联编。

### 第二步：单模块闭环开发（控制单次额度）
1. 每次会话聚焦当前排在第一位的 **1 个子任务**（若额度充裕再推进下一个相邻子任务），遵循 **「定位问题 → 最小改动 → 针对性单测 → 基线回归 → 记录留档」** 循环。
2. **不可妥协的算法约束**：
   - 保持现有 8 方向输出 `T(x, y, θ)`，不改 16 通道、不重训模型；`θ` 始终为实际车头朝向（含倒车与转弯中间姿态）；
   - 不篡改 `src/tare_planner/src/*/tare_original.cpp` 中的 6 个上游函数体，不修改 `scripts/check_tare_waypoint_contract.py` 的断言掩盖问题；
   - 不改动原有碰撞、物理支撑与 `motionSupport` 执行门禁，M4 反事实假设边**绝不进入**正式路网或可执行路径；
   - 诚实统计并报告 M3 往返检查实际筛除的候选数（静态可逆条件下若筛除数为 `0` 必须如实报告，严禁为制造优势禁用倒车、硬造单向边或调低 `0.5` 概率阈值）；
   - 新策略通过默认关闭的独立参数开关接入（默认 `false`），无合法可往返候选时不输出新运动路径并给出明确原因。

### 第三步：验收留痕与推送交接
1. 开发期间用 `python scripts/bootstrap.py --verify` 只测当前工作树。逐项满足任务书后在协作仓执行下列命令，把 T3 换成本次实际模块编号：
   ```bash
   python scripts/bootstrap.py --finish T3
   ```
2. `--finish` 不重新导入，复跑契约和 C++17 测试，核对所需套件，成功后把源码增量、哈希清单与已有跟踪文件的差异导出到 `code_overlay/`。在新建的 `progress/runs/<YYYYMMDD_HHMMSS>_T<k>_offline/` 补充本次实际命令、输入、退出码、专项验收结果及任务要求的图表。保留历史失败记录。T7 的消融分析、T8 的交付审查等仍需按任务书单独完成。
3. 更新 `progress/STATUS.md`（勾选已完成项、填入最新测试结果、写明下一位 Agent 直接可跑的命令）与 `progress/DECISIONS.md`（如有新设计取舍或失败反例）。
4. 提交并推送至 `CQULzz/explore_goal`：
   ```bash
   git status -sb
   git add -- code_overlay progress/STATUS.md progress/DECISIONS.md progress/runs/<本次目录>
   git diff --cached --stat
   git diff --cached --check
   git commit -m "T<k>: <简明中文总结本次完成的模块与验收结果>"
   git push origin main
   git ls-remote origin refs/heads/main
   ```
   暂存前审阅变更，仅选取本次相关文件及脚本。核对远端提交号与本地 `git rev-parse HEAD`。如远端有更新，先核对任务是否已被完成并合并验证，禁止强推。脚本不会代替 Agent 提交或推送。
5. 用简体中文向用户简明汇报：完成了哪个模块、哪些属于「已实现且验证」/「已实现但未验证」/「待授权」，以及下一个会话直接发哪句话即可继续。
