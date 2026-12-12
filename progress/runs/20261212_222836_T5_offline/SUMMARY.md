# T1–T5 代码审查与一致性修复验收回执（`20261212_222836_T5_offline`）

- **运行编号**：`20261212_222836_T5_offline`
- **基线源码仓**：`https://github.com/CQULzz/HT_Explo.git`（固定基线 `b97d0fad5d15c0c7c37cec0499312f74afe6dd1d`）
- **独立开发工作树**：`codex/xytheta-exploration`
- **编译器与标准**：`zig c++ (0.13.0)`，`-std=c++17 -O2 -Wall -Wextra`（全部 6 套套件零警告、零错误）
- **安全边界核查**：未启动仿真器、实车或硬件；受保护实车检出目录 `8dNav`（`real/scout-helios32`）零改动。

---

## 一、本次审查修复清单（共 6 项）

1. **对比分支 Tier-2 环状采样对称性（`xytheta_active_observation.h` / `xytheta_next_station.h`）**
   - 抽取共享两阶段补观测生成器 `generateSupplementCandidatesFromUnlock(...)`，使主策略 `DIRECTIONAL_XYTHETA`、**仅收益估计八方向取最大消融分支**与**按缺测面积补扫组 `AREA_SUPPLEMENT`** 共享完全一致的 Tier-1（复用现有视点）+ Tier-2（围绕缺测簇 `K` 环状采样并通过正式 M3 真实朝向往返校验）候选生成机制，消除无现成侧方视点场景下的对比偏差。
2. **按面积补扫兜底多缺测区连通分量分簇（`xytheta_active_observation.h` / `xytheta_next_station.h`）**
   - 新增 `clusterUnobservedMapPockets(...)`，采用与 M4a 一致的 Chebyshev 连通分量聚类拆分地图内多处分离的未观测区，避免将分离缺测坑合并求平均质心落入中间障碍物。
3. **Tier-1 直接收益 `direct_gain_g` 点集优先一致性（`xytheta_active_observation.h` / `xytheta_next_station.h`）**
   - 统一通过 `m4_detail::effectiveCandidateDirectGain(...)` 优先采用去重点集 `covered_ground_cells ∪ covered_frontier_cells` 计数，点集为空时回退至标量 `direct_gain_cells`。
4. **防抖承诺记忆 `commit()` 匹配半径参数对齐（`xytheta_next_station.h`）**
   - `NextStationCommitmentMemory::commit(...)` 透传配置的 `cfg.commitment_match_radius_m`（保留 `0.45` 默认兼容值），确保自定义匹配半径下 `committed_at_sec` 保持计时窗口不误重置。
5. **Tier-2 采样点多跳中继 `transit_waypoints` 透传（`xytheta_sparse_graph.h` / `xytheta_active_observation.h`）**
   - 在不改动 `CandidateInput` 既有 8 字段聚合布局的前提下，支持为采样视点指定定向视场目标朝向并透传 `transit_waypoints` 进行多跳去程与返程往返校验。
6. **M3 多跳中继第二段 `INSUFFICIENT_OBSERVATION` 缺测格传递（`xytheta_sparse_graph.h`）**
   - 当单跳直连超出搜索半径而 `P -> transit` 已验证可行、`transit -> V` 仅被真实遮挡缺测区 `K` 阻断（或返程经中继仅被缺测区阻断）时，保留该 `INSUFFICIENT_OBSERVATION` 诊断与 `missing_cells` 供 M4 聚类评估。

---

## 二、全量回归验证结果

- **验收命令**：
  ```powershell
  python scripts/bootstrap.py --finish T5 --no-bootstrap
  python scripts/test_bootstrap.py
  ```
- **上游 TARE 6 函数字节哈希契约**：`6 / 6 PASS`
- **纯 C++17 离线测试套件（共 23,858 项断言，全部 `exit_code = 0`）**：
  - `ht_core_test`：`15,241` 项通过
  - `xytheta_m3_diagnostics_test`：`8,301` 项通过（`117,342` 格膨胀与 `4,096` 组随机运动零差异）
  - `xytheta_m3_graph_test`：`96` 项通过（零编译警告）
  - `xytheta_m4_unlock_test`：`64` 项通过
  - `xytheta_m4_visibility_test`：`93` 项通过（新增点集 `G=18`、双分离缺测坑分簇、多跳中继定向视场 Tier-2 往返验证）
  - `xytheta_m5_decision_test`：`63` 项通过（新增无预置 `B` 场景下主策略/方向消融/面积补扫三组 Tier-2 对称验证、双缺测坑面积补扫端到端选点、自定义 `commitment_match_radius_m = 1.20` 承诺窗口到期切换验证）
- **跨机器协同脚本单元测试（`scripts/test_bootstrap.py`）**：`14 / 14 PASS`
