# 增量源码镜像与补丁目录（`code_overlay/`）

本目录保存相对主源码仓 [`CQULzz/HT_Explo`](https://github.com/CQULzz/HT_Explo)（基线提交 `b97d0fad5d15c0c7c37cec0499312f74afe6dd1d`）的所有**新增文件、修改文件副本、SHA-256 清单（`MANIFEST.json`）以及已跟踪文件修改补丁（`tracked_changes.patch`）**。

## 为什么采用 `code_overlay/`？
1. 彻底保护 `HT_Explo` 专用实车分支 `real/scout-helios32`，防止不同 Agent 误操作实车工作树；
2. 任何机器上的 Agent 只需同时拥有 `HT_Explo` 的 `codex/xytheta-exploration` 独立工作树与本协作仓 `explore_goal`，即可用 `scripts/sync_overlay.py` 一键双向同步全部最新代码。

## 同步命令

- **从本仓库恢复到开发工作树（开工前）**：
  ```bash
  python scripts/sync_overlay.py --to-worktree <path/to/xytheta-exploration>
  ```
- **从开发工作树导出回本仓库（完工推送前）**：
  ```bash
  python scripts/sync_overlay.py --from-worktree <path/to/xytheta-exploration>
  ```
