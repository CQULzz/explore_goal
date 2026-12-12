# 增量源码镜像与补丁目录（`code_overlay/`）

本目录保存相对主源码仓 [`CQULzz/HT_Explo`](https://github.com/CQULzz/HT_Explo)（基线提交 `b97d0fad5d15c0c7c37cec0499312f74afe6dd1d`）的所有**新增文件、修改文件副本、SHA-256 清单（`MANIFEST.json`）以及已跟踪文件修改补丁（`tracked_changes.patch`）**。

## 为什么采用 `code_overlay/`？
1. 彻底保护 `HT_Explo` 专用实车分支 `real/scout-helios32`，防止不同 Agent 误操作实车工作树；
2. 任何机器上的 Agent 只需同时拥有 `HT_Explo` 的 `codex/xytheta-exploration` 独立工作树与本协作仓 `explore_goal`，即可用 `scripts/sync_overlay.py` 一键双向同步全部最新代码。

## 从新电脑开始

在协作仓根目录运行 `python scripts/bootstrap.py`。它会准备独立工作树，按清单比对 SHA-256 后导入，并跑契约检查与离线测试。只在脚本打印的开发工作树中修改源码，不要直接编辑镜像。开发期间用 `python scripts/bootstrap.py --verify`。验收时用 `python scripts/bootstrap.py --finish T3`，将 T3 换成本次任务号。

## 手动同步命令

以下命令只处理文件，不替代验收。两种方向都校验工作树、分支和基线。遇到冲突、损坏、删除或改名需先审阅差异，脚本不会自动清空旧镜像。增量按基线工作树的未提交变更导出，提交与推送均在协作仓进行。

- **从本仓库恢复到开发工作树（开工前）**：
  ```bash
  python scripts/sync_overlay.py --to-worktree <path/to/xytheta-exploration>
  ```
- **从开发工作树导出回本仓库（完工推送前）**：
  ```bash
  python scripts/sync_overlay.py --from-worktree <path/to/xytheta-exploration>
  ```
