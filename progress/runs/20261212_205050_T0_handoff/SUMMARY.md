# 新电脑离线接力验收

2026-12-12 在同一台 Windows x64 电脑上，从空目录克隆 `CQULzz/explore_goal` 的 `main @ 76f4826` 并加入本次脚本，使用 Python 3.12、Git 和独立源码缓存复现新机流程。未使用原电脑的 `8dNav`、`workspace` 或未提交的 T3 草稿。首个未完成项仍为 **T3**。

## 复现步骤

下表命令从协作仓根目录执行。验收使用的回执目录已保留，复跑时应选新目录或让 `--finish` 自动生成目录名。

| 命令 | 退出码 | 观测结果 |
|---|---|---|
| `python scripts/bootstrap.py --prepare-only` | 0 | 从 GitHub 拉取 `HT_Explo @ b97d0fad5d15c0c7c37cec0499312f74afe6dd1d`。在专用工作树上导入 4 个文件，识别出 T3 |
| `python scripts/bootstrap.py` | 0 | 重跑校验 4 个文件，复制 0 个。契约及三套 C++17 测试通过 |
| `python scripts/bootstrap.py --finish T2 --out-dir progress/runs/20261212_205050_T0_handoff` | 0 | 用已验收的 T2 检查首次安装编译器、复测与导出。导出的 4 个文件和清单没有 Git 差异 |
| `python scripts/bootstrap.py --finish T3 --out-dir build/expected-missing-T3 --no-bootstrap` | 1（预期） | 三套既有测试均通过，缺少 `xytheta_m4_unlock_test`，脚本拒绝导出 |
| `python scripts/test_bootstrap.py -v` | 0 | [14 项交接测试](handoff_tests.log)通过，覆盖错误分支或基线、复制的 Git 链接、损坏的增量、本地冲突、旧回执和漏测 |

## 验收结果

- [TARE 契约](tare_contract.json)中 6 个函数体均与参考实现相符。
- [编译与运行记录](test_report.json)及[测试输出](stdout.log)显示核心 15,241 项、缺测诊断 8,301 项、路网 96 项通过。首次编译时 Zig 自带的 libunwind 产生 Windows 属性重声明警告，三个编译和运行退出码均为 0。
- 117,342 个足迹格、固定种子 20261212 的 4,096 组运动对照均零差异。静态可逆场景筛除 0 个目标，朝向不兼容反例筛除 1 个。生成的[足迹数据](../20261212_201935_T2_m3_verified/m3_footprints.json)和[弯道路网](../20261212_201935_T2_m3_verified/m3_gully_case.json)与 T2 存档的 SHA-256 分别一致。

## 验证边界

源码通过 GitHub 实际拉取。编译器安装测试使用空用户缓存和本地 pip 包目录，设置 `PIP_NO_INDEX=1` 和 `PIP_FIND_LINKS`。使用的 `ziglang-0.13.0-py3-none-win_amd64.whl` 已核对 PyPI 发布哈希 `b64b2aa936ebbfeecfbb2611df331a5474edebe1246b98c2f56d6ae4d58b71fc`。新机器在线下载仍取决于网络与 pip 配置。

本次未验证其他操作系统、ROS 2 联编、闭环仿真或硬件。初始化只准备开发和复测环境，模块实现、专项验收、进度更新和推送仍由接手的编程 Agent 完成。
