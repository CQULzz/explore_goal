# R1、R2 的复核方法

## 仅有协作仓时

在协作仓根目录运行下面的只读命令，Python 3 标准库即可。它交叉检查候选分数、决策分母、每个阶段首次观测格的计数、地面面积、起点摘要、前后往返差集、点云删除对照与历史统计。它不编译程序，也不重跑仿真或推理。

```bash
python3 -B research/r1r2/validate.py
```

- [R1 帧](r1out/frames.csv)、[运动候选](r1out/motion.csv)含 8,000 与 50,000 两次计算，主表只取后者。线上日志单列在 [online.csv](r1out/online.csv)。
- [R2 分支](r2out/branches.csv)的 `map` 是首批短前缀诊断，`p42` 与 `p73` 是对齐 P 后的两次主试验。`actual_K_ever` 是累计新增实测格，`final_new_me/ph/v` 是结束时新增的实测、物理支撑和 HT 有效格。条件会重叠，不能相加。`new_Q` 是重算后相对共同前缀的可往返目标差集。`new_without_K` 与 `new_only_K` 是输出层网格替换，均保留目的图已有障碍。
- [点云移除](r2out/attribution.csv)来自重新建图与推理。`removed_Q` 是原本新增、移除 K 内回波后不再新增的目标。`appeared_Q` 是相反方向的差集。`first_timeout` 和 `timeout` 分别为复查前、后的超时数。最终图与输出层替换的详细原因在 [replans.json](r2out/replans.json)。
- [事后估值](r2out/hindsight.csv)的 `measured` 给两法相同的严格实测子集，`supported` 给两法相同的无障碍物理支撑子集。这两个输入来自执行后的实际观测，不可在执行前使用。
- [历史复核](historical/README.md)、[传感器核查](sensor/audit.md)、[两轮前缀一致性](sensor/audit_extra.json)有各自的分母。原始居中负对照失败，`sensor/check.py` 仍保留原阈值。

## 已有本机原始数据时

本次数据根目录 X 为独立开发工作树的 `build/r1r2a`。原始日志、MCAP、逐点云 NPY、HT 的 NPZ、二进制地图、可执行程序和权重不入 Git。脚本存档时沿用实验目录的相对层次。先进入 X，使用此目录内的同版脚本。以下重算仅重写派生统计，可在本机数据副本操作。需要 Python、NumPy，绘图另需 Matplotlib 和 Noto Sans CJK。

```bash
# H 指向协作仓，T 指向独立 HT_Explo 工作树
cd "$T/build/r1r2a"
g++ -O3 -std=c++17 -I"$H/code_overlay/src/tare_planner/include" \
  -I"$T/src/tare_planner/include" probe.cpp -o probe
R1_EXP=8000 python3 -B probebatch.py tunnel indoor
R1_EXP=50000 python3 -B probebatch.py tunnel indoor
python3 -B r1stats.py --history ../cmu_shift_p1/long --origin-check
python3 -B historical.py ../cmu_shift_p1/long --out historical
python3 -B r2stats.py
python3 -B hindsight.py
python3 -B attribution.py
python3 -B plot.py
python3 -B validate.py
```

`probebatch.py` 复用现存的 study 文件。要重新运行全部查询，可在独立数据副本只带入两场景的 `snap`、日志和重放产物，不带两个 study 目录。计时受主机负载影响，若发生超时，应保留诊断，不能把未解出的目标直接记为不可达。

## 实际采集顺序

下述是已授权本机 CMU AEDE 的记录，不是跨机器一键安装入口。完整采集还依赖本机 O5 的 `cmu_shift_p1`、`cmu_loop_OoHoLKUD`、`cmu_aede_euSI6xY3` 构建目录，ROS 2 Humble、Gazebo、CMU 世界、CuPy 与已固定的 HT 权重。原始绝对时间戳只对这批录包成立。启动新仿真需要相应授权和新的输出目录。

1. `nav/make.py` 用 O5 诊断源和原头文件制作独立记录副本，`nav/dump.inc` 在原决策结束后写出 F、Q、A、K、B、TR 和网格。R1 用本机域 93、私有仿真话题，依次运行 `python3 trial.py tunnel full 160` 和 `R1_SCENE=indoor python3 trial.py indoor full 150`。两次均为 7 个直接进程退出 0，仿真 5 个子进程正常退出。
2. `python3 paths.py tunnel 3 b3` 和 `python3 paths.py indoor 55 i55` 导出去程、1.5 秒观测、回程及尾部补时。速度取前进 0.5 m/s、倒车 0.25 m/s、原地转向 0.8 rad/s。每条去回时间均与 M3 原记录核对。
3. `batch.sh b3`、`batch.sh i55` 分别运行首批隔离雷达采集和 20 秒以内的前缀重放。`seed2.sh` 按逆序重新采样。`align.sh` 对两批都使用从录包开头到与 P 匹配的最后一对扫描和里程计。`ablate.sh` 仅重放删除 K 回波后的扫描。二者的输入和输出路径针对本次实际录包，不能拿到新录包上照搬。雷达采样仅与本机隔离 Gazebo 服务通信，域 92。重放使用域 91，无车辆命令发布。
4. 传感器复核见 [audit.md](sensor/audit.md)，同样环境下另运行 `sensor/audit_extra.py`。如果缺失原始数据，使用本页第一节，不以汇总复查替代重新仿真。
