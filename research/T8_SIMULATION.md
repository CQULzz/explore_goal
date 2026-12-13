# T8 仿真实验准备与复核

**当前只允许离线准备。** 本页的闭环执行命令须在用户另行明确授权仿真后使用。授权仿真不包含实车、硬件、对外发布或删除历史数据。代码沿用 [D8 选型](SIMULATION_BENCHMARKS.md)，仅对 [固定版本](https://github.com/CQULzz/HT_Explo/tree/b97d0fad5d15c0c7c37cec0499312f74afe6dd1d) 及本仓增量设计。当前机器只完成离线检查和 Humble 联编。

## 一、现在可做的离线检查

在协作仓运行 `python3 scripts/bootstrap.py`。将其输出的 `Worktree` 绝对路径记作 `WORKTREE`。以下命令在协作仓执行，`build/t8-plan-01` 必须是新目录。第一次生成约几 MB 的地形文本，脚本不会调用 ROS 或 Gazebo。

```bash
EXP="$WORKTREE/tools/xytheta_experiments"
python3 "$EXP/experiment.py" --output "$PWD/build/t8-plan-01"
python3 "$EXP/slope_check.py"
```

不传 `--output` 时两个脚本默认只打印计划。[生成入口](../code_overlay/tools/xytheta_experiments/experiment.py) 写出 `params/*.yaml`、`matrix.csv`、`plan.json`、`slopes.json`、`terrain/*.world` 和弯道网格 `*.dae`。网格引用本次输出目录的绝对 URI，换机器后重新生成。当前提交中可直接核对[完整配置和排程](../progress/runs/20261213_025355_T8_offline/t8_plan.json)、[离线检查代码](../code_overlay/tools/xytheta_experiments/test_experiment.py)与[结果](../progress/runs/20261213_025355_T8_offline/t8_checks.log)。

## 二、锁定对照条件

| 组别 | 新开关 | `ht_xytheta_strategy` | 解释 |
|---|---|---|---|
| native | false | 不传 | 本项目原生 TARE 选点，保留当前 HT 执行检查 |
| return | true | ROUND_TRIP_ONLY | 只做真实往返检查与普通点评分，跳过 M4 |
| area | true | AREA_SUPPLEMENT | 用缺测格数乘 8 作面积代理，沿用 T7 对照权重 |
| direction | true | DIRECTIONAL_XYTHETA | 按实际朝向计算新增可往返覆盖并去重 |

四组都用 `tare_waypoint`、八方向配置分数、0.5 门槛和相同几何门禁。保留 0.5 m/s 前进、0.25 m/s 倒车上限。新策略周期参考 0.35 s，λ 为 0.5，观测时间 1.5 s。32 是规划器离散朝向数，网络仍为 8 通道。T7 仅去程代理和最大值消融无法作为闭环执行组。使用 [TARE 原生入口与参数分发](../code_overlay/presentations/run_scheduled_comparison.py)，四组均传入同一项目的跟踪器与各自的参数文件。

**每轮 600 s，五个场景各做四次四组配对，共 80 轮。** 每次重复把首组轮换到末位，使各组占过每个顺位。每轮重启进程并隔离高程历史。首次同时有里程计、配准扫描及 TARE 运行周期后开始计时。提前停下仍保留观测至期满。实际起点允许相差 0.10 m、0.05 rad。重复次数、容差及以下统计条件是初始实验设计，先用独立调试批次确认，冻结后另开正式批次。不要将调参批次并入独立测试。

| 场景 | 共用地形及起点 | 揭露后的空间差异 | 待检查的现象 |
|---|---|---|---|
| open | 朝东的原点，直道后向北转 | 后段按 12% 缓坡上升 | B 是否能看清 K，Q 能否进入候选 |
| drop | 同上 | 弯后下降 1.4 m 形成断坎 | 揭露后是否拒绝进入，有无错误放行 |
| screen | 同上 | 弯后 1.8 m 土脊继续遮挡 | 无新增证据时是否抑制原位重复补扫 |
| forest、campus | 各自 CMU 原生出生位姿，各场景单独配对 | 已安装的公开场景 | 观察范围、受困、退回与计算开销 |

[地形生成器](../code_overlay/tools/xytheta_experiments/terrain.py) 在 32 m × 32 m 区域用 0.2 m 网格生成同一套碰撞和可见表面。弯道使用 forest 规划参数。仅当北向坐标 y > 7 m 且在弯后通道内时改变地面。入口到差异顶点的直线经过内侧 3 m 高土坡。几何检查已通过。正式配对前还要比对实际首帧点云、占据层和八通道观测，确认遮挡、坡向、无初始穿模及传感器外参。首帧不匹配的批次保留为失败记录。仅 Gazebo 收到场景替换参数，CMU 地形话题保持隔离。当前矩阵没有加载 LRAE、hill 或 volcano，待确认资产版本、许可、尺度和坐标后另行扩展。

## 三、仅在明确授权后的闭环入口

使用无硬件接口、无实车 ROS 网络的独立 Linux 仿真机，专用空闲 ROS 域。依赖 ROS 2 Jazzy、Gazebo、MCAP、CMU Jazzy 四个仿真包及下视雷达资源、已构建的 CuPy 高程工作区、CUDA、模型推理依赖、OpenCV、PyYAML、psutil 和 OR-Tools 9.8。参考主源码的 [CMU 修正说明](https://github.com/CQULzz/HT_Explo/tree/b97d0fad5d15c0c7c37cec0499312f74afe6dd1d/tools/cmu_sim_fixes)。设置 `HT_SIM_WS` 和 `HT_CUPY_WS` 为两个独立工作区的绝对路径，`RESULTS` 为本地数据盘目录，`SIM_DOMAIN` 为 1～101 的独占域号。清除外部发现服务和硬件环境变量。独占域和本机发现不能代替物理隔离。

初次使用需补齐稀疏树内的仿真只读资源和依赖。下面以 x86_64 为例，仅编译规划包。先核对未导出修改和剩余空间，保留所有旧记录。

```bash
cd "$WORKTREE"
git sparse-checkout add /src/tare_planner/or-tools/ /tools/ht_cupy_bridge/ \
  /presentations/stage_garage_pose.py /presentations/paired_probe.py \
  /presentations/benchmark_probe.py /presentations/endurance_probe.py
source /opt/ros/jazzy/setup.bash
colcon --log-base log_standalone build --base-paths src/tare_planner \
  --build-base build_standalone --install-base install_standalone \
  --packages-select tare_planner --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
```

**授权后的单条执行命令**。仅授权一个场景或一次配对时，按授权范围追加例如 `--scene open --repeat 1`，限制为该场景的四组各一轮。完整排程测量时间为 13 小时 20 分，另计准备和收尾。以下命令不会调用上传、归档或清理脚本。

```bash
python3 tools/xytheta_experiments/experiment.py --output "${RESULTS:?}/batch-01" \
  --domain "${SIM_DOMAIN:?}" --execute --authorized-simulation-only
```

两个标志只防误操作，不能代替用户授权。[执行适配器](../code_overlay/tools/xytheta_experiments/simulation.py) 检查独立工作树、文件、模型哈希和二进制中的策略参数，写入 `frozen.json`。每轮前后复核输入。每轮开始前至少留 20 GiB，实际用量需先估测，尤其是 80 轮全量运行。每轮分别保存 `input.json`、`current/{measurement_started.json,timeseries.csv,summary.json,tare.log,shutdown.json}`、MCAP、健康采样、快照及视频。只有计时、采样、起点、策略日志、录包与退出检查通过才写 `MEASURED.json`。计时完成不等于探索成功。失败写 `INCOMPLETE.json` 后停止，排查后另用新目录重新配对。预检阶段缺依赖时命令直接报错，保留已生成计划。正式分析前还需独立复核 MCAP 完整性、视频可解码性、全程时钟与数据缺口。

### S10 采集完整性

正式采集环境还需可导入 Python `mcap`（本次离线构造使用 1.7.0，带 Zstandard、LZ4）和 PyYAML。离线交接的默认测试可在无 ROS、无上述 Python 扩展时运行。采集器记录单调时钟跨度和每路首尾时刻、最大断流。接收窗口按起始墙钟对齐录包的 log time。600 s 窗口允许收尾延迟 2 s，CSV 至少 1020 行，时间单调递增，含首尾的最大间隔 2 s。

| 输入 | 探针最低平均频率 | MCAP 最低平均频率 | 最长无消息时间，含首尾 |
|---|---:|---:|---:|
| 里程计 | 25 Hz | 25 Hz | 2 s |
| 配准扫描 | 2 Hz | 0.5 Hz，录制约 1 Hz 的转发流 | 3 s |
| HT 地图 | 1 Hz | 1 Hz | 5 s |
| 规划周期 | 0.25 Hz | 0.25 Hz | 10 s |

里程计、配准扫描和规划周期的探针最低频率沿用既有配对脚本。地图频率、转发流下限与断流阈值是本轮初始实验参数，须在独立调试批次验证后冻结。静止或无运动命令本身不使实验失效。核对分卷清单、消息总量及各话题计数，顺序读取全部压缩块并检查可用 CRC。此检查不解释每条 ROS 消息的语义。八个受管进程均须有退出记录，探针正常退出，其他进程接受正常退出或本次明确发送 SIGINT 对应的退出，拒绝强制结束和残留进程。

## 四、测量和归因

- **覆盖率与漏探索**。先在仿真真值上冻结可观测地面掩码及 0.2 m 栅格，按 1 s 统计去重的实测地面格交集除以掩码总格数，另存最终未测格。真值只用于事后评价。缺可靠分母时只报告实测面积和轨迹长度。访问过的里程计格数不能代替覆盖率。
- **退回**。用策略日志的锚点、目标与里程计标出确实尝试退回的区间。实际回到上一 P 的容差圆并恢复兼容朝向的次数除以退回尝试数，回到起点 S 另计。没有尝试的分母标为缺失。只看 M3 预测、正常前进或 B 升级均不能计为退回成功。
- **受困与补扫**。未完成任务时，连续 30 s 位移不足 0.2 m 且没有新覆盖，先标为受困候选，再按日志排除正常原地转向和停驻观测。报告含受困事件轮数占有效轮数的比例。按 B 的实际到达位姿与当时缺口 K 配对，在到达后 3 s 内出现新实测 K 格记为有效，否则记为无效。未到达、无法还原 K 的事件另列。
- **资源与失败**。用里程计累计路程，记录决策次数、候选数、真实退路筛除数、超时数、耗时中位数、P95 和最大值。原生组共同比较使用 `/runtime`，新分支 `elapsed_us` 单列。按场景和重复编号对齐，报告配对差值、退化和失败原因。未配对、缺证据及中断不得当作成功，也不能悄悄删去。覆盖真值标注、事件复判和统计出图仍待采集后完成。

## 五、独立同坡验证

[验证脚本](../code_overlay/tools/xytheta_experiments/slope_check.py) 与导航进程分离。CMU 的[归档车辆实现](https://github.com/CQULzz/HT_Explo/blob/b97d0fad5d15c0c7c37cec0499312f74afe6dd1d/docs/results/ht_tare_waypoint_10min_2026-10-20/frozen_external_sources/07_vehicleSimulator.cpp#L424-L510) 按速度更新位置并设置模型位姿，无法独立检验轮地牵引和打滑。标准坡面世界只提供地形。后续需经授权的独立轮地动力学模型、碰撞及真实位姿输出，禁止用 CMU 的积分里程计充当通过标签。

- +X 上坡，15°、20°、25°、30°，实际车头 0° 或 180°。每个坡度、车头、重复编号为一对，均从坡面中心静止复位，前进和倒车独立采集，各 4 次。共 32 对、64 条轨迹。另一朝向前进可作对照。固定摩擦、载荷、轮胎与速度幅值，建议 0.25 m/s。每条轨迹的地面投影初始位置在原点 0.05 m 内，每对初始三维位置差不超过 0.05 m、各姿态差不超过 2°。
- 按 `slopes.json` 的 `header` 列顺序写 CSV。来源为 `DYNAMIC_SIMULATION`，构造算例仅用 `SYNTHETIC_CONSTRUCTED`。角度字段以 `_deg` 或 `_rad` 为准。时间从 0 开始，建议 10 Hz 以上，间隔不得超过 0.51 s。位置取世界系车体中心，俯仰按绕 Y 轴右手定则，`collision` 为非地面碰撞标记 0 或 1。
- 在 12 s 内沿规定符号的水平投影达到 2 m 算通过。判定时检查非地面碰撞、横移超过 0.3 m、偏航超过 15°、横滚超过 30°、俯仰超过 45°、相对理想坡面高度偏差超过 0.15 m。动力学轨迹决定结果，随后才查[既有坡面分数](slope_scores.csv)，按坡度和动作分别统计车头、相反朝向、两者均过 0.5 三种规则的误放行和漏放行。没有分母用 null，丢失配对或截断输入拒收。

有独立轨迹后，在协作仓运行以下离线命令。全矩阵退出 0，缺整对时输出缺项并退出 2。验证器不会启动动力学采集器、控制器或发布指令。

```bash
python3 "$EXP/slope_check.py" --traces "$TRACE_CSV" --scores research/slope_scores.csv
```
