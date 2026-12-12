# 未知起伏地形无人车探索｜可用开源仿真环境调研与选型建议

针对本课题 **“八方向可通过性 $T(x, y, \theta)$ + 往返退路检查（M3）+ 遮挡缺口主动补观测（M4）+ 统一选点（M5）”** 的特点，仿真环境必须同时满足三个条件：
1. **有真实三维地形起伏（坡面、沟壑、土丘遮挡、断坎）**——平地迷宫里八方向分数全为 `1.0`，无法体现方向各向异性（顺坡可通 vs. 横切陡坡/转向中间朝向不可通）；
2. **支持 3D 激光雷达点云实时遮挡与高程建图**；
3. **具备真实车体物理碰撞与前进/倒车动力学**（能够独立检验地图判定的倒车退路在物理引擎中是否真能退回）。

---

## 一、论文与开源社区中最匹配的 4 套仿真资源

| 环境 / 来源论文 | 开源仓库地址 | 地形特点与优势 | 与现有 `8dNav (HT_Explo)` 兼容方式 |
|---|---|---|---|
| **1. CMU AEDE 探索基准环境**（TARE 原作者团队） | https://github.com/HongbiaoZ/autonomous_exploration_development_environment | 含 `forest`（林地起伏坡）、`campus`、`tunnel`、`garage`、`indoor` 5 大标准场景，探索领域审稿人公认基准 | **零改造成本**：`8dNav/tools/ht_cupy_bridge/cmu_sim.launch.py` 与 `cmu_vehicle_downward.launch.py` **已现成适配 ROS 2 + Gazebo 及下视雷达 SDF** |
| **2. LRAE 起伏地形探索场景**（IEEE RA-L 2024，南开团队） | https://github.com/NKU-MobFly-Robotics/LRAE | 专为**未知起伏地形地面机器人自主探索**设计，提供 **4 套不同尺度与坡度起伏的连续非结构化地形（Scene 1～4）** | 原工程为 ROS 1，**无需移植其代码**，直接提取其 Gazebo 地形 `.dae` / `.world` 网格加载进 `8dNav` 现有 ROS 2 Gazebo 底座即可 |
| **3. Uneven_Planner & PUTN 崎岖地形库**（浙大 FAST-Lab / 清华 IROS 2022 / ICRA 2024 `gp-navigation`） | - https://github.com/ZJU-FAST-Lab/uneven_planner<br>- https://github.com/jianzhuozhuTHU/putn<br>- https://github.com/abeleinin/gp-navigation | 含 **`hill`（丘陵陡坡）、`volcano`（火山口环形坡肩，天然带视线遮挡与强横坡方向差异）、`desert`（沙丘沟壑）** 等经典三维地形 | 同样**只提取三维 `.dae` / 高度图网格资产**放入现有 ROS 2 Gazebo，最能拉开八方向 $T(x,y,\theta)$ 与无方向方法的差距 |
| **4. DARPA SubT 洞穴/矿道场景库（`terra-incognita`）** | https://github.com/ygd551/terra-incognita | 打包了 **35 套 DARPA SubT 地下洞穴/矿道/隧道场景**，且已集成 ROS 2 Humble + 高程建图 + TARE | 原仓基于 Isaac Sim（对显卡要求高），可提取其转换前的 **SubT Gazebo SDF 洞穴地形**用于复杂拐角遮挡测试 |

---

## 二、推荐本课题采用的“两层仿真组合方案”（待授权仿真阶段使用）

为了避免把精力浪费在移植别人老旧的 ROS 1 代码上，建议直接**以 `8dNav` 现有的 ROS 2 + Gazebo 仿真底座为唯一运行容器**，只导入地形模型：

1. **第一层：公开论文大场景基准（验证整体覆盖率与探索效率）**
   - 直接使用 `8dNav` 已跑通的 **CMU `forest` / `campus`**，外加从 **`LRAE`（Scene 1～4）** 和 **`Uneven_Planner`（`hill` / `volcano`）** 提取的三维起伏 `.dae` 地形网格。
   - 作用：在公开论文地形上对比原版 TARE 与本方法的时间-覆盖面积曲线、受困率与返航率，审稿说服力强。
2. **第二层：受控成对山沟弯道机理场景（验证 M3→M4→M5 核心创新点）**
   - 用 Python 脚本参数化生成高度图（导出标准 Gazebo `.dae` / Heightmap SDF），构造总体设计要求的**三组入口外观完全一致的山沟弯道**（① 弯道后缓坡连通、② 弯道后断坎阻断、③ 持续遮挡 / 入口转向横坡受阻）+ **一组 `15°～30°` 标准斜坡**（专门独立测试同一位姿下的前进 vs. 倒车物理通过率）。
   - 作用：干净剥离干扰变量，定量证明“方向连通性驱动的主动补观测”为什么能多解锁新区域、少做无效补扫。

> **状态说明**：当前阶段未启动任何仿真器；上述调研结论与选型留存于协作仓，供 `T8` 编写仿真实验配置包及后续获得用户明确仿真授权后执行。
