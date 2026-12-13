# CMU AEDE Humble 仿真进程退出修复

仅用于本机 O5 诊断。基于同一份 CMU AEDE 四个节点，逐个用原工作区 CMake 生成的 flags.make 和 link.txt 重建。各包 share 链接至原安装，车辆、雷达、地形参数、启动顺序、仿真步长和运动循环均沿用已有配置。原安装目录未写入。启动脚本仅在既有仿真进程内前置四个包的 AMENT_PREFIX_PATH，域编号、回环限制和速度主题隔离不变。

原日志记录停测后 terrainAnalysis 和 terrainAnalysisExt 在上下文已关闭时创建 guard condition，vehicleSimulator 和 sensorScanGeneration 也发生退出异常。后两者的析构问题是根据全局 ROS 对象生命周期提出的假设，尚无堆栈定论。

- 信号处理函数仅写入无锁原子标志。三个轮询节点在原循环边界检查该标志。sensorScanGeneration 用相同的单线程执行器，每次等待最多 100 ms，有消息可立即处理，便于无消息时响应退出信号。
- 主线程结束回调后释放全局发布器及 TF 广播器，离开作用域销毁局部对象，再调用 rclcpp::shutdown()。没有更改节点返回值或捕获、忽略异常。
- 将存档脚本 `build_sim_shutdown.py` 放到单独实验目录的 `clean` 子目录中，显式设置 `AEDE_INSTALL` 指向包含 `build_ws` 的原安装根目录。运行 `python3 -B build_sim_shutdown.py`  生成 shutdown.patch、构建命令、二进制与 manifest.json。源数据来自同级目录旁的 cmu_loop_OoHoLKUD/sim 和本机 tare_tunnel_top1_top2/build_ws，并依赖原构建目录和相同环境。bash verify.sh 只检查包前缀、文件哈希和 ELF 依赖。
- 记录每次测试的 sim.log。检查每个节点有无 process has died、退出信号升级或抛出异常，并查找对应的 process has finished cleanly。launch 父进程返回 0 单独不足以证明子进程正常退出。

仿真收尾副本先后用于原版对照、预热对照和 600 秒自主闭环，三轮均由五个子进程正常退出，未升级信号。生成脚本依赖本机历史工作区，存档版去掉了本机默认路径并增加目录检查。冻结清单记录实验时所用原件。
