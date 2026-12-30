# 第四章 Step 1A · 隔离与动态场景

仅做静态准备，未启动 Gazebo server、仿真行驶、导航或探索。未构建插件、安装依赖或推送。冻结文件身份见 sources.json。第三章 Git 快照 6b78830；V5 联合快照位于当时未跟踪的 runs/，其文件按原 SHA256SUMS 核对，不能用 Git SHA 代替。J-DA 实际采用 release.json 中的 shared_parameters 和 online 参数，候选 4、视距 4、单轮 16、单局 450、DA 方向改善门控开启；不要误用 O12 的 DP 字段。基线控制器建议固定 M3（进展 4.0，空间 1.0）。未复制整个部署或运行原件。

## 只读环境

镜像 sha256:8a4fb7bc31bc7ea81893e34e5d979acd02bf8f220ed95f17c56500242c2a1e59。容器均 --network none --pull=never --read-only --tmpfs /tmp，场景检查只挂本仓 :ro。Jazzy、Nav2 MPPI 1.3.13、slam_toolbox 2.8.5、Gazebo Sim 8.15.0、SDFormat 14.9.0。benchmark 的 navigation_with_slam.launch.py 引入 online_async_launch.py，async_slam_toolbox_node 为 LifecycleNode，autostart=true、use_lifecycle_manager=false 时 launch 请求 configure 后 activate。实际 ACTIVE 未测。laser_filters 包与头文件未发现。laser_geometry 2.7.2、LaserScan、tf2_ros、rclcpp、slam_toolbox、System.hh、Link.hh、Model.hh、JointVelocityCmd.hh、GpuLidarSensor.hh 可见。JointController 运行库存在，未找到其同名公开头文件，未做编译链接验证。

原始 scan 经 gz_bridge 送 ROS，slam_toolbox_mapping.yaml 与 M3 局部/全局障碍源使用 /scan。后续只给建图节点独立改源，原始基线不生成 /scan_static。原始全局代价图也可能留下动态障碍，必须单独核对 SLAM 栅格、全局/局部 costmap，不能将规划失败直接归因于建图。

## 场景及验收矩阵

- scenes/build.py 从完整静态 world 插入模型，保留相邻模型目录。资源路径同时设置 SDF_PATH 与 GZ_SIM_RESOURCE_PATH，指向本仓 frozen/worlds/bookstore/models。独立 gz sdf 工具只设置后者时曾找不到 model://，补充前者后两图均 Valid。勿重跑生成器覆盖已签场景。
- 每个模型为 world 约束的 prismatic 直线关节，原生 JointController，实体与不透明 visual 同形同位，半径 0.20 m、高 1.60 m、z 覆盖 0.02–1.62 m。gpu_lidar 依赖渲染几何；安装在 base_link 上方 0.15 m，720 束、20 Hz、0.05–10 m。10 m 内无遮挡时圆柱角宽至少约 2.29°，大于约 0.5° 束距。碰撞与传感器实测均 NOT_RUN。
- routes.json 记录端点、名义周期与余量。固定栅格扫掠下界扣除半径和半格对角；出生余量扣除机器人外接圆和圆柱半径。两轨迹互不相交。换向离线验证 PASS。未实测接触、速度跟踪或物理限位。
- **SDF 单独打开时障碍物静止**。在同一 Gazebo 分区、同一场景中启动 scenes/motion.py，等待两关节订阅匹配后按 /world/<world>/clock 每约 20 ms 仿真时间发布速度方向，记录 SCENE_CLOCK_START_NS。无 ROS 控制或去残影逻辑。实际换向时间受仿真步进和传输延迟影响。通道丢失、超时或时钟重置须停批。后续先无车验证至少两整周期，再在静止机器人可见区域验证 /scan，分开记录有遮挡与无遮挡样本。
- 原样保留的第三章 lifecycle_gate_result.py 与 evidence.py 面向 AMCL 与静态地图。Step 1B 须在本仓新入口中切换到实时 SLAM、持久核验 /slam_toolbox 与导航节点；禁止等 /amcl 或用固定图作在线地图。冻结脚本只读参考。

## Step 1B 预案（未授权，三局入口待接入）

建议 Corridor C0、C1 与 Bookstore S0，各一局，预登记种子 401001–401003。两局窄门两侧起点和一局书架交叉路口，均为 J-DA + M3 原始 /scan 对照。先补全本仓独立部署、图形预检、关节随动与激光可见性门禁、清理和证据链。不得跨仓加载。三局仅检验可复现性，不能预设一定堵门。记录动态体实际离开时刻、再次无遮挡观测后占据残留、恢复自由时间、门口有效宽度和规划结果。无有效观测单列。

已有离线自检（仓库根目录）：

```bash
sha256sum --quiet -c docs/STEP1A.sha256
```

场景驱动子命令（未来运行容器内，工作目录为第四章根，已 source Jazzy，按场景二选一）：

```bash
python3 -B scenes/motion.py corridor
python3 -B scenes/motion.py bookstore
```

计划中的统一入口命令（尚未实现，不能直接启动）：

```bash
python3 -B scripts/step1b.py check
python3 -B scripts/step1b.py probe --scenes corridor bookstore
python3 -B scripts/step1b.py batch --plan configs/step1b_raw.yaml --authorized
```
