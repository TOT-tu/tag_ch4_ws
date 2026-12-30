# 第四章｜动态环境去残影 2D 建图与鲁棒探索

## 工作区与冻结边界

仅在 /home/robot/tag_ch4_ws 工作。原章仓库、部署、镜像和历史证据禁止写入，禁止跨仓 import、软链接和挂载。本仓 frozen/ 与 src/tag_ch3_mppi_critics/ 为只读资产，来源及 SHA-256 见 docs/sources.json。Git 检出后须重新检查内容和只读权限。冻结基线为第二章 J-DA 与第三章 66cbe86 双插件（进展 4.0、空间 1.0），不得修改其源码、配置、权重、预算或控制链。保留 MPPI 12.5 Hz、700×30、0.08 s、vx_min=0、八项原生 Critic、死区、膨胀和容差。后续 /scan_static 仅送 slam_toolbox，Nav2 local_costmap 与安全链保留原始 /scan；原始对照两路均用 /scan。按实测订阅与回读验收。

## 构建与恢复

宿主和容器均强制 CMAKE_BUILD_PARALLEL_LEVEL=2、MAKEFLAGS=-j2、colcon --executor sequential，直接 CMake 用 cmake --build <dir> --parallel 2，禁止并行多套构建。独立断网编译容器 --network none --pull=never --read-only --tmpfs /tmp，源码只读，输出仅写本仓隔离构建目录。编译与运行容器分离，不安装依赖、不覆盖镜像。优先原生 ROS 2、Nav2、Gazebo 接口，不改上游，不拦截控制指令。

阶段、运行编号、启动、动作与恢复预算需明确授权。可逆技术错误每项最多三次有依据修复，禁止换号重置。发车前恢复须另有预算、Start 未发送、零动作且容器与进程组清空。已 Start 的正式样本不补跑。状态不明、数据异常或清理残留立即 HOLD，保留原件。科研失败照实记入分母。

## §0.13 长期实验规范

G0–G3 核对授权、身份唯一、磁盘、镜像、只读部署、UID、桌面认证与图形预检。G4–G5 使用持久 GetState，核对 SLAM 和导航节点 ACTIVE、扫描时间与来源、TF、时钟、控制源、参数、世界、种子、动态体往返和碰撞。禁止 CLI 轮询替代准入。G6–G8 记录动作 UUID、终态、清理、参数回读和归档。
批量实验后台串行。启动后留在当前回合，以单条轻量 shell 循环每 180 s 静默只读检查 PID 与 batch_status.json，直至 COMPLETE、HOLD 或异常消失后汇报。每局 Start 前启用连续 10 Hz map→odom→base_footprint TF 旁路，保留 world_start_pose、alignment.json、目标和阶段锚点、末图、动态物体轨迹。TF 定位估计与 Gazebo 世界真值分列，禁止用里程计冒充真值。批后自动核对参数、完整性、终态、进程组和容器；生成 SHA-256 清单与独立 ZIP，实际解压逐文件回读。

## 验收与交付

先建立入口、输入、断言和证据矩阵。任务分 IN_PROGRESS、COMPLETE、BLOCKED、INCOMPLETE；验收分 PASS、FAIL、NOT_RUN、NOT_IMPLEMENTED、BLOCKED。静态检查或 Mock 不代替实测。仅按当轮授权 commit/push，不使用第二章交付技能，不提交 runs/、凭据、大日志、构建产物及未经许可的第三方资源。
