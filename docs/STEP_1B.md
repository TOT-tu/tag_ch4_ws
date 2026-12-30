# Step 1B 动态基线
验收矩阵（初始 NOT_RUN）。check：受控镜像、图形、资产摘要、四关节限位与地图副本。probe：无 Start，SLAM 与 Nav2 双轮 ACTIVE、J-DA/M3 参数、世界真值、实际往返至少两次、逐体激光命中、三图分流、清理，任一缺失 HOLD。batch：只允许两 probe 通过后各槽位一次 Start；仅已核实冷启动且从未发送、全清空后可恢复三次。按目标与阶段保留终态、轨迹、接触和规划事件，离线分层核查，ZIP 解压回读。

## 400001 Corridor HOLD
原指纹见 STEP1B.400001.sha256。check PASS，layers 在启动 motion 之前因 ROS Time 无 nsec 异常退出，导致 CLEANUP_FAILED。START_ATTEMPT 0，commands 0，未生成 actions.json。8 组 empty=true，layers 返回 1，其余 0，容器已移除。23 帧世界位姿不足以证明动态往返。扫描和三层地图均无有效记录。55 文件 SHA-256 与独立 ZIP 解压逐项回读 PASS。
修复后镜像内 LaserScan、OccupancyGrid、Pose_V、Contacts 时间戳均实测返回 7123456789 ns。新指纹 check 和两场景 probe 待执行。批量探索 NOT_RUN。批后分层评价模块尚未接通。未做冷启动自动重试。
