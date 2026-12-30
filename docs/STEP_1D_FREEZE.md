# 第四章动态实验场冻结规范

本次冻结范围为 Bookstore S0，配对种子 401003。Corridor 尚未通过同版礼让复验。场景采用 configs/step1d/bookstore.sdf，SHA-256 为 b8c3be13ec2ebf97e01ed277fb79ca42bb264ae94087126709e202b44f7db0ce。核对 docs/STEP1D.sha256、docs/sources.json 与本地部署清单后才能复用。历史清单仅对应历史快照。

## 行为和身份
- 两个 30 kg 圆柱直径 0.40 m、高 1.60 m。沿书架 (-4.25,1.55) 至 (-0.50,1.55)，交叉口 (1,-4) 至 (1,1)。滑动关节硬限位分别为 [0,3.75]、[0,5] m，速度上限 0.60 m/s，effort 上限 1e6 N。
- scenes/motion.py 按世界真值与仿真时间控制。CH4_MOTION=intermittent 每个单程在中点驻足 4 s，continuous 取消驻足。两模式均在机器人位于运动前方且中心距小于 0.85 m 时停步，解除后恢复，持续 2.5 s 则换向并在 0.5 s 内线性加速。二者均不得干预机器人控制。
- 统一实时 SLAM、原始 /scan、J-DA、66cbe86 M3、本地 voxel_layer。403001 使用原始全局层，403002 使用 M3_static_global.yaml。两局均完成探索并首次返航。控制不同可改变相遇时序，单次配对不支持显著性结论。

## 证据与验收
- 实际接触话题为 /world/default/model/ch4_{n}/link/body/sensor/contact_{n}/contact，n 取 aisle、cross。按秒核查 gz.msgs.Contacts 双端匹配，contacts.jsonl 保存事件，contact_health.jsonl 保存拓扑心跳。心跳不代表碰撞事件；缺链不可判零接触。
- step1d/review.py 将圆柱圆心转入机器人坐标，计算车体、轮、前置传感器等 URDF 碰撞投影的最小距离减半径，负值标红。TF 估计与插值世界真值独立核对。403001 / 403002 最小间隙 0.4745 / 0.1569 m，最大定位误差 0.1056 / 0.1321 m。受采样频率与二维投影限制。
- 用 5 cm 静态参考自由格度量已扫掠且当前距圆柱中心大于 0.25 m 的已知区域，值 100 的占比为疑似 GCR。三层独立计算；不把膨胀格或无观测区域计作残影。末帧取返航结束前最后合格样本。通道宽度为固定截面最长连续非致命区段。
- 本地 runs/step1d_calib/complete.zip 摘要 125e908ef939f7064a3090c1dda8330e3a3f34fe77db6cb36421b55d07951d0c。原件、模型、部署二进制均不入库。单独克隆不能直接运行，须在第四章本地恢复匹配的模型与 runs/step1b_deploy 资产后校验。禁止覆盖历史编号。
