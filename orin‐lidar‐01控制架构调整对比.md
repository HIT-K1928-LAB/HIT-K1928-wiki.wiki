<font style="color:#666666;">FAST LIVO2外部定位->PX4 EKF2 融合->PX4 原生 MPC </font>

<font style="color:#666666;"></font>

# 结论与适用范围
**结论：**当前飞机应保留 **PX4 原生位置控制架构**。**FAST-LIVO2 **负责输出飞控 IMU 机体位姿、速度和姿态，**PX4 EKF2** 负责统一融合，**PX4 MPC** 负责位置和速度闭环；Orin 侧不再使用 PX4Ctrl 直接计算姿态与推力。EGO-Planner 等上层规划器只向 PX4 提供位置、速度和加速度期望。

迁移后的主要收益不是简单地更换一组 PID，而是**缩短控制闭环**、**统一估计状态**和**时间基准**，并把限幅、模式管理、失效保护和内外环协调**交还给 PX4**。当前实飞已经验证 Position 模式定点、OFFBOARD 悬停、连续圆周飞行、egoplanner外部轨迹规划器，动态表现稳定。

本文记录两种架构的数据流、控制边界、已调整参数、实测曲线和后续调参顺序。曲线来自不同日期和电池条件，不构成严格的同条件 A B 基准；它们用于说明控制特征及迁移后的总体改善。



**目的：**

1. 消除 **ROS 外环**对消息抖动、速度噪声和 D 项放大的敏感性。
2. 让 PX4 使用与姿态内环一致的状态估计、限幅和实时调度。
3. 让 Position 模式和 OFFBOARD 模式**共用同一套原生位置控制器**。
4. 为 EGO-Planner 提供稳定的标准位置、速度和加速度指令入口。
5. 在规划器停止、指令超时或模式退出时仍可由 PX4 保持位置或由飞手接管。



**架构调整前后控制层级对比：**

| 层级 | 调整前 | 调整后 |
| --- | --- | --- |
| 定位 | <font style="color:black;">FAST-LIVO2输出ROS里程计</font> | <font style="color:black;">FAST-LIVO2输出机体ODOMETRY并送入PX4 EKF2</font> |
| <font style="color:black;">位置与速度外环</font> | <font style="color:black;">PX4Ctrl 在 Orin 上计算</font> | <font style="color:black;">PX4 MPC 在飞控上计算</font> |
| <font style="color:black;">姿态与角速度内环</font> | <font style="color:black;">PX4</font> | <font style="color:black;">PX4</font> |
| <font style="color:black;">规划接口</font> | <font style="color:black;">进入 PX4Ctrl 的 cmd 控制</font> | <font style="color:black;">经安全桥接进入 PX4 OFFBOARD 本地期望</font> |




**之前的架构：**

PX4Ctrl 同时承担状态机、自动起降、遥控速度模式、位置与速度 PID、几何姿态解算、推力模型和电池补偿。其最终输出是**姿态与归一化推力**，而 PX4 只继续执行**姿态与角速度内环**。

主要数据流如下：

1. FAST-LIVO2 通过 /LIVO2/imu_propagate 提供位置、速度和机体姿态。
2. PX4Ctrl 读取里程计、遥控器、飞控 IMU、电池和状态消息。
3. 位置误差和速度误差经 Kp Ki Kd 形成期望加速度。
4. 几何姿态解算把期望加速度转换成 roll pitch yaw 和推力。
5. 通过 /mavros/setpoint_raw/attitude 发送至 PX4 姿态与角速度内环。

**之前架构的问题：**

+ FAST-LIVO2 **速度**在悬停时存在厘米每秒量级的噪声，速度 D 项会把噪声转成姿态修正。
+ ROS 回调、网络传输和 200 Hz 控制循环不完全同相，消息时间戳与到达时间不均匀会形成附加相位延迟。
+ 推力模型、电压补偿、位置积分、速度滤波和 PX4 内环同时影响最终响应，**调参耦合较强**。
+ 外环和飞控内环处于**不同计算机与时间基准**，饱和和抗积分饱和难以做到全链路一致。
+ 摇杆回中、速度停止和位置捕获逻辑需要在 ROS 侧额外维护。

![画板](https://cdn.nlark.com/yuque/0/2026/jpeg/8427069/1790041207142-e198ebb0-2d3e-41b4-884a-31c2acd40161.jpeg)

**现在的架构：**

FAST-LIVO2 先使用雷达 IMU 到飞控 IMU 的标定外参，把状态**转换到飞机机体系**，再通过 /mavros/odometry/out 发送 ODOMETRY。MAVROS 完成 ROS ENU FLU 与 PX4 NED FRD 的标准坐标转换，PX4 EKF2 融合位置、速度和姿态，原生 MPC 使用融合后的本地状态完成位置与速度闭环。

在 Position 模式中，遥控器由 PX4 直接生成位置和速度期望。在 OFFBOARD 模式中，规划器通过安全桥接提供本地位置、速度、加速度、yaw 和 yaw rate 期望。两种模式使用相同的 EKF2 状态和 MPC 控制器，因此模式切换时**控制结构不变**。

| **<font style="color:rgb(255,255,255);">环节</font>** | **<font style="color:rgb(255,255,255);">输入</font>** | **<font style="color:rgb(255,255,255);">输出</font>** | **<font style="color:rgb(255,255,255);">运行位置</font>** |
| :---: | --- | --- | --- |
| <font style="color:rgb(0,0,0);">FAST-LIVO2</font> | <font style="color:rgb(0,0,0);">MID360 IMU 点云 D455</font> | <font style="color:rgb(0,0,0);">机体位姿</font><font style="color:rgb(0,0,0);">速度</font><font style="color:rgb(0,0,0);">协方差</font> | <font style="color:rgb(0,0,0);">Orin</font> |
| <font style="color:rgb(0,0,0);">MAVROS</font> | <font style="color:rgb(0,0,0);">ROS ODOMETRY</font> | <font style="color:rgb(0,0,0);">MAVLink ODOMETRY</font> | <font style="color:rgb(0,0,0);">Orin</font> |
| <font style="color:rgb(0,0,0);">EKF2</font> | <font style="color:rgb(0,0,0);">外部视觉和飞控</font><font style="color:rgb(0,0,0);"> IMU</font> | <font style="color:rgb(0,0,0);">PX4 本地状态</font> | <font style="color:rgb(0,0,0);">飞控</font> |
| <font style="color:rgb(0,0,0);">MPC</font> | <font style="color:rgb(0,0,0);">位置速度加速度期望</font> | <font style="color:rgb(0,0,0);">姿态与推力期望</font> | <font style="color:rgb(0,0,0);">飞控</font> |
| <font style="color:rgb(0,0,0);">姿态与角速度内环</font> | <font style="color:rgb(0,0,0);">姿态与推力期望</font> | <font style="color:rgb(0,0,0);">电机控制量</font> | <font style="color:rgb(0,0,0);">飞控</font> |


![画板](https://cdn.nlark.com/yuque/0/2026/jpeg/8427069/1790041876704-2fb9e0dd-28c3-4c82-9750-def2d641b8c5.jpeg)



# 架构对比
| **<font style="color:rgb(255,255,255);">比较项</font>** | **<font style="color:rgb(255,255,255);">PX4Ctrl 方案</font>** | **<font style="color:rgb(255,255,255);">PX4 原生方案</font>** | **<font style="color:rgb(255,255,255);">迁移收益</font>** |
| :---: | --- | --- | --- |
| <font style="color:rgb(0,0,0);">状态估计</font> | <font style="color:rgb(0,0,0);">ROS 里程计直接进入控制器</font> | <font style="color:rgb(0,0,0);">EKF2 融合后统一提供状态</font> | <font style="color:rgb(0,0,0);">状态、协方差和有效性由飞控统一管理</font> |
| <font style="color:rgb(0,0,0);">位置控制周期</font> | <font style="color:rgb(0,0,0);">受</font><font style="color:rgb(0,0,0);"> ROS 调度与消息到达影响</font> | <font style="color:rgb(0,0,0);">运行在</font><font style="color:rgb(0,0,0);"> PX4 实时控制周期</font> | <font style="color:rgb(0,0,0);">延迟和周期抖动更可控</font> |
| <font style="color:rgb(0,0,0);">速度噪声</font> | <font style="color:rgb(0,0,0);">直接进入</font><font style="color:rgb(0,0,0);"> Kd，需额外低通</font> | <font style="color:rgb(0,0,0);">由</font><font style="color:rgb(0,0,0);"> EKF2 和 MPC 统一处理</font> | <font style="color:rgb(0,0,0);">降低高频姿态修正</font> |
| <font style="color:rgb(0,0,0);">推力处理</font> | <font style="color:rgb(0,0,0);">自定义电压模型与在线估计</font> | <font style="color:rgb(0,0,0);">PX4 悬停推力和原生控制</font> | <font style="color:rgb(0,0,0);">参数更少，控制链更一致</font> |
| <font style="color:rgb(0,0,0);">饱和与积分</font> | <font style="color:rgb(0,0,0);">ROS 外环和 PX4 内环分离</font> | <font style="color:rgb(0,0,0);">MPC 内统一限幅与抗饱和</font> | <font style="color:rgb(0,0,0);">减少积分积累和恢复振荡</font> |
| <font style="color:rgb(0,0,0);">模式与失效保护</font> | <font style="color:rgb(0,0,0);">PX4Ctrl FSM 自行管理</font> | <font style="color:rgb(0,0,0);">PX4 Position OFFBOARD 和 failsafe</font> | <font style="color:rgb(0,0,0);">飞手接管路径更直接</font> |
| <font style="color:rgb(0,0,0);">规划器接入</font> | <font style="color:rgb(0,0,0);">规划器依赖</font><font style="color:rgb(0,0,0);"> PX4Ctrl</font> | <font style="color:rgb(0,0,0);">标准本地</font><font style="color:rgb(0,0,0);"> setpoint 接入 MPC</font> | <font style="color:rgb(0,0,0);">EGO-Planner 接口更清晰</font> |
| <font style="color:rgb(0,0,0);">维护成本</font> | <font style="color:rgb(0,0,0);">控制器、推力模型和飞控均需调</font> | <font style="color:rgb(0,0,0);">重点调整</font><font style="color:rgb(0,0,0);"> EKF2 与 MPC</font> | <font style="color:rgb(0,0,0);">减少重复控制逻辑</font> |




## 表现上的优点
+ 悬停姿态修正幅度降低，飞行中不再出现明显的高频来回纠正。
+ Position 模式、OFFBOARD 悬停和圆周轨迹共用 PX4 MPC，动态响应连续。
+ 位置指令丢失时，桥接节点可以锁存当前位置，PX4 继续执行原生定点。
+ 规划器不需要知道电机推力、机体质量、电压曲线或姿态内环参数。
+ 后续更换 EGO-Planner 或其他规划器时，只需保持本地轨迹期望接口一致。



# 实测曲线日志对比
## 调整架构前**<font style="color:rgb(0,0,0);">PX4Ctrl AUTO HOVER</font>**
<!-- 这是一张图片，ocr 内容为： -->
![rosbag 中连续约 35 秒 AUTO_HOVER 的位置误差 速度 姿态误差和推力](https://cdn.nlark.com/yuque/0/2026/png/8427069/1790042349394-ae91e8ea-fd34-4e5a-909c-9654d7a29668.png)



<font style="color:rgb(0,0,0);">该片段来自 hover_voltage_20260919_222405.bag。X 方向存在较明显的低频偏差恢复过程；三轴速度在零附近持续变化，姿态误差曲线中可见由速度和位置反馈触发的连续修正。</font>

<font style="color:rgb(0,0,0);"></font>

## <font style="color:rgb(0,0,0);">调整架构后</font>**<font style="color:rgb(0,0,0);">PX4原生Position控制</font>**
<!-- 这是一张图片，ocr 内容为： -->
![最新 ULog 中约 45 秒 Position 悬停的误差 速度 姿态误差和推力](https://cdn.nlark.com/yuque/0/2026/png/8427069/1790042446038-6e63dd78-9e24-42da-9fbe-99a67d933041.png)

<font style="color:rgb(0,0,0);">该片段来自 2026-09-21_08_31_32.ulg。位置误差仍存在低频变化，但垂向误差和速度明显收敛；姿态误差多数时间保持在较小范围，推力期望稳定在约 0.44。虚线为 PX4 内部速度期望，实线为融合后的本地速度。</font>

<font style="color:rgb(0,0,0);"></font>

## <font style="color:rgb(0,0,0);">量化指标对比</font>
| **<font style="color:rgb(255,255,255);">指标</font>** | **<font style="color:rgb(255,255,255);">PX4Ctrl</font>** | **<font style="color:rgb(255,255,255);">PX4 原生</font>** | **<font style="color:rgb(255,255,255);">相对变化</font>** |
| :---: | --- | --- | --- |
| <font style="color:rgb(0,0,0);">X 位置误差 RMS cm</font> | <font style="color:rgb(0,0,0);">4.86</font> | <font style="color:rgb(0,0,0);">1.79</font> | <font style="color:rgb(0,0,0);">+63%</font> |
| <font style="color:rgb(0,0,0);">Y 位置误差 RMS cm</font> | <font style="color:rgb(0,0,0);">1.42</font> | <font style="color:rgb(0,0,0);">1.92</font> | <font style="color:rgb(0,0,0);">-36%</font> |
| <font style="color:rgb(0,0,0);">Z 位置误差 RMS cm</font> | <font style="color:rgb(0,0,0);">1.30</font> | <font style="color:rgb(0,0,0);">0.58</font> | <font style="color:rgb(0,0,0);">+56%</font> |
| <font style="color:rgb(0,0,0);">X 速度 RMS cm s</font> | <font style="color:rgb(0,0,0);">2.35</font> | <font style="color:rgb(0,0,0);">1.58</font> | <font style="color:rgb(0,0,0);">+33%</font> |
| <font style="color:rgb(0,0,0);">Y 速度 RMS cm s</font> | <font style="color:rgb(0,0,0);">2.46</font> | <font style="color:rgb(0,0,0);">1.58</font> | <font style="color:rgb(0,0,0);">+36%</font> |
| <font style="color:rgb(0,0,0);">Z 速度 RMS cm s</font> | <font style="color:rgb(0,0,0);">2.89</font> | <font style="color:rgb(0,0,0);">0.80</font> | <font style="color:rgb(0,0,0);">+72%</font> |
| <font style="color:rgb(0,0,0);">Roll 姿态误差 RMS deg</font> | <font style="color:rgb(0,0,0);">0.581</font> | <font style="color:rgb(0,0,0);">0.165</font> | <font style="color:rgb(0,0,0);">+72%</font> |
| <font style="color:rgb(0,0,0);">Pitch 姿态误差 RMS deg</font> | <font style="color:rgb(0,0,0);">0.515</font> | <font style="color:rgb(0,0,0);">0.231</font> | <font style="color:rgb(0,0,0);">+55%</font> |


**结果解读：**迁移后 X 位置误差、Z 位置误差、三轴速度和姿态误差在所选片段中整体下降，其中 Z 速度 RMS 从约 2.89 cm/s 降至约 0.80 cm/s。Y 位置误差 RMS 略有增加，且峰峰值受到低频运动和两个测试片段不同初始条件影响，说明当前剩余问题主要是低频位置估计和外部视觉融合，而不是姿态内环高频不稳定。



# 架构调整前后参数对比
## 调整前
<font style="color:rgb(0,0,0);">这些参数保留在 ctrl_param_fpv.yaml 中用于历史对照，但在当前 PX4 原生位置控制架构中不再参与位置外环。正常飞行时不要同时启动 px4ctrl_node。</font>

| **<font style="color:rgb(255,255,255);">参数组</font>** | **<font style="color:rgb(255,255,255);">当前记录值</font>** | **<font style="color:rgb(255,255,255);">作用</font>** |
| :---: | --- | --- |
| <font style="color:rgb(0,0,0);">控制频率</font> | <font style="color:rgb(0,0,0);">ctrl_freq_max 200 Hz</font> | <font style="color:rgb(0,0,0);">ROS 位置外环最大运行频率</font> |
| <font style="color:rgb(0,0,0);">质量与姿态解算</font> | <font style="color:rgb(0,0,0);">mass 1.32 kg </font><font style="color:rgb(0,0,0);"> </font><font style="color:rgb(0,0,0);">pose_solver 1</font> | <font style="color:rgb(0,0,0);">加速度到姿态推力的几何解算</font> |
| <font style="color:rgb(0,0,0);">位置</font><font style="color:rgb(0,0,0);"> P</font> | <font style="color:rgb(0,0,0);">Kp 3.5 3.5 4.0</font> | <font style="color:rgb(0,0,0);">位置误差到期望速度或加速度</font> |
| <font style="color:rgb(0,0,0);">位置</font><font style="color:rgb(0,0,0);"> I</font> | <font style="color:rgb(0,0,0);">Ki 0.15 0.15 0.0</font> | <font style="color:rgb(0,0,0);">消除水平稳态位置偏差</font> |
| <font style="color:rgb(0,0,0);">速度</font><font style="color:rgb(0,0,0);"> D</font> | <font style="color:rgb(0,0,0);">Kd 4.0 4.0 4.0</font> | <font style="color:rgb(0,0,0);">速度误差反馈</font><font style="color:rgb(0,0,0);">阻尼项</font> |
| <font style="color:rgb(0,0,0);">速度滤波</font> | <font style="color:rgb(0,0,0);">3.0 Hz</font> | <font style="color:rgb(0,0,0);">抑制</font><font style="color:rgb(0,0,0);"> FAST-LIVO2 速度噪声</font> |
| <font style="color:rgb(0,0,0);">手动速度</font> | <font style="color:rgb(0,0,0);">2.0 m/s </font><font style="color:rgb(0,0,0);"> </font><font style="color:rgb(0,0,0);">1.0 m/s2</font> | <font style="color:rgb(0,0,0);">遥控最大速度和加减速度</font> |
| <font style="color:rgb(0,0,0);">悬停捕获</font> | <font style="color:rgb(0,0,0);">0.08 m/s</font> | <font style="color:rgb(0,0,0);">回中停稳后捕获实际位置</font> |
| <font style="color:rgb(0,0,0);">电池补偿</font> | <font style="color:rgb(0,0,0);">20 V 时 0.4685 </font><font style="color:rgb(0,0,0);"> </font><font style="color:rgb(0,0,0);">指数 -1.1121</font> | <font style="color:rgb(0,0,0);">根据电池电压前馈悬停油门</font> |
| <font style="color:rgb(0,0,0);">在线推力估计</font> | <font style="color:rgb(0,0,0);">AUTO_HOVER 3 s 后启用</font> | <font style="color:rgb(0,0,0);">速度稳定时才允许</font><font style="color:rgb(0,0,0);"> RLS 更新</font> |


<font style="color:rgb(0,0,0);">这些补偿使 PX4Ctrl 方案能够飞行，但也增加了状态机、滤波、积分、油门估计与飞控内环之间的耦合。调整后不应继续通过修改这些增益来改善 Position 或 OFFBOARD 悬停。</font>

<font style="color:rgb(0,0,0);"></font>

## <font style="color:rgb(0,0,0);">调整后</font>
### FAST LIVO2机体输出
| **<font style="color:rgb(255,255,255);">参数</font>** | **<font style="color:rgb(255,255,255);">值</font>** | **<font style="color:rgb(255,255,255);">作用</font>** |
| :---: | --- | --- |
| <font style="color:rgb(0,0,0);">body_pose enabled</font> | <font style="color:rgb(0,0,0);">true</font> | <font style="color:rgb(0,0,0);">启用雷达</font><font style="color:rgb(0,0,0);"> IMU 到飞控 IMU 的刚体变换</font> |
| <font style="color:rgb(0,0,0);">zero_initial_position</font> | <font style="color:rgb(0,0,0);">true</font> | <font style="color:rgb(0,0,0);">启动时将飞控机体位置定义为局部原点</font> |
| <font style="color:rgb(0,0,0);">px4_external_odometry enabled</font> | <font style="color:rgb(0,0,0);">true</font> | <font style="color:rgb(0,0,0);">发布</font><font style="color:rgb(0,0,0);"> MAVROS ODOMETRY 输入</font> |
| <font style="color:rgb(0,0,0);">topic</font> | <font style="color:rgb(0,0,0);">/mavros/odometry/out</font> | <font style="color:rgb(0,0,0);">送入</font><font style="color:rgb(0,0,0);"> PX4 EKF2 的标准接口</font> |
| <font style="color:rgb(0,0,0);">rate_hz</font> | <font style="color:rgb(0,0,0);">0</font> | <font style="color:rgb(0,0,0);">每个新鲜</font><font style="color:rgb(0,0,0);"> IMU 传播状态均发布 约 80 到 100 Hz</font> |
| <font style="color:rgb(0,0,0);">position stddev</font> | <font style="color:rgb(0,0,0);">0.05 m</font> | <font style="color:rgb(0,0,0);">发送给</font><font style="color:rgb(0,0,0);"> EKF2 的位置不确定度</font> |
| <font style="color:rgb(0,0,0);">linear velocity stddev</font> | <font style="color:rgb(0,0,0);">0.10 m/s</font> | <font style="color:rgb(0,0,0);">发送给</font><font style="color:rgb(0,0,0);"> EKF2 的速度不确定度</font> |
| <font style="color:rgb(0,0,0);">orientation stddev</font> | <font style="color:rgb(0,0,0);">0.05 rad</font> | <font style="color:rgb(0,0,0);">发送给</font><font style="color:rgb(0,0,0);"> EKF2 的姿态不确定度</font> |


<font style="color:rgb(0,0,0);">外参使用 Kalibr 标定的 R_fcu_livox 和 t_fcu_livox。该变换确保 FAST-LIVO2 发布的是飞控 IMU 机体位姿，而不是倾斜安装的雷达 IMU 位姿。</font>

<font style="color:rgb(0,0,0);"></font>

### <font style="color:rgb(0,0,0);">PX4 EKF2 外部视觉融合</font>
| **<font style="color:rgb(255,255,255);">PX4 参数</font>** | **<font style="color:rgb(255,255,255);">最新</font>****<font style="color:rgb(255,255,255);"> ULog 值</font>** | **<font style="color:rgb(255,255,255);">作用</font>** |
| :---: | --- | --- |
| <font style="color:rgb(0,0,0);">EKF2_EV_CTRL</font> | <font style="color:rgb(0,0,0);">15</font> | <font style="color:rgb(0,0,0);">融合外部视觉水平位置</font><font style="color:rgb(0,0,0);">垂直位置</font><font style="color:rgb(0,0,0);">三维速度和</font><font style="color:rgb(0,0,0);"> yaw</font> |
| <font style="color:rgb(0,0,0);">EKF2_EVP_NOISE</font> | <font style="color:rgb(0,0,0);">0.05 m</font> | <font style="color:rgb(0,0,0);">外部视觉位置观测噪声</font> |
| <font style="color:rgb(0,0,0);">EKF2_EVV_NOISE</font> | <font style="color:rgb(0,0,0);">0.15 m/s</font> | <font style="color:rgb(0,0,0);">外部视觉速度观测噪声</font> |
| <font style="color:rgb(0,0,0);">EKF2_EVA_NOISE</font> | <font style="color:rgb(0,0,0);">0.05 rad</font> | <font style="color:rgb(0,0,0);">外部视觉姿态观测噪声</font> |
| <font style="color:rgb(0,0,0);">EKF2_EV_NOISE_MD</font> | <font style="color:rgb(0,0,0);">1</font> | <font style="color:rgb(0,0,0);">选择</font><font style="color:rgb(0,0,0);"> EVP EVV EVA 配置参数作为不确定度来源</font> |
| <font style="color:rgb(0,0,0);">EKF2_HGT_REF</font> | <font style="color:rgb(0,0,0);">3</font> | <font style="color:rgb(0,0,0);">以外部视觉作为高度参考</font> |
| <font style="color:rgb(0,0,0);">EKF2_OF_CTRL</font> | <font style="color:rgb(0,0,0);">0</font> | <font style="color:rgb(0,0,0);">不融合光流</font> |
| <font style="color:rgb(0,0,0);">EKF2_RNG_CTRL</font> | <font style="color:rgb(0,0,0);">0</font> | <font style="color:rgb(0,0,0);">不融合对地测距</font> |




### PX4 MPC 位置和速度参数
| **<font style="color:rgb(255,255,255);">PX4 参数</font>** | **<font style="color:rgb(255,255,255);">最新</font>****<font style="color:rgb(255,255,255);"> ULog 值</font>** | **<font style="color:rgb(255,255,255);">调整作用</font>** |
| :---: | --- | --- |
| <font style="color:rgb(0,0,0);">MPC_XY_P</font> | <font style="color:rgb(0,0,0);">0.95</font> | <font style="color:rgb(0,0,0);">水平位置误差到速度期望的比例</font> |
| <font style="color:rgb(0,0,0);">MPC_XY_VEL_P_ACC</font> | <font style="color:rgb(0,0,0);">2.40</font> | <font style="color:rgb(0,0,0);">水平速度误差到加速度期望的比例</font> |
| <font style="color:rgb(0,0,0);">MPC_XY_VEL_I_ACC</font> | <font style="color:rgb(0,0,0);">0.30</font> | <font style="color:rgb(0,0,0);">消除水平速度稳态偏差</font> |
| <font style="color:rgb(0,0,0);">MPC_XY_VEL_D_ACC</font> | <font style="color:rgb(0,0,0);">0.20</font> | <font style="color:rgb(0,0,0);">水平速度环阻尼</font><font style="color:rgb(0,0,0);">对速度噪声敏感</font> |
| <font style="color:rgb(0,0,0);">MPC_Z_P</font> | <font style="color:rgb(0,0,0);">1.00</font> | <font style="color:rgb(0,0,0);">高度误差到垂直速度期望</font> |
| <font style="color:rgb(0,0,0);">MPC_Z_VEL_P_ACC</font> | <font style="color:rgb(0,0,0);">4.00</font> | <font style="color:rgb(0,0,0);">垂直速度比例增益</font> |
| <font style="color:rgb(0,0,0);">MPC_Z_VEL_I_ACC</font> | <font style="color:rgb(0,0,0);">2.00</font> | <font style="color:rgb(0,0,0);">垂直速度积分增益</font> |
| <font style="color:rgb(0,0,0);">MPC_Z_VEL_D_ACC</font> | <font style="color:rgb(0,0,0);">0.00</font> | <font style="color:rgb(0,0,0);">垂直速度微分项</font><font style="color:rgb(0,0,0);">当前关闭</font> |
| <font style="color:rgb(0,0,0);">MPC_THR_HOVER</font> | <font style="color:rgb(0,0,0);">0.45</font> | <font style="color:rgb(0,0,0);">PX4 悬停推力基准</font> |


<font style="color:rgb(0,0,0);">调参关系：MPC_XY_P 决定位置回正强度；MPC_XY_VEL_P_ACC 决定速度环响应；I 项消除持续偏差；D 项提供阻尼但会放大速度噪声。FAST-LIVO2 的低频漂移不能仅靠继续提高 P 或 I 消除，否则可能把估计误差变成可见的机体摆动。</font>

<font style="color:rgb(0,0,0);"></font>

# **<font style="color:rgb(0,0,0);">最终结论</font>**
此次迁移把 Orin 从直接飞行控制器调整为定位与规划计算机，把状态融合、位置速度闭环、限幅和失效保护集中到 PX4。它减少了重复控制逻辑和跨计算机闭环，提高了 Position 与 OFFBOARD 模式的一致性，并为 EGO-Planner 提供了更清晰、更安全的接入方式。现阶段应继续保留该架构，将后续工作集中在 FAST-LIVO2 速度与延迟、EKF2 外部视觉融合质量以及 EGO-Planner 轨迹安全验证。





# 代码解读


## 配置文件


```plain
schema_version: 1
```

配置文件版本。用于防止误加载旧版 PX4Ctrl 配置，不要修改。



```plain
node:
  control_rate: 50.0
  status_rate: 10.0
  start_enabled: true
  prestream_when_ready: true
  prestream_min_time: 1.2
  request_offboard_automatically: false
```

+ `control_rate`：向 PX4 发布 OFFBOARD setpoint 的频率，50 Hz 合适。
+ `status_rate`：发布状态和诊断信息的频率。
+ `start_enabled`：节点启动后是否立即启用状态机。
+ `prestream_when_ready`：进入 OFFBOARD 前是否持续发送当前位置。通常必须为 `true`。
+ `prestream_min_time`：至少预发送多少秒后才允许自动请求 OFFBOARD。
+ `request_offboard_automatically`：
    - `false`：由遥控器切换 OFFBOARD，更安全。
    - `true`：收到起飞指令后节点会调用 MAVROS 自动切换 OFFBOARD。

```plain
topics:
  mavros_state: "/mavros/state"
  extended_state: "/mavros/extended_state"
  px4_odometry: "/mavros/local_position/odom"
  livo_odometry: "/LIVO2/imu_propagate"
  rc_input: "/mavros/rc/in"
  planner_command: "/position_cmd"
  planner_emergency_hover: "/planning/Emergency_hover"
  fsm_command: "/offboard_fsm/command"
  planner_lifecycle: "/px4ctrl/takeoff_land"
  setpoint: "/mavros/setpoint_raw/local"
  status: "/offboard_fsm/status"
  reference: "/offboard_fsm/reference"
  diagnostics: "/diagnostics"
```

节点订阅的topic的名字

+ `mavros_state`：PX4连接、解锁和模式状态。
+ `extended_state`：判断在地面、起飞中、空中或降落中。
+ `px4_odometry`：PX4 EKF 融合后的本地位置、速度和姿态，状态机的主要反馈。
+ `livo_odometry`：FAST-LIVO 原始里程计，用于计算规划器坐标系到 PX4 坐标系的对齐关系。
+ `rc_input`：遥控器通道。
+ `planner_command`：EGO-Planner等规划器输出的位置、速度、加速度指令。
+ `planner_emergency_hover`：规划器紧急悬停信号。
+ `fsm_command`：起飞、降落、悬停等状态机命令。
+ `planner_lifecycle`：通知规划器起飞或降落。
+ `setpoint`：发送给 PX4 的 OFFBOARD 控制目标。
+ `status`：状态机当前状态。
+ `reference`：状态机当前发送的目标位置、速度和姿态。
+ `diagnostics`：诊断信息。



```plain
services:
  arming: "/mavros/cmd/arming"
  set_mode: "/mavros/set_mode"
  message_interval: "/mavros/set_message_interval"
```

分别用于：

+ 解锁/上锁
+ 设置 PX4 模式
+ 设置 MAVLink 消息频率



```plain
timeouts:
  mavros_state: 0.5
  extended_state: 1.0
  px4_odometry: 0.30
  livo_odometry: 0.30
  planner_command: 0.25
  rc_input: 0.5
  arm_request: 5.0
  disarm_request: 5.0
  takeoff: 10.0
  landing: 30.0
```

+ `mavros_state`：PX4连接状态最大允许间隔。
+ `extended_state`：起飞/着陆状态最大允许间隔。
+ `px4_odometry`：PX4里程计超时阈值。超时会进入失效保护。
+ `livo_odometry`：FAST-LIVO里程计超时阈值。
+ `planner_command`：规划指令超时阈值，超时进入 `BRAKE → HOVER`。
+ `rc_input`：遥控器数据超时阈值。
+ `arm_request`：解锁请求最大等待时间。
+ `disarm_request`：上锁请求最大等待时间。
+ `takeoff`：自动起飞最长允许时间。
+ `landing`：自动降落最长允许时间。



```plain
rc:
  enabled: false
  index_base: 1
  debounce_time: 0.15
  require_release_before_trigger: true
```

+ `enabled`：是否允许遥控器通道触发自动起降。
+ `index_base`：通道编号从 0 还是 1 开始。通常用户习惯使用 `1`。
+ `debounce_time`：开关保持多久才认为有效。
+ `require_release_before_trigger`：启动节点后，开关必须先回到释放位置，才能触发。



```plain
takeoff:
  channel: 7
  reversed: false
  trigger_pwm: 1700
  release_pwm: 1300
```

+ `channel`：遥控器通道。
+ `reversed`：是否反向。
+ `trigger_pwm`：触发阈值。
+ `release_pwm`：释放阈值。

当前 `enabled: false`，因此遥控器自动起降尚未启用。



```plain
takeoff:
  relative_height: 0.7
  max_velocity: 0.4
  max_acceleration: 0.5
  max_jerk: 1.0
  position_tolerance: 0.08
  velocity_tolerance: 0.12
  stable_time: 1.0
```

+ `relative_height`：相对起飞点的目标高度。
+ `max_velocity`：最大上升速度。
+ `max_acceleration`：最大垂直加速度。
+ `max_jerk`：加速度最大变化速度，让起飞更平滑。
+ `position_tolerance`：高度误差小于该值才认为接近目标。
+ `velocity_tolerance`：垂直速度小于该值才认为稳定。
+ `stable_time`：连续满足位置和速度条件多久后进入 `HOVER`。



```plain
planner:
  activation_messages: 3
  max_position_jump: 0.5
  max_yaw_jump_deg: 30.0
  max_velocity: 3.0
  max_acceleration: 4.0
  brake_acceleration: 1.0
  brake_velocity_tolerance: 0.15
  brake_stable_time: 0.5
```

+ `activation_messages`：连续收到多少条有效指令后才进入外部规划控制。
+ `max_position_jump`：第一条规划目标相对当前位置允许的最大跳变。
+ `max_yaw_jump_deg`：进入规划控制时允许的最大 yaw 跳变。
+ `max_velocity`：规划器允许输出的最大三维速度。
+ `max_acceleration`：规划器允许输出的最大三维加速度。
+ `brake_acceleration`：规划指令中断后的刹停减速度。
+ `brake_velocity_tolerance`：速度低于该值认为基本停稳。
+ `brake_stable_time`：持续停稳多久后进入 `HOVER`。



```plain
landing:
  strategy: "offboard_descent"
  max_velocity: 0.30
  max_acceleration: 0.40
  flare_height: 0.30
  flare_velocity: 0.15
  touchdown_confirm_time: 1.0
  auto_disarm: true
  disarm_delay: 1.0
  max_descent_distance: 10.0
```

+ `strategy`：当前仅支持 OFFBOARD 垂直下降。
+ `max_velocity`：正常下降速度。
+ `max_acceleration`：下降加速度限制。
+ `flare_height`：距离起飞地面低于该高度后减速。
+ `flare_velocity`：接近地面时的下降速度。
+ `touchdown_confirm_time`：PX4连续报告落地多久才确认着陆。
+ `auto_disarm`：落地后是否自动上锁。
+ `disarm_delay`：确认落地后等待多久再上锁。
+ `max_descent_distance`：无法获得起飞原点时，允许生成的最大下降距离。



```plain
frames:
  align_planner_on_offboard_entry: true
```

+ `true`：进入悬停时，根据 FAST-LIVO 和 PX4 当前位姿计算水平 yaw 与位置偏移，再转换规划器指令。
+ `false`：认为规划器世界系与 PX4 本地世界系已经完全一致。



```plain
limits:
  max_horizontal_distance: 10.0
  max_height_above_origin: 3.0
  min_height_below_origin: -0.30
```

相对于进入地面状态时记录的安全原点：

+ `max_horizontal_distance`：最大水平飞行半径。
+ `max_height_above_origin`：最大飞行高度。
+ `min_height_below_origin`：允许低于原点的最低高度。

超出范围的规划指令会被拒绝并进入刹停悬停。



```plain
failsafe:
  stop_setpoints_on_critical_failure: true
```

当 MAVROS 断开或 PX4里程计超时时：

+ `true`：停止发送 OFFBOARD setpoint，让 PX4 的 OFFBOARD-loss failsafe 接管。
+ `false`：继续发送最后目标，不推荐。



```plain
requests:
  retry_interval: 1.0
```

调用解锁、上锁或模式切换服务失败后，两次请求之间的最小时间。



### `message_intervals`
+ `enabled`：是否启用整组消息频率设置。
+ `reapply_on_reconnect`：MAVROS重新连接后是否重新设置。
+ `retry_count`：每条消息最多尝试次数。
+ `retry_delay`：重试间隔。
+ `messages`：需要设置频率的可变长度消息列表。



