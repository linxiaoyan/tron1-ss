# TRON1 仓库定位改进（方案 1）测试与验证指南

本文档用于指导在 **离线 `rosbag` 回放环境**、**Gazebo 闭环仿真环境** 以及 **实车上线前**，对本次 `fast_lio_localization_sc_qn`（方案 1）与 `Trans_TF_2d` 修改效果进行系统验证与参数调优。

---

## 1. 测试目标

本次代码修改（方案 1）核心解决了以下 4 类问题，测试时需逐项确认：

1. **靠墙死胡同底部转身防 3D 侧翻与丢定位**：验证局部持续跟踪的 **平地 3-DoF 约束** 与 **单次跳变门控** 生效，彻底消除 `/pose_stamped` 蓝轴（Z 轴）倾倒或位姿被动态货物拉飞的现象。
2. **局部子图匹配生效**：验证修复 `map_matcher.cpp` 子图覆盖 Bug 后，局部跟踪真正对齐前后 `±num_submap_keyframes` 帧拼接的 3D 子图，并同步输出 `/src`、`/dst` 供 RViz 调试。
3. **动态货物抗干扰**：验证收紧 `local_nano_gicp` 对应点距离与 RANSAC 外点阈值后，货位发生“左有右无 ↔ 左无右有”变化时，不会将位姿拉偏，而是跳过异常帧并由 FAST-LIO 平稳过渡。
4. **杜绝运行中途自动跨通道串道**：验证关闭 `enable_auto_relocalization` 后，不会在窄通道/退化区域连续跳过匹配时突然触发全图 ScanContext 盲搜跳到隔壁对称通道。

---

## 2. 编译与前置检查（Ubuntu 20.04 + ROS Noetic）

1. 将修改后的代码同步至 Ubuntu 20.04 编译环境并重新编译：
   ```bash
   cd ~/tron1-ss
   catkin_make_isolated
   source devel_isolated/setup.bash
   ```
2. 检查配置文件 `src/fast-lio-mapping_and_localization-sc-qn/fast_lio_localization_sc_qn/config/config.yaml`：
   - 确认 `basic/saved_map` 指向目标仓库建图生成的 `result.bag` 绝对路径。
   - 确认已包含本次新增的 `local_nano_gicp` 与 `local_tracking` 参数段。

---

## 3. 测试方案一：真实仓库 `rosbag` 离线回放测试（强烈推荐）

定位算法仅依赖原始激光点云 `/livox/lidar`、IMU `/livox/imu` 及离线地图 `result.bag`，**无需真机底盘与物理仿真引擎**。直接回放真实仓库录制的 `rosbag` 能最真实地还原动态货物变化、MID-360 点云特性与机身行走晃动，且可零风险反复调参。

### 3.1 现场录包规范（在实车上操作）

只需启动雷达驱动（**不需要启动 `move_base` 导航**），使用遥控器驾驶机器人录制以下 3 组典型测试包：

```bash
# 仅启动 MID-360 驱动
roslaunch livox_ros_driver2 msg_MID360.launch

# 录制原始传感器数据（注意磁盘空间，建议每段 1~3 分钟）
rosbag record -O case1_deadend_turn.bag /livox/lidar /livox/imu
```

| 推荐录包用例 | 遥控路线与场景要求 | 重点验证项 |
| :--- | :--- | :--- |
| **Case 1：靠墙死胡同进出掉头** | 主通道完成重定位 → 驶入货位已变化的靠墙通道底部 → 原地 180° 转身 → 驶出回到主通道 | 蓝轴不侧翻、门控拦截异常 GICP、靠 FAST-LIO 稳出死胡同后在主通道恢复匹配 |
| **Case 2：对称主通道长距离往返** | 在左大通道与右大通道分别直线行走、掉头（包含货物与建图时不同的路段） | 不出现中途跨通道跳转、局部点云与栅格/3D 地图稳定贴合 |
| **Case 3：复杂连续巡航（可选）** | 连续进入 2~3 个靠墙通道并穿梭主通道，总时长 3~5 分钟 | 长距离无累积漂移、无 Roll/Pitch/Z 慢漂 |

### 3.2 离线回放步骤（Ubuntu 电脑 / 虚拟机 / Docker）

```bash
# 终端 1：启动 roscore 并开启仿真时钟
roscore
rosparam set /use_sim_time true

# 终端 2：启动定位节点（无需启动 livox_ros_driver2）
source devel_isolated/setup.bash
roslaunch fast_lio_localization_sc_qn run.launch lidar:=livox_mid360

# 终端 3：启动 RViz 观察定位状态
source devel_isolated/setup.bash
rviz -d src/fast-lio-mapping_and_localization-sc-qn/fast_lio_localization_sc_qn/config/localization_rviz.rviz

# 终端 4：回放录制的 rosbag（务必加 --clock 发布仿真时间）
rosbag play --clock case1_deadend_turn.bag
```

> **提示**：如想同时测试 `Trans_TF_2d` 节点，可另开终端运行 `rosrun sentry_nav trans_tf_2d`，并用 `rosrun tf tf_echo map body_2d` 确认输出的四元数始终满足 `x=0, y=0` 且归一化。

### 3.3 观测指标与验收标准

#### RViz 视觉检查项
- **`/pose_stamped`（粗红绿蓝三色坐标轴）**：全程蓝色 Z 轴必须垂直向上，严禁出现水平倾倒/侧翻。
- **`/corrected_current_pcd` 与 `/saved_map`**：实时点云与历史 3D 墙体/立柱/通道口重合良好，驶出死胡同后迅速拉齐。
- **`/src` 与 `/dst`（调试点云）**：局部跟踪阶段 `/dst` 应呈现前后多帧拼接的稠密局部子图，而非稀疏单帧。

#### 终端日志判定标准
| 终端日志 | 含义 | 是否正常 |
| :--- | :--- | :--- |
| `Map matching accepted. Score: 0.xxx`（绿色） | 局部子图配准通过得分与门控校验，已安全纠偏 | 正常（主通道/开阔处应频繁出现） |
| `[LocalTracking Gate] Reject abnormal GICP correction! ... Keep FAST-LIO odom.`（黄色） | 门控成功拦截了异常跳变或倾斜配准，已跳过并沿用 FAST-LIO | **符合预期**（死胡同/货位剧变处触发即说明保护生效） |
| `[LocalTracking] Match skipped/failed (score=..., failures=...). Relying on FAST-LIO odom.`（黄色） | 当前位置变化过大导致 GICP 未达标，临时依赖 FAST-LIO 推算 | **符合预期**（只要驶出死胡同后能恢复绿色 Accepted 即可） |
| `loopclouse success` | 首次全局重定位通过双帧一致性校验，正式进入局部持续跟踪 | 正常（仅应在开机初始化时出现一次） |

### 3.4 回归对比测试方法

在 Git 中分别切回修改前版本与当前方案 1 版本，回放**同一份 `case1_deadend_turn.bag`**，记录并对比：
1. 是否仍出现 3D 位姿侧翻或 TF 异常跳变；
2. 驶出死胡同回到主通道时的位置误差与航向角误差；
3. 整个过程中 `Map matching accepted` 占比与 `Matching: xx.x ms` 耗时（确保单次局部子图配准耗时 `< 150ms`，不影响 4Hz 定时循环）。

### 3.5 离线参数调优速查表

对应文件：`fast_lio_localization_sc_qn/config/config.yaml`

| 现象 | 涉及参数 | 调整建议 |
| :--- | :--- | :--- |
| 正常通道内也频繁打印 `Match skipped/failed`，`score` 常在 `0.35 ~ 0.6` | `local_nano_gicp/icp_score_threshold` | 适当放宽至 `0.45 ~ 0.55` |
| 货位变化稍大时仍感觉位姿被货物轻微“扯偏” | `local_nano_gicp/max_correspondence_distance`<br>`local_nano_gicp/ransac/outlier_rejection_threshold` | 分别收紧至 `1.0` 和 `0.3` |
| 机器人转弯较快时合法纠偏被门控误拦（日志显示 `d_yaw` 超限） | `local_tracking/max_yaw_deg` | 从 `15.0` 适当放宽至 `20.0` |
| 走完较长无匹配死胡同刚出来时，首次拉回位移略超 `0.5m` 被门控拦截 | `local_tracking/max_trans_xy` | 从 `0.5` 适当放宽至 `0.8` |
| 局部子图配准单次耗时偏高（`> 200ms`） | `keyframe/num_submap_keyframes`<br>`match/quatro_nano_gicp_voxel_resolution` | 将 `num_submap_keyframes` 从 `10` 降到 `6~8`，或将 `voxel_res` 从 `0.1` 提到 `0.15` |

---

## 4. 测试方案二：Gazebo 闭环仿真测试（定位 + 导航全流程）

如需在不依赖真机的情况下，同时测试 **“货位变化 + 定位纠偏 + `move_base`/TEB 窄通道规划与 180° 掉头”** 完整闭环，可在 ROS Noetic 下搭建轻量 Gazebo 仿真。

### 4.1 仿真组件准备

1. **虚拟雷达插件**：安装开源 `livox_laser_simulation`（ROS Noetic），在机器人 URDF 中添加 MID-360 仿真插件与 IMU 插件，使其发布与实车一致的话题 `/livox/lidar`（`livox_ros_driver2/CustomMsg` 或点云话题）和 `/livox/imu`。
2. **虚拟底盘驱动**：在 URDF 中配置 Gazebo 差速插件 `libgazebo_ros_diff_drive.so`，直接订阅 `/cmd_vel` 驱动小车运动。
3. **屏蔽 WebSocket 桥接**：在 `sentry_nav/launch/sentry_movebase.launch` 中临时注释掉 `velocity_smoother_ema.launch`（不连接实车 `ws://10.192.1.2:5000`）。

### 4.2 搭建仿真时的 3 个关键注意事项

1. **MID-360 倒装坐标系对齐（非常重要）**：
   `fast_lio_sam_sc_qn` 和 `fast_lio_localization_sc_qn` 均硬编码了 `transform_base_pose = diag(1, -1, -1, 1)` 以适配实车**倒装**的 MID-360。在 Gazebo URDF 中安装虚拟 MID-360 时，请同样绕 X 轴旋转 `3.14159`（倒装），以保证仿真与实车坐标变换逻辑完全一致。
2. **仿真时间同步**：所有仿真 launch 文件需统一启用 `<param name="/use_sim_time" value="true"/>`。
3. **窄通道机器人包络一致**：仿真小车尺寸与 `sentry_nav/w1_param/costmap_common_params.yaml` 中的 `footprint` 保持匹配，便于同步验证 TEB 在靠墙窄通道内的掉头能力。

### 4.3 动态货位 A/B 世界对照测试流程

1. **构建地图世界 `warehouse_A.world`**：
   - 在 Gazebo 中按实际仓库布局摆放外围墙体与三排长方体货堆（留出中间两条对称主通道和靠墙死胡同通道）。
   - 启动仿真与 `fast_lio_sam_sc_qn`，遥控虚拟车绕场一周建图，保存 `result.bag` 与 `result.pcd`，并用 `pcd2pgm` 生成 2D 栅格图（按现场习惯在货区画好黑色禁止边框线）。
2. **构建货位变化世界 `warehouse_B.world`**：
   - 复制 `warehouse_A.world`，将靠墙通道与主通道两侧的多组货箱删除、增补或左右对调，模拟真实仓库每天的货位变化。
3. **闭环导航压测**：
   - 在 `warehouse_B.world` 中启动 `fast_lio_localization_sc_qn` 和 `sentry_movebase.launch`。
   - 先遥控小车走几步确认首次重定位成功（`loopclouse success`）。
   - 在 RViz 中交替向 **靠墙死胡同底部** 和 **主通道远端** 发送 `2D Nav Goal`，连续测试 10~20 次进出与掉头，验证定位稳定性与 `move_base` 规划成功率。

---

## 5. 实车上线前安全检查清单（Checklist）

在离线 `rosbag` 验证通过、准备上实车运行前，请逐项核对：

- [ ] **确认首次重定位后再发目标**：开机启动后先遥控机器人行走 `1 ~ 2m`，确认终端打印 `loopclouse success` 且 RViz 中实时点云与地图墙体完全重合后，再使用 `2D Nav Goal` 下发导航任务（注意：当前代码在未重定位前也会发布默认原点 TF，切勿未对齐就盲发目标）。
- [ ] **确认对称仓库防串道配置**：核对 `config.yaml` 中 `local_tracking/enable_auto_relocalization` 为 `false`，避免运行中途意外触发全图 ScanContext 跳道。
- [ ] **检查窄通道碰撞尺寸参数**：对照 TRON1 实车物理尺寸复核 `sentry_nav/w1_param/costmap_common_params.yaml` 中的 `footprint`（当前 `1.2m × 0.5m`）和 `inflation_radius`（`0.65m`）以及 `teb_local_planner_params.yaml` 中的 `min_obstacle_dist`（`0.5m`），避免死胡同转身时因包络冗余过大导致 `move_base` 卡死。
- [ ] **首次实车测试准备急停与录包**：实车首测时保持遥控器急停随时待命，同时在后台执行 `rosbag record /livox/lidar /livox/imu /pose_stamped /odom /tf /scan`，一旦出现异常可第一时间复盘。
