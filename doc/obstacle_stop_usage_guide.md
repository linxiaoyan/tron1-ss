# TRON1 前向矩形框停障模块（只停不绕）使用手册

本文档介绍 `velocity_smoother_ema` 中新增的 **前向矩形安全框停障模块** 的编译、配置、启动流程、现场调参与常见问题排查。

该模块适用于**狭窄仓库通道**场景：在关闭 `move_base` 局部绕障（防止窄通道避障抖动）的前提下，通过实时监测 2D 激光话题 `/scan`，在机器人正前方车宽范围内提供**“有障碍原地停等、不绕路、障碍移开自动恢复前行”**的安全保护。

---

## 1. 工作原理简述

```text
move_base (/cmd_vel) ──▶ velocity_smoother_ema_node ──▶ WebSocket (request_twist) ──▶ TRON1
                                   ▲
pointcloud_to_laserscan (/scan) ───┘  前向矩形框检测: x ∈ [stop_min_x, stop_max_x], |y| ≤ stop_half_width_y
```

- **矩形框防误停**：只检测机器人正前方车宽范围内的矩形区域（而非圆形半径），不会因为窄通道两侧货堆靠近而误触发急停。
- **瞬时急停**：机器人在前进过程中若前方突然出现行人/叉车/异物，在收到该帧 `/scan` 时立刻下发 `request_twist(0, 0, 0)`，无需等待下一帧 `/cmd_vel`。
- **死胡同掉头友好**：默认 `stop_rotation_on_obstacle: false`，仅拦截前进指令（`linear.x > 0.01`），允许机器人在靠墙通道底部面对墙面/货堆时自由原地 180° 掉头或后退离开。
- **防抖自动恢复**：障碍物移开且安全框持续清空达到 `obstacle_clear_delay` 秒后，自动放行后续导航指令，机器人无缝继续前往原目标点。

---

## 2. 编译与前置检查（Ubuntu 20.04 + ROS Noetic）

### 2.1 确认机器人序列号（ACCID）
编译前检查 `src/sentry_navigation/sentry_tools/velocity_smoother_ema/src/velocity_smoother_ema.cpp` 第 23 行：
```cpp
static const std::string ACCID = "WF_TRON1A_301"; // 替换为实际机器人 SN 号
```

### 2.2 编译功能包
```bash
cd ~/tron1-ss
catkin_make_isolated --pkg velocity_smoother_ema
source devel_isolated/setup.bash
```
*(若同时更新了定位包 `fast_lio_localization_sc_qn` 和 `sentry_nav`，建议直接执行 `catkin_make_isolated` 全量编译。)*

---

## 3. 参数配置说明

### 3.1 停障与速度平滑参数
配置文件：`src/sentry_navigation/sentry_tools/velocity_smoother_ema/param/smoother.yaml`

| 参数名 | 默认值 | 单位 | 说明与调参建议 |
| :--- | :--- | :--- | :--- |
| `obstacle_stop_enable` | `true` | bool | 前向停障总开关。设为 `false` 可完全退回原始透传模式 |
| `scan_topic` | `"/scan"` | string | 订阅的 2D 激光话题，由 `pointcloud_to_laserscan` 发布 |
| `stop_min_x` | `0.15` | m | 安全框最近距离。需大于雷达盲区/机身前缘，防止扫到自身结构误停 |
| `stop_max_x` | `0.85` | m | 安全框最远停障距离。巡航速度越快需适当调大（如 `0.9 ~ 1.2m`），窄通道末端贴墙过近时可适当调小（如 `0.6 ~ 0.75m`） |
| `stop_half_width_y` | `0.32` | m | 安全框半宽（总宽 `0.64m`）。建议设为**机器人实际半宽 + `0.05 ~ 0.08m` 安全余量**，避免通道两侧货堆误触发 |
| `stop_min_points` | `5` | 个 | 安全框内至少命中多少个有效激光点才判定为障碍。偶发飞点误停可调大至 `8 ~ 10`；需要检测细杆/腿部可保持 `3 ~ 5` |
| `obstacle_clear_delay` | `0.5` | s | 障碍物离开后持续无障碍达到该时长才恢复通行，防止边缘闪烁导致机器人一顿一顿 |
| `stop_rotation_on_obstacle` | `false` | bool | `false`：仅拦前进，允许原地掉头和后退；`true`：前方有障碍时连原地旋转也一并锁停 |
| `enable_ema_to_robot` | `false` | bool | 是否将 EMA 平滑后的速度发给 TRON1。默认 `false` 保持原直通响应；若想抑制速度阶跃抖动可设为 `true`（配套调节 `alpha_v`、`alpha_w`） |

### 3.2 配套 `move_base` 参数建议（防止停等超时中止导航）
当机器人因前方有行人/叉车而停在原地等待超过 10~15 秒时，`move_base` 默认的振荡检测与恢复行为会误以为“卡死”，从而触发原地旋转或直接取消任务。

建议在 `src/sentry_navigation/sentry_nav/w1_param/move_base_params.yaml` 中同步调整：
```yaml
oscillation_timeout: 0.0          # 关闭振荡超时（允许在通道里长时间安心等行人/叉车让路）
recovery_behavior_enabled: false  # 关闭恢复行为（防止停等时触发原地旋转）
clearing_rotation_allowed: false  # 禁止清除旋转
```

> **提示**：2D 激光 `/scan` 的高度截断范围由 `fast_lio_localization_sc_qn/launch/PointsCloud2toLaserscan.launch` 中的 `min_height`（默认 `-0.2`）和 `max_height`（默认 `1.5`）决定。如果实车行走起伏导致地面点进入 `/scan` 引起空地误停，可将 `min_height` 适当抬高（例如 `0.05 ~ 0.15`）。

---

## 4. 启动与使用流程

按常规顺序分终端启动即可（无需额外运行新节点）：

```bash
# 终端 1：启动 MID-360 激光雷达驱动
source devel_isolated/setup.bash
roslaunch livox_ros_driver2 msg_MID360.launch

# 终端 2：启动定位、2D 静态地图与 pointcloud_to_laserscan（发布 /scan）
source devel_isolated/setup.bash
roslaunch fast_lio_localization_sc_qn run.launch lidar:=livox_mid360

# 终端 3：启动 move_base 与带前向停障的 velocity_smoother_ema
source devel_isolated/setup.bash
roslaunch sentry_nav sentry_movebase.launch
```

启动 `sentry_movebase.launch` 后，终端会立即打印如下配置摘要，确认停障模块已激活：
```text
[ INFO] [ObstacleStop] Enabled on /scan | box: x=[0.15, 0.85]m, |y|<=0.32m, min_pts=5, clear_delay=0.50s, stop_rot=false
```

---

## 5. 上机验证步骤（4 步验收）

建议按以下顺序先低速实测验收，再投入正式运行：

1. **验证空通道不误停**：
   发送一个沿主通道和窄通道直行的导航目标，确认机器人正常匀速通过，终端**不出现** `[ObstacleStop]` 告警。
2. **验证前方遇障立即停住**：
   在机器人直线前进过程中，测试人员（或放一个纸箱）在机器人正前方 `0.6 ~ 0.8m` 处挡路：
   - 预期行为：机器人**立刻原地停住**，不尝试左右绕行；
   - 预期日志：
     ```text
     [ WARN] [ObstacleStop] Obstacle detected in forward box (xx pts)! Immediate stop sent.
     [ WARN] [ObstacleStop] Holding stop (forward obstacle detected). Waiting for path to clear...
     ```
3. **验证障碍移开自动恢复**：
   移开前方障碍物，等待 `0.5s` 后：
   - 预期日志：
     ```text
     [ INFO] [ObstacleStop] Forward safety box cleared for 0.50s, resuming motion.
     ```
   - 预期行为：机器人自动平稳继续走向原定目标点。
4. **验证靠墙死胡同底部掉头不锁死**：
   导航至靠墙通道底部，面对墙面/货堆（距离 `< 0.85m`）后再发离开通道的导航目标：
   - 预期行为：因为 `stop_rotation_on_obstacle: false`，机器人能正常原地旋转 180° 转身，转过身前方空旷后自动驶出通道。

---

## 6. 常见问题排查

| 现象 | 可能原因 | 解决方法 |
| :--- | :--- | :--- |
| **空旷通道里机器人平白无故停住** | ① `PointsCloud2toLaserscan.launch` 的 `min_height` 过低，机身起伏时扫到地面点<br>② `stop_min_x` 太小，扫到了机器人自身外壳/支架 | 检查 RViz 中 `/scan` 红色点是否落在车前空地；适当提高 `min_height`（如 `0.1`）或增大 `stop_min_x`（如 `0.25`） |
| **进窄通道时走着走着就停，但正前方没人** | `stop_half_width_y` 设得偏宽，把通道两侧货堆边缘算进了安全框 | 缩小 `stop_half_width_y`（例如从 `0.32` 调到 `0.26 ~ 0.28`），贴合真实车宽 |
| **人挡路时停住了，但过了十几秒导航任务取消了** | `move_base` 触发了 `oscillation_timeout` 振荡超时或恢复失败 | 按第 3.2 节修改 `move_base_params.yaml`，将 `oscillation_timeout` 设为 `0.0`、`recovery_behavior_enabled` 设为 `false` |
| **停障生效后，想在车头前面测但一直没触发** | ① `/scan` 话题没有数据<br>② 障碍物太矮（低于 `min_height`）或太细（命中点数 `< stop_min_points`） | 执行 `rostopic hz /scan` 确认激光频率正常；适当降低 `stop_min_points`（如改为 `3`）或增大 `stop_max_x` |
| **在死胡同底端想转身离开，但一直卡住不转** | `stop_rotation_on_obstacle` 被设为了 `true`，或者 TEB 发出的是带正 `linear.x` 的弧线转向指令 | 确认 `stop_rotation_on_obstacle: false`；若 TEB 拐弯时带微弱前进速度导致被拦截，可确保 TEB `min_turning_radius: 0.0` 并略微调小 `stop_max_x` |
