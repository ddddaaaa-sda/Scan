# 架构：SCAN 输出到 /cmd_vel 的三段链路

```mermaid
flowchart LR
    A[SCAN-Planner-Pure-ROS2<br/>src/SCAN-Planner-Pure-ROS2-master] -->|/visual_local_trajectory<br/>nav_msgs/Path| G[scan_humanoid_adaptation<br/>TrajectoryGuard 轨迹可行性检查]
    O[FAST-LIO<br/>lio_ws] -->|/scan/Odometry<br/>nav_msgs/Odometry| N[path_to_cmdvel_node]
    G -->|通过| F[path_to_cmdvel<br/>FollowerCore 路径转速度]
    G -->|拒绝: 飞远/跳变/NaN| S[nav_safety_supervisor<br/>watchdog + 打转检测]
    F --> S
    S -->|正常| C[/cmd_vel<br/>geometry_msgs/Twist/]
    S -->|FAULT 锁存| Z[覆盖零速]
    S --> ST[/nav_guard/status<br/>std_msgs/String/]
    P[humanoid_nav_common<br/>类型 + 人形参数档案] -.-> G
    P -.-> F
    P -.-> S
```

## 接口话题表

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/visual_local_trajectory` | nav_msgs/Path | 订阅 | SCAN-Planner 轨迹输出，frame 默认 `scan_map`，不一致丢弃 |
| `/scan/Odometry` | nav_msgs/Odometry | 订阅 | FAST-LIO 里程计，取平面位姿 x/y/yaw |
| `/cmd_vel` | geometry_msgs/Twist | 发布 | 速度指令，depth 1 + best effort，只保留最新 |
| `/nav_guard/status` | std_msgs/String | 发布 | 监督状态 + follower 状态 + 守卫拒绝原因，`ros2 topic echo` 可读 |
| `~/reset_faults` | std_msgs/Bool | 订阅 | true 时人工复位锁存故障 |

话题名、frame、控制频率（默认 20 Hz）与监督阈值在
`src/path_to_cmdvel/config/path_to_cmdvel.yaml` 配置；人形参数档案在
`src/scan_humanoid_adaptation/config/humanoid_profile.yaml`，launch 时一并加载，
参数非法节点启动失败。

## 设计取舍

- 核心与 ROS 解耦：守卫/follower/监督为纯 C++17，时间以 double 秒注入，可离线单测；
  节点只做话题、消息转换与参数加载。
- 单线程足够：20 Hz 单机器人控制不需要多线程/高并发；回调存快照、定时器驱动计算。
- 失败安全优先：NaN 整帧拒绝而非 clamp 成满舵；超时立即零速；故障锁存必须人工复位。
- 几何不合理（飞远、跳变）硬拒绝；几何合理但动力学超限给时间缩放系数。
