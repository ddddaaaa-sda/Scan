# path_to_cmdvel

改进②：path_to_cmdvel 连接件的 C++ 自研简化版，替代实习期间的 Python follower
（`src/scan_cmd_vel_follower/`，保留作旧版对照）。

- `follower_core`：路径跟随核心。速度缩放前视（L=clamp(v·T,min,max)）沿弧长插值、曲率限速（v²|κ|≤a_lat）、单调进度（U 形不抄近道）、
  双 P + 前进/侧移/后退不对称限幅、加速度斜率限制、大角度原地转向迟滞、
  到达锁存、path/odom 超时停车、NaN 整帧拒绝。不依赖 ROS。
- `path_to_cmdvel_node`：ROS 2 节点。订阅 `/visual_local_trajectory`（nav_msgs/Path）
  与 `/scan/Odometry`（nav_msgs/Odometry），轨迹先过
  `scan_humanoid_adaptation` 的轨迹守卫，follower 出指令，
  `nav_safety_supervisor` 评估，FAULT 锁存时覆盖零速；
  发布 `/cmd_vel`（geometry_msgs/Twist，depth 1 + best effort）与
  `/nav_guard/status`（std_msgs/String）；`~/reset_faults`（std_msgs/Bool）人工复位。
  参数非法时启动失败。
- `test/`：核心单元测试与合成场景演示，覆盖三部分（守卫/follower/监督），
  放在本包是因为本包是三者的集成点；可用纯 g++ 编译运行，见仓库根 README / CI。

设计参考（借鉴思路、自写简化实现）：Nav2 Regulated Pure Pursuit、Nav2 velocity_smoother。
