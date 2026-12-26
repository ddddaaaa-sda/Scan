# scan_humanoid_adaptation

改进①：SCAN-Planner-Pure-ROS2 人形适配。本包位于规划器输出侧、速度指令执行之前，
与上游规划器包 `src/SCAN-Planner-Pure-ROS2-master/` 并列，**不修改规划器本体**，
只消费其轨迹输出（默认 `/visual_local_trajectory`，nav_msgs/Path）。

## 内容

- `trajectory_guard`：轨迹可行性检查层。点数不足、NaN/Inf、首点距机器人过远、
  相邻点跳变、总长/点距超限、曲率超限 → 硬拒绝（防定位异常时规划线飞远被跟随）；
  几何合理但速度/加速度超人形限值 → 给出时间缩放系数而非硬拒绝。
- `config/humanoid_profile.yaml`：人形参数档案（footprint、不对称限速、加速度、
  planning horizon 等）。当前为保守占位值，上实机前必须换成实测值。
  参数类型与校验在 `humanoid_nav_common`。

## 边界

- 点云高度过滤（可通行地图底部黑色不可通行区域）是实习期间在部署版本中完成的工作，
  属于规划器输入侧处理，**不在本包内**；本包只处理规划器输出侧。
- 规划器内部 gridmap/occmap 与点云处理不在本包范围。
- 本包为离职后个人复盘改进，未上实机验证。
