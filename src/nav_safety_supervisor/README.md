# nav_safety_supervisor

改进③：安全监督。话题新鲜度 watchdog（odom 超时为故障、path/cmd 超时为降级）+
原地打转/卡死检测（幻影障碍残留时机器人原地打转的复现防护）+
`NORMAL / DEGRADED / FAULT_LATCHED` 状态机，故障锁存、人工复位，故障时由节点覆盖零速。

核心逻辑不依赖 ROS，时间以 double 秒注入，可离线单测。
