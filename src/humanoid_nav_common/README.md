# humanoid_nav_common

三部分改进共享的基础包：`types.hpp`（Pose2D / PathPoint / Command / HumanoidProfile 人形参数档案）与 `profile_validation`（参数合法性校验，非法参数返回明确错误列表）。

核心头文件不依赖 ROS，可用纯 g++ 编译测试。命名空间统一为 `humanoid_nav_guard`（四个包一致）。
