# Scan — 人形机器人导航部署工作空间（上位机板卡移植）

本仓库是人形机器人上位机（NX 板卡）ROS 2 工作空间的移植整理版：实习期间在板卡上
部署 Livox MID-360 驱动、FAST-LIO 与 SCAN-Planner-Pure-ROS2，配置 DDS 跨板通信
与下位机联动，机器人可在平地按目标点行走。离职后把部署时真实遇到的故障
（定位异常导致规划线飞远、幻影障碍残留导致原地打转）做成三个 C++ 改进包，
按板卡工作空间的包结构放回 `src/` 下，与上游部署包并列。

**定位与边界（先读）**

- 成熟开源包（Livox 驱动、FAST-LIO、SCAN-Planner-Pure-ROS2、下位机）只做部署联调，
  不声称改进其源码；自研部分是下表标注的三个改进包与共享基础包。
- 三个改进包是**离职后的个人复盘项目**，用合成场景与 CI 验证，**未上实机**，
  默认参数为保守占位值，上实机前必须换成实测值并做台架测试。
- 点云高度过滤（可通行地图底部黑色不可通行区域）为实习期间在部署版本完成，
  属于规划器输入侧，不在改进包内。

## 工作空间布局

| 目录 | 来源 | 说明 |
|---|---|---|
| `src/SCAN-Planner-Pure-ROS2-master/` | 上游部署 | SCAN-Planner 的 ROS 2 版，轨迹规划输出 `/visual_local_trajectory` |
| `src/scan_humanoid_adaptation/` | 自研改进① | SCAN 人形适配：轨迹可行性守卫 + 人形参数档案，只消费规划器输出、不改规划器本体 |
| `src/path_to_cmdvel/` | 自研改进② | path_to_cmdvel C++ 自研简化版：follower 核心 + 节点，串联守卫/跟随/监督出 `/cmd_vel` |
| `src/nav_safety_supervisor/` | 自研改进③ | 安全监督：话题 watchdog + 打转/卡死检测 + 故障锁存 |
| `src/humanoid_nav_common/` | 自研共享 | 三部分共享类型与人形参数档案校验，核心头文件不依赖 ROS |
| `src/scan_cmd_vel_follower/` | 旧版（实习期间） | Python 版路径跟随节点，保留作对照，已被 `path_to_cmdvel` 替代 |
| `lio_ws/`、`livox_ws/` | 上游部署 | FAST-LIO 与 Livox 驱动的板卡工作空间 |
| `config/` | 部署配置 | RViz 配置等 |
| `tools/` | 部署脚本 | 板卡启停/触发脚本 |
| `docs/ARCHITECTURE.md` | 文档 | 流水线图与接口话题表 |

## 三部分改进与目录对应

| 改进 | 包 | 内容 |
|---|---|---|
| ① SCAN-Planner-Pure-ROS2 人形适配 | `src/scan_humanoid_adaptation/` | 轨迹可行性检查层（飞远/跳变/NaN 硬拒绝，动力学超限给时间缩放）+ `config/humanoid_profile.yaml` 人形参数档案 |
| ② path_to_cmdvel C++ 自研简化版 | `src/path_to_cmdvel/` | 速度缩放前视、曲率限速、双 P、不对称限幅、加速度限制、超时停车；节点订阅轨迹/odom、发布 `/cmd_vel` 与状态 |
| ③ 安全监督 | `src/nav_safety_supervisor/` | watchdog + 原地打转/卡死检测 + 故障锁存/人工复位，故障时覆盖零速 |

## 构建

```bash
# 板卡 / 开发机 ROS 2 环境（Humble）下，在仓库根目录：
colcon build --packages-select \
  humanoid_nav_common scan_humanoid_adaptation \
  nav_safety_supervisor path_to_cmdvel
source install/setup.bash
```

核心逻辑（守卫/follower/监督）不依赖 ROS，可纯 g++ 编译测试：

```bash
g++ -std=c++17 -Wall -Wextra \
  -Isrc/humanoid_nav_common/include \
  -Isrc/scan_humanoid_adaptation/include \
  -Isrc/path_to_cmdvel/include \
  -Isrc/nav_safety_supervisor/include \
  src/humanoid_nav_common/src/profile_validation.cpp \
  src/scan_humanoid_adaptation/src/trajectory_guard.cpp \
  src/path_to_cmdvel/src/follower_core.cpp \
  src/nav_safety_supervisor/src/safety_supervisor.cpp \
  src/path_to_cmdvel/test/test_core.cpp -o /tmp/test_core
/tmp/test_core
```

## 启动顺序（板卡部署链）

1. Livox 驱动（`livox_ws/`）→ 点云；
2. FAST-LIO（`lio_ws/`）→ 里程计 `/scan/Odometry`；
3. SCAN-Planner-Pure-ROS2 → 轨迹 `/visual_local_trajectory`；
4. `ros2 launch path_to_cmdvel path_to_cmdvel.launch.py` → 守卫 + 跟随 + 监督 → `/cmd_vel`；
5. 下位机经 DDS 接收速度指令执行。

`tools/` 下脚本为板卡上的启停编排（部署时使用）。

## DDS 跨板通信配置

来自现有部署脚本的环境变量配置（上位机与下位机同 domain）：

```bash
export ROS_DOMAIN_ID=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

这是环境变量级配置，未做 DDS XML/QoS 调优，不声称调优。

## 验证状态

- 核心测试：纯 g++ 编译运行，56 项检查 0 失败；合成演示 3 场景
  （规划线飞远拒绝、打转锁存、正常到达）符合预期。CI 见
  `.github/workflows/nav-packages-ci.yml`（core job + ROS 2 Humble 容器 colcon job）。
- ROS 2 包在开发机无 ROS 环境未本地编译，靠 CI 的 Humble 容器 job 验证。
- 未上实机；参数占位；故障动作仅为覆盖零速，未与下位机停止接口联调。

## 仓库清理说明

`build/`、`install/`、`log/` 为历史误入库的构建产物，已加入 `.gitignore`，
待后续单独清理提交移除（本次不删，避免与功能提交混杂）。
