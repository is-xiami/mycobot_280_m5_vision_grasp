# myCobot 280 M5 视觉抓取-放置系统

基于 ROS 2 Jazzy + Gazebo Sim 的 myCobot 280 M5 机械臂视觉抓取项目。
RGB-D 相机检测 3 cm 红色方块，生成俯视抓取位姿，经 MoveIt 规划后完成
"接近 → 闭合夹爪 → 抬升 → 搬运 → 放置 → 回观察位"全流程，并附带随机化
批量试验工具。

> 当前状态：仿真链路已跑通，单轮与多次连续试验成功；30 次随机化成功率统计
> 尚未完成。所有结果均来自仿真，未做实机标定。

## 功能

| 功能 | 说明 |
|---|---|
| RGB-D 目标检测 | HSV 红色分割 + 深度反投影 + TF，发布 `/perception/detection`、`/perception/object_pose` |
| 抓取位姿生成 | 生成 pregrasp / grasp / lift / retreat / place 位姿与夹爪开闭角，发布 `/grasp_plan` |
| 抓取执行 | IK → 关节规划 → 笛卡尔直线接近 → 逐步闭爪 → PlanningScene 附着 → 抬升 → 放置 → 张开 → 回观察位 |
| 批量试验 | 随机化方块位置/朝向，感知一致性门控，Gazebo 真值评分，输出 JSON |
| 一键启动 | `robot_bringup` 统一拉起仿真、感知、MoveIt、规划与执行 |
| 观测接口 | `robot_learning_interfaces` 提供相机/关节/位姿同步观测 |

## 系统结构

```
/camera/image + /camera/depth_image + /camera/camera_info
        │
        ▼
robot_perception（object_detector：HSV 分割 + 深度反投影 + TF）
        │  /perception/detection（g_base 下的方块中心）
        ▼
robot_grasp_planning（grasp_pose_generator）
        │  /grasp_plan（pregrasp / grasp / lift / retreat / place + 开闭角）
        ▼
robot_execution（grasp_executor）
        │  MoveIt：/compute_ik、/plan_kinematic_path、/compute_cartesian_path、
        │          /apply_planning_scene、/execute_trajectory
        │  夹爪：/gripper_position_controller/commands
        ▼
Gazebo Sim（gz_ros2_control 驱动 6 轴 + 夹爪主动关节）
```

| 包 | 作用 |
|---|---|
| `robot_arm` | URDF/xacro（自适应夹爪、相机插件）、控制器配置、Gazebo/RViz launch |
| `robot_arm_moveit_config` | MoveIt 配置：SRDF、运动学、OMPL、关节限速 |
| `robot_perception` | 红色方块检测与位姿发布；含 `grasp_test.world` 场景 |
| `robot_grasp_planning` | 抓取/放置位姿生成（`config/grasp_config.yaml`） |
| `robot_execution` | 抓取执行器与随机化批量基准（`config/grasp_executor.yaml`、`config/benchmark.yaml`） |
| `robot_bringup` | 一键启动入口，组合各包 launch 与启动时序 |
| `robot_learning_interfaces` | 观测数据接口与测试 |

## 环境要求

| 组件 | 版本 |
|---|---|
| 操作系统 | Ubuntu 24.04（WSL2 可用） |
| ROS 2 | Jazzy |
| Gazebo | Gazebo Sim 8（Harmonic，`ros-jazzy-ros-gz`） |
| MoveIt | 2.12.x |
| Python | 3.12 + `numpy`、`PyYAML`、系统包 `python3-opencv` |

安装系统依赖（ROS、Gazebo、MoveIt 无法用 pip 安装）：

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-moveit \
  ros-jazzy-gz-ros2-control ros-jazzy-controller-manager \
  ros-jazzy-joint-state-broadcaster ros-jazzy-joint-trajectory-controller \
  ros-jazzy-position-controllers ros-jazzy-moveit-configs-utils \
  python3-opencv python3-numpy python3-yaml
```

Python 侧依赖见 `requirements.txt`（可选安装）：

```bash
python3 -m pip install -r requirements.txt
```

要求 4 核 CPU / 8 GB 内存起步；批量试验建议 8 核 / 16 GB，并使用无界面模式。

## 快速开始

本仓库内容对应 ROS 2 工作区的 `src/`。克隆到工作区后直接构建：

```bash
mkdir -p ~/robotarm_ws/src
cd ~/robotarm_ws/src
git clone <本仓库地址> .

cd ~/robotarm_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

注意：`robot_perception` 的 world、`robot_grasp_planning` 与 `robot_execution`
的 YAML 是拷贝到 `install/` 的，修改后需要重新构建对应包；`robot_arm` 为
symlink-install 时改 xacro/YAML 不需重编译。

## 运行

一键启动全栈并跑 1 轮随机化试验（推荐无界面）：

```bash
source /opt/ros/jazzy/setup.bash
source ~/robotarm_ws/install/setup.bash
ros2 launch robot_bringup bringup.launch.py \
  sim_headless:=true sim_rviz:=false benchmark:=true trials:=1
```

只启动全栈、手动触发单次抓取：

```bash
ros2 launch robot_bringup bringup.launch.py \
  sim_headless:=true sim_rviz:=false benchmark:=false
# 等 /grasp_plan 有输出后
ros2 topic pub --once /grasp_executor/command std_msgs/msg/String "{data: start}"
```

`robot_bringup` 参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `world` | `robot_perception/worlds/grasp_test.world` | Gazebo 场景 |
| `sim_headless` | `false` | 不弹 Gazebo 界面（批量试验建议开启） |
| `sim_rviz` | `true` | 是否启动 RViz |
| `benchmark` | `true` | 整栈就绪后是否自动跑批量试验 |
| `trials` | `1` | 批量轮数 |

带界面会明显降低仿真实时因子（RTF 约 0.65 → 0.35 以下），批量统计请使用
`sim_headless:=true sim_rviz:=false`。

分模块调试：

```bash
ros2 launch robot_arm gazebo.launch.py headless:=true rviz:=false
ros2 launch robot_perception perception.launch.py
ros2 launch robot_arm_moveit_config move_group.launch.py
ros2 launch robot_execution grasp_execution.launch.py
ros2 launch robot_execution benchmark.launch.py     # 默认 30 轮
```

## 验证

- 感知（320×200@10 Hz，30 次采样）：中心误差 0.97 mm，标准差 0。
- 抓取-放置（headless，单轮）：成功，放置偏差 1.1 mm，墙钟约 82 s。
- 夹爪几何：q=0 时内夹持面间距约 39.2 mm，q=-0.33 约 26.2 mm，3 cm 方块有可用过盈。
- 包测试：

```bash
colcon test --packages-select robot_bringup robot_execution robot_grasp_planning
colcon test-result --verbose
```

以上为有限轮次数据，不作为 30 次统计的验收结论。

## 已知限制

- 仅仿真，TCP、手眼、夹持力均未做实机标定。
- 只做俯视位置抓取（固定姿态），没有 6D 姿态估计。
- 抓取失败不会自动重试或重新观测。
- 相机被夹爪部分遮挡，稳定可检测区域约 3 cm × 3 cm。
- Gazebo 的 DART 后端不支持 URDF mimic（日志会报错），夹爪从指依赖
  `gz_ros2_control` 速度跟随。
- `joint_limits.yaml` 的限速必须写成浮点（`1.0`），否则 move_group 启动崩溃。

## 常见问题

**spawner 报 `Could not contact service /controller_manager/list_controllers`**
多为同时跑了两套栈（上一次 Gazebo 未退出）。先清理再启动：

```bash
pgrep -af "gz sim|bringup.launch|move_group|grasp_executor|object_detector"
```

**仿真很慢**：确认 `sim_headless:=true`，用 `pgrep -a -f "gz sim"` 检查命令行是否带
`-s --headless-rendering`；也可在 `robot_arm/configs/camera_config.yaml` 降低分辨率/帧率。

**触发抓取报 `Service compute_ik unavailable`**：`move_group` 未就绪或已崩溃，
等启动 30–40 s，并确认 `ros2 service list | grep compute_ik` 有服务。

**改了 world/YAML 不生效**：安装目录是拷贝，需要重新
`colcon build --packages-select <包名>`。

## 许可

各 ROS 2 包均声明 Apache-2.0；第三方网格与模型素材的许可见对应目录。
