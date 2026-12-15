# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""
Single launch entry for the Phase 2 pick-and-place stack.

本文件不定义任何节点，只负责：
1. 声明可调参数（世界文件、无界面渲染、RViz、是否跑批量试验、试验次数）；
2. 按固定顺序 include 各功能包自己的 launch 文件；
3. 在仿真、控制器和 MoveIt 就绪后（延迟 35 s）再启动批量试验。
单独调试某个功能时，仍可直接运行对应包的 launch。
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Combine the package launch files and forward arguments."""
    # 注意：这里刻意用 sim_headless / sim_rviz 命名。若 bringup 自己也声明
    # headless/rviz，再把 LaunchConfiguration('headless') 传给被 include 的
    # gazebo.launch.py，子 launch 里同名参数会解析成它自己的默认值（false），
    # 导致 headless:=true 失效、Gazebo 以带界面的方式启动并拖慢仿真。
    world = LaunchConfiguration('world')
    sim_headless = LaunchConfiguration('sim_headless')
    sim_rviz = LaunchConfiguration('sim_rviz')
    benchmark = LaunchConfiguration('benchmark')
    trials = LaunchConfiguration('trials')
    # 在描述阶段解析各包的安装目录（share/），用于定位它们的 launch 文件。
    arm_root = Path(get_package_share_directory('robot_arm'))
    perception_root = Path(get_package_share_directory('robot_perception'))
    moveit_root = Path(get_package_share_directory('robot_arm_moveit_config'))
    execution_root = Path(get_package_share_directory('robot_execution'))
    return LaunchDescription([
        # ---------- 可调参数 ----------
        # Gazebo 世界文件：默认使用感知包里的抓取测试场景
        # （桌子 + 3 cm 红方块 + 绿色放置区标记）。
        DeclareLaunchArgument(
            'world',
            default_value=str(perception_root / 'worlds/grasp_test.world'),
            description='Gazebo world with the grasp test scene',
        ),
        # 无界面渲染：true 时 Gazebo 用 server-only + EGL，不弹图形窗口。
        # 注意：带 GUI（false）时渲染负载很重，仿真 RTF 会从约 0.6 掉到 0.3 以下。
        DeclareLaunchArgument(
            'sim_headless', default_value='false',
            description='Use server-only rendering for Gazebo',
        ),
        # 是否启动 RViz（只影响可视化，不影响算法，但会占用 CPU/GPU）。
        DeclareLaunchArgument(
            'sim_rviz', default_value='true', description='Start RViz',
        ),
        # 是否在整栈就绪后自动启动随机化批量试验（默认启动 1 轮）。
        DeclareLaunchArgument(
            'benchmark', default_value='true',
            description='Start the randomized benchmark after the stack is up',
        ),
        # 批量试验次数，仅在 benchmark:=true 时生效。
        DeclareLaunchArgument(
            'trials', default_value='1', description='Benchmark trial count',
        ),

        # ---------- 第 1 步：仿真 ----------
        # robot_arm/gazebo.launch.py：
        #   - 启动 Gazebo Sim 并加载 world；
        #   - spawn 机械臂、桥接相机/点云/关节状态；
        #   - 加载 joint_state_broadcaster、arm_controller、
        #     gripper_position_controller；
        #   - 把机械臂摆到观察姿态、夹爪归零。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(arm_root / 'launch/gazebo.launch.py')),
            launch_arguments={
                'world': world, 'headless': sim_headless, 'rviz': sim_rviz,
            }.items(),
        ),

        # ---------- 第 2 步：感知 ----------
        # robot_perception/perception.launch.py：
        #   object_detector 订阅 RGB-D 与 TF，做红色分割、深度反投影，
        #   发布 /perception/detection（位置 JSON）与 /perception/object_pose。
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(perception_root / 'launch/perception.launch.py'),
        )),

        # ---------- 第 3 步：运动规划 ----------
        # robot_arm_moveit_config/move_group.launch.py：
        #   启动 move_group，提供 /compute_ik、/plan_kinematic_path、
        #   /compute_cartesian_path、/apply_planning_scene 和
        #   /execute_trajectory；执行器依赖这些接口。
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(moveit_root / 'launch/move_group.launch.py'),
        )),

        # ---------- 第 4 步：抓取规划与执行 ----------
        # robot_execution/grasp_execution.launch.py 内部会启动：
        #   - robot_grasp_planning/grasp_pose_generator：由检测结果生成
        #     pregrasp/approach/lift/retreat/place 位姿，发布 /grasp_plan；
        #   - robot_execution/grasp_executor：等待 /grasp_executor/command，
        #     执行 IK→接近→闭爪→抬升→放置→回观察位，发布 /grasp_result。
        # 注意：它不会自动动作，需要手动发 "start" 或由批量试验触发。
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(execution_root / 'launch/grasp_execution.launch.py'),
        )),

        # ---------- 第 5 步（可选）：批量试验 ----------
        # 延迟 35 s 再启动，等待 Gazebo 加载世界、控制器激活和 MoveIt 初始化；
        # 否则第一轮可能在服务/相机就绪前就设置方块位姿。
        # benchmark:=true 时才启动：
        #   grasp_benchmark 会随机移动方块（仅随机化/评估用途），
        #   等感知给出与请求位置一致的结果后触发执行器，
        #   最后用 Gazebo 真值判断是否放到绿色放置区，并写 JSON 结果。
        TimerAction(
            period=35.0,
            actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(execution_root / 'launch/benchmark.launch.py'),
                ),
                launch_arguments={'trials': trials}.items(),
                condition=IfCondition(benchmark),
            )],
        ),
    ])
