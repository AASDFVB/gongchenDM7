"""一条命令启动：关节滑块 + robot_state_publisher + RViz。

滑块拖动的值 → /rebotarm/joint_states → robot_state_publisher → TF → RViz 模型跟着动。

用法:
    cd ~/Desktop/gongchenDM7/ros2_ws_skeleton
    source /opt/ros/jazzy/setup.bash
    source install/local_setup.bash
    ros2 launch rebotarm_mujoco joint_slider_rviz.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_share = FindPackageShare("rebotarm_bringup")
    mujoco_share = FindPackageShare("rebotarm_mujoco")

    arm_namespace = LaunchConfiguration("arm_namespace")
    publish_hz = LaunchConfiguration("publish_hz")
    use_rviz = LaunchConfiguration("use_rviz")
    frame_id = LaunchConfiguration("frame_id")

    urdf_file = PathJoinSubstitution(
        [bringup_share, "description", "urdf", "ReBot_Arm_DM.urdf"]
    )
    # 复用 bringup 里同一个 URDF 兼容处理脚本，保证 RViz 材质/多 visual 正常
    rviz_urdf_compat = PathJoinSubstitution(
        [bringup_share, "launch", "rviz_urdf_compat.py"]
    )
    rviz_config = PathJoinSubstitution([bringup_share, "rviz", "rebotarm.rviz"])

    robot_description = ParameterValue(
        Command(["python3 ", rviz_urdf_compat, " ", urdf_file]), value_type=str
    )

    joint_state_topic = ["/", arm_namespace, "/joint_states"]
    real_joint_state_topic = ["/", arm_namespace, "/real_joint_states"]

    return LaunchDescription(
        [
            DeclareLaunchArgument("arm_namespace", default_value="rebotarm"),
            DeclareLaunchArgument("publish_hz", default_value="30.0"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("frame_id", default_value="base_link"),

            # ① 关节滑块（发布 /rebotarm/joint_states）
            Node(
                package="rebotarm_mujoco",
                executable="joint_slider_gui",
                name="rebotarm_joint_slider_gui",
                output="screen",
                parameters=[
                    {
                        "joint_state_topic": joint_state_topic,
                        "real_joint_state_topic": real_joint_state_topic,
                        "publish_hz": publish_hz,
                        "arm_namespace": arm_namespace,
                    }
                ],
            ),

            # ② 机器人模型发布（把 /joint_states 映射到滑块的 topic）
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[
                    {
                        "robot_description": robot_description,
                        "frame_prefix": "",
                        "use_sim_time": False,
                    }
                ],
                remappings=[("/joint_states", joint_state_topic)],
            ),

            # ③ RViz
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": False}],
                condition=IfCondition(use_rviz),
            ),
        ]
    )
