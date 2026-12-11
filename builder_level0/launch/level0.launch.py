"""builder's Level 0 on the lab cell: the arm (mock, or the robot PC's), the Allegro hand, and builder_level0.

    ros2 launch builder_level0 level0.launch.py                          # everything mocked
    ros2 launch builder_level0 level0.launch.py mode:=hardware hand:=none # the real arm, no hand
    ros2 launch builder_level0 level0.launch.py mode:=hardware hand:=driver

builder_level0 streams joint positions to forward_position_controller, so nothing else may publish to it. That is
why this file doesn't include lbr_allegro.launch.py, whose servo:=true starts MoveIt Servo (a second publisher there)
and whose servo:=false loads joint_trajectory_controller instead.

mode:=mock brings up the arm on mock ros2_control with forward_position_controller. mode:=hardware brings up no arm
here: the robot PC runs, first,
    ros2 launch lbr_bringup hardware.launch.py model:=med14_allegro ctrl:=forward_position_controller
hand:=driver needs the CAN bus up first (see lbr_allegro.launch.py).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    mode, hand, rviz = LaunchConfiguration("mode"), LaunchConfiguration("hand"), LaunchConfiguration("rviz")
    lbr_bringup = FindPackageShare("lbr_bringup")
    hand_remap = [("allegroHand/joint_states", "/lbr/joint_states")]  # one joint_states for the arm and hand
    ld = LaunchDescription([
        DeclareLaunchArgument("mode", default_value="mock", choices=["mock", "hardware"],
                              description="mock: the arm on mock ros2_control; hardware: the robot PC's arm"),
        DeclareLaunchArgument("hand", default_value="mock", choices=["driver", "mock", "none"],
                              description="driver: the real hand over CAN; mock: the stack's mock node; none"),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("model", default_value="med14_allegro"),
        DeclareLaunchArgument("which_hand", default_value="right"),
        DeclareLaunchArgument("which_type", default_value="B"),
        DeclareLaunchArgument("can_device", default_value="can0"),
        DeclareLaunchArgument("mock_contact_at", default_value="0.0",
                              description="hand:=mock only: joint travel (rad) at which the mock fingers touch"),
    ])
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource([PathJoinSubstitution([lbr_bringup, "launch", "mock.launch.py"])]),
        launch_arguments={"model": LaunchConfiguration("model"), "ctrl": "forward_position_controller"}.items(),
        condition=IfCondition(PythonExpression(["'", mode, "' == 'mock'"])),
    ))
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource([PathJoinSubstitution([lbr_bringup, "launch", "rviz.launch.py"])]),
        condition=IfCondition(rviz),
    ))
    ld.add_action(Node(
        package="allegro_hand_controllers", executable="allegro_node_grasp", name="allegro_node_grasp",
        output="screen", remappings=hand_remap, arguments=["true"],  # polling the CAN bus
        parameters=[{"hand_info/which_hand": LaunchConfiguration("which_hand"),
                     "hand_info/which_type": LaunchConfiguration("which_type"),
                     "comm/CAN_CH": LaunchConfiguration("can_device")}],
        condition=IfCondition(PythonExpression(["'", hand, "' == 'driver'"])),
    ))
    ld.add_action(Node(
        package="allegro_hand_controllers", executable="allegro_mock_node.py", name="allegro_mock_node",
        output="screen", remappings=hand_remap,
        parameters=[{"tactile_contact_at": LaunchConfiguration("mock_contact_at")}],
        condition=IfCondition(PythonExpression(["'", hand, "' == 'mock'"])),
    ))
    ld.add_action(Node(
        package="builder_level0", executable="level0_node", name="builder_level0", output="screen",
        parameters=[{"mode": mode, "hand": hand}],
    ))
    return ld
