import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from adapt_hand_driver.utility import get_robot_id
    
def generate_launch_description():

    id = get_robot_id("../robot_config")

    # Declare namespace as a launch argument
    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='adapt_' + id,
        description='Namespace for all nodes'
    )

    namespace = LaunchConfiguration('namespace')

    # Declare simulation mode and VSA module launch arguments
    simulation_mode_arg = DeclareLaunchArgument(
        'is_sim',
        default_value='false',
        description='Whether the robot is simulated or not'
    )

    simulation_mode = LaunchConfiguration('is_sim')

    vsa_arg = DeclareLaunchArgument(
        'has_vsa',
        default_value='false',
        description='Whether the robot incorporates a VSA module'
    )

    has_vsa = LaunchConfiguration('has_vsa')

    # Load robot description
    robot_description = os.path.join(get_package_share_directory("adapt_hand_driver"), "urdf", "adapt_hand.urdf.xacro")
    robot_description_config = xacro.process_file(robot_description)

    # Define nodes explicitly with a namespace
    nodes = [
        Node(
            package="adapt_hand_driver",
            executable="adapt_hand_driver_node",
            name="adapt_hand_driver_node",
            namespace=namespace,
            output="screen",
            parameters=[{'is_sim': simulation_mode, 'has_vsa': has_vsa}]
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            namespace=namespace,
            parameters=[{"robot_description": robot_description_config.toxml()}],
            output="screen",
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            namespace=namespace,
            parameters=[{'source_list': ['est_joint_states_sim']}]
        ),
        # Node(
        #     package="rosbridge_server",
        #     executable="rosbridge_websocket.py",
        #     name="rosbridge_server",
        #     namespace=namespace,
        #     output="screen"
        # ),
        Node(
            package="rosapi",
            executable="rosapi_node",
            name="rosapi",
            namespace=namespace,
            output="screen"
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            namespace=namespace,
            arguments=["-d", os.path.join(get_package_share_directory("adapt_hand_driver"), "rviz_config", "rviz_config.rviz")],
            output="screen",
        ),
    ]

    return LaunchDescription([
        namespace_arg,
        simulation_mode_arg,
        vsa_arg,
    ] + nodes)
