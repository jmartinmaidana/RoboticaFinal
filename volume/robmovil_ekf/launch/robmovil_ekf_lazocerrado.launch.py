from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    debug = LaunchConfiguration('debug')
    detector = LaunchConfiguration('detector')
    kx = LaunchConfiguration('KX')
    ky = LaunchConfiguration('KY')
    kth = LaunchConfiguration('KTH')
    lookahead = LaunchConfiguration('lookahead')
    feedback_source = LaunchConfiguration('feedback_source')
    log_path = LaunchConfiguration('path')

    return LaunchDescription([
        DeclareLaunchArgument('debug', default_value='true'),
        DeclareLaunchArgument('detector', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('KX', default_value='0.4'),
        DeclareLaunchArgument('KY', default_value='0.4'),
        DeclareLaunchArgument('KTH', default_value='3.0'),
        DeclareLaunchArgument('lookahead', default_value='0.1'),
        DeclareLaunchArgument('feedback_source', default_value='ekf'),
        DeclareLaunchArgument('path', default_value='poses_vs_goal_ekf.csv'),

        Node(
            package='imu_laser',
            executable='landmark_detector',
            name='landmark_detector',
            output='screen',
            parameters=[{'publish_robot_frame': 'base_link_ekf'},
                        {"use_sim_time": True}], 
            condition=IfCondition(detector)
        ),

        Node(
            package='imu_laser',
            executable='landmark_detector',
            name='landmark_detector_gt',
            output='screen',
            parameters=[{'publish_robot_frame': 'base_link_gt'},
                        {"use_sim_time": True}], 
            remappings=[
                ('/landmarks_pointcloud', '/landmarks_pointcloud/groundtruth'),
                ('/landmarks', '/landmarks/groundtruth'),
            ],
            condition=IfCondition(detector)
        ),

        Node(
            package='ejercicio_1',
            executable='pioneer_odometry_node',
            name='pioneer_odometry',
            output='screen',
            parameters=[{"use_sim_time": True}]
        ),
    
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_laser',
            arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'laser', "--ros-args", "-log-level", "WARN"],
            parameters=[{"use_sim_time": True}]
        ),

        # EKF node
        Node(
            package='robmovil_ekf',
            executable='localizer',
            name='localizer',
            output='screen',
            parameters=[{'only_prediction': False},
                        {'min_landmark_size': 2},
                        {"use_sim_time": True}],
        ),

        Node(
            package="lazo_cerrado",
            executable="trajectory_follower_cl",
            name="trajectory_follower_cl",
            output="screen",
            parameters=[
                {'use_sim_time': True},
                {"feedback_source": feedback_source},
                {"KX": ParameterValue(kx, value_type=float)},
                {"KY": ParameterValue(ky, value_type=float)},
                {"KTH": ParameterValue(kth, value_type=float)},
                {"lookahead": ParameterValue(lookahead, value_type=float)},
                {"path": log_path},
                {"goal_selection": "PURSUIT_BASED"}, #FIXED_GOAL, PURSUIT_BASED
                {"fixed_goal_x": float(-2.0)},
                {"fixed_goal_y": float(-2.0)},
                {"fixed_goal_a": float(-0.785)}, # -1/2 * PI
            ],
        ),

        Node(
            package="lazo_abierto",
            executable="trajectory_generator",
            name="trajectory_generator",
            output="screen",
            parameters=[
                {'use_sim_time': True},
                {'trajectory_type': 'spline'}, #sin or spline
                {"stepping": float(0.1)},
                {"total_time": float(40.0)},
                {"amplitude": float(1.0)},
                {"cycles": float(1.0)},
                {'spline_waypoints': [
                    0., 0., 0., 0.,
                    100., -2., 0., 2.356,
                    200., -2., -2., -2.356,
                    300., 0., -2., -0.785,
                    400., 0., 0., 0.785
                ]}
            ],
        ),
    ])
