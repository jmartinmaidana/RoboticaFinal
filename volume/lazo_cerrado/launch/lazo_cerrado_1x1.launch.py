from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    kx = LaunchConfiguration('KX')
    ky = LaunchConfiguration('KY')
    kth = LaunchConfiguration('KTH')
    lookahead = LaunchConfiguration('lookahead')
    feedback_source = LaunchConfiguration('feedback_source')
    log_path = LaunchConfiguration('path')

    return LaunchDescription([
        DeclareLaunchArgument('KX', default_value='0.4'),
        DeclareLaunchArgument('KY', default_value='0.4'),
        DeclareLaunchArgument('KTH', default_value='3.0'),
        DeclareLaunchArgument('lookahead', default_value='0.1'),
        DeclareLaunchArgument('feedback_source', default_value='odometry'),
        DeclareLaunchArgument('path', default_value='poses_vs_goal_1x1.csv'),

        Node(
            package="ejercicio_1",
            executable="pioneer_odometry_node",
            name="pioneer_odometry",
            output="screen",
            parameters=[{'use_sim_time': True}]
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
                {"goal_selection": "PURSUIT_BASED"},
                {"fixed_goal_x": float(-1.0)},
                {"fixed_goal_y": float(-1.0)},
                {"fixed_goal_a": float(-0.785)},
            ],
        ),

        Node(
            package="lazo_abierto",
            executable="trajectory_generator",
            name="trajectory_generator",
            output="screen",
            parameters=[
                {'use_sim_time': True},
                {'trajectory_type': 'spline'},
                {"stepping": float(0.1)},
                {"total_time": float(40.0)},
                {"amplitude": float(1.0)},
                {"cycles": float(1.0)},
                {'spline_waypoints': [
                    0., 0., 0., 0.,
                    50., -1., 0., 2.356,
                    100., -1., -1., -2.356,
                    150., 0., -1., -0.785,
                    200., 0., 0., 0.785
                ]}
            ],
        ),

        Node(
            package="lazo_cerrado",
            executable="logger",
            name="logger",
            output="screen",
            parameters=[{'use_sim_time': True}]
        ),
    ])
