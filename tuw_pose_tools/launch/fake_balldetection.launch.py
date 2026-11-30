from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='namespace of the node and its relative topics (e.g. r0 --> output on /r0/ball01)')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='use simulation clock (true for gz)')

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    balls = ['ball01', 'ball02', 'ball03', 'ball04', 'ball05']

    # parameters of the noise node as launch arguments (defaults of tuw_pose_tools noise, see README.md)
    # e.g. ros2 launch tuw_pose_tools fake_balldetection.launch.py skip_rate:=0.3 max_r:=1.5
    noise_parameter_defaults = [
        ('skip_rate', '0.1', 'probability that a pose is not published (0.0 = always published, 1.0 = never)'),
        ('noise_radius', '0.0005', 'constant noise sigma on the distance [m]'),
        ('noise_angle', '0.0001', 'constant noise sigma on the angles [rad]'),
        ('sigma_radius', '0.001', 'distance noise sigma, scaled with r^2 [m]'),
        ('sigma_angle', '0.0002', 'angle noise sigma, scaled with 1/r^2 [rad]'),
        ('fov_phi', '1.2', 'horizontal (azimuthal) field of view [rad]'),
        ('fov_theta', '2.2', 'vertical (polar) field of view [rad]'),
        ('min_r', '0.01', 'minimum detection range [m]'),
        ('max_r', '2.0', 'maximum detection range [m]'),
    ]
    noise_parameter_args = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, description in noise_parameter_defaults
    ]
    # value_type=float: an argument like max_r:=2 is still passed as double to the node
    noise_parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=float)
        for name, _, _ in noise_parameter_defaults
    }

    # fake ball detection: adds detection noise to the ground truth ball poses (see README.md, noise)
    # one node per ball: ballXX/ground_truth/pose (PoseStamped, frame world, from the ros_gz_bridge vehicle.yaml)
    #   --> transformed into frame_id --> ballXX (PointStamped), no pose topic
    noise_nodes = [
        Node(
            package='tuw_pose_tools',
            executable='noise',
            name=f'fake_balldetection_{ball}',
            namespace=LaunchConfiguration('namespace'),
            remappings=[('input', f'{ball}/ground_truth_detection/pose'),
                        ('point', ball)],
            parameters=[noise_parameters,
                        {'publish_pose': False,
                         'publish_point': True,
                         'use_sim_time': use_sim_time}],
            output='screen',
        )
        for ball in balls
    ]
    
    return LaunchDescription([
        namespace_arg,
        use_sim_time_arg,
        *noise_parameter_args,
        *noise_nodes,
    ])
