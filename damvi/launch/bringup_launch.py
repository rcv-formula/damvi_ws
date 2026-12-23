from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command
from launch.substitutions import LaunchConfiguration
from launch.substitutions import NotEqualsSubstitution
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from lifecycle_msgs.msg import Transition
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os
import yaml
import time


_PACKAGE_NAME = 'microstrain_inertial_driver'
_DEFAULT_PARAMS_FILE = os.path.join(
    get_package_share_directory(_PACKAGE_NAME),
    'microstrain_inertial_driver_common',
    'config',
    'params.yml'
)
_EMPTY_PARAMS_FILE = os.path.join(
    get_package_share_directory(_PACKAGE_NAME),
    'config',
    'empty.yml'
)


def generate_launch_description():

    joy_teleop_config = os.path.join(
        get_package_share_directory('f1tenth_stack'),
        'config',
        'joy_teleop.yaml'
    )
    vesc_config = os.path.join(
        get_package_share_directory('f1tenth_stack'),
        'config',
        'vesc.yaml'
    )
    sensors_config = os.path.join(
        get_package_share_directory('f1tenth_stack'),
        'config',
        'sensors.yaml'
    )
    mux_config = os.path.join(
        get_package_share_directory('f1tenth_stack'),
        'config',
        'mux.yaml'
    )
    imu_config = os.path.join(
        get_package_share_directory('microstrain_inertial_driver'),
        'config',
        'empty.yaml'
    )
    steering_config = os.path.join(
        get_package_share_directory('damvi_steering'),
        'config',
        'damvi_steering.yaml'
    )

    joy_la = DeclareLaunchArgument(
        'joy_config',
        default_value=joy_teleop_config,
        description='Descriptions for joy and joy_teleop configs')
    vesc_la = DeclareLaunchArgument(
        'vesc_config',
        default_value=vesc_config,
        description='Descriptions for vesc configs')
    sensors_la = DeclareLaunchArgument(
        'sensors_config',
        default_value=sensors_config,
        description='Descriptions for sensor configs')
    mux_la = DeclareLaunchArgument(
        'mux_config',
        default_value=mux_config,
        description='Descriptions for ackermann mux configs')
    imu_la = DeclareLaunchArgument(
        'imu_config',
        default_value=imu_config,
        description='Descriptions for imu configs')
    steering_la = DeclareLaunchArgument(
        'steering_config',
        default_value=steering_config,
        description='RP2350 steering pulse calibration YAML (B200 measured pulse endpoints)')
    rp2350_port_la = DeclareLaunchArgument(
        'rp2350_steering_port',
        default_value='auto',
        description='RP2350 steering USB port; auto for one DAMVI RP2350, empty string disables the bridge')
    
    imu_namespace_la = DeclareLaunchArgument('namespace',   default_value='/',                description='Namespace to use when launching the nodes in this launch file')
    imu_node_name_la = DeclareLaunchArgument('node_name',   default_value=_PACKAGE_NAME,      description='Name to give the Microstrain Inertial Driver node')
    imu_debug_la = DeclareLaunchArgument('debug',       default_value='false',            description='Whether or not to log debug information.')
    imu_param_file_la = DeclareLaunchArgument('params_file', default_value=_EMPTY_PARAMS_FILE, description='Path to file that will load additional parameters')

  # Pass an environment variable to the node to determine if it is in debug or not
    imu_env_val_la = SetEnvironmentVariable('MICROSTRAIN_INERTIAL_DEBUG', value=LaunchConfiguration('debug'))
    microstrain_node = Node(
      package    = _PACKAGE_NAME,
      executable = "microstrain_inertial_driver_node",
      name       = LaunchConfiguration('node_name'),
      namespace  = LaunchConfiguration('namespace'),
      parameters = [
      # Load the default params file manually, since this is a ROS params file, we will need to load the file manually
        yaml.safe_load(open(_DEFAULT_PARAMS_FILE, 'r')),

      # If you want to override any settings in the params.yml file, make a new yaml file, and set the value via the params_file arg
        LaunchConfiguration('params_file'),

      # Supported overrides
        {
            "debug" : LaunchConfiguration('debug')
        },
      ]
    )

    ld = LaunchDescription([joy_la, vesc_la, sensors_la, mux_la, imu_la, steering_la, rp2350_port_la, imu_namespace_la, imu_node_name_la, imu_debug_la, imu_param_file_la, imu_env_val_la, microstrain_node])
    
    
    # imu_node = Node(
    #     package='stella_ahrs',
    #     executable='stella_ahrs_node',
    #     name='stella_ahrs_node',
    #     output='log',
    #     emulate_tty=True,
    #     namespace='/',
    # )
    
    rf_input_node = Node(
        package='rf_joy',
        executable='rf_publisher_node',
        name='rf_publisher_node',
        output='screen'
    )

    rf_joy_node = Node(
        package='rf_joy',
        executable='rf_to_joy_node',
        name='rf_to_joy_node',
        output='screen'
    )

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy',
        parameters=[LaunchConfiguration('joy_config')]
    )
    joy_teleop_node = Node(
        package='joy_teleop',
        executable='joy_teleop',
        name='joy_teleop',
        parameters=[LaunchConfiguration('joy_config')]
    )
    ackermann_to_vesc_node = Node(
        package='vesc_ackermann',
        executable='ackermann_to_vesc_node',
        name='ackermann_to_vesc_node',
        parameters=[LaunchConfiguration('vesc_config')]
    )
    vesc_driver_node = Node(
        package='vesc_driver',
        executable='vesc_driver_node',
        name='vesc_driver_node',
        parameters=[LaunchConfiguration('vesc_config')]
    )
    urg_node = Node(
        package='urg_node',
        executable='urg_node_driver',
        name='urg_node',
        parameters=[LaunchConfiguration('sensors_config')]
    )
    ackermann_mux_node = Node(
        package='ackermann_mux',
        executable='ackermann_mux',
        name='ackermann_mux',
        parameters=[LaunchConfiguration('mux_config')],
        remappings=[('ackermann_cmd_out', 'ackermann_drive')]
    )
    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_baselink_to_laser',
        arguments=['0.27', '0.0', '0.11', '0.0', '0.0', '0.0', 'base_link', 'laser']
    )
    tf_publisher_node = Node(
    	package='f1tenth_stack',
        executable='tf_publisher',
        name='tf_publisher',
        parameters=[LaunchConfiguration('vesc_config')]
    )
    drive_publisher_node = Node(
    	package='f1tenth_stack',
        executable='drive_publisher',
        name='drive_publisher',
        parameters=[LaunchConfiguration('mux_config')]
    )    
    vesc_to_odom_node = Node(
        package='vesc_ackermann',
        executable='vesc_to_odom_node',
        name='vesc_to_odom_node',
        parameters=[LaunchConfiguration('vesc_config')]
    )
    # Steering-only C++ bridge: commands/servo/position -> USB CDC -> RP2350 GPIO15 PWM.
    # Uses vesc_config for servo_min/servo_max. Empty rp2350_steering_port disables it.
    steering_port = LaunchConfiguration('rp2350_steering_port')
    rp2350_steering_node = Node(
        package='damvi_steering',
        executable='damvi_steering_node',
        name='damvi_steering_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            LaunchConfiguration('steering_config'),
            LaunchConfiguration('vesc_config'),
            {'serial_port': ParameterValue(steering_port, value_type=str)},
        ],
        condition=IfCondition(NotEqualsSubstitution(steering_port, ''))
    )

    
    # finalize
    # ld.add_action(imu_node)
    time.sleep(1)
    ld.add_action(joy_node)
    ld.add_action(joy_teleop_node)
    ld.add_action(ackermann_to_vesc_node)
    ld.add_action(rf_input_node)
    ld.add_action(rf_joy_node)
    ld.add_action(vesc_driver_node)
    ld.add_action(vesc_to_odom_node)
    ld.add_action(rp2350_steering_node)
    

    ld.add_action(urg_node)
    ld.add_action(ackermann_mux_node)
    ld.add_action(static_tf_node)
    ld.add_action(tf_publisher_node)
    ld.add_action(drive_publisher_node)


    return ld
