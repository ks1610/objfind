
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_ros.descriptions
from launch.substitutions import Command
from launch.substitutions import PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.actions import OpaqueFunction
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
import os
 
    
def generate_launch_description():

    ld = LaunchDescription()

    xacro_path = 'nav2_mobile_robot.xacro'
    
    robot_description = PathJoinSubstitution([
        get_package_share_directory('nav2_mobile_robot'),	
        xacro_path
    ])
    
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',        
        parameters=[{
            'robot_description':Command(['xacro ', robot_description])
        }]
    )
    
    joint_state_publisher_node = Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            parameters=[{
                'robot_description':Command(['xacro ', robot_description])
            }]
        )
    # Spawn
    spawn_node = Node(package='ros_gz_sim', executable='create',
                 arguments=[
                    '-name', 'diff_drive',
                    '-x', '0',
                    '-y', '0',
                    '-z', '0.1',
                    '-r', '0',
                    '-p', '0',
                    '-Y', '0',
                    '-topic', '/robot_description'],
                 output='screen')
    #pkg_nav2_mobile_robot = get_package_share_directory( 'nav2_mobile_robot')
    #ign_resource_path = SetEnvironmentVariable(
    #    name='IGN_GAZEBO_RESOURCE_PATH',
    #    value=[os.path.join(pkg_nav2_mobile_robot   )])
    #
    sdf_file_path = os.path.join(
        FindPackageShare('seek_and_go_world').find('seek_and_go_world'),
        'world',
        'seek_and_go.sdf'
    )

    pkg_model_directory = os.path.join(get_package_share_directory('seek_and_go_world'), 'models')
    
    current_gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_resource_paths = pkg_model_directory + (':' + current_gz_path if current_gz_path else '')

    current_ign_path = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    ign_resource_paths = pkg_model_directory + (':' + current_ign_path if current_ign_path else '')

    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[gz_resource_paths]
    )
    ign_resource_path = SetEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=[ign_resource_paths]
    )
    print("pkg_model_directory: ", pkg_model_directory)
    
    ignition_gazebo_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            ])
        ),
        launch_arguments={
            'gz_args': f'-r -v 4  {sdf_file_path}'
        }.items()
    )
    
    
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['lidar@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
                '/lidar/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked',
                '/odom/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                'cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/depth/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                '/model/diff_drive/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry'],                
        output='screen',
        remappings=[
            ('/model/diff_drive/odometry', '/odom'),
            ('/odom/tf', '/tf'),
        ])
    
    ld.add_action( gz_resource_path )
    ld.add_action( ign_resource_path )
    ld.add_action( robot_state_publisher_node )
    ld.add_action( spawn_node )
    ld.add_action( ignition_gazebo_node )
    ld.add_action( bridge )
    
    return ld


