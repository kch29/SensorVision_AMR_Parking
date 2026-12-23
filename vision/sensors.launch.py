"""Bridge the AMR sensors to ROS 2, publish sensor TF frames, locate the car ahead, propose how to
drive under it, judge the lift and open RViz.

    ros2 launch vision/sensors.launch.py [rviz:=false] [mapping:=true | locate:=true]

mapping:=true also draws a map with slam_toolbox (vision/slam.yaml) and opens the map view instead.
locate:=true also finds the robot on maps/car_park with AMCL (vision/locate.yaml), same view, and
proposes how to drive to a bay.

Needs the simulation running with sensors (bash start.sh drive sensors).
"""
from math import pi
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from sensors import CAMERA, CAMERA_OPTICAL_FRAME, LIDARS  # noqa: E402

SIM_TIME = {'use_sim_time': True}


def static_tf(parent, child, x=0., y=0., z=0., roll=0., pitch=0., yaw=0.):
    values = dict(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw)
    args = [text for key, value in values.items() for text in ('--' + key, str(value))]
    return Node(package='tf2_ros', executable='static_transform_publisher', name=child + '_tf',
                arguments=args + ['--frame-id', parent, '--child-frame-id', child],
                parameters=[SIM_TIME])


def program(name, *more, **options):
    return ExecuteProcess(name=name, output='screen', cmd=[
        sys.executable, str(HERE / (name + '.py')), '--ros-args', '-p', 'use_sim_time:=true', *more], **options)


def generate_launch_description():
    mapping, locate = LaunchConfiguration('mapping'), LaunchConfiguration('locate')
    on_map = PythonExpression(["'true' in ('", mapping, "', '", locate, "')"])
    settings = str(HERE / 'locate.yaml')
    # In locate mode scan_odometry.py sends odom -> base_link. The wheels then report on /wheel_tf, which
    # tire_detector keeps using: align_controller and lift_monitor also count in wheel odometry (/odom).
    wheel_tf = PythonExpression(["'/wheel_tf' if '", locate, "' == 'true' else '/tf'"])
    frames = [static_tf('base_link', m.frame, m.x, m.y, m.z, pitch=m.pitch, yaw=m.yaw)
              for m in (*LIDARS, CAMERA)]
    frames.append(static_tf(CAMERA.frame, CAMERA_OPTICAL_FRAME, roll=-pi / 2, yaw=-pi / 2))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('mapping', default_value='false'),
        DeclareLaunchArgument('locate', default_value='false'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='sensor_bridge',
             parameters=[{'config_file': str(HERE / 'bridge.yaml')}, SIM_TIME],
             remappings=[('/tf', wheel_tf)]),
        *frames,
        program('tire_detector', '-r', ['/tf:=', wheel_tf]),
        *[program(name) for name in ('align_controller', 'lift_monitor')],
        program('scan_merger', condition=IfCondition(on_map)),
        *[program(name, condition=IfCondition(locate)) for name in ('scan_odometry', 'bay_filter', 'route_controller')],
        program('map_recorder', condition=IfCondition(mapping)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([FindPackageShare('slam_toolbox'), '/launch/online_sync_launch.py']),
            launch_arguments={'use_sim_time': 'true', 'slam_params_file': str(HERE / 'slam.yaml')}.items(),
            condition=IfCondition(mapping)),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[settings, {'yaml_filename': str(HERE.parent / 'maps/car_park_amcl.yaml')}],
             condition=IfCondition(locate)),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[settings], condition=IfCondition(locate)),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='locate_manager',
             output='screen', parameters=[SIM_TIME, {'autostart': True, 'node_names': ['map_server', 'amcl']}],
             condition=IfCondition(locate)),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', PythonExpression([
                 repr(str(HERE)), " + ('/mapping.rviz' if ", on_map, " else '/sensors.rviz')"])],
             parameters=[SIM_TIME],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
