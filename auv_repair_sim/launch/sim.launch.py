"""ros2 launch auv_repair_sim sim.launch.py  [filter:=robot_localization] [bad_dvl:=true] [mission:=false] [gui:=false] [view:=true]"""
import pathlib
import tempfile
import xml.etree.ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def filters(context, share, markers):
    """robot_localization beside our own filter, and the node that compares them."""
    chosen = LaunchConfiguration('filter').perform(context)
    compare = Node(package='auv_repair_sim', executable='compare', output='screen',
                   parameters=[{'use_sim_time': True, 'filter': chosen, 'markers': markers}])
    try:
        get_package_share_directory('robot_localization')
    except PackageNotFoundError:
        hint = 'robot_localization is not installed. Run: sudo apt install ros-lyrical-robot-localization'
        if chosen == 'robot_localization':
            raise RuntimeError(hint)
        return [LogInfo(msg=hint + ' (continuing with kalman only)'), compare]
    s = yaml.safe_load((share / 'config/vehicle.yaml').read_text())['start']
    start = [float(a) for a in (s['x'], s['y'], s['z'], 0, 0, s['yaw'])] + [0.0] * 9
    # A lifecycle node in ROS 2 Lyrical: autostart configures and activates it
    return [compare, LifecycleNode(
        package='robot_localization', executable='ekf_node', name='robot_localization', namespace='', autostart=True, output='screen',
        parameters=[str(share / 'config/robot_localization.yaml'), {'use_sim_time': True, 'initial_state': start}],
        remappings=[('odometry/filtered', '/filters/robot_localization'), ('set_pose', '/filters/set_pose')])]


def setup(context):
    on = lambda n: LaunchConfiguration(n).perform(context).lower() in ('true', '1')
    share = pathlib.Path(get_package_share_directory('auv_repair_sim'))
    sdf = xacro.process_file(str(share / 'worlds/pool.sdf.xacro'), mappings={'pkg': str(share)}).toprettyxml()
    world = pathlib.Path(tempfile.mkdtemp(prefix='auv_repair_sim_')) / 'pool.sdf'
    world.write_text(sdf)
    camera_x = float(ET.fromstring(sdf).find(".//sensor[@name='camera']/pose").text.split()[0])

    gz_args = f'-r -v 1 {world}' + (f" --gui-config {share / 'config/gui.config'}" if on('gui') else ' -s --headless-rendering')
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(pathlib.Path(get_package_share_directory('ros_gz_sim')) / 'launch/gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    params = [{'use_sim_time': True, 'camera_x': camera_x, 'bad_dvl': on('bad_dvl')}]
    node = lambda name: Node(package='auv_repair_sim', executable=name, parameters=params, output='screen')
    actions = [gz, Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                        parameters=[{'config_file': str(share / 'config/bridge.yaml'), 'use_sim_time': True}])]
    actions += [node(n) for n in ('firmware', 'sensors', 'kalman', 'crack_detector', 'arm', 'sealant')]
    actions += filters(context, share, on('gui') and on('markers'))
    if on('mission'):
        actions.append(node('mission'))
    if on('view'):
        actions.append(Node(package='rqt_image_view', executable='rqt_image_view', arguments=['/crack/image']))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('mission', default_value='true', description='Run the automatic mission'),
        DeclareLaunchArgument('view', default_value='false', description='Show the crack detector image'),
        DeclareLaunchArgument('filter', default_value='kalman', choices=['kalman', 'robot_localization'],
                              description='Which position filter steers the vehicle'),
        DeclareLaunchArgument('bad_dvl', default_value='false', description='Add false DVL readings, about one every 5 s'),
        DeclareLaunchArgument('markers', default_value='true', description='Show the estimated positions as coloured balls'),
        OpaqueFunction(function=setup)])
