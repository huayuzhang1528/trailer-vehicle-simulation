from pathlib import Path
import json
import os
import sys
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'trailer_vehicle_sim'
MODEL = 'trailer_vehicle'
CONTROLLERS = ['joint_state_broadcaster', 'position_controller', 'velocity_controller']
# Start pose (x, y, yaw) for worlds where the origin is not drivable: behind the start line, facing along the lane.
SPAWN_POSES = {'silverstone': ('14.53', '-23.93', '0.838')}


def _has_package(name):
    try:
        get_package_share_directory(name)
        return True
    except PackageNotFoundError:
        return False


def _arg(context, name):
    return LaunchConfiguration(name).perform(context)


def _spawn_args(world):
    x, y, yaw = SPAWN_POSES.get(world.stem, ('0', '0', '0'))
    return ['-x', x, '-y', y, '-z', '.064', '-Y', yaw]


def _model_path(variable, folder):
    paths = [str(folder/'models'), os.environ.get(variable, '')]
    return SetEnvironmentVariable(variable, os.pathsep.join(p for p in paths if p))


def classic_nodes(context, folder, description, world):
    # Resolve mesh resources for both the Gazebo server and client.
    description = description.replace(f"package://{PACKAGE}/", folder.as_uri() + "/")
    nodes = [
        _model_path('GAZEBO_MODEL_PATH', folder),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('gazebo_ros'))/'launch/gazebo.launch.py')),launch_arguments={'world':str(world),'gui':_arg(context,'gz_gui')}.items()),
        Node(package='gazebo_ros',executable='spawn_entity.py',arguments=['-entity',MODEL,'-topic','robot_description']+_spawn_args(world),output='screen'),
    ]
    return nodes, description


def gz_nodes(context, folder, description, world):
    # ROS 2 Jazzy + Gazebo Harmonic: convert the Classic world/URDF at launch, bridge topics to ROS.
    sys.path.insert(0, str(folder/'launch'))
    import gz_compat
    out_dir = Path(os.environ.get('ROS_LOG_DIR', '/tmp'))
    out_dir.mkdir(parents=True, exist_ok=True)
    gz_world = out_dir/(world.stem + '_gz.sdf')
    world_name = gz_compat.convert_world(world, gz_world)
    gz_urdf, joint_topic = gz_compat.convert_urdf(description, PACKAGE, folder, world_name, MODEL)
    gz_urdf_path = out_dir/'vehicle_gz.urdf'
    gz_urdf_path.write_text(gz_urdf)

    gz_args = f'-r {gz_world}'
    if _arg(context, 'gz_gui').lower() != 'true':
        gz_args = '-s ' + gz_args
    nodes = [
        _model_path('GZ_SIM_RESOURCE_PATH', folder),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('ros_gz_sim'))/'launch/gz_sim.launch.py')),launch_arguments={'gz_args':gz_args,'on_exit_shutdown':'true'}.items()),
        Node(package='ros_gz_sim',executable='create',arguments=['-world',world_name,'-file',str(gz_urdf_path),'-name',MODEL]+_spawn_args(world),output='screen'),
        Node(package='ros_gz_bridge',executable='parameter_bridge',name='sensor_bridge',
             arguments=gz_compat.bridge_args([gz_world.read_text(), gz_urdf], joint_topic),
             remappings=[(joint_topic,'/joint_states')] if joint_topic else [],
             parameters=[{'use_sim_time':True}],output='screen'),
    ]
    # gz_ros2_control reads robot_description from robot_state_publisher, so it must see the gz hardware names.
    return nodes, gz_urdf


def setup(context):
    folder=Path(get_package_share_directory(PACKAGE))
    static=_arg(context,'static_test').lower()=='true'
    description=(folder/'urdf'/('vehicle_sensors_static.urdf' if static else 'vehicle_sensors_dynamic.urdf')).read_text()
    description=description.replace(f'$(find {PACKAGE})', str(folder))
    # Humble gazebo_ros2_control passes this XML through a ROS parameter override.
    # Remove XML comments containing YAML-significant text before that parsing step.
    description=ET.tostring(ET.fromstring(description), encoding='unicode')
    world_arg=_arg(context,'world')
    world=Path(world_arg) if os.path.isabs(world_arg) else folder/'worlds'/(world_arg if world_arg.endswith('.world') else world_arg+'.world')
    if _has_package('gazebo_ros'):
        nodes, rsp_description = classic_nodes(context, folder, description, world)
    elif _has_package('ros_gz_sim'):
        nodes, rsp_description = gz_nodes(context, folder, description, world)
    else:
        raise RuntimeError('Neither gazebo_ros (Gazebo Classic) nor ros_gz_sim (Gazebo Harmonic) is installed.')
    nodes.append(Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':rsp_description,'use_sim_time':True}]))
    if _arg(context,'rviz').lower()=='true':
        nodes.append(Node(package='rviz2',executable='rviz2',arguments=['-d',str(folder/'config/vehicle_sensors.rviz')],parameters=[{'use_sim_time':True}]))
    if static:
        names=json.loads((folder/'config/sensor_mounts.json').read_text())['movable_joints']
        nodes.append(Node(package=PACKAGE,executable='static_joint_states.py',parameters=[{'use_sim_time':True,'joint_names':names}]))
    else:
        nodes += [Node(package='controller_manager',executable='spawner',arguments=[c,'--controller-manager-timeout','60'],output='screen') for c in CONTROLLERS]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('static_test',default_value='true',description='true: fixed sensor inspection; false: driving model with ros2_control'),
        DeclareLaunchArgument('world',default_value='sensor_check',description='world in worlds/ (e.g. sensor_check, empty, silverstone) or an absolute path'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('gz_gui',default_value='true',description='show the Gazebo window'),
        OpaqueFunction(function=setup),
    ])
