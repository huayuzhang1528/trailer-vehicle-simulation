"""Convert this package's Gazebo Classic world and URDF for Gazebo Harmonic at launch (ROS 2 Jazzy)."""
import xml.etree.ElementTree as ET

WORLD_PLUGINS = [
    ('gz-sim-physics-system', 'gz::sim::systems::Physics', ''),
    ('gz-sim-scene-broadcaster-system', 'gz::sim::systems::SceneBroadcaster', ''),
    ('gz-sim-user-commands-system', 'gz::sim::systems::UserCommands', ''),
    ('gz-sim-sensors-system', 'gz::sim::systems::Sensors', '<render_engine>ogre2</render_engine>'),
]

ODOMETRY_PLUGIN = 'gz-sim-odometry-publisher-system'

# Wheels cannot grip without this friction.
GROUND_PLANE = """<model name="ground_plane"><static>true</static><link name="link">
<collision name="collision"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry><surface><friction><ode><mu>100</mu><mu2>50</mu2></ode></friction></surface></collision>
<visual name="visual"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
<material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material></visual></link></model>"""


def _add(parent, tag, text):
    el = ET.SubElement(parent, tag)
    el.text = text


def _remapped_topic(plugin, default):
    for r in plugin.findall('ros/remapping'):
        if r.text and r.text.strip().startswith('~/out:='):
            return r.text.split(':=', 1)[1].strip()
    return default


def _ns(plugin):
    ns = plugin.findtext('ros/namespace', default='').strip('/')
    return '/' + ns if ns else ''


def _convert_sensors(root):
    for sensor in root.iter('sensor'):
        plugin = sensor.find('plugin')
        if plugin is None:
            continue
        ns, frame, stype = _ns(plugin), plugin.findtext('frame_name'), sensor.get('type')
        if stype == 'camera':
            cam = plugin.findtext('camera_name') or sensor.get('name')
            _add(sensor, 'topic', f'{ns}/{cam}/image_raw')
        elif stype == 'ray':
            sensor.set('type', 'gpu_lidar')
            ray = sensor.find('ray')
            if ray is not None:
                ray.tag = 'lidar'
            topic = _remapped_topic(plugin, 'scan')
            _add(sensor, 'topic', topic if topic.startswith('/') else f'{ns}/{topic}')
        else:
            raise ValueError(f'unsupported sensor type {stype!r}')
        if frame:
            _add(sensor, 'gz_frame_id', frame)
        sensor.remove(plugin)


def convert_world(classic_path, out_path):
    root = ET.parse(classic_path).getroot()
    root.set('version', '1.9')
    world = root.find('world')
    for i, (fname, name, body) in enumerate(WORLD_PLUGINS):
        world.insert(i, ET.fromstring(f'<plugin filename="{fname}" name="{name}">{body}</plugin>'))
    for inc in world.findall('include'):
        if inc.findtext('uri', '').strip() == 'model://ground_plane':
            world.remove(inc)
            world.append(ET.fromstring(GROUND_PLANE))
    for coll in root.iter('collision'):  # SDF >= 1.7: visual and collision may not share a name
        coll.set('name', coll.get('name') + '_collision')
    for mat in root.iter('material'):  # Classic shows ambient-only colors; gz ogre2 renders them black
        amb = mat.find('ambient')
        if amb is not None and mat.find('diffuse') is None:
            _add(mat, 'diffuse', amb.text)
    phys = world.find('physics')
    if phys is not None:
        phys.set('type', 'dart')
    gui = world.find('gui')
    if gui is not None:
        world.remove(gui)
    _convert_sensors(root)
    ET.ElementTree(root).write(out_path, encoding='unicode', xml_declaration=True)
    return world.get('name')


def convert_urdf(urdf_text, package_name, share_dir, world_name, model_name):
    """Return (gz_urdf_text, joint_state_gz_topic or None)."""
    root = ET.fromstring(urdf_text)
    prefix = f'package://{package_name}/'
    for mesh in root.iter('mesh'):
        fn = mesh.get('filename', '')
        if fn.startswith(prefix):
            mesh.set('filename', f'file://{share_dir}/{fn[len(prefix):]}')
    _convert_sensors(root)

    for hw in root.iter('hardware'):
        p = hw.find('plugin')
        if p is not None and p.text and p.text.strip() == 'gazebo_ros2_control/GazeboSystem':
            p.text = 'gz_ros2_control/GazeboSimSystem'

    joint_topic = None
    for gz in root.findall('gazebo'):
        for plugin in gz.findall('plugin'):
            if plugin.get('filename') == 'libgazebo_ros2_control.so':
                plugin.set('filename', 'gz_ros2_control-system')
                plugin.set('name', 'gz_ros2_control::GazeboSimROS2ControlPlugin')
                continue
            if plugin.get('filename') == 'libgazebo_ros_p3d.so':
                new = ET.Element('plugin', filename=ODOMETRY_PLUGIN,
                                 name='gz::sim::systems::OdometryPublisher')
                _add(new, 'odom_frame', 'world')
                _add(new, 'robot_base_frame', plugin.findtext('body_name'))
                _add(new, 'odom_topic', '/odom')
                _add(new, 'odom_publish_frequency', plugin.findtext('update_rate'))
                _add(new, 'dimensions', '3')
                gz.remove(plugin)
                gz.append(new)
                continue
            if plugin.get('filename') == 'libgazebo_ros_joint_state_publisher.so':
                joint_topic = f'/world/{world_name}/model/{model_name}/joint_state'
                new = ET.Element('plugin', filename='gz-sim-joint-state-publisher-system',
                                 name='gz::sim::systems::JointStatePublisher')
                for j in plugin.findall('joint_name'):
                    _add(new, 'joint_name', j.text)
                gz.remove(plugin)
                gz.append(new)
    return ET.tostring(root, encoding='unicode'), joint_topic


def bridge_args(sdf_or_urdf_texts, joint_topic=None):
    """parameter_bridge arguments for every converted sensor, /clock, and optional joint states."""
    args = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    for text in sdf_or_urdf_texts:
        for plugin in ET.fromstring(text).iter('plugin'):
            if plugin.get('filename') == ODOMETRY_PLUGIN:
                args.append(f"{plugin.findtext('odom_topic')}@nav_msgs/msg/Odometry[gz.msgs.Odometry")
        for sensor in ET.fromstring(text).iter('sensor'):
            topic = sensor.findtext('topic')
            if sensor.get('type') == 'camera':
                args.append(f'{topic}@sensor_msgs/msg/Image[gz.msgs.Image')
                args.append(f"{topic.rsplit('/', 1)[0]}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo")
            elif sensor.get('type') == 'gpu_lidar':
                args.append(f'{topic}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan')
    if joint_topic:
        args.append(f'{joint_topic}@sensor_msgs/msg/JointState[gz.msgs.Model')
    return args
