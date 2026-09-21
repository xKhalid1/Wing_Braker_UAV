"""Full-stack launch: PX4 SITL + Gazebo + bridges + interceptor nodes.

Usage:
    ros2 launch wingbreaker_uav wingbreaker.launch.py
    ros2 launch wingbreaker_uav wingbreaker.launch.py intruder_mode:=static
    ros2 launch wingbreaker_uav wingbreaker.launch.py approval_mode:=llm run_llm:=true
    ros2 launch wingbreaker_uav wingbreaker.launch.py with_qgc:=true
    ros2 launch wingbreaker_uav wingbreaker.launch.py night:=true headless:=true

All paths resolve inside THIS checkout (~/UAV_PROJECT_REMASTERED).

Startup order (why): the px4 binary re-sources its own rootfs/gz_env.sh at
boot, which resets PX4_GZ_WORLDS to the PX4 tree — and it spawns the drone
model via file://${PX4_GZ_MODELS}/... (NOT via GZ_SIM_RESOURCE_PATH). So:
  * worlds come from a gz server WE start first on this checkout's
    sim/worlds (day + night); px4 sees "gazebo already running" and attaches
    instead of launching its own world;
  * the drone model inside ~/PX4-Autopilot was updated under the user's
    explicit copy-first permission (backup: model.sdf.pre_remastered_backup
    next to it; our source of truth stays sim/models/zam_uav_v2/model.sdf
    with byte backup model.sdf.orig). Nothing else in PX4 is touched.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, \
    RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

PX4_DIR = os.path.expanduser('~/PX4-Autopilot')
# NOTE: remastered checkout — never point back at ~/UAV_Project, and never
# write into ~/PX4-Autopilot (see sim/README.md for the copy-first rule).
REMASTERED_DIR = os.path.expanduser('~/UAV_PROJECT_REMASTERED')


def _sim_dir(*parts):
    """Resolve a path under this checkout's sim/ (dev or installed layout)."""
    try:
        if os.path.isdir(os.path.join(REMASTERED_DIR, 'sim', 'models')):
            return os.path.join(REMASTERED_DIR, 'sim', *parts)
        share = get_package_share_directory('wingbreaker_uav')
        return os.path.join(os.path.dirname(share), '..', 'sim', *parts)
    except Exception:  # noqa: BLE001
        return os.path.join(REMASTERED_DIR, 'sim', *parts)


def _sim_models_path():
    return _sim_dir('models')


def generate_launch_description():
    intruder_mode = LaunchConfiguration('intruder_mode')
    approval_mode = LaunchConfiguration('approval_mode')
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')

    config = PathJoinSubstitution([
        FindPackageShare('wingbreaker_uav'), 'config', 'uav.yaml'])
    pkg_share = get_package_share_directory('wingbreaker_uav')
    intruder_script = os.path.join(pkg_share, 'scripts', 'intruder_sim.py')
    novnc_script = os.path.join(pkg_share, 'scripts', 'novnc_bridge.py')

    # --- simulation backend ---
    # Headless rendering for weak hardware: PX4's gz runner honours
    # HEADLESS=1; also pass GZ headless hint for direct gz invocations.
    px4_env = {
        **os.environ,
        'PX4_SYS_AUTOSTART': '4031',
        'PX4_SIM_MODEL': 'gz_zam_uav_v2',
        # world selected via launch arg (day/night variants in sim/worlds)
        # NOTE: LaunchConfiguration objects are substituted at launch time;
        # ExecuteProcess env accepts substitutions.
        'PX4_GZ_WORLD': world,
        # Point PX4 at THIS checkout's worlds (day + night) without touching
        # the PX4 tree: px4-rc.gzsim launches ${PX4_GZ_WORLDS}/${PX4_GZ_WORLD}.
        'PX4_GZ_WORLDS': _sim_dir('worlds'),
        # Spawn on top of the runway (model centre at z=17; +0.5 clearance)
        'PX4_GZ_MODEL_POSE': '37,18,6.5',
        # make sure OUR copies of the custom models win resolution order
        'GZ_SIM_RESOURCE_PATH':
            _sim_models_path() + ':' +
            os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
    }

    # --- our gz server FIRST (worlds from this checkout, day + night) ---
    # PX4 server config = the sensors system (ogre2) + airspeed plugins.
    # Env-only references into the PX4 tree; the tree itself is not written.
    gz_server_env = {
        **os.environ,
        'GZ_SIM_RESOURCE_PATH':
            _sim_models_path() + ':' +
            os.path.join(PX4_DIR, 'Tools', 'simulation', 'gz', 'models') +
            ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        'GZ_SIM_SYSTEM_PLUGIN_PATH':
            os.path.join(PX4_DIR, 'build', 'px4_sitl_default', 'src',
                         'modules', 'simulation', 'gz_plugins') + ':' +
            os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
        'GZ_SIM_SERVER_CONFIG_PATH':
            os.path.join(PX4_DIR, 'src', 'modules', 'simulation',
                         'gz_bridge', 'server.config'),
    }
    world_file = [_sim_dir('worlds') + '/', world, '.sdf']
    gz_server_headless = ExecuteProcess(
        cmd=['gz', 'sim', '--headless-rendering', '-r', '-s'] + [world_file],
        env=gz_server_env, output='screen',  # type: ignore[arg-type]
        condition=IfCondition(LaunchConfiguration('headless')))
    gz_server_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s'] + [world_file],
        env=gz_server_env, output='screen',  # type: ignore[arg-type]
        condition=UnlessCondition(LaunchConfiguration('headless')))

    # PX4 attaches to the already-running world (see module docstring).
    # Delayed so its one-shot "gazebo already running?" check wins the race.
    px4 = TimerAction(
        period=10.0,
        actions=[ExecuteProcess(
            cmd=['./build/px4_sitl_default/bin/px4'],
            cwd=PX4_DIR, env=px4_env, output='screen')],  # type: ignore[arg-type]
    )

    intruder = ExecuteProcess(
        cmd=['python3', intruder_script,
             '--mode', intruder_mode, '--world', world,
             # Intruders scattered in a wide ring around the runway so the
             # orbiting UAV's wide-FOV turret camera sweeps across them.
             '--cx', '37', '--cy', '18', '--radius', '40',
             '--alt', '65', '--num-intruders', '1'],
        output='screen')

    # QGC-in-browser (noVNC) — opt-in via with_qgc:=true so headless boxes
    # don't pay for Xvfb/QGC unless the dashboard QGC tab is needed.
    novnc = ExecuteProcess(
        cmd=['python3', novnc_script], output='screen',
        condition=IfCondition(LaunchConfiguration('with_qgc')))

    # PX4 names spawned vehicles "<model>_<px4_instance>" (px4-rc.gzsim), so
    # the first vehicle is zam_uav_v2_0 - NOT plain zam_uav_v2.
    # NOTE: world is a LaunchConfiguration, so topic names are built as
    # substitution lists (f-strings would freeze the repr, not the value).
    gz_model = 'zam_uav_v2_0'
    camera_gz = ['/world/', world, f'/model/{gz_model}'
                 '/link/turret_payload/sensor/camera/image']
    laser_gz = ['/world/', world, f'/model/{gz_model}'
                '/link/turret_payload/sensor/laser/scan']
    thermal_gz = ['/world/', world, f'/model/{gz_model}'
                  '/link/turret_payload/sensor/thermal/image']
    turret_yaw_gz = f'/model/{gz_model}/command/turret_yaw'
    turret_pitch_gz = f'/model/{gz_model}/command/turret_pitch'

    camera_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='camera_bridge',
        arguments=[
            camera_gz + ['@sensor_msgs/msg/Image@gz.msgs.Image']],
        remappings=[(camera_gz, '/camera/image_raw')],
        output='screen')

    # Optimized single-beam laser (see sim/models/zam_uav_v2/model.sdf):
    # 1 horizontal x 1 vertical sample @ 10 Hz — negligible GPU/CPU cost.
    laser_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='laser_bridge',
        arguments=[
            laser_gz + ['@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan']],
        remappings=[(laser_gz, '/laser/scan')],
        output='screen',
        condition=IfCondition(LaunchConfiguration('laser_enabled')))

    # Real FLIR feed (320x256 @10 Hz thermal_camera on the turret link).
    thermal_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='thermal_bridge',
        arguments=[
            thermal_gz + ['@sensor_msgs/msg/Image@gz.msgs.Image']],
        remappings=[(thermal_gz, '/thermal/image_raw')],
        output='screen')

    # Turret command bridges (ROS Float64 -> GZ Double). Same topic name on
    # both sides; the bridge converts the type in the ROS->GZ direction.
    turret_yaw_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='turret_yaw_bridge',
        arguments=[
            f'{turret_yaw_gz}@std_msgs/msg/Float64@gz.msgs.Double'],
        output='screen')
    turret_pitch_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='turret_pitch_bridge',
        arguments=[
            f'{turret_pitch_gz}@std_msgs/msg/Float64@gz.msgs.Double'],
        output='screen')

    # --- gated application nodes ---
    gate = Node(
        package='wingbreaker_uav', executable='wait_for_topic',
        name='wait_for_camera',
        arguments=['/camera/image_raw', '180', 'sensor_msgs/msg/Image'],
        output='screen')

    flight = Node(package='wingbreaker_uav', executable='flight_node',
                  name='flight_node', parameters=[config], output='screen')
    safety = Node(package='wingbreaker_uav', executable='safety_node',
                  name='safety_node', parameters=[config], output='screen')
    detector = Node(package='wingbreaker_uav', executable='detector',
                    name='detector', parameters=[config], output='screen')
    tracker = Node(package='wingbreaker_uav', executable='tracker_node',
                   name='tracker_node', parameters=[config], output='screen')
    engagement = Node(package='wingbreaker_uav', executable='engagement_node',
                      name='engagement_node', output='screen')
    # Forward the launch arg into the brain (config file alone would pin
    # approval_mode to its default; later entries override earlier ones).
    brain = Node(package='wingbreaker_uav', executable='brain',
                 name='brain',
                 parameters=[config, {'approval_mode': approval_mode}],
                 output='screen')
    dashboard = Node(package='wingbreaker_uav', executable='web_dashboard',
                     name='web_dashboard', parameters=[config], output='screen')
    llm = Node(package='wingbreaker_uav', executable='intercept_llm',
               name='intercept_llm', parameters=[config], output='screen',
               condition=IfCondition(LaunchConfiguration('run_llm')))

    app_nodes = [flight, safety, detector, tracker, engagement, brain,
                 dashboard, llm]

    return LaunchDescription([
        DeclareLaunchArgument(
            'intruder_mode', default_value='static',
            description='flying | static | none'),
        DeclareLaunchArgument(
            'approval_mode', default_value='human',
            description='human | llm | auto'),
        DeclareLaunchArgument(
            'run_llm', default_value='false',
            description='start the intercept_llm node (set true with '
                        'approval_mode:=llm)'),
        DeclareLaunchArgument(
            'with_qgc', default_value='false',
            description='start the noVNC QGC bridge (dashboard QGC tab)'),
        DeclareLaunchArgument(
            'world', default_value='runway_world',
            description='GZ world (runway_world | runway_world_night)'),
        DeclareLaunchArgument(
            'night', default_value='false',
            description='hint for detector/dashboard night vision mode'),
        DeclareLaunchArgument(
            'headless', default_value='true',
            description='run gz-sim headless until tuned (saves GPU)'),
        DeclareLaunchArgument(
            'laser_enabled', default_value='true',
            description='bridge the forward laser rangefinder'),
        # Headless GZ rendering until tuned (saves GPU on weak hardware).
        # Our own server takes --headless-rendering; PX4's runner honours
        # HEADLESS=1 for anything it spawns itself.
        SetEnvironmentVariable(
            'HEADLESS', '1',
            condition=IfCondition(LaunchConfiguration('headless'))),
        gz_server_headless,
        gz_server_gui,
        px4,
        intruder,
        novnc,
        camera_bridge,
        laser_bridge,
        thermal_bridge,
        turret_yaw_bridge,
        turret_pitch_bridge,
        gate,
        RegisterEventHandler(OnProcessExit(target_action=gate,
                                           on_exit=app_nodes)),
    ])
