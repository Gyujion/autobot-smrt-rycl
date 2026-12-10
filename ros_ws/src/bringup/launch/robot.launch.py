"""Controllers and drivers of the robot. mode:=hardware is the real robot (OpenCR on /dev/ttyACM0, LiDAR, D435);
mode:=virtual is the same OpenCR path against the virtual board of Isaac (/tmp/vopencr; Isaac publishes the LiDAR
and camera itself, and /clock: every node here runs with use_sim_time, like the board's firmware); mode:=mock replaces
the board with mock_components (no hardware, no IMU).

picam: the Pi front camera (camera_ros, /camera/front/...) starts only with picam:=true (mode:=hardware); off by
default.

The screen shows scripts/bringup_status.py: one line per part (board and servos, IMU, LiDAR, camera, odometry,
controllers, arm to stow) and a green BRINGUP READY at the end. The other nodes' start-up info (controller loading,
the joint limiter settings, the spawner's parameters, the camera's device info) goes to the launch log only; their
warnings and errors still show.

wheel_radius_multiplier, wheel_separation_multiplier: diff_drive_controller's corrections for the floor, used by both
the odometry and the cmd_vel -> wheel speed conversion. On the lab floor the wheels roll a shorter way than their 65 mm
diameter gives: 1.5 m out and back by odom measured 1.43 m on a tape (2026-12-03), so the radius multiplier is 0.95.
They also scrub through turns: wheel odom turned 12 % more than the LiDAR scan matching and the IMU gyro saw
(2026-12-02 driving bags, radius multiplier 1.0). The turn goes with radius / separation, so the separation
multiplier is 1.12 x 0.95 = 1.06. mode:=hardware defaults to these; the sim wheels neither sink nor scrub, so the
other modes default to 1.0. Another floor needs its own values.

sag_fit: joint2 and joint3 bend under gravity behind their encoders, so the real arm sits below the pose
the servos report. A tape from the floor to the fingertip at 12 poses (2026-12-04) put it 10-31 mm low, and a sag of
3.14 and 2.94 deg per N m of gravity torque (joint2, joint3) left 1.4 mm rms. waffle_hardware reports the real pose and
aims the servos above the commanded one by that much when sag_fit:=true. The default sag_fit:=false leaves it off:
the joint values are the encoder angles, as in the VLA teleop data (leader-follower arm without compensation). The
Isaac virtual OpenCR bends its arm the same way (run_virtual.py --sag, default true). mock never sags."""
import tempfile
from pathlib import Path
from xml.dom import minidom

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

# D435 streams (image topic under ~/<stream>/) moved to the flowchart's /camera/wrist/<stream>/... by remapping. The
# node stays /camera: in a /camera namespace image_transport would name its parameters ".wrist.color..." (leading
# dot, refused by --ros-args), and the TF frames (camera_link, camera_*_optical_frame) do not follow the name anyway.
# The compressed subtopics follow their remapped base topic.
WRIST_STREAMS = {'color': 'image_raw', 'aligned_depth_to_color': 'image_raw', 'depth': 'image_rect_raw',
                 'infra1': 'image_rect_raw', 'infra2': 'image_rect_raw'}


def drop_driver_frames(model, root='camera_link'):
    """Leave the frames below camera_link to realsense2_camera (factory-calibrated extrinsics), so each frame has one
    publisher. mode:=virtual and mock keep the URDF's nominal frames, the ones the Isaac camera is placed at."""
    robot = model.documentElement
    joints = [j for j in robot.childNodes if j.nodeName == 'joint']
    parent_of = {j.getElementsByTagName('child')[0].getAttribute('link'): j for j in joints}
    below = {c for c in parent_of if root in chain_up(c, parent_of)}
    for node in list(robot.childNodes):
        if (node.nodeName == 'link' and node.getAttribute('name') in below) or \
                (node.nodeName == 'joint' and node.getElementsByTagName('child')[0].getAttribute('link') in below):
            robot.removeChild(node)


def chain_up(link, parent_of):
    while link in parent_of:
        link = parent_of[link].getElementsByTagName('parent')[0].getAttribute('link')
        yield link


def stow_pose():
    """Joint names and positions of the SRDF group_state "stow" (the start pose of the Isaac asset)."""
    srdf = minidom.parse(str(Path(share('waffle_bringup')) / 'config/waffle.srdf'))
    state = next(g for g in srdf.getElementsByTagName('group_state') if g.getAttribute('name') == 'stow')
    joints = {j.getAttribute('name'): float(j.getAttribute('value')) for j in state.getElementsByTagName('joint')}
    return list(joints), list(joints.values())


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    model = xacro.process_file(str(Path(share('waffle_description')) / 'urdf/waffle.urdf.xacro'), mappings={
        'mock': str(mode == 'mock').lower(),
        'opencr_port': arg('opencr_port') or {'virtual': '/tmp/vopencr'}.get(mode, '/dev/ttyACM0'),
        'arm_sag': '0.0548 0.0513' if arg('sag_fit') == 'true' and mode != 'mock' else '0 0',
    })
    if mode == 'hardware':
        drop_driver_frames(model)
    model = model.toxml()
    sim_time = {'use_sim_time': mode == 'virtual' and arg('use_sim_time').lower() == 'true'}
    controllers_yaml = str(Path(share('waffle_bringup')) / 'config/controllers.yaml')
    radius = float(arg('wheel_radius_multiplier') or (0.95 if mode == 'hardware' else 1.0))
    separation = float(arg('wheel_separation_multiplier') or (1.06 if mode == 'hardware' else 1.0))
    # spawner: a later --param-file overrides the same controller's values from an earlier one
    floor_yaml = tempfile.NamedTemporaryFile('w', prefix='waffle_floor_', suffix='.yaml', delete=False)
    floor_yaml.write(f'diff_drive_controller:\n  ros__parameters:\n    wheel_separation_multiplier: {separation}\n'
                     f'    left_wheel_radius_multiplier: {radius}\n    right_wheel_radius_multiplier: {radius}\n'
                     # odom_tf:=false: the PC's EKF (nav2.launch.py ekf:=true) publishes odom -> base_footprint instead
                     f"    enable_odom_tf: {arg('odom_tf').lower()}\n")
    floor_yaml.close()
    controllers = ['joint_state_broadcaster', 'diff_drive_controller', 'arm_controller', 'gripper_controller',
                   'profile_controller']
    if mode != 'mock':
        controllers.append('imu_broadcaster')
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(model, value_type=str)}, sim_time]),
        # Warnings and errors only (the info is the controller loading, every joint limiter's settings and each
        # controller's configuration), but the board's own info. diff_drive_controller errors only: it warns once a second while no cmd_vel
        # comes (cmd_vel_timeout, the robot at rest).
        Node(package='controller_manager', executable='ros2_control_node', parameters=[controllers_yaml, sim_time],
             ros_arguments=['--log-level', 'warn', '--log-level', 'diff_drive_controller:=error',
                            '--log-level', 'waffle_hardware:=info']),  # the board's few lines: IMU calibration
        Node(package='controller_manager', executable='spawner', ros_arguments=['--log-level', 'warn'],
             arguments=[*controllers, '--param-file', controllers_yaml, '--param-file', floor_yaml.name,
                        '--activate-as-group',
                        '--switch-timeout', '120', '--controller-ros-args',
                        '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom '
                        '-r /imu_broadcaster/imu:=/imu']),  # use_sim_time: the manager passes its own
    ]
    stow_joints, stow_positions = stow_pose()
    # Checks each part as it comes up and, with stow:=true, sends the arm to stow (the stack starts by holding the
    # present pose) once the controllers are active
    nodes.append(Node(package='waffle_bringup', executable='bringup_status.py', output='screen',
                      parameters=[{'mode': mode, 'picam': arg('picam').lower() == 'true',
                                   'stow': arg('stow').lower() == 'true', 'stow_joints': stow_joints,
                                   'stow_positions': stow_positions, 'controllers': controllers}]))
    if sim_time['use_sim_time']:
        # With use_sim_time and no /clock every node here waits without an error: say so once.
        nodes.append(ExecuteProcess(output='screen', cmd=['bash', '-c', (
            'timeout 30 ros2 topic echo --once /clock rosgraph_msgs/msg/Clock > /dev/null || echo "[robot.launch] no '
            '/clock after 30 s: start Isaac (sim/run_virtual.py) and Play, with waffle.sensors enabled (it needs the '
            'Lyrical rclpy: source /opt/ros/lyrical/setup.bash before Isaac); the board alone needs use_sim_time:=false" >&2')]))
    if mode == 'hardware':
        stereo = arg('stereo').lower() == 'true'
        nodes += [
            Node(package='coin_d4_driver', executable='single_coin_d4_node',
                 parameters=[{'port': arg('lidar_port'), 'frame_id': 'base_scan', 'baudrate': 230400, 'version': 4,
                              'topic_name': 'scan', 'reverse': False, 'warmup_time': 5}]),
            GroupAction([*(SetRemap(f'/camera/{s}/{t}', f'/camera/wrist/{s}/{t}')
                           for s, image in WRIST_STREAMS.items() for t in (image, 'camera_info')),
                         IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(Path(share('realsense2_camera')) / 'launch/rs_launch.py')),
                launch_arguments={
                    'camera_namespace': '', 'camera_name': 'camera', 'align_depth.enable': 'true', 'log_level': 'warn',
                    'enable_sync': 'true',
                    # depth 6 fps: it streams all the time (localizer, 5 Hz) and at 15 fps the depth copies flooded the
                    # Pi's Wi-Fi (bag 2026-12-05: /scan 2.7 Hz, collision_monitor stopped the robot). Color stays at
                    # 15 fps: only INSPECT / PICK subscribe to it, and the VLA runs at 15 Hz
                    'rgb_camera.color_profile': '640,480,15', 'depth_module.depth_profile': '640,480,6',
                    'depth_module.infra_profile': '640,480,6',
                    'enable_infra1': str(stereo).lower(), 'enable_infra2': str(stereo).lower(),
                    # compressed formats (color JPEG, depth PNG); stereo also turns the IR emitter off (its pattern spoils
                    # stereo matching)
                    'config_file': str(Path(share('waffle_bringup')) / f"config/{'d435_stereo' if stereo else 'd435'}.yaml"),
                }.items())]),
        ]
        if arg('picam').lower() == 'true':
            nodes += [
                # Raspberry Pi camera (Camera Module v2, CSI) through libcamera: /camera/front/image_raw, camera_info,
                # image_raw/compressed. Same size and rate as the D435 and the Isaac pi_camera (sim/build_robot.py).
                # use_node_time: the sensor timestamp is the boot clock, not the ROS (system) time the TF and the other
                # sensors use. camera_info from config/pi_camera.yaml (checkerboard calibration, 2026-12-03).
                Node(package='camera_ros', executable='camera_node', namespace='camera', name='front',
                     ros_arguments=['--log-level', 'warn'],
                     # format BGR888: libcamera's name for R, G, B bytes in memory, published as rgb8 like the sim (unset,
                     # libcamera picks XRGB8888 and the image goes out as bgra8)
                     # sensor_mode 1640:1232: the IMX219's full sensor read 2x2 binned (65 deg wide, up to 41 fps), scaled to
                     # 640x480 by the ISP. Left on auto, libcamera picks the 640x480 mode, a centre crop 26.5 deg wide.
                     # orientation 180: the bracket hangs upside down under the plate since 2026-12-04 (model/waffle.urdf);
                     # the sensor reads out flipped (hflip + vflip), so the image comes out upright at no CPU cost
                     parameters=[{'camera': 0, 'format': 'BGR888', 'sensor_mode': '1640:1232', 'width': 640, 'height': 480,
                                  'orientation': 180,
                                  'frame_id': 'pi_camera_optical_frame',
                                  'camera_info_url': 'file://' + str(Path(share('waffle_bringup')) / 'config/pi_camera.yaml'),
                                  'FrameDurationLimits': [66666, 66666],  # us per frame: 15 fps
                                  'jpeg_quality': 80, 'use_node_time': True,
                                  # images best effort, keep last 1 (a late frame is worth nothing; camera_info stays reliable)
                                  **{f'qos_overrides./camera/front/{t}.publisher.{k}': v for t in ('image_raw', 'image_raw/compressed')
                                     for k, v in (('reliability', 'best_effort'), ('history', 'keep_last'), ('depth', 1))}}]),
            ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='hardware', choices=['hardware', 'virtual', 'mock']),
        DeclareLaunchArgument('opencr_port', default_value='',
                              description='empty: /dev/ttyACM0, or /tmp/vopencr for mode:=virtual'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('stereo', default_value='false', description='D435 infra pair on, emitter off'),
        DeclareLaunchArgument('picam', default_value='false', description='mode:=hardware: start the Pi front camera'),
        DeclareLaunchArgument('stow', default_value='true', description='move the arm to stow once the controllers are up'),
        DeclareLaunchArgument('wheel_radius_multiplier', default_value='',
                              description='empty: 0.95 for mode:=hardware (lab floor), 1.0 otherwise'),
        DeclareLaunchArgument('wheel_separation_multiplier', default_value='',
                              description='empty: 1.06 for mode:=hardware (lab floor), 1.0 otherwise'),
        DeclareLaunchArgument('sag_fit', default_value='false', choices=['true', 'false'],
                              description='arm sag compensation (joint2 0.0548, joint3 0.0513 rad per N m)'),
        DeclareLaunchArgument('odom_tf', default_value='true', choices=['true', 'false'],
                              description='false: no odom TF from diff_drive_controller (the PC EKF publishes it)'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description="mode:=virtual only: Isaac's /clock; false for the board without Isaac"),
        OpaqueFunction(function=start),
    ])
