import errno
import os
import socket
import stat
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import TimerAction

sys.path.append(os.path.join(get_package_share_directory('rm_bringup'), 'launch'))

def claim_instance(context, *, address='\0qdvision.rm_bringup.single_process'):
    """在启动组件前占用 Linux 抽象套接字，由内核在进程退出时回收。"""
    guard = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        guard.bind(address)
    except OSError as exc:
        guard.close()
        if exc.errno == errno.EADDRINUSE:
            raise RuntimeError('已有主程序在运行，请先退出原来的 launch。') from exc
        raise
    # 保持到 launch 上下文销毁，避免第二次启动向同名容器加载组件。
    context.extend_globals({'qdvision_instance_guard': guard})


def stop_on_container_exit(event, context):
    if context.is_shutdown:
        return []
    # 令 launch 以非零状态退出，桌面终端会保留错误，桥接和转发也会随之关闭。
    raise RuntimeError(f'rm_container 意外退出（退出码 {event.returncode}），停止本次启动和桥接。')


def jetson_serial_params(settings, *, feedback_only=False):
    """校验 Jetson 固定串口设备，按 serial_monitor_only 返回双向或仅监测参数。"""
    monitor_only = settings.get('serial_monitor_only', True)
    if not isinstance(monitor_only, bool):
        raise ValueError('serial_monitor_only 必须是布尔值')
    port = settings.get('serial_port') or settings.get('serial_monitor_port')
    if not isinstance(port, str) or os.path.dirname(port) != '/dev/serial/by-id':
        raise ValueError('Jetson 串口必须是 /dev/serial/by-id 下的固定设备')
    try:
        if not stat.S_ISCHR(os.stat(port).st_mode):
            raise ValueError(f'串口不是字符设备 {port}')
    except OSError as exc:
        raise RuntimeError(f'无法访问串口 {port}，请检查 USB 设备和容器映射') from exc
    if monitor_only or feedback_only:
        # 监测模式下清空通用端口，防止不认识 monitor_port 的旧驱动误用 CH340。
        return {'monitor_port': port, 'port_name': ParameterValue('', value_type=str),
                'publish_monitor_feedback': feedback_only and not monitor_only}
    return {'monitor_port': ParameterValue('', value_type=str), 'port_name': port}


def generate_launch_description():

    # 载入参数
    config_dir = Path(get_package_share_directory('rm_bringup')) / 'config'
    with (config_dir / 'launch_params.yaml').open(encoding='utf-8') as stream:
        launch_params = yaml.safe_load(stream)

    # 按部署环境追加参数，避免覆盖普通开发机器的配置。
    profile = os.environ.get('RM_VISION_PROFILE', '')
    if profile not in ('', 'jetson'):
        raise ValueError('RM_VISION_PROFILE must be empty or jetson')
    profile_dir = config_dir / profile
    if profile:
        with open(os.path.join(profile_dir, 'launch_params.yaml'), encoding='utf-8') as stream:
            launch_params.update(yaml.safe_load(stream))

    feedback_only = os.environ.get('RM_VISION_FEEDBACK_ONLY', '')
    if feedback_only and (feedback_only != '1' or profile != 'jetson'):
        raise ValueError('RM_VISION_FEEDBACK_ONLY 仅支持在 Jetson 上设置为 1')

    inference_backend = os.environ.get('RM_VISION_INFERENCE_BACKEND', '')
    if inference_backend not in ('', 'openvino', 'tensorrt'):
        raise ValueError('RM_VISION_INFERENCE_BACKEND must be empty, openvino or tensorrt')
    if inference_backend and profile != 'jetson':
        raise ValueError('RM_VISION_INFERENCE_BACKEND requires RM_VISION_PROFILE=jetson')

    # replay 模式自身会回放图像和串口，优先级最高，避免和其它输入源冲突
    if launch_params.get('replay', False):
        launch_params['use_state_machine_camera'] = False
        launch_params['video_player'] = False
        launch_params['virtual_serial'] = False

    if launch_params.get('record', False) and launch_params.get('auto_record', False):
        print('[rm_bringup] record and auto_record cannot both be true; disabling record.')
        launch_params['record'] = False

    # 命名空间处理
    node_namespace = launch_params['namespace']

    # 定义获取参数文件的辅助函数
    def get_params(name):
        path = os.path.join(get_package_share_directory('rm_bringup'), 'config', 'node_params', '{}_params.yaml'.format(name))
        if name == 'camera_driver':
            # 相机文件是普通嵌套 YAML，转为字典后由 launch 展平参数名。
            with open(path, encoding='utf-8') as stream:
                return yaml.safe_load(stream)
        return path

    def get_profile_params(name):
        """返回可选的部署参数覆盖文件，后面的文件具有更高优先级。"""
        path = os.path.join(profile_dir, '{}_params.yaml'.format(name))
        paths = [path] if profile and os.path.isfile(path) else []
        if name == 'armor_detector' and inference_backend == 'tensorrt':
            gpu_path = os.path.join(profile_dir, 'armor_detector_tensorrt_params.yaml')
            if not os.path.isfile(gpu_path):
                raise FileNotFoundError(gpu_path)
            paths.append(gpu_path)
        return paths

    # --- 准备 ComposableNode 列表 ---
    composable_nodes = []

    # 1. 机器人模型发布 (Robot State Publisher)
    # 这一步通常可以使用官方的 robot_state_publisher::RobotStatePublisher 组件
    robot_gimbal_description = Command(['xacro ', os.path.join(
        get_package_share_directory('rm_robot_description'), 'urdf', 'rm_gimbal.urdf.xacro'),
        ' xyz:=', launch_params['gimbal2camera']['xyz'], ' rpy:=', launch_params['gimbal2camera']['rpy'],
        ' xyz_:=', launch_params['gimbal2camera']['xyz_'], ' rpy_:=', launch_params['gimbal2camera']['rpy_']
    ])
    
    composable_nodes.append(ComposableNode(
        package='robot_state_publisher',
        plugin='robot_state_publisher::RobotStatePublisher', # 官方组件类名
        name='robot_state_publisher',
        parameters=[{'robot_description': ParameterValue(robot_gimbal_description, value_type=str),
                    'publish_frequency': 1000.0}]
    ))

    if launch_params['navigation']:
        robot_navigation_description = Command(['xacro ', os.path.join(
            get_package_share_directory('rm_robot_description'), 'urdf', 'sentry.urdf.xacro')])
        composable_nodes.append(ComposableNode(
            package='robot_state_publisher',
            plugin='robot_state_publisher::RobotStatePublisher',
            name='nav_state_publisher', # 避免重名
            parameters=[{'robot_description': ParameterValue(robot_navigation_description, value_type=str)}]
        ))

    # 2. 相机驱动 (Camera)
    if not launch_params['use_state_machine_camera'] and not launch_params['replay']:
        if launch_params.get('video_player', False):
            composable_nodes.append(ComposableNode(
                package='hik_camera',
                plugin='qd::camera_driver::VideoPlayerNode',
                name='video_player',
                namespace=node_namespace,
                parameters=[get_params('video_player')],
                extra_arguments=[{'use_intra_process_comms': True}]
            ))
        else:
            composable_nodes.append(ComposableNode(
                package='hik_camera',
                plugin='hik_camera::HikCameraNode',
                name='camera_driver',
                namespace=node_namespace,
                parameters=[get_params('camera_driver'), *get_profile_params('camera_driver')],
                extra_arguments=[{'use_intra_process_comms': True}]
            ))
    # 3. 串口驱动 (Serial Driver)
    if not launch_params['replay']:
        if launch_params.get('virtual_serial', False):
            composable_nodes.append(ComposableNode(
                package='rm_serial_driver',
                plugin='qd::serial_driver::VirtualSerialNode',
                name='virtual_serial',
                namespace=node_namespace,
                parameters=[get_params('virtual_serial'),
                            {'has_rune': launch_params.get('rune', False)}],
                extra_arguments=[{'use_intra_process_comms': True}]
            ))
        else:
            serial_driver_params = [get_params('serial_driver')]
            if profile == 'jetson':
                serial_driver_params.append(jetson_serial_params(
                    launch_params, feedback_only=bool(feedback_only)))
            composable_nodes.append(ComposableNode(
                package='rm_serial_driver',
                plugin='qd::serial_driver::SerialDriverNode',
                name='serial_driver',
                namespace=node_namespace,
                parameters=serial_driver_params,
                extra_arguments=[{'use_intra_process_comms': True}]
            ))
    # 4. 装甲板识别 (Armor Detector)
    composable_nodes.append(ComposableNode(
        package='armor_detector', 
        plugin='qd::auto_aim::ArmorDetectorNode',
        name='armor_detector',
        namespace=node_namespace,
        parameters=[get_params('armor_detector'), 
                    get_params('camera_driver'), 
                    *get_profile_params('armor_detector'),
                    *get_profile_params('camera_driver'),
                    {"use_state_machine_camera": launch_params['use_state_machine_camera'],
                    "enable_record": launch_params['record']
                    }
        ],
        extra_arguments=[{'use_intra_process_comms': True}]
    ))

    # 5. 装甲板解算 (Armor Solver)
    if launch_params['hero_solver']:
        composable_nodes.append(ComposableNode(
            package='hero_armor_solver',
            plugin='qd::auto_aim::ArmorSolverNode',
            name='armor_solver',
            parameters=[get_params('armor_solver')],
            extra_arguments=[{'use_intra_process_comms': True}]
        ))
    else:
        composable_nodes.append(ComposableNode(
            package='armor_solver',
            plugin='qd::auto_aim::ArmorSolverNode',
            name='armor_solver',
            namespace=node_namespace,
            parameters=[get_params('armor_solver')],
            extra_arguments=[{'use_intra_process_comms': True}]
        ))

    if launch_params['rune']:
        # 6. 打符 (Rune)
        composable_nodes.append(ComposableNode(    
            package='rune_detector',
            plugin='qd::rune::RuneDetectorNode',
            name='rune_detector',
            namespace=node_namespace,
            parameters=[get_params('rune_detector')],
            extra_arguments=[{'use_intra_process_comms': True}]
        ))
        composable_nodes.append(ComposableNode(
            package='rune_solver',
            plugin='qd::rune::RuneSolverNode',
            name='rune_solver',
            namespace=node_namespace,
            parameters=[get_params('rune_solver')],
            extra_arguments=[{'use_intra_process_comms': True}]
        ))

    if launch_params['replay']:
        # 7. 自动回放 (Auto Replay)
        composable_nodes.append(ComposableNode(
            package='rm_auto_replay',
            plugin='qd::auto_replay::AutoReplayNode',
            name='auto_replay',
            namespace=node_namespace,
            parameters=[get_params('auto_replay')],
            extra_arguments=[{'use_intra_process_comms': True}]
        ))

    if launch_params.get('auto_record', False):
        auto_record_params = os.path.join(
            get_package_share_directory('rm_auto_record'), 'config', 'node_params.yaml')
        composable_nodes.append(ComposableNode(
            package='rm_auto_record',
            plugin='rm_auto_record::RecordNode',
            name='rm_auto_record',
            namespace=node_namespace,
            parameters=[auto_record_params],
            extra_arguments=[{'use_intra_process_comms': True}]
        ))

    # 在已有进程内生成显示副本，避免让桥接跨进程订阅全分辨率原图。
    jetson_preview = profile == 'jetson' and launch_params.get('foxglove_bridge', False)
    if jetson_preview:
        composable_nodes.append(ComposableNode(
            package='hik_camera',
            plugin='hik_camera::CameraPreview',
            name='camera_preview',
            namespace=node_namespace,
            parameters=[{
                'rotate_180': launch_params.get('preview_rotate_180', False),
                'max_fps': launch_params.get('preview_max_fps', 45),
                'jpeg_quality': launch_params.get('preview_jpeg_quality', 70),
            }],
            remappings=[('camera_preview/compressed', '/camera_preview/compressed')],
            extra_arguments=[{'use_intra_process_comms': True}],
        ))

    # --- 创建唯一的容器 ---
    # component_container_mt 支持多线程，适合图像和解算并行处理
    container = ComposableNodeContainer(
        name='rm_container',
        package='rclcpp_components',
        executable='component_container_mt', # 使用多线程容器
        namespace='',
        composable_node_descriptions=composable_nodes,
        on_exit=stop_on_container_exit,
        output='both',
        emulate_tty=True,
        ros_arguments=['--ros-args', '--log-level', 'info'],
    )

    # 保留调用方的 ROS_DOMAIN_ID，未设置时 ROS 默认使用 0。
    actions = [OpaqueFunction(function=claim_instance), container]
    if jetson_preview:
        preview_launch = Path(__file__).resolve().with_name('camera_preview.launch.py')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(preview_launch)),
            launch_arguments={'with_camera': 'false', 'port': '8765'}.items(),
        ))
    elif launch_params.get('foxglove_bridge', False):
        actions.append(Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            parameters=[{'address': '0.0.0.0', 'port': 8765}],
            output='screen'
        ))
    else:
        print('[rm_bringup] Foxglove bridge is disabled. To start it manually: '
              'ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=8765')

    if launch_params.get('enable_dynamic_camera_tf', True):
        # 动态 TF 调参节点（用于调试相机安装的 rpy 误差）
        # 使用 ros2 param set /dynamic_camera_tf pitch 0.02 来调整
        actions.append(Node(
            package='rm_bringup',
            executable='dynamic_camera_tf.py',
            name='dynamic_camera_tf',
            parameters=[{
                'x': float(launch_params['gimbal2camera']['xyz'].strip('"').split()[0]),
                'y': float(launch_params['gimbal2camera']['xyz'].strip('"').split()[1]),
                'z': float(launch_params['gimbal2camera']['xyz'].strip('"').split()[2]),
                'roll': float(launch_params['gimbal2camera']['rpy'].strip('"').split()[0]),
                'pitch': float(launch_params['gimbal2camera']['rpy'].strip('"').split()[1]),
                'yaw': float(launch_params['gimbal2camera']['rpy'].strip('"').split()[2]),
            }],
            output='screen'
        ))

    if launch_params.get('enable_pitch_calibration', False):
        # gimbal2camera pitch 自动标定节点
        # 采集数据后自动搜索最优 pitch，结果输出到控制台
        actions.append(Node(
            package='rm_bringup',
            executable='calibrate_gimbal2camera_pitch.py',
            name='gimbal2camera_pitch_calibrator',
            namespace=node_namespace,
            parameters=[{
                'sample_duration': 30.0,
                'gimbal2camera_x': float(launch_params['gimbal2camera']['xyz'].strip('"').split()[0]),
                'gimbal2camera_y': float(launch_params['gimbal2camera']['xyz'].strip('"').split()[1]),
                'gimbal2camera_z': float(launch_params['gimbal2camera']['xyz'].strip('"').split()[2]),
                'gimbal2camera_pitch': float(launch_params['gimbal2camera']['rpy'].strip('"').split()[1]),
                'pitch_min': -0.3,
                'pitch_max': 0.3,
                'pitch_step': 0.001,
            }],
            output='screen'
        ))
    return LaunchDescription(actions)
