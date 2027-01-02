"""只读 JPEG 预览。可选向单个局域网地址转发，桥接本身仅监听本机。"""

from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import matches_action
from launch.events.process import ShutdownProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
import yaml


def stop_on_camera_exit(event, context):
    # Ctrl+C 已在关闭整个 launch，避免第二次关闭 ROS 适配器。
    if not context.is_shutdown:
        return [Shutdown(reason='Camera container exited')]
    return []


def start_preview(context, config_dir, preview_params, settings):
    standalone = IfCondition(LaunchConfiguration('with_camera')).evaluate(context)
    actions = []
    if standalone:
        with (config_dir / 'node_params' / 'camera_driver_params.yaml').open(
            encoding='utf-8'
        ) as config:
            camera_params = yaml.safe_load(config)
        overrides = dict(preview_params)
        for arg, param in (
            ('exposure_us', 'camera_6mm.exposure_time'),
            ('frame_rate', 'camera_6mm.acquisition_frame_rate'),
        ):
            overrides[param] = float(LaunchConfiguration(arg).perform(context))
        components = [
            ComposableNode(
                package='hik_camera',
                plugin='hik_camera::HikCameraNode',
                name='camera_driver',
                parameters=[
                    camera_params,
                    str(config_dir / 'jetson' / 'camera_driver_params.yaml'),
                    overrides,
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='hik_camera',
                plugin='hik_camera::CameraPreview',
                name='camera_preview',
                parameters=[{'jpeg_quality': settings.get('preview_jpeg_quality', 70)}],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ]
        actions.append(ComposableNodeContainer(
            name='camera_preview_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=components,
            on_exit=stop_on_camera_exit,
            output='screen',
        ))

    port = int(LaunchConfiguration('port').perform(context))
    topic_whitelist = [
        '^/camera_preview/compressed$',
        '^/camera_info$',
        '^/camera_driver/heartbeat$',
    ]
    if not standalone:
        # 主程序模式下放行自瞄识别、解算、串口反馈、TF 及压缩结果图，仍过滤未压缩原图以保护带宽。
        topic_whitelist.extend([
            '^/armor_solver/result_img/compressed$',
            '^/armor_solver/cmd_gimbal$',
            '^/armor_solver/target$',
            '^/armor_solver/tracking_debug$',
            '^/armor_solver/solver_debug$',
            '^/serial/armor_send_debug$',
            '^/armor_solver/ballistic_debug$',
            '^/armor_solver/measurement$',
            '^/armor_solver/marker$',
            '^/armor_solver/armors$',
            '^/armor_detector/armors$',
            '^/armor_detector/marker$',
            '^/serial/receive$',
            '^/tf$',
            '^/tf_static$',
            '^/robot_description$',
            '^/.*/heartbeat$',
        ])
    bridge = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='camera_preview_bridge',
        parameters=[{
            'address': '127.0.0.1',
            'port': port,
            'topic_whitelist': topic_whitelist,
            'capabilities': ['connectionGraph'],
            'sysinfo': False,
            # 显示链路只保留最新帧。这样网络或 Foxglove 短暂变慢时会丢旧画面，
            # 不会把小电脑拖入越来越长的发送队列，也不会影响 160 Hz 采集。
            'max_qos_depth': 1,
            'message_backlog_size': 1,
            'send_buffer_limit': 262144 if standalone else 2000000,
        }],
        output='screen',
    )
    viewer = LaunchConfiguration('viewer').perform(context).strip()
    if viewer:
        address = LaunchConfiguration('lan_address').perform(context).strip()
        relay = ExecuteProcess(
            cmd=[sys.executable, str(Path(__file__).with_name('preview_lan.py')),
                 address, viewer, str(port)], output='screen')
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=bridge,
            on_exit=[EmitEvent(event=ShutdownProcess(process_matcher=matches_action(relay)))],
        )))
        actions.append(relay)
    actions.append(bridge)
    return actions


def generate_launch_description():
    config_dir = Path(get_package_share_directory('rm_bringup')) / 'config'
    with (config_dir / 'jetson' / 'camera_preview_params.yaml').open(encoding='utf-8') as config:
        preview_params = yaml.safe_load(config)
    with (config_dir / 'jetson' / 'launch_params.yaml').open(encoding='utf-8') as config:
        network = yaml.safe_load(config)
    return LaunchDescription([
        DeclareLaunchArgument('with_camera', default_value='false',
                              description='true 启动独立相机，false 仅桥接已有 JPEG 预览。'),
        DeclareLaunchArgument(
            'exposure_us', default_value=str(preview_params['camera_6mm.exposure_time']),
            description='独立相机曝光时间，单位微秒。'),
        DeclareLaunchArgument(
            'frame_rate', default_value=str(preview_params['camera_6mm.acquisition_frame_rate']),
            description='独立相机的请求采集频率，单位 Hz。'),
        DeclareLaunchArgument('port', default_value='8765', description='WebSocket 端口。'),
        DeclareLaunchArgument('lan_address', default_value=network.get('preview_lan_address', ''),
                              description='Jetson 局域网 IPv4。'),
        DeclareLaunchArgument('viewer', default_value=network.get('preview_lan_viewer', ''),
                              description='允许查看的客户端 IPv4，留空只监听本机。'),
        OpaqueFunction(function=start_preview, args=[config_dir, preview_params, network]),
    ])
