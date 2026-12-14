import json
import os

import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node, PushRosNamespace
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def convert_value(value):
    if not isinstance(value, str):
        return value
    try:
        return int(value)
    except ValueError:
        pass
    try:
        return float(value)
    except ValueError:
        pass
    if value.lower() == 'true':
        return True
    if value.lower() == 'false':
        return False
    return value


def load_launch_values(context, args):
    values = {arg.name: LaunchConfiguration(arg.name).perform(context) for arg in args}
    if values['config_file_path']:
        with open(values['config_file_path'], 'r') as config_file:
            overrides = yaml.safe_load(config_file)
        if overrides is None:
            overrides = {}
        if not isinstance(overrides, dict):
            raise ValueError('config_file_path must contain a flat mapping of launch arguments')
        # Match the existing camera launches: merge declared keys and ignore other keys.
        for key, value in overrides.items():
            if key in values:
                values[key] = value
    sync_mode = str(values['sync_mode']).upper()
    if sync_mode not in ('', 'STANDALONE', 'SECONDARY'):
        raise ValueError('sync_mode must be empty, STANDALONE or SECONDARY')
    values['sync_mode'] = sync_mode
    return values


def load_parameters(args, values):
    string_params = {
        'camera_name', 'serial_number', 'usb_port', 'uvc_backend', 'time_domain',
        'log_level', 'log_file_name', 'frame_timestamp_csv_file',
        'bag_filename', 'bag_record_filename', 'sync_mode', 'color_powerline_freq',
        'timestamp_clock_type', 'frame_aggregate_mode',
    }
    float_params = {'tf_publish_rate', 'diagnostic_period', 'time_sync_period'}
    parameters = {}
    for arg in args:
        if arg.name == 'config_file_path':
            continue
        value = values[arg.name]
        if arg.name.endswith('.enable_pub_plugins'):
            if value == '':
                continue
            if isinstance(value, str):
                if value.startswith('[') and value.endswith(']'):
                    try:
                        parameters[arg.name] = yaml.safe_load(value)
                    except yaml.YAMLError:
                        parameters[arg.name] = [value]
                else:
                    parameters[arg.name] = [value]
            elif isinstance(value, list):
                parameters[arg.name] = value
            else:
                parameters[arg.name] = [str(value)]
        elif arg.name in string_params or arg.name.endswith(('_format', '_qos', '_qos_history')):
            parameters[arg.name] = ParameterValue(str(value), value_type=str)
        elif arg.name in float_params:
            parameters[arg.name] = float(value)
        else:
            parameters[arg.name] = convert_value(value)
    return parameters


def generate_launch_description():
    args = [
        DeclareLaunchArgument('camera_name', default_value='camera'),
        DeclareLaunchArgument('serial_number', default_value=''),
        DeclareLaunchArgument('usb_port', default_value=''),
        DeclareLaunchArgument('device_num', default_value='1'),
        # Bag recording: record the live stream to an Orbbec .bag file.
        DeclareLaunchArgument('bag_record_filename', default_value=''),
        DeclareLaunchArgument('bag_record_compression', default_value='true'),
        # Bag playback: load an Orbbec .bag file as a virtual device.
        DeclareLaunchArgument('bag_filename', default_value=''),
        DeclareLaunchArgument('bag_loop', default_value='false'),
        # Common ROS driver options; preserve the current driver defaults.
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('log_file_name', default_value=''),
        DeclareLaunchArgument('connection_delay', default_value='100'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('tf_publish_rate', default_value='0.0'),
        DeclareLaunchArgument('diagnostic_period', default_value='0.0'),
        DeclareLaunchArgument('enable_frame_drop_log', default_value='false'),
        DeclareLaunchArgument('frame_timestamp_csv_file', default_value=''),
        # Flat YAML launch configuration; YAML values take precedence
        DeclareLaunchArgument('config_file_path', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('show_fps_enable', default_value='false'),
        DeclareLaunchArgument('enable_sync_host_time', default_value='true'),
        DeclareLaunchArgument('enable_heartbeat', default_value='false'),
        DeclareLaunchArgument('enable_firmware_log', default_value='false'),
        DeclareLaunchArgument('time_sync_period', default_value='60.0'),
        DeclareLaunchArgument('timestamp_clock_type', default_value=''),
        DeclareLaunchArgument('frame_aggregate_mode', default_value='ANY'),
        DeclareLaunchArgument('max_save_images_count', default_value='10'),
        DeclareLaunchArgument('color_frame_queue_max_frames', default_value='1'),
        DeclareLaunchArgument('uvc_backend', default_value='v4l2'),
        DeclareLaunchArgument('time_domain', default_value='global'),
        DeclareLaunchArgument('enable_frame_sync', default_value='true'),
        DeclareLaunchArgument('sync_mode', default_value='',
                              description='STANDALONE or SECONDARY. Empty keeps the device setting.'),
        DeclareLaunchArgument('color_delay_us', default_value='0'),
        DeclareLaunchArgument('trigger2image_delay_us', default_value='0'),
        DeclareLaunchArgument('trigger_out_delay_us', default_value='0'),
        DeclareLaunchArgument('trigger_out_enabled', default_value='true'),
        DeclareLaunchArgument('color_width', default_value='0'),
        DeclareLaunchArgument('color_height', default_value='0'),
        DeclareLaunchArgument('color_fps', default_value='0'),
        DeclareLaunchArgument('color_format', default_value='YUYV'),
        DeclareLaunchArgument('enable_color', default_value='true'),
        DeclareLaunchArgument('color_qos', default_value='default'),
        DeclareLaunchArgument('color_qos_history', default_value='default'),
        DeclareLaunchArgument('color_qos_depth', default_value='-1'),
        DeclareLaunchArgument('color_camera_info_qos', default_value='default'),
        DeclareLaunchArgument(
            'color.image_raw.enable_pub_plugins',
            default_value='["image_transport/compressed", "image_transport/raw", '
                          '"image_transport/theora"]'),
        DeclareLaunchArgument('enable_color_auto_exposure', default_value='true'),
        DeclareLaunchArgument('color_exposure', default_value='-1'),
        DeclareLaunchArgument('color_ae_max_exposure', default_value='-1'),
        DeclareLaunchArgument('color_gain', default_value='-1'),
        DeclareLaunchArgument('enable_color_auto_white_balance', default_value='true'),
        DeclareLaunchArgument('color_white_balance', default_value='-1'),
        DeclareLaunchArgument('color_brightness', default_value='-1'),
        DeclareLaunchArgument('color_contrast', default_value='-1'),
        DeclareLaunchArgument('color_saturation', default_value='-1'),
        DeclareLaunchArgument('color_sharpness', default_value='-1'),
        DeclareLaunchArgument('color_backlight_compensation', default_value='-1'),
        DeclareLaunchArgument('color_powerline_freq', default_value=''),
        DeclareLaunchArgument('color_ae_roi_left', default_value='-1'),
        DeclareLaunchArgument('color_ae_roi_top', default_value='-1'),
        DeclareLaunchArgument('color_ae_roi_right', default_value='-1'),
        DeclareLaunchArgument('color_ae_roi_bottom', default_value='-1'),
        DeclareLaunchArgument('enable_color_undistortion', default_value='false'),
        DeclareLaunchArgument('enable_color_decimation_filter', default_value='false'),
        DeclareLaunchArgument('color_decimation_filter_scale', default_value='-1'),
    ]

    def create_node_action(context):
        values = load_launch_values(context, args)
        parameters = load_parameters(args, values)
        parameters['enable_depth'] = False
        if os.environ.get('ROS_DISTRO', 'humble') == 'foxy':
            # The executable path still needs quoting for numeric serial numbers.
            serial_number = parameters.pop('serial_number')
            node_actions = [Node(
                package='orbbec_camera',
                executable='orbbec_camera_node',
                name='ob_camera_node',
                namespace=str(values['camera_name']),
                parameters=[parameters],
                arguments=['--ros-args', '-p', 'serial_number:=' + json.dumps(
                    serial_number.evaluate(context))],
                output='log',
            )]
        else:
            node_actions = [
                PushRosNamespace(str(values['camera_name'])),
                ComposableNodeContainer(
                    name='camera_container',
                    namespace='',
                    package='rclcpp_components',
                    executable='component_container',
                    composable_node_descriptions=[
                        ComposableNode(
                            package='orbbec_camera',
                            plugin='orbbec_camera::OBCameraNodeDriver',
                            name=str(values['camera_name']),
                            parameters=[parameters],
                        ),
                    ],
                    output='log',
                ),
            ]
        return [GroupAction(node_actions)]

    return LaunchDescription(args + [OpaqueFunction(function=create_node_action)])
