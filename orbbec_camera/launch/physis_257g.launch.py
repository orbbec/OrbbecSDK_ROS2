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
    if not 1 <= int(str(values['point_cloud_decimation_filter_factor'])) <= 8:
        raise ValueError('point_cloud_decimation_filter_factor must be between 1 and 8')
    return values


def load_parameters(args, values):
    string_params = {
        'camera_name', 'serial_number', 'usb_port', 'uvc_backend', 'time_domain',
        'log_level', 'log_file_name', 'frame_timestamp_csv_file',
        'bag_filename', 'bag_record_filename', 'sync_mode', 'color_powerline_freq',
        'timestamp_clock_type', 'frame_aggregate_mode',
        'accel_rate', 'accel_range', 'gyro_rate', 'gyro_range',
        'stereo_model_type', 'stereo_rectify_mode', 'disparity_to_depth_mode',
        'align_mode', 'align_target_stream', 'hole_filling_filter_mode',
        'cloud_frame_id', 'depth_colorizer_mode',
    }
    float_params = {'tf_publish_rate', 'diagnostic_period', 'time_sync_period',
                    'linear_accel_cov', 'angular_vel_cov', 'spatial_filter_alpha',
                    'temporal_filter_diff_threshold', 'temporal_filter_weight'}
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
        elif arg.name == 'enable_temperature_compensation':
            if value in ('', None):
                continue
            value = convert_value(value)
            if not isinstance(value, bool):
                raise ValueError('enable_temperature_compensation must be empty, true or false')
            parameters[arg.name] = value
        elif arg.name == 'confidence_threshold':
            parameters[arg.name] = int(str(value))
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
        DeclareLaunchArgument('enable_temperature_compensation', default_value='',
                              description='true or false. Empty keeps the device setting.'),
        DeclareLaunchArgument('enable_firmware_log', default_value='false'),
        DeclareLaunchArgument('time_sync_period', default_value='60.0'),
        DeclareLaunchArgument('timestamp_clock_type', default_value=''),
        DeclareLaunchArgument('frame_aggregate_mode', default_value='ANY'),
        DeclareLaunchArgument('max_save_images_count', default_value='10'),
        DeclareLaunchArgument('left_color_frame_queue_max_frames', default_value='1'),
        DeclareLaunchArgument('right_color_frame_queue_max_frames', default_value='1'),
        DeclareLaunchArgument('enable_publish_extrinsic', default_value='false'),
        DeclareLaunchArgument('uvc_backend', default_value='v4l2'),
        DeclareLaunchArgument('time_domain', default_value='global'),
        DeclareLaunchArgument('enable_frame_sync', default_value='true'),
        DeclareLaunchArgument('sync_mode', default_value='',
                              description='STANDALONE or SECONDARY. Empty keeps the device setting.'),
        DeclareLaunchArgument('color_delay_us', default_value='0'),
        DeclareLaunchArgument('trigger2image_delay_us', default_value='0'),
        DeclareLaunchArgument('trigger_out_delay_us', default_value='0'),
        DeclareLaunchArgument('trigger_out_enabled', default_value='true'),
        DeclareLaunchArgument('depth_delay_us', default_value='0'),
        DeclareLaunchArgument('left_color_width', default_value='0'),
        DeclareLaunchArgument('left_color_height', default_value='0'),
        DeclareLaunchArgument('left_color_fps', default_value='0'),
        DeclareLaunchArgument('left_color_format', default_value='',
                              description='Empty uses RGB for alignment or colored point clouds '
                                          'and YUYV otherwise. RAW10 publishes grayscale.'),
        DeclareLaunchArgument('enable_left_color', default_value='true'),
        DeclareLaunchArgument('left_color_qos', default_value='default'),
        DeclareLaunchArgument('left_color_qos_history', default_value='default'),
        DeclareLaunchArgument('left_color_qos_depth', default_value='-1'),
        DeclareLaunchArgument('left_color_camera_info_qos', default_value='default'),
        DeclareLaunchArgument(
            'left_color.image_raw.enable_pub_plugins',
            default_value='["image_transport/compressed", "image_transport/raw", '
                          '"image_transport/theora"]'),
        DeclareLaunchArgument('right_color_width', default_value='0'),
        DeclareLaunchArgument('right_color_height', default_value='0'),
        DeclareLaunchArgument('right_color_fps', default_value='0'),
        DeclareLaunchArgument('right_color_format', default_value='',
                              description='Empty follows the left format when depth is enabled.'),
        DeclareLaunchArgument('enable_right_color', default_value='true'),
        DeclareLaunchArgument('right_color_qos', default_value='default'),
        DeclareLaunchArgument('right_color_qos_history', default_value='default'),
        DeclareLaunchArgument('right_color_qos_depth', default_value='-1'),
        DeclareLaunchArgument('right_color_camera_info_qos', default_value='default'),
        DeclareLaunchArgument(
            'right_color.image_raw.enable_pub_plugins',
            default_value='["image_transport/compressed", "image_transport/raw", '
                          '"image_transport/theora"]'),
        # Shared color controls for both eyes.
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
        DeclareLaunchArgument('enable_left_color_undistortion', default_value='false'),
        DeclareLaunchArgument('enable_left_color_decimation_filter', default_value='false'),
        DeclareLaunchArgument('left_color_decimation_filter_scale', default_value='-1'),
        DeclareLaunchArgument('enable_right_color_undistortion', default_value='false'),
        DeclareLaunchArgument('enable_right_color_decimation_filter', default_value='false'),
        DeclareLaunchArgument('right_color_decimation_filter_scale', default_value='-1'),
        DeclareLaunchArgument('depth_width', default_value='0'),
        DeclareLaunchArgument('depth_height', default_value='0'),
        DeclareLaunchArgument('depth_fps', default_value='0'),
        DeclareLaunchArgument('depth_format', default_value='Y16'),
        DeclareLaunchArgument('enable_depth', default_value='true'),
        DeclareLaunchArgument('depth_qos', default_value='default'),
        DeclareLaunchArgument('depth_qos_history', default_value='default'),
        DeclareLaunchArgument('depth_qos_depth', default_value='-1'),
        DeclareLaunchArgument('depth_camera_info_qos', default_value='default'),
        DeclareLaunchArgument(
            'depth.image_raw.enable_pub_plugins',
            default_value='["image_transport/compressed", "image_transport/compressedDepth", '
                          '"image_transport/raw"]'),
        DeclareLaunchArgument('.depth.image_raw.format', default_value='png'),
        DeclareLaunchArgument('.depth.image_raw.compressed.format', default_value='png'),
        DeclareLaunchArgument('enable_confidence', default_value='true'),
        # Depth post-processing leaves confidence in the original depth pixel grid.
        DeclareLaunchArgument('enable_decimation_filter', default_value='false'),
        DeclareLaunchArgument('decimation_filter_scale', default_value='-1'),
        DeclareLaunchArgument('enable_threshold_filter', default_value='false'),
        DeclareLaunchArgument('threshold_filter_min', default_value='-1'),
        DeclareLaunchArgument('threshold_filter_max', default_value='-1'),
        DeclareLaunchArgument('enable_spatial_fast_filter', default_value='false'),
        DeclareLaunchArgument('spatial_fast_filter_radius', default_value='-1'),
        DeclareLaunchArgument('enable_spatial_moderate_filter', default_value='false'),
        DeclareLaunchArgument('spatial_moderate_filter_diff_threshold', default_value='-1'),
        DeclareLaunchArgument('spatial_moderate_filter_magnitude', default_value='-1'),
        DeclareLaunchArgument('spatial_moderate_filter_radius', default_value='-1'),
        DeclareLaunchArgument('enable_spatial_filter', default_value='false'),
        DeclareLaunchArgument('spatial_filter_alpha', default_value='-1.0'),
        DeclareLaunchArgument('spatial_filter_diff_threshold', default_value='-1'),
        DeclareLaunchArgument('spatial_filter_magnitude', default_value='-1'),
        DeclareLaunchArgument('spatial_filter_radius', default_value='-1'),
        DeclareLaunchArgument('enable_temporal_filter', default_value='false'),
        DeclareLaunchArgument('temporal_filter_diff_threshold', default_value='-1.0'),
        DeclareLaunchArgument('temporal_filter_weight', default_value='-1.0'),
        DeclareLaunchArgument('enable_hole_filling_filter', default_value='false'),
        DeclareLaunchArgument('hole_filling_filter_mode', default_value=''),
        DeclareLaunchArgument('enable_point_cloud', default_value='false'),
        DeclareLaunchArgument('enable_colored_point_cloud', default_value='false',
                              description='Publish XYZRGB using aligned left color and depth.'),
        DeclareLaunchArgument('point_cloud_qos', default_value='default'),
        DeclareLaunchArgument('ordered_pc', default_value='false'),
        DeclareLaunchArgument('point_cloud_decimation_filter_factor', default_value='1'),
        DeclareLaunchArgument('cloud_frame_id', default_value=''),
        DeclareLaunchArgument('depth_colorizer_mode', default_value='none'),
        DeclareLaunchArgument('depth_registration', default_value='false'),
        DeclareLaunchArgument('align_mode', default_value='SW'),
        DeclareLaunchArgument('align_target_stream', default_value='COLOR',
                              description='COLOR aligns depth to left color. '
                                          'DEPTH aligns left color to depth.'),
        # Apply stereo settings before starting the depth stream.
        DeclareLaunchArgument('stereo_model_type', default_value='',
                              description='small, medium or large. Empty keeps the SDK setting.'),
        DeclareLaunchArgument('stereo_rectify_mode', default_value='',
                              description='crop or preserve. Empty keeps the SDK setting.'),
        DeclareLaunchArgument('confidence_threshold', default_value='-1',
                              description='0 to 255. -1 keeps the SDK setting.'),
        DeclareLaunchArgument(
            'disparity_to_depth_mode', default_value='',
            description='SW publishes depth/image_raw. disable publishes disparity/image_raw. '
                        'Empty keeps the SDK setting.'),
        DeclareLaunchArgument('enable_sync_output_accel_gyro', default_value='false'),
        DeclareLaunchArgument('enable_accel', default_value='false'),
        DeclareLaunchArgument('enable_accel_data_correction', default_value='true'),
        DeclareLaunchArgument('accel_rate', default_value='200hz'),
        # Empty selects a supported accelerometer range from the SDK
        DeclareLaunchArgument('accel_range', default_value=''),
        DeclareLaunchArgument('enable_gyro', default_value='false'),
        DeclareLaunchArgument('enable_gyro_data_correction', default_value='true'),
        DeclareLaunchArgument('gyro_rate', default_value='200hz'),
        DeclareLaunchArgument('gyro_range', default_value='1000dps'),
        DeclareLaunchArgument('accel_qos', default_value='default'),
        DeclareLaunchArgument('gyro_qos', default_value='default'),
        DeclareLaunchArgument('linear_accel_cov', default_value='0.0003'),
        DeclareLaunchArgument('angular_vel_cov', default_value='0.02'),
    ]

    def create_node_action(context):
        values = load_launch_values(context, args)
        align = (convert_value(values['depth_registration'])
                 or convert_value(values['enable_colored_point_cloud']))
        default_color_format = 'RGB' if align else 'YUYV'
        left_format = values['left_color_format']
        right_format = values['right_color_format']
        if convert_value(values['enable_depth']) and convert_value(values['enable_left_color']) \
                and convert_value(values['enable_right_color']):
            left_format = left_format or right_format
            right_format = right_format or left_format
        values['left_color_format'] = left_format or default_color_format
        values['right_color_format'] = right_format or default_color_format
        parameters = load_parameters(args, values)
        # COLOR aliases the left sensor. Publish the two named stereo streams.
        parameters['enable_color'] = False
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
