# 可用话题

话题按数据流和功能组织。默认情况下，所有话题都发布在 `/camera` 命名空间下，可以通过 `camera_name` 启动参数进行更改。

> **注意：** 特定数据流的话题（例如 `/camera/color/...`）只有在相应的启动参数（例如 `enable_color`）设置为 `true` 时才会发布。

### 图像流

这些话题提供每个启用的相机数据流的原始图像数据和相应的校准信息。对于 `color`、`left_color`、`right_color`、`depth`、`ir`、`left_ir` 和 `right_ir` 数据流，模式是一致的。

对于支持的 RAW10（`RW10`）彩色输入，驱动以 `mono8` 编码发布图像。如需对齐或生成彩色点云，请选用与该功能兼容的彩色输入格式。

*   `/camera/color/image_raw`
    *   彩色流的 ROS 图像数据。订阅该话题时，输入格式为 `YUYV`、`UYVY`、`I420`、`NV12`、`NV21` 或 `MJPG` 的彩色图像会在主机侧转换或解码为 `rgb8` 后发布；输入为 `RGB` 或 `RGB888` 时发布编码为 `rgb8`，输入为 `BGR`、`RGBA` 或 `BGRA` 时分别保留为 `bgr8`、`rgba8` 或 `bgra8`。
*   `/camera/color/image_raw/compressed`
    *   来自 MJPG 彩色流的压缩图像数据。使用 `color_format:=MJPG` 时建议订阅该话题，以避免 ROS wrapper 侧额外解码并降低 CPU 占用。
*   `/camera/color/camera_info`
    *   彩色流的相机校准数据和元数据。
*   `/camera/color/metadata`
    *   来自彩色流固件的底层元数据。

*   `/camera/left_color/image_raw`
    *   左彩色流的 ROS 图像数据。
*   `/camera/left_color/camera_info`
    *   左彩色流的相机校准数据。
*   `/camera/left_color/metadata`
    *   左彩色流的元数据，仅在设备支持时发布。
*   `/camera/right_color/image_raw`
    *   右彩色流的 ROS 图像数据。
*   `/camera/right_color/camera_info`
    *   右彩色流的相机校准数据。
*   `/camera/right_color/metadata`
    *   右彩色流的元数据，仅在设备支持时发布。

*   `/camera/depth/image_raw`
    *   深度流的原始图像数据。
    *   当 `depth_colorizer_mode` 为 `none` 时保持原始深度编码；`gray` 会将发布编码改为 `mono8`，`jet` 和 `jet_inv` 会改为 `rgb8`。
*   `/camera/depth/camera_info`
    *   深度流的相机校准数据和元数据。
*   `/camera/depth/metadata`
    *   来自深度流固件的底层元数据。
*   `/camera/depth/image_unaligned`
    *   软件对齐前的深度图像。
    *   **条件：** 仅在 `depth_registration` 为 `true`、`align_mode` 为 `SW` 且对齐目标为 `COLOR`（SW D2C）时发布；SW C2D 和硬件对齐时不发布。
*   `/camera/disparity/image_raw`
    *   使用 `16UC1` 编码的原始视差图。切换到深度模式后，深度图发布在 `/camera/depth/image_raw`。
    *   **条件：** 设备支持独立视差话题，且设置了 `disparity_to_depth_mode:=disable`。此模式会关闭图像对齐和点云输出。
*   `/camera/disparity/camera_info`
    *   原始视差模式下的相机校准数据。
*   `/camera/disparity/metadata`
    *   原始视差模式下的元数据，仅在设备支持时发布。
*   `/camera/confidence/image_raw`
    *   设备原生或 `EnhancedDepthFilter` 生成的置信度图像。`Y8` 帧发布为 `mono8`，`Y16` 帧发布为 `mono16`。
    *   **条件：** 仅在该话题有订阅者时发布。输出设备原生置信度图时，需将 `enable_depth` 和 `enable_confidence` 同时设为 `true`。

*   `/camera/ir/image_raw`
    *   红外（IR）流的原始图像数据。
*   `/camera/ir/camera_info`
    *   IR流的相机校准数据和元数据。
*   `/camera/ir/metadata`
    *   来自IR流固件的底层元数据。
*   `/camera/left_ir/image_raw`
    *   左红外流的原始图像数据。
*   `/camera/right_ir/image_raw`
    *   右红外流的原始图像数据。

### LRM 障碍物距离

*   `/camera/lrm/obstacle_distance`
    *   发布 LRM 测得的障碍物距离，消息类型为 `std_msgs/msg/Int32`，单位为毫米。
    *   **条件：** 仅在 `enable_lrm_obstacle_distance_publish` 为 `true` 时发布。发布频率由 `lrm_obstacle_distance_publish_rate` 设置，默认值为 `10.0` Hz。

### 点云话题

*   `/camera/depth/points`
    *   从深度流生成的点云数据。
    *   **条件：** 仅在 `enable_point_cloud` 为 `true` 时发布。

*   `/camera/depth_registered/points`
    *   融合深度与彩色的 XYZRGB 点云。默认坐标系由对齐目标决定，D2C 使用彩色光学坐标系，C2D 使用深度光学坐标系。
    *   **条件：** 仅在 `enable_colored_point_cloud` 为 `true` 时发布。

### IMU话题

惯性测量单元（IMU）话题提供加速度计和陀螺仪数据。其行为取决于同步设置。

*   `/camera/accel/sample`
    *   单独的加速度计数据流。
    *   **条件：** 在 `enable_accel` 为 `true` 且 `enable_sync_output_accel_gyro` 为 `false` 时发布。

*   `/camera/gyro/sample`
    *   单独的陀螺仪数据流。
    *   **条件：** 在 `enable_gyro` 为 `true` 且 `enable_sync_output_accel_gyro` 为 `false` 时发布。

*   `/camera/gyro_accel/sample`
    *   包含加速度计和陀螺仪数据的同步数据流（单条消息）。
    *   **条件：** 在 `enable_sync_output_accel_gyro` 为 `true` 时发布。

*   `/camera/accel/imu_info`
    *   加速度计标定信息和噪声特性，类型为 `orbbec_camera_msgs/msg/IMUInfo`。
    *   **条件：** 随加速度计输出提供。

*   `/camera/gyro/imu_info`
    *   陀螺仪标定信息和噪声特性，类型为 `orbbec_camera_msgs/msg/IMUInfo`。
    *   **条件：** 随陀螺仪输出提供。

### 外参话题

以下话题使用 `orbbec_camera_msgs/msg/Extrinsics` 类型发布数据流之间的外参：

*   `/camera/depth_to_ir`
*   `/camera/depth_to_color`
*   `/camera/depth_to_left_ir`
*   `/camera/depth_to_right_ir`
*   `/camera/depth_to_accel`
*   `/camera/depth_to_gyro`
*   `/camera/left_color_to_right_color`

**条件：** `enable_publish_extrinsic` 必须为 `true`，且所选话题对应的两个数据流均已启用。仅发布连接设备支持的话题。

### 设备状态与诊断

*   `/camera/device_status`
    *   报告相机设备的当前状态，消息类型为 `orbbec_camera_msgs/msg/DeviceStatus`。
    *   消息包含设备在线状态、连接类型和标定状态，以及 `streams` 数组。每个元素包含 `topic_name`、`has_subscribers`、`publish_rate_hz` 和 `delay_ms_avg`；状态发布频率为 1 Hz。
    *   启用原生置信度或增强深度置信度后，可在 `streams` 中查看 `confidence/image_raw` 的订阅状态、发布帧率和平均延迟。

*   `/camera/depth_filters/status`
    *   报告深度传感器后处理滤波器的结构化状态，类型为 `orbbec_camera_msgs/msg/DepthFiltersStatus`。
    *   消息中包含 `DepthFilterState[] filters`，每个滤波器状态包含 `filter_name`、`enabled` 和 `DepthFilterParam[] params`。

*   `/diagnostics`
    *   发布相机节点的诊断信息。目前包括设备温度。
