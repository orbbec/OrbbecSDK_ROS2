# GMSL 多相机同步

主机 SoC 可以通过 GMSL 链路向多台相机发送同一组 PWM 触发信号，无需 Multi-Camera Sync Hub Pro。使用相机的 8 针同步接口时，请参阅[多相机同步](./multi_camera_synced.md)。

## 配置设备文件权限

只有启动 SoC 触发源的进程（`enable_gmsl_trigger:=true`）需要读写 `/dev/camsync`。使用运行 ROS 2 的账号检查权限。

```bash
ls -l /dev/camsync
test -r /dev/camsync && test -w /dev/camsync && echo OK
```

如果设备节点不存在，请检查板端 GMSL 同步驱动。如果节点存在但未输出 `OK`，可使用 `acl` 软件包中的 `setfacl` 为当前用户授权。系统重新创建设备节点后，请重新检查权限。

```bash
sudo setfacl -m "u:$(id -un):rw" /dev/camsync
```

## 配置相机

加载 ROS 2 工作空间环境后，按序列号确认每台相机的 `usb_port`，再查询当前使用的包路径。

```bash
ros2 run orbbec_camera list_devices_node
ros2 pkg prefix --share orbbec_camera
```

下表中的路径相对于第二条命令输出的目录。在源码中，对应的起始目录是 `orbbec_camera/`。

| 文件 | 用途 |
| --- | --- |
| [`examples/gmsl_multi_camera_sync/multi_gmsl_camera_synced.launch.py`](https://github.com/orbbec/OrbbecSDK_ROS2/blob/v2-main/orbbec_camera/examples/gmsl_multi_camera_sync/multi_gmsl_camera_synced.launch.py) | 多机启动入口，指定每台相机的启动文件、参数和启动顺序。 |
| [`config/camera_secondary_params.yaml`](https://github.com/orbbec/OrbbecSDK_ROS2/blob/v2-main/orbbec_camera/config/camera_secondary_params.yaml) | 示例中的两台相机共用此文件，默认启用 Gemini 330 系列的彩色流和深度流。 |
| `launch/gemini_330_series.launch.py` | Gemini 330 系列。通过 `enable_color`、`color_fps`、`enable_depth` 和 `depth_fps` 设置彩色流和深度流。 |
| `launch/physis_157g.launch.py` | Physis 157g。通过 `enable_color` 和 `color_fps` 设置彩色流。 |
| `launch/physis_257g.launch.py` | Physis 257g。通过 `enable_left_color`、`enable_right_color` 和 `enable_depth` 开关各路流。已启用的流应设置相同的帧率，分别使用 `left_color_fps`、`right_color_fps` 和 `depth_fps`。 |

### 更换端口、机型或出流配置

将[双机示例](https://github.com/orbbec/OrbbecSDK_ROS2/tree/v2-main/orbbec_camera/examples/gmsl_multi_camera_sync)的启动文件和 YAML 复制到用户目录。只测试单台相机时可跳过这一步。

```bash
share=$(ros2 pkg prefix --share orbbec_camera)
mkdir -p ~/gmsl
cp -n "$share/examples/gmsl_multi_camera_sync/multi_gmsl_camera_synced.launch.py" ~/gmsl/
cp -n "$share/config/camera_secondary_params.yaml" ~/gmsl/
```

打开 `~/gmsl/multi_gmsl_camera_synced.launch.py`，将定义 `config_file_dir` 的一行替换为下面这行，让示例读取 `~/gmsl/camera_secondary_params.yaml`。保留 `launch_file_dir` 的原值。

```python
    config_file_dir = os.path.dirname(__file__)
```

分别修改 `launch1_include` 和 `launch2_include` 中的相机配置。

- 为每台相机设置唯一的 `camera_name`（话题命名空间），将 `usb_port` 的示例值 `gmsl2-1`、`gmsl2-3` 替换为实际端口。每个配置块的 `device_num` 都填相机总数，双机填 `2`。
- 更换机型时，替换 `os.path.join(launch_file_dir, "gemini_330_series.launch.py")` 中的文件名，并按下表选择 `sync_mode`。例如，换成两台 Physis 257g 时，两处都改用 `physis_257g.launch.py`，同步模式都改为 `secondary`。
- 共用配置时，两处保留 `"config_file_path": secondary_config_file_path`。如需分别配置，在 `~/gmsl/` 下创建 `camera_01.yaml` 和 `camera_02.yaml`。第一处改为 `"config_file_path": os.path.join(config_file_dir, "camera_01.yaml"),`，第二处使用 `camera_02.yaml`。

YAML 中的参数直接写在顶层。启动文件已声明的同名参数以 YAML 为准，未声明的参数会被忽略。建议将端口、相机名称和触发设置留在各自的启动配置中，避免被共用 YAML 覆盖。

例如，换用 Physis 257g 时，可以将 YAML 内容替换为以下 30 FPS 配置。

```yaml
enable_left_color: true
enable_right_color: true
enable_depth: true
left_color_fps: 30
right_color_fps: 30
depth_fps: 30
```

## 同步配置

### GMSL 链路触发模式

| `sync_mode` | 无触发信号时 | 有触发信号时 |
| --- | --- | --- |
| `secondary_synced` | 按配置帧率采集，触发停止后仍继续采集。 | 根据 PWM 信号调整采集时刻，触发频率应与出流帧率一致。Gemini 330 双机示例使用此模式。 |
| `secondary` | 等待触发，触发停止后停止采集。 | 按脉冲采集，触发频率应与配置帧率一致。Physis 157g 和 257g 支持 `secondary`，不支持 `secondary_synced`。 |
| `hardware_triggering` | 等待触发。 | 支持此模式的相机每次触发采集 `frames_per_trigger` 帧。Gemini 330 系列的 GMSL 触发频率不应超过配置帧率的一半。例如，30 FPS、每次触发一帧时，最高为 15 Hz。 |

使用 SDK 2.10.8 时，`hardware_triggering` 要求 Physis 157g 固件为 1.1.2 或更高版本，Physis 257g 固件为 1.6.64 或更高版本。请根据机型、固件和 SDK 版本选择支持的模式。

| 启动参数 | 默认值 | 设置方法 |
| --- | --- | --- |
| `sync_mode` | Gemini 330 为 `standalone`，Physis 为空 | 留空时保留设备原有模式。多机同步时为每台相机明确指定模式。 |
| `enable_gmsl_trigger` | `false` | 使用主机 PWM 时，同一组仅在一台相机上设为 `true`，其他相机保持 `false` 接收信号。 |
| `gmsl_trigger_fps` | `3000` | 仅在启用 PWM 的相机上设置，单位为 0.01 Hz。`3000` 表示 30 Hz，`1500` 表示 15 Hz，`300` 表示 3 Hz。 |
| `frames_per_trigger` | `1` | 在 `hardware_triggering` 模式下设置每次触发的采集帧数。触发频率乘以每次采集帧数应小于配置帧率。 |

### 运行双机示例

保留 `TimerAction` 的启动顺序，让启用 PWM 的节点最后启动。示例先启动 `camera_02`，2 秒后启动 `camera_01`。仅在 `camera_01` 上将 `enable_gmsl_trigger` 设为 `true`，并将 `gmsl_trigger_fps` 设为 `3000`。

在加载了工作空间环境的终端中运行修改后的副本。

```bash
ros2 launch ~/gmsl/multi_gmsl_camera_synced.launch.py
```

如果安装目录中的示例已符合实际配置，可直接运行 `ros2 launch orbbec_camera multi_gmsl_camera_synced.launch.py`。

### 单台 Physis 257g 触发测试

先停止其他占用该相机或 PWM 触发源的程序。将 `gmsl2-7` 替换为实际端口。

```bash
ros2 launch orbbec_camera physis_257g.launch.py \
  usb_port:=gmsl2-7 sync_mode:=secondary \
  left_color_fps:=30 right_color_fps:=30 depth_fps:=30 \
  enable_gmsl_trigger:=true gmsl_trigger_fps:=3000
```

### 验证出流帧率

在加载了相同 ROS 2 环境的另一个终端中订阅图像话题。使用 Gemini 双机示例时，分别检查 `/camera_01/color/image_raw` 和 `/camera_02/color/image_raw`。

```bash
ros2 topic list
ros2 topic hz /camera/left_color/image_raw
```

保持图像订阅，在第三个终端查看对应的 `topic_name` 和 `publish_rate_hz`。多机时将 `/camera` 换为各相机的命名空间。

```bash
ros2 topic echo /camera/device_status --field streams
```

单机示例以 30 Hz 触发，预期约为 30 FPS。启动日志中的 `fps` 是配置帧率，`publish_rate_hz` 是实际发布频率，`ros2 topic hz` 测量的是接收频率。仅凭多台相机帧率相同，无法判断同步精度。

要验证 `secondary` 在无触发信号时的行为，先停止单机示例，将 `enable_gmsl_trigger` 改为 `false` 后重新启动。没有其他触发源时，相机应不出图。

## GMSL 相机的使用限制

以下限制适用于 Gemini 330 系列 GMSL 示例。

- 彩色流使用 V4L2 和 YUYV 格式，不支持 MJPG。RGB 输出由 YUYV 转换而来。
- Gemini-335Lg 的元数据通过单独的节点提供，而其他型号的元数据嵌入在视频帧中，这对用户保持透明。
- 使用 MAX96712 时，`secondary_synced` 模式下需持续提供触发信号，否则切换数据流时可能中断。
- 连接在同一个 MAX9296、MAX96712 LinkA/B 或 MAX96712 LinkC/D 上的两个相机有以下限制：
  - 在驱动程序版本 v1.2.02 之前，存在一个限制，即一个相机的 RGB 和另一个相机的右 IR 不能同时流式传输。在驱动程序版本 v1.2.02 之后，限制修改为一个相机的 RGB 和另一个相机的左 IR 不能同时流式传输。
  - 在驱动程序版本 v1.2.02 之前，存在一个限制，即一个相机的 DEPTH 和另一个相机的左 IR 不能同时流式传输。在驱动程序版本 v1.2.02 之后，限制修改为一个相机的 DEPTH 和另一个相机的右 IR 不能同时流式传输。
  - 两个相机的活动流的组合最大数量限制为四个（满足上述两个条件即可确保合规）。

有关更多已知限制，请参考 [Orbbec GMSL 相机的使用限制](https://github.com/orbbec/MIPI_Camera_Platform_Driver/blob/main/doc/Instructions%20for%20Using%20GMSL%20Camera.md)
