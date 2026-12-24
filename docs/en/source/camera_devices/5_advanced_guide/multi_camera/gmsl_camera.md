# GMSL Multi-Camera Synchronization

Use the host SoC to send a shared PWM trigger over GMSL. You do not need a Multi-Camera Sync Hub Pro. For cameras connected through the 8-pin sync port, see [Multi-Camera Synchronization](./multi_camera_synced.md).

## Configure device file permissions

Only the process that starts the SoC trigger (`enable_gmsl_trigger:=true`) needs read and write access to `/dev/camsync`. Check access as the user who runs ROS 2.

```bash
ls -l /dev/camsync
test -r /dev/camsync && test -w /dev/camsync && echo OK
```

If the node is missing, check the board's GMSL sync driver. If the node exists but the check does not print `OK`, grant your user access with `setfacl` (from the `acl` package). Repeat the check if the system recreates the node.

```bash
sudo setfacl -m "u:$(id -un):rw" /dev/camsync
```

## Configure the cameras

Source your ROS 2 workspace. Match each serial number to its `usb_port` and locate the active package.

```bash
ros2 run orbbec_camera list_devices_node
ros2 pkg prefix --share orbbec_camera
```

The paths below are relative to the directory printed by the second command, or to `orbbec_camera/` in the source tree.

| File | Purpose |
| --- | --- |
| [`examples/gmsl_multi_camera_sync/multi_gmsl_camera_synced.launch.py`](https://github.com/orbbec/OrbbecSDK_ROS2/blob/v2-main/orbbec_camera/examples/gmsl_multi_camera_sync/multi_gmsl_camera_synced.launch.py) | Defines one launch block per camera and the startup order. |
| [`config/camera_secondary_params.yaml`](https://github.com/orbbec/OrbbecSDK_ROS2/blob/v2-main/orbbec_camera/config/camera_secondary_params.yaml) | Both blocks load this file by default. It enables color and depth on Gemini 330 series cameras. |
| `launch/gemini_330_series.launch.py` | Gemini 330 series. Use `enable_color`, `color_fps`, `enable_depth` and `depth_fps`. |
| `launch/physis_157g.launch.py` | Physis 157g. Use `enable_color` and `color_fps` for its color stream. |
| `launch/physis_257g.launch.py` | Physis 257g. Use `enable_left_color`, `enable_right_color` and `enable_depth`. Set `left_color_fps`, `right_color_fps` and `depth_fps` to the same rate for enabled streams. |

### Change ports, models or stream settings

For the [two-camera example](https://github.com/orbbec/OrbbecSDK_ROS2/tree/v2-main/orbbec_camera/examples/gmsl_multi_camera_sync), copy both files to your home directory. Skip this step for the single-camera test.

```bash
share=$(ros2 pkg prefix --share orbbec_camera)
mkdir -p ~/gmsl
cp -n "$share/examples/gmsl_multi_camera_sync/multi_gmsl_camera_synced.launch.py" ~/gmsl/
cp -n "$share/config/camera_secondary_params.yaml" ~/gmsl/
```

In `~/gmsl/multi_gmsl_camera_synced.launch.py`, replace the `config_file_dir` line with the following line so the example reads `~/gmsl/camera_secondary_params.yaml`. Keep `launch_file_dir` unchanged.

```python
    config_file_dir = os.path.dirname(__file__)
```

Edit both camera blocks (`launch1_include` and `launch2_include`).

- Give each camera a unique `camera_name` (topic namespace) and its own `usb_port`. Replace `gmsl2-1` and `gmsl2-3` with the reported ports. Set `device_num` to the total camera count in each block (`2` here).
- When you change models, replace the filename in `os.path.join(launch_file_dir, "gemini_330_series.launch.py")` and select a supported `sync_mode` below. For two Physis 257g cameras, use `physis_257g.launch.py` and `secondary` in both blocks.
- For identical settings, keep `"config_file_path": secondary_config_file_path` in both blocks. For different settings, create `camera_01.yaml` and `camera_02.yaml` in `~/gmsl/`. Use `"config_file_path": os.path.join(config_file_dir, "camera_01.yaml"),` in the first block and substitute `camera_02.yaml` in the second.

Put parameters at the top level of the YAML file. YAML values override matching launch arguments. The launch files ignore unknown keys. Keep ports, names and trigger settings out of shared YAML.

For a Physis 257g at 30 FPS, replace the YAML contents with these settings.

```yaml
enable_left_color: true
enable_right_color: true
enable_depth: true
left_color_fps: 30
right_color_fps: 30
depth_fps: 30
```

## Synchronization setup

### GMSL link triggering modes

| `sync_mode` | Without a trigger | With a trigger |
| --- | --- | --- |
| `secondary_synced` | Starts and continues capturing at the configured rate. | Adjusts capture timing to the PWM signal. Match the trigger frequency to the stream rate. The Gemini 330 example uses this mode. |
| `secondary` | Waits for a trigger and stops capturing when the signal stops. | Captures on each pulse. Match the trigger frequency to the stream rate. Physis 157g and 257g support `secondary` but do not support `secondary_synced`. |
| `hardware_triggering` | Waits for a trigger. | Captures `frames_per_trigger` frames per trigger on supported cameras. For Gemini 330 GMSL cameras, keep the frequency at or below half the stream rate (up to 15 Hz at 30 FPS with one frame per trigger). |

With SDK 2.10.8, `hardware_triggering` requires Physis 157g firmware 1.1.2 or later, or Physis 257g firmware 1.6.64 or later. Check the supported modes for your model, firmware and SDK.

| Launch argument | Default | How to set it |
| --- | --- | --- |
| `sync_mode` | `standalone` on Gemini 330, empty on Physis | An empty value leaves the device mode unchanged. Set a mode explicitly for each camera. |
| `enable_gmsl_trigger` | `false` | Set to `true` on one camera per group to start the host PWM signal. Leave it off on the receivers. |
| `gmsl_trigger_fps` | `3000` | On the camera that starts PWM, enter the frequency in 0.01 Hz units. `3000` means 30 Hz, `1500` means 15 Hz and `300` means 3 Hz. |
| `frames_per_trigger` | `1` | In `hardware_triggering` mode, keep the trigger frequency multiplied by this count below the stream frame rate. |

### Run the two-camera example

Keep the `TimerAction` start order. The example starts `camera_02` first. Two seconds later, `camera_01` starts with `enable_gmsl_trigger` set to `true` and `gmsl_trigger_fps` set to `3000`. Always start the node that enables PWM last.

Run your edited copy from a terminal with the workspace sourced.

```bash
ros2 launch ~/gmsl/multi_gmsl_camera_synced.launch.py
```

If the installed example already matches your setup, run `ros2 launch orbbec_camera multi_gmsl_camera_synced.launch.py` instead.

### Test one Physis 257g

Stop any other launch using the camera or PWM source. Replace `gmsl2-7` with your port.

```bash
ros2 launch orbbec_camera physis_257g.launch.py \
  usb_port:=gmsl2-7 sync_mode:=secondary \
  left_color_fps:=30 right_color_fps:=30 depth_fps:=30 \
  enable_gmsl_trigger:=true gmsl_trigger_fps:=3000
```

### Check the frame rate

In another terminal with the same ROS 2 environment, subscribe to the image topic. For the two-camera Gemini example, check `/camera_01/color/image_raw` and `/camera_02/color/image_raw` instead.

```bash
ros2 topic list
ros2 topic hz /camera/left_color/image_raw
```

Keep the subscription running and check the matching `topic_name` and `publish_rate_hz` in a third terminal. Replace `/camera` with the appropriate namespace for each camera.

```bash
ros2 topic echo /camera/device_status --field streams
```

At 30 Hz, expect about 30 FPS for the single-camera example. The startup log shows the configured rate. `publish_rate_hz` measures publication and `ros2 topic hz` measures reception. Matching rates alone do not establish synchronization accuracy.

To check `secondary` without a trigger, stop the launch and rerun it with `enable_gmsl_trigger:=false`. If no other source supplies pulses, expect no images.

## Usage Limitations of GMSL Cameras

The following limits apply to the Gemini 330 series GMSL example.

- Use V4L2 and YUYV for color. RGB output comes from YUYV conversion. MJPG is unsupported.
- Metadata for Gemini-335Lg is provided via a separate node, while metadata for other models is embedded within video frames, which remains transparent to users.
- With MAX96712, keep the trigger active in `secondary_synced` mode to avoid interruptions when switching streams.
- Two cameras connected on the same MAX9296, MAX96712 LinkA/B, or MAX96712 LinkC/D have the following limitations:
  - Before driver version v1.2.02, there was a restriction that the RGB of one camera and the right IR of another camera could not stream simultaneously. After driver version v1.2.02, the restriction was modified to that the RGB of one camera and the left IR of another camera cannot stream simultaneously.
  - Before driver version v1.2.02, there was a restriction that the DEPTH of one camera and the left IR of another camera could not stream simultaneously. After driver version v1.2.02, the restriction was modified to that the DEPTH of one camera and the right IR of another camera cannot stream simultaneously.
  - The combined maximum number of active streams from both cameras is limited to four (satisfying the above two conditions ensures compliance).

For further known limitations, please refer to [Usage Limitations of Orbbec GMSL Cameras](https://github.com/orbbec/MIPI_Camera_Platform_Driver/blob/main/doc/Instructions%20for%20Using%20GMSL%20Camera.md)
