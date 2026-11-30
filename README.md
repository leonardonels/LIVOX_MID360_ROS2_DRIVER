# Livox Mid-360 ROS 2 Driver

ROS 2 driver for the Livox **Mid-360 family** (Mid-360, Mid-360s, Mid-360L).

This is a fork of [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2),
trimmed to ROS 2 and Mid-360 LiDARs only (ROS 1, HAP and Avia2 support removed) and
restructured for readability.

**Package and message rename.** The ROS package is `livox_mid360_driver`, so the
custom message type is `livox_mid360_driver/msg/CustomMsg` (upstream:
`livox_ros_driver2/msg/CustomMsg`). Consumers of the custom format (e.g. FAST-LIO) must
switch to the new type. To replay bags recorded with the upstream driver, keep a
`livox_ros_driver2` messages package in the workspace; both can be built side by side.
The PointCloud2 and Imu outputs are standard types and are unaffected.

## 1. Requirements

* ROS 2 Humble (Ubuntu 22.04) or Jazzy (Ubuntu 24.04)
* [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) installed (default prefix `/usr/local`)
* PCL, APR (`libapr1-dev`)

## 2. Build

### 2.1 colcon workspace

Clone this repo and [Livox-SDK2](https://github.com/leonardonels/LIVOX-SDK2) side by side into
the workspace `src/` folder; colcon builds the SDK first (`/usr/local` installs also work):

```shell
source /opt/ros/$ROS_DISTRO/setup.bash
cd <ws>
colcon build --packages-up-to livox_mid360_driver --cmake-args -DCMAKE_BUILD_TYPE=Release
```

`rosdep install` needs `--skip-keys livox_sdk2` (the SDK has no `package.xml`). Build Release:
an unoptimized build is about 8x slower converting point clouds.

### 2.2 Docker (x86_64 and Jetson arm64)

[docker/](docker/) holds a multi-arch image (ROS 2 Humble, Livox-SDK2 fetched at a pinned
commit, no CUDA needed) and a compose file. GitHub Actions builds it for amd64 and arm64 on every
push to `master` and publishes one tag that pulls the right architecture on a PC or a Jetson:

```shell
docker pull ghcr.io/leonardonels/livox_mid360_ros2_driver:humble
```

Run it with compose from the `docker/` folder (only `docker/` and a lidar json are needed on the
robot):

```shell
cd docker
docker compose pull         # or ./build.sh to build locally for this machine's architecture
docker compose up -d        # start the driver (host network), restarts with the machine
docker compose logs -f
docker compose down
```

Settings (lidar json, `xfer_format`, frame ids, ROS domain, image) go in `docker/.env`, see
[docker/.env.example](docker/.env.example). The json is mounted into the container, so config
changes need only `docker compose restart`.

The container uses a UDP-only Fast DDS profile so that other containers/users can receive its
topics (shared memory fails across UIDs). The host still needs the network setup from section 4
and, with ufw, `sudo ufw allow in on <lidar_nic> from 192.168.1.0/24 proto udp`.

Published tags: `humble` and `latest` (master), `<version>` (git tags `vX.Y.Z`), `sha-<commit>`.
See [.github/workflows/docker.yml](.github/workflows/docker.yml). Building locally for the other
architecture needs QEMU (`docker run --privileged --rm tonistiigi/binfmt --install arm64`, once
per boot), then `./build.sh --platform linux/arm64`.

## 3. Run

```shell
source <ws>/install/setup.bash
ros2 launch livox_mid360_driver msg_MID360_launch.py
```

| Launch file               | Description                                                  |
| ------------------------- | ------------------------------------------------------------ |
| rviz_MID360_launch.py     | Mid-360, PointCloud2 output, opens RViz                      |
| msg_MID360_launch.py      | Mid-360, Livox `CustomMsg` output                            |
| rviz_MID360s_launch.py    | Mid-360s, PointCloud2 output, opens RViz                     |
| msg_MID360s_launch.py     | Mid-360s, Livox `CustomMsg` output                           |
| rviz_MID360l_launch.py    | Mid-360L, PointCloud2 output, opens RViz                     |
| msg_MID360l_launch.py     | Mid-360L, Livox `CustomMsg` output                           |
| driver_launch.py          | Any model, every parameter as a launch argument (`name:=value`), used by Docker |

### 3.1 Node parameters

Set in the launch file:

| Parameter        | Description                                                                                                                         | Default |
| ---------------- | ----------------------------------------------------------------------------------------------------------------------------------- | ------- |
| publish_freq     | Point cloud publish frequency (Hz), e.g. 5.0, 10.0, 20.0, 50.0. Max 100.0.                                                          | 10.0    |
| data_src         | 0 -- raw lidar (the only supported source)                                                                                          | 0       |
| multi_topic      | 0 -- all LiDARs share one topic<br>1 -- one topic per LiDAR                                                                          | 0       |
| xfer_format      | 0 -- Livox PointCloud2 (PointXYZRTLT)<br>1 -- Livox `CustomMsg`<br>Other values fall back to 0 with an error.                        | 0       |
| frame_id         | Frame id of the published point clouds                                                                                              | livox_frame |
| imu_frame_id     | Frame id of the published IMU messages. Empty -- same as `frame_id`                                                                 |         |
| imu_acc_unit     | `m/s2` -- linear acceleration in m/s² (REP 103)<br>`g` -- raw sensor unit, as published by upstream livox_ros_driver2 (e.g. Point-LIO `acc_norm: 1.0`) | m/s2 |
| enable_metrics   | Publish driver performance metrics on `livox/metrics` (see 3.3)                                                                    | true    |
| metrics_period   | Metrics window and publish period (s), 0.1 to 60                                                                                    | 1.0     |
| min_range        | Drop points closer than this (m, from the sensor origin), including no-returns, which the sensor sends as (0, 0, 0). 0 keeps all | 0.1 |
| noise_tag_mask   | Drop points with `(tag & mask) != 0`. Mid-360 tag: bit 0-1 glue between objects, bit 2-3 rain/fog/dust, bit 4-5 other (2-bit confidence each, 0 = normal), bit 6-7 reserved. 15 = glue + rain/fog/dust (as the old fnc_tools relay), 63 = all noise types, 0 keeps all | 15 |
| user_config_path | Path to the LiDAR json config (see section 4)                                                                                       |         |

### 3.2 Output formats

Livox PointCloud2 (PointXYZRTLT) point fields:

```c
float32 x               # m
float32 y               # m
float32 z               # m
float32 intensity       # reflectivity, 0.0~255.0
uint8   tag             # livox tag
uint8   line            # laser number in lidar
float64 timestamp       # timestamp of point
```

Livox `CustomMsg`:

```c
std_msgs/Header header     # ROS standard message header
uint64          timebase   # time of first point
uint32          point_num  # number of points
uint8           lidar_id   # lidar device id
uint8[3]        rsvd       # reserved
CustomPoint[]   points     # points
```

`CustomPoint`:

```c
uint32  offset_time     # offset relative to timebase
float32 x               # m
float32 y               # m
float32 z               # m
uint8   reflectivity    # 0~255
uint8   tag             # livox tag
uint8   line            # laser number in lidar
```

### 3.3 Performance metrics

With `enable_metrics` (default on) the driver publishes `livox_mid360_driver/msg/DriverMetrics`
on `livox/metrics` every `metrics_period` seconds: one entry per lidar (`LidarMetrics`) covering
every stage of the pipeline. See [msg/LidarMetrics.msg](msg/LidarMetrics.msg) for all fields.

| Stage | Main fields | What to look for |
| ----- | ----------- | ---------------- |
| Network (SDK) | `point_packet_rate`, `point_rate`, `*_packets_lost` (gaps in the packet `udp_cnt`), `time_sync` | lost packets: NIC, switch, socket buffers (`net.core.rmem_max`) |
| Raw queue | `raw_queue_max`, `packet_process_us_*` | `raw_queue_max` growing: the processing thread can't keep up (the queue is unbounded) |
| Frame building | `frame_rate`, `frame_points_mean`, `frame_span_ms_*` | span should be about 1000 / `publish_freq` ms |
| Ring buffer | `frames_dropped`, `ring_used_max` / `ring_capacity` | any drop: the publisher thread is too slow |
| Publishing | `publish_rate`, `convert_ms_*`, `publish_call_ms_*`, `pipeline_ms_*`, `cloud_age_ms_*` | `cloud_age_ms` = how old the newest point is at publish time |
| IMU | `imu_packet_rate` (about 200 Hz), `imu_publish_rate`, `imu_queue_max`, `imu_age_ms_*` | |

The driver also logs a warning for every window with lost packets or dropped frames.
`cloud_age_ms` and `imu_age_ms` compare the host clock against the point timestamps. They are
meaningful without time sync (timestamps are then host receive times) or with PTP/GPS when the
host is on the same time base; otherwise they show the clock offset.

```bash
ros2 topic echo /livox/metrics --field lidars
```

PlotJuggler can plot the fields directly (live, or from a bag that records `/livox/metrics`).

## 4. LiDAR config

LiDAR network and runtime settings live in a json file under `config/`
(`MID360_config.json`, `MID360s_config.json`, `MID360l_config.json`), selected by the
`user_config_path` launch parameter. Example (`config/MID360_config.json`):

```json
{
  "lidar_summary_info" : {
    "lidar_type": 8          # protocol type index, do not change
  },
  "MID360": {
    "lidar_net_info" : {     # LiDAR-side ports, do not change
      "cmd_data_port": 56100,
      "push_msg_port": 56200,
      "point_data_port": 56300,
      "imu_data_port": 56400,
      "log_data_port": 56500
    },
    "host_net_info" : {
      "cmd_data_ip" : "192.168.1.5",   # host ip
      "cmd_data_port": 56101,
      "push_msg_ip": "192.168.1.5",
      "push_msg_port": 56201,
      "point_data_ip": "192.168.1.5",
      "point_data_port": 56301,
      "imu_data_ip" : "192.168.1.5",
      "imu_data_port": 56401,
      "log_data_ip" : "",
      "log_data_port": 56501
    }
  },
  "lidar_configs" : [
    {
      "ip" : "192.168.1.12",           # ip of the LiDAR to configure
      "pcl_data_type" : 1,
      "pattern_mode" : 0,
      "extrinsic_parameter" : {
        "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
        "x": 0, "y": 0, "z": 0
      }
    }
  ]
}
```

| Parameter           | Type   | Description                                                                                                          | Default |
| ------------------- | ------ | -------------------------------------------------------------------------------------------------------------------- | ------- |
| ip                  | String | IP of the LiDAR to configure                                                                                         |         |
| pcl_data_type       | Int    | 1 -- Cartesian (32 bit)<br>2 -- Cartesian (16 bit)<br>3 -- Spherical                                                 | 1       |
| pattern_mode        | Int    | 0 -- non-repeating scan<br>1 -- repeating scan<br>2 -- repeating scan (low rate)                                     | 0       |
| extrinsic_parameter |        | Mounting of the LiDAR: roll/pitch/yaw in degrees (float), x/y/z in mm (int). Applied to points and IMU, see 4.1    | all 0   |

To drive several LiDARs from one host, add one entry per LiDAR to `lidar_configs`.
When they sit on different NICs, `host_net_info` can be an array, one object per host
interface, each with a `lidar_ip` list:

```json
"host_net_info": [
  {
    "lidar_ip": ["192.168.1.100"],
    "host_ip": "192.168.1.5",
    "cmd_data_port": 56101,
    "push_msg_port": 56201,
    "point_data_port": 56301,
    "imu_data_port": 56401,
    "log_data_port": 56501
  }
]
```

### 4.1 Extrinsics and the IMU

`extrinsic_parameter` moves the data from the sensor frame into a mounting frame (e.g. the
robot base), published under `frame_id`:

```
p' = R * p + t      R = Rz(yaw) * Ry(pitch) * Rx(roll)   (degrees),   t = (x, y, z)   (mm)
```

| Stream | What the driver applies |
| ------ | ----------------------- |
| Points | `R` and `t`, in software while converting packets. `min_range` is measured before, on the raw sensor coordinates. |
| IMU    | The same `R` to `angular_velocity` and `linear_acceleration`, so points and IMU agree. `t` is not applied: it does not change angular velocity, and its lever-arm effect on acceleration is not modelled. |

* The values are also sent to the sensor as its install attitude
  (`SetLivoxLidarInstallAttitude`). The Mid-360 stores it but does not apply it to its output
  (checked with roll 90: points and IMU turn by 90 deg, not 180), so nothing is rotated twice.
* A LiDAR that is not listed in `lidar_configs` has no extrinsics: points and IMU are
  published in the sensor frame.
* The IMU sits inside the sensor about (11.0, 23.3, -44.1) mm from the lidar origin; the driver
  does not compensate this offset. To expose it, set `imu_frame_id` to its own frame and
  publish the static transform `frame_id -> imu_frame_id`.
* With `pcl_data_type` 2 (Cartesian 16 bit, cm), `x/y/z` are truncated to whole cm.

Alternatively keep all extrinsics at 0 and publish the mounting as TF instead (URDF /
`robot_state_publisher`, `base_link -> frame_id`): points and IMU then stay in the raw sensor
frame and consumers take the mounting from TF. Use one or the other, not both, or the mounting
is applied twice.

## 5. Code layout

| Path                                   | Role                                                                                       |
| -------------------------------------- | ------------------------------------------------------------------------------------------ |
| `src/driver_node.cpp`                  | `DriverNode` (rclcpp component): reads parameters, wires source and publisher, poll threads |
| `src/livox_lidar_source.cpp`           | `LivoxLidarSource`: initializes Livox SDK2 from the json config, registers SDK callbacks   |
| `src/lidar_data_source.cpp`            | `LidarDataSource`: per-lidar point/IMU queues filled by the SDK callbacks                  |
| `src/lidar_publisher.cpp`              | `LidarPublisher`: drains the queues and publishes PointCloud2 / CustomMsg / Imu            |
| `src/common/pub_handler.cpp`           | Raw SDK packets to point frames: point filter, extrinsics (points and IMU), frame batching |
| `src/common/driver_metrics.cpp`        | Pipeline performance counters (packet loss, queue depths, latencies) for `livox/metrics`   |
| `src/common/`                          | Shared types (`common.h`), lidar/IMU queues, lidar index cache, semaphore                  |
| `src/config/`                          | json config parsing (`lidar_summary_info`, `lidar_configs`)                                |
| `src/callbacks/`                       | Livox SDK2 callbacks (device info, work mode, extrinsics, point/IMU data)                  |
| `include/livox_mid360_driver/`    | Headers, mirroring `src/`                                                                  |

## 6. Known issues

* **Mid-360L `line` field is always 0.** The driver derives `line` from the point index
  (`index % line_num`) and the Mid-360L laser count is not documented, so it is not mapped
  yet (see the TODO in `src/common/pub_handler.cpp`). Only consumers that use `line`
  (e.g. FAST-LIO's `N_SCANS` filter) are affected.
* **Crash at shutdown (SIGSEGV / exit 139, or SIGBUS / -7) with an unpatched Livox-SDK2.**
  Upstream SDK2 exports its bundled spdlog 1.3.1, which clashes with the spdlog ROS 2 loads; the
  SDK logger is then destroyed by the wrong code at exit. Fixed in
  [our SDK fork](https://github.com/leonardonels/LIVOX-SDK2) (export map, only the C API is
  exported), which the Docker image and section 2.1 use.

## 7. FAQ

**No point cloud in RViz.** Set *Global Options → Fixed Frame* to `livox_frame`.

**`cannot open shared object file: liblivox_lidar_sdk_shared.so`.** Add `/usr/local/lib`
to `LD_LIBRARY_PATH`:

```shell
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib
```
