# ekf — odometry + IMU fusion (2D extended Kalman filter)

> **Summary**: A port of robot_localization's `ekf_node` to 2D (`two_d_mode`). It predicts the state `[x, y, yaw, v, w]` with a constant-velocity model, corrects it with wheel odometry and IMU measurements, and publishes `odometry/filtered` and the `odom → base_footprint` TF.

## When to use

- When wheel odometry alone lets the heading drift because **rotation slips** — mixing in the IMU gyro (angular velocity) makes rotation much more accurate.
- When you want multiple sensors fused automatically according to their covariance (how much to trust each).
- When you want outlier measurements filtered out by Mahalanobis distance.

## Flow diagram

```mermaid
flowchart LR
    O["odom0 topic<br/>(nav_msgs/Odometry)"] --> Q[(measurement queue)]
    I["imu0 topic<br/>(sensor_msgs/Imu)"] --> Q
    Q -- "frequency Hz timer" --> F[sort by time → predict → correct]
    F --> P["odometry/filtered"]
    F --> T["tf: odom → base_footprint"]
```

```mermaid
sequenceDiagram
    participant S as sensor callback (odom/imu)
    participant Q as measurement queue
    participant T as timer (1/frequency s)
    S->>Q: push measurement (only values selected by config)
    S->>Q: push measurement
    T->>Q: drain the whole queue
    T->>T: sort by time
    loop for each measurement
        T->>T: if earlier than last time, late++ and skip
        T->>T: predict(dt) — constant-velocity model
        T->>T: correct(pose) / correct(twist) — if it passes the distance check
    end
    T-->>T: publish odometry/filtered + TF
```

## How it works

1. **Selecting measurements (`*_config`)**: a **15-element bool array**, same as robot_localization. The order is
   `[x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az]`.
   Being a 2D filter, it only looks at five of them: **x(0), y(1), yaw(5), vx(6), vyaw(11)**. The other elements are ignored even if enabled.
   - Usable from `odom0`: position x, y, yaw / velocity vx, vyaw.
   - Usable from `imu0`: orientation yaw (only when the IMU provides orientation — `orientation_covariance[0] == -1` means no orientation) / angular velocity vyaw.
2. **Variance**: measurement variance is read from the message covariance (odom: pose `[0]`, `[7]`, `[35]` / twist `[0]`, `[35]`; imu: `orientation_covariance[8]`, `angular_velocity_covariance[8]`). A 0 is raised to `1e-9` to avoid numerical problems.
3. **Queue + timer**: sensor callbacks only push measurements onto the queue. A `frequency` Hz timer drains the queue, **sorts it by time**, and processes measurements one by one. The time of the first measurement becomes the origin; old measurements that arrive later than an already-processed time are dropped and counted in `late()`.
4. **Predict**: `x += v·cos(yaw)·dt`, `y += v·sin(yaw)·dt`, `yaw += w·dt` (v and w unchanged). Covariance is `F·P·Fᵀ + Q·dt` (`Q` = the five relevant elements of `process_noise_covariance`).
5. **Correct + reject**: if the squared Mahalanobis distance of the innovation (measurement − prediction) exceeds `threshold²`, that measurement group is dropped and counted in `rejected()`. The pose group and the twist group are checked **separately**. The default threshold is infinity (no rejection).
6. **Relative IMU orientation (`imu0_relative`)**: when enabled, the first IMU yaw received is taken as 0 and only differences are used afterward (to align with the odom origin when a magnetometer reports absolute yaw relative to north).
7. **Publish**: on each timer tick (once at least one measurement has arrived), publishes `odometry/filtered` stamped with the last processed time, plus TF if `publish_tf=true`. Even without new measurements it republishes with the same stamp.

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In | value of the `odom0` parameter (e.g. `odom`) | `nav_msgs/Odometry` | `QOS_DEFAULT` | Not subscribed if empty |
| In | value of the `imu0` parameter (e.g. `imu`) | `sensor_msgs/Imu` | `QOS_DEFAULT` | Not subscribed if empty |
| Out | `odometry/filtered` | `nav_msgs/Odometry` | `QOS_DEFAULT` | Filter output. Fills pose covariance x/y/yaw and twist covariance vx/vyaw |
| Out | `tf` | `tf2_msgs/TFMessage` | `QOS_TF` | `odom_frame → base_link_frame` (`publish_tf=true`) |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `frequency` | double | `30.0` | > 0 | Processing and publish rate (Hz) |
| `odom_frame` | string | `"odom"` | | Parent frame |
| `base_link_frame` | string | `"base_footprint"` | | Child frame |
| `publish_tf` | bool | `true` | | Whether to publish TF |
| `odom0` | string | `""` | | Odometry topic name |
| `odom0_config` | bool[15] | all `false` | 15 values | Select values to use |
| `odom0_pose_rejection_threshold` | double | `inf` | > 0 | Pose group rejection (Mahalanobis distance) |
| `odom0_twist_rejection_threshold` | double | `inf` | > 0 | Twist group rejection |
| `imu0` | string | `""` | | IMU topic name |
| `imu0_config` | bool[15] | all `false` | 15 values | Select values to use |
| `imu0_relative` | bool | `false` | | Take the first yaw as 0 |
| `imu0_pose_rejection_threshold` | double | `inf` | > 0 | |
| `imu0_twist_rejection_threshold` | double | `inf` | > 0 | |
| `process_noise_covariance` | double[15] | `[0.05, 0.05, 0.06, 0.03, 0.03, 0.06, 0.025, 0.025, 0.04, 0.01, 0.01, 0.02, 0.01, 0.01, 0.015]` | 15 values, ≥ 0 | Diagonal only. Elements 0, 1, 5, 6, 11 are used |
| `initial_estimate_covariance` | double[15] | all `1e-9` | 15 values, ≥ 0 | Initial covariance diagonal |

> Note: the default `odom0` and `imu0` are empty, so **if you configure nothing there is no input**. Always provide topic names and configs.

## Example

```cpp
#include "srf_engine/nodes/diff_drive_odometry.hpp"
#include "srf_engine/nodes/ekf.hpp"

// 15 elements: x y z roll pitch yaw | vx vy vz vroll vpitch vyaw | ax ay az
std::vector<bool> odom_config(15, false);
odom_config[6] = true;    // vx
odom_config[11] = true;   // vyaw
std::vector<bool> imu_config(15, false);
imu_config[11] = true;    // vyaw (gyro)

nodes.push_back(std::make_unique<srf_engine::nodes::DiffDriveOdometry>(
    context, "diff_drive_odometry", std::map<std::string, srf_engine::ParamValue>{{"publish_tf", false}}));
nodes.push_back(std::make_unique<srf_engine::nodes::Ekf>(
    context, "ekf_filter_node",
    std::map<std::string, srf_engine::ParamValue>{
        {"odom0", std::string("odom")},
        {"odom0_config", odom_config},
        {"imu0", std::string("imu")},
        {"imu0_config", imu_config},
        {"odom0_twist_rejection_threshold", 5.0},
    }));
```

You can also inspect the filter directly: state via `ekf.state()` (`[x, y, yaw, v, w]`), rejected count via `rejected()`, and late measurement count via `late()`.

## Differences from ROS 2

- Only one `odom0` and one `imu0` input (no `odom1`, `pose0`, `twist0`, etc.).
- 2D only (as if `two_d_mode` were always on). No acceleration state and no 3D orientation.
- Parameter names and the 15-element config order match robot_localization, so configurations are easy to carry over.
- The default node name is also the same: `ekf_filter_node`.

## Caveats and limitations

- If you enable the same value from both sensors (e.g. yaw position from odom and yaw position from the IMU), the two absolute values can fight. Usually you enable only **velocity (vx, vyaw) from the wheels and angular velocity (vyaw) from the IMU**.
- The measurement queue is drained only when the timer runs, so output lags by up to `1/frequency` seconds.
- If measurement stamps (`header.stamp`) are 0 or come from different clocks, the ordering gets scrambled. Don't mix simulation time and real time.
- If `publish_tf=true` and diff_drive_odometry's `publish_tf` is also on, two sources publish the same TF.

## Related docs

- [diff_drive_odometry](diff_drive_odometry.md) — wheel odometry
- [cartographer](https://github.com/dooboostore-robotics/srf-cartographer#readme) — map-based `map → odom` correction
- [Engine guide: TF](../README.md#tf-coordinate-transforms)

## Source locations

- [`include/srf_engine/nodes/ekf.hpp`](../../include/srf_engine/nodes/ekf.hpp)
- [`src/nodes/ekf.cpp`](../../src/nodes/ekf.cpp)
