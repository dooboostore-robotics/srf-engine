English · [한국어](messages_KO.md)

# Messages

The message types this library defines, in [`msgs.hpp`](../include/srf_engine/msgs.hpp) and [`msgs/`](../include/srf_engine/msgs/). They are plain C++ structs with the names and fields of the ROS 2 messages. What is different is said below. Units: m, rad, s; a time (`Time`) is a `double` in seconds.

Every library of the family uses these types. Those only one library needs are in that library ([srf-nav](https://github.com/dooboostore-robotics/srf-nav), [srf-map](https://github.com/dooboostore-robotics/srf-map), [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation)). How a message travels between Apps, byte by byte, is in [peer networking](peer-network.md).

The types that are srf's own, or carry more than the original:

```mermaid
classDiagram
  class MapMarkers {
    Header header
  }
  class MapMarker {
    string name
    string kind
    string frame_id
    string owner
    Pose pose
    Vector3 scale
    double lifetime
    bool persistent
  }
  class MapZone {
    string name
    string kind
    string shape
    Point[] polygon
    double min_z
    double max_z
    Pose pose
    Vector3 size
  }
  class KeyValue {
    string key
    string value
  }
  class Mesh {
    Header header
    float block_size_m
    Index3D[] block_indices
    bool clear
    uint32 seq
  }
  class MeshBlock {
    Point32[] vertices
    Point32[] normals
    ColorRGBA[] colors
    int32[] triangles
  }
  MapMarkers *-- MapMarker : markers
  MapMarkers *-- MapZone : zones
  MapMarker *-- KeyValue : properties
  MapZone *-- KeyValue : properties
  Mesh *-- MeshBlock : blocks
```

## Which ones cross the network

A topic type has a number (`Kind`, [`net/net_protocol.hpp`](../include/srf_engine/net/net_protocol.hpp)) that recordings and the web viewer use too, so it never changes.

| Kind | Type | Kind | Type | Kind | Type |
|---:|---|---:|---|---:|---|
| 1 | `Twist` | 9 | `Path` | 18 | `ParameterEvent` |
| 2 | `String` | 10 | `DiagnosticArray` | 19 | `MapMarkers` |
| 3 | `TFMessage` | 11 | `Log` | 20 | `DiagnosticStatus` |
| 4 | `LaserScan` | 12 | `PoseStamped` | 21 | `PointCloud2` |
| 5 | `Imu` | 13 | `PoseWithCovarianceStamped` | 22 | `NavSatFix` |
| 6 | `Odometry` | 14 | `Empty` | 23 | `CameraInfo` |
| 7 | `JointState` | 15 | `Bool` | 24 | `srf_msgs::Mesh` |
| 27 | `Joy` | 28 | `JoyFeedback` | 29 | `BatteryState` |
| 30 | `srf_msgs::Audio` | | | | |
| 8 | `OccupancyGrid` | 17 | `Image` | 64–255 | your own ([how](README.md#type-names-message_type_name)) |

16 marks service and action frames. Any other type works as a topic only inside one process. Services and actions that cross the network: the [parameter services](#rcl_interfaces), `SetBool`, `Trigger`, the [controller manager services](#controller_manager_msgs) and `follow_joint_trajectory`. `String`, `Bool`, `Empty`, `MapMarkers` and `Mesh` can be a service request or answer too.

## Same as ROS 2

Fields as in ROS 2, except that a time is a `double` in seconds, a few single `float32` values are `double` (angles and limits of `LaserScan`, `resolution` of a map), and what the last column says.

| Package | Types | What to know |
|---|---|---|
| std_msgs | `Header`, `String`, `Bool`, `Empty`, `ColorRGBA` | Colors 0–1 |
| geometry_msgs | `Vector3`, `Point`, `Point32`, `Quaternion`, `Pose`, `Pose2D`, `Twist`, `Transform`, `PoseWithCovariance`, `TwistWithCovariance`, and stamped: `PointStamped`, `PoseStamped`, `PoseWithCovarianceStamped`, `TwistStamped`, `TransformStamped` | Covariances are 6 × 6, row by row |
| nav_msgs | `Odometry`, `Path`, `MapMetaData`, `OccupancyGrid` | Grid cells 0–100, −1 = unknown; index = `y * width + x` |
| tf2_msgs | `TFMessage` | |
| diagnostic_msgs | `DiagnosticArray`, `DiagnosticStatus`, `KeyValue` | `level` 0 OK · 1 WARN · 2 ERROR · 3 STALE |
| std_srvs | `SetBoolRequest` · `SetBoolResponse`, `TriggerRequest` · `TriggerResponse` | |
| sensor_msgs | `LaserScan`, `JointState`, `Imu`, `Image`, `PointField`, `PointCloud2`, `NavSatStatus`, `NavSatFix`, `RegionOfInterest`, `CameraInfo`, `Joy`, `JoyFeedback`, `BatteryState` | see below |

### sensor_msgs

| Type | Field | Unit | Meaning |
|---|---|---|---|
| `LaserScan` | `ranges` | m | Distance at `angle_min + i * angle_increment`; out of range = inf. `time_increment` and `scan_time` of ROS 2 are not there |
| `Image` | `encoding` | | `jpeg` (`data` is the JPEG file, `step` 0) · `rgb8`, `bgr8` (`step` = 3 × width) · `16UC1` (depth in mm, little endian, `step` = 2 × width). `is_bigendian` of ROS 2 is not there |
| `PointCloud2` | `fields`, `data` | m | `width` × `height` points of `point_step` bytes; unorganized = `height` 1. Color clouds have `x` `y` `z` `rgb` as RealSense does in ROS |
| `NavSatFix` | `latitude`, `longitude` | deg | WGS 84, north and east are + |
| | `altitude` | m | Above the WGS 84 ellipsoid, not above sea level; unknown = NaN |
| | `position_covariance` | m² | East, north, up |
| `CameraInfo` | `k`, `p` | px | `k[0]` == 0: not calibrated. `header` is that of the image |
| `Joy` | `axes`, `buttons` | | Axes −1–1, left and forward are +. Buttons 1 = pressed. What a number means is up to the sender |
| `BatteryState` | `percentage` | | 0–1. This and every other value that is not measured: NaN |

## srf_msgs

What stands on a map. In ROS 2 this is spread over RViz markers, costmap filter masks, collision monitor polygons and waypoint files. The node is [map_marker](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_marker.md).

| `MapMarker` field | Type | Default | Meaning |
|---|---|---|---|
| `name` | `string` | | Unique; the same name again replaces it |
| `kind` | `string` | | Free text |
| `frame_id` | `string` | `map` | |
| `owner` | `string` | empty | The node that looks after it; empty = a person made it |
| `pose` | `Pose` | | |
| `scale` | `Vector3` | 0 | Size [m]; 0 = a point |
| `properties` | `KeyValue[]` | | Anything (`category=can`) |
| `lifetime` | `double` | 0 | Gone after this long [s]; 0 = stays |
| `persistent` | `bool` | `true` | `false` = not saved to the file |

`MapZone` has `name`, `kind`, `frame_id`, `owner`, `properties`, `lifetime` and `persistent` too, and the area:

| `shape` | Fields it uses |
|---|---|
| `polygon` (default) | `polygon`: 3 or more corners · `min_z`, `max_z` [m]; both 0 = any height |
| `box` | `pose`: center and direction · `size`: side lengths [m] |
| `sphere` | `pose`: center · `size.x`: radius [m] |
| `path` | `polygon`: 2 or more points in order, an open line without area |

Zone kinds with a meaning: `keepout` and `speed` (property `speed_limit` [m/s]).

`Audio` ([`msgs/srf_msgs.hpp`](../include/srf_engine/msgs/srf_msgs.hpp)) is a piece of sound. The field names are those of `audio_common_msgs`, and every piece can be read by itself.

| `Audio` field | Type | Meaning |
|---|---|---|
| `header.stamp` | | When the first sample was measured |
| `channels` | `uint8` | Interleaved |
| `sample_rate` | `uint32` | Hz |
| `sample_format` | `string` | `S16LE`: signed 16 bit, little endian, not compressed |
| `data` | `uint8[]` | |

`Mesh` and `EsdfAndGradients` are in [`msgs/srf_msgs.hpp`](../include/srf_engine/msgs/srf_msgs.hpp) (namespace `msgs::srf_msgs`): a colored surface in blocks, only the changed ones.

| `Mesh` field | Type | Meaning |
|---|---|---|
| `block_size_m` | `float` | Side of a block [m] |
| `block_indices` | `Index3D[]` | Block number × `block_size_m` = its low corner |
| `blocks` | `MeshBlock[]` | In the same order. A block replaces the old one with that number; without vertices it is deleted |
| `clear` | `bool` | Throw away everything received so far first |
| `seq` | `uint32` | + 1 per message. After a gap fetch the whole mesh with the node's `get_mesh`; 0 = not used |

| `MeshBlock` field | Meaning |
|---|---|
| `vertices` | In `header.frame_id`, not relative to the block [m] |
| `normals` | May be empty |
| `colors` | 0–1. `a` says where the surface is from: 1.0 seen · 0.5 filled in · 0.9 loaded · 0.4 filled in, loaded |
| `triangles` | Vertex numbers of this block, three each, counterclockwise from the front |

`EsdfAndGradientsRequest` → `EsdfAndGradientsResponse` (`srf_msgs/srv/EsdfAndGradients`): the distance [m] from every cell in a box to the nearest surface, negative inside. The request has `update_esdf`, `visualize_esdf`, `use_aabb`, `frame_id`, `aabb_min_m`, `aabb_size_m` ; the answer `origin_m`, `voxel_size_m`, `esdf_and_gradients` (`Float32MultiArray`, x · y · z, z fastest) and `success`. **Only inside one process**: it has no wire codec.

## rcl_interfaces

[`msgs/rcl_interfaces.hpp`](../include/srf_engine/msgs/rcl_interfaces.hpp): the five [parameter services](README.md#parameter-services). `Log` (topic `rosout`, levels 10 · 20 · 30 · 40 · 50) is in `msgs.hpp`.

| Type | Fields | Different from ROS 2 |
|---|---|---|
| `ParameterValue` | `type` and one field per type: bool, integer, double, string and the array of each | no byte array (5) |
| `ParameterDescriptor` | `name`, `type`, `description`, `additional_info`, `read_only` | `additional_info` is `additional_constraints` there; no ranges, no `dynamic_typing` |
| `SetParametersResponse` | `results[]` of `successful`, `reason` | used for `set_parameters_atomically` too: one result per parameter |
| `ListParametersResponse` | `result[]`: names | no prefixes |

`ParameterEvent` ([`parameter/parameter_event.hpp`](../include/srf_engine/parameter/parameter_event.hpp), topic `parameter_events`) holds one change: `node`, `name`, `declared` (`true` = declared, `false` = changed), `old_value`, `new_value`. ROS 2 sends lists of new, changed and deleted parameters.

## control_msgs

[`msgs/control_msgs.hpp`](../include/srf_engine/msgs/control_msgs.hpp), namespace `msgs::control`: the action `follow_joint_trajectory`.

| Part | Fields |
|---|---|
| `FollowJointTrajectoryGoal` | `trajectory` (`JointTrajectory`), `path_tolerance[]`, `goal_tolerance[]`, `goal_time_tolerance` [s] |
| `FollowJointTrajectoryFeedback` | `header`, `joint_names`, `desired`, `actual`, `error` |
| `FollowJointTrajectoryResult` | `error_code`, `error_string` |
| `JointTrajectoryPoint` | `positions` [rad], `velocities`, `accelerations`, `effort`, `time_from_start` [s] |

`error_code`: 0 successful · −1 invalid goal · −2 invalid joints · −3 old header timestamp · −4 path tolerance · −5 goal tolerance, as in ROS 2, and −6 invalid trajectory (ours). The fields for joints with several degrees of freedom are not there. `JointTrajectoryControllerState` has the fields of the feedback (ROS 2 now calls them `reference`, `feedback`, `error`, `output`).

## controller_manager_msgs

[`msgs/controller_manager_msgs.hpp`](../include/srf_engine/msgs/controller_manager_msgs.hpp): shorter forms of the ROS 2 services. The `ControllerManagerNode` of [srf-control](https://github.com/dooboostore-robotics/srf-control) answers them.

| Service | Request | Response |
|---|---|---|
| `ListControllers` | | `name[]`, `type[]`, `state[]` side by side (ROS 2: a list of `ControllerState`) |
| `ListControllerTypes` | | `types[]`, `base_classes[]` |
| `LoadController`, `ConfigureController` | `name` | `ok`, `message` |
| `SwitchController` | `start_controllers[]`, `stop_controllers[]`, `strictness` (0 best effort · 1 strict); `start_asap` and `timeout` [s] are not used yet. ROS 2: `activate_controllers`, `deactivate_controllers`, `strictness` 1 · 2 | `ok`, `message` |

## Actions

An action is two services and a topic, [`action/action_types.hpp`](../include/srf_engine/action/action_types.hpp). Goal, feedback and result are your own types.

| Type | Fields | On |
|---|---|---|
| `SendGoalRequest` → `SendGoalResponse` | `goal_id`, `goal` → `accepted`, `server` (id of the App that took it) | service `ACTION/send_goal` |
| `CancelGoalRequest` → `CancelGoalResponse` | `goal_id` (empty = all goals of the server) → `canceled` | service `ACTION/cancel_goal` |
| `ActionEvent` | `goal_id`, `has_feedback`, `feedback`, `has_result`, `result`, `status` | topic `ACTION/_action/event` |

In ROS 2 the result comes from a service (`get_result`) and feedback and status are two topics.
