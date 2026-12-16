#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/parameter.hpp"

#include <array>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <shared_mutex>
#include <stdexcept>
#include <variant>
#include <zlib.h>
#include <optional>
#include <type_traits>
#include <unordered_map>


namespace srf_engine::net {

using detail::Reader;
using detail::Writer;

namespace {

void encode(Writer& w, const msgs::Header& header) {
  w.f64(header.stamp);
  w.str(header.frame_id);
}
void encode(Writer& w, const msgs::Vector3& v) {
  w.f64(v.x);
  w.f64(v.y);
  w.f64(v.z);
}
void encode(Writer& w, const msgs::Quaternion& q) {
  w.f64(q.x);
  w.f64(q.y);
  w.f64(q.z);
  w.f64(q.w);
}
void encode(Writer& w, const msgs::Pose& pose) {
  encode(w, msgs::Vector3{pose.position.x, pose.position.y, pose.position.z});
  encode(w, pose.orientation);
}
void encode(Writer& w, const msgs::Twist& twist) {
  encode(w, twist.linear);
  encode(w, twist.angular);
}
void encode(Writer& w, const msgs::Transform& transform) {
  encode(w, transform.translation);
  encode(w, transform.rotation);
}
void encode(Writer& w, const msgs::TransformStamped& stamped) {
  encode(w, stamped.header);
  w.str(stamped.child_frame_id);
  encode(w, stamped.transform);
}

void encode(Writer& w, const msgs::String& message) { w.str(message.data); }
void encode(Writer& w, const msgs::PoseStamped& message) {
  encode(w, message.header);
  encode(w, message.pose);
}
void encode(Writer& w, const msgs::PoseWithCovarianceStamped& message) {
  encode(w, message.header);
  encode(w, message.pose.pose);
  w.f64s(message.pose.covariance.data(), message.pose.covariance.size());
}
void encode(Writer& w, const msgs::Bool& message) { w.u8(message.data ? 1U : 0U); }
void encode(Writer& w, const msgs::Empty&) { (void)w; }

void encode(Writer& w, const msgs::TFMessage& message) {
  w.u32(static_cast<std::uint32_t>(message.transforms.size()));
  for (const auto& transform : message.transforms) {
    encode(w, transform);
  }
}

void encode(Writer& w, const msgs::LaserScan& message) {
  encode(w, message.header);
  w.f64(message.angle_min);
  w.f64(message.angle_max);
  w.f64(message.angle_increment);
  w.f64(message.range_min);
  w.f64(message.range_max);
  w.u32(static_cast<std::uint32_t>(message.ranges.size()));
  w.f32s(message.ranges.data(), message.ranges.size());
  w.u32(static_cast<std::uint32_t>(message.intensities.size()));
  w.f32s(message.intensities.data(), message.intensities.size());
}

// depth(16UC1) 는 압축 없이 보내면 Wi-Fi 를 먹는다: 선 위에서만 zlib 으로 줄이고 (encoding "16UC1;zlib") 받는 쪽 decode 가 되돌린다.
// 프로세스 안 구독자는 늘 원래 16UC1 을 본다. 브라우저(viz-web camera.js)는 DecompressionStream("deflate") 로 푼다.
constexpr const char* kDepthZlib = "16UC1;zlib";

void encode(Writer& w, const msgs::Image& message) {
  encode(w, message.header);
  w.u32(message.width);
  w.u32(message.height);
  if (message.encoding == "16UC1" && !message.data.empty()) {
    uLongf size = compressBound(message.data.size());
    std::vector<std::uint8_t> packed(size);
    if (compress2(packed.data(), &size, message.data.data(), message.data.size(), Z_BEST_SPEED) == Z_OK && size < message.data.size()) {
      packed.resize(size);
      w.str(kDepthZlib);
      w.u32(message.step);
      w.u32(static_cast<std::uint32_t>(packed.size()));
      w.bytes(packed);
      return;
    }
  }
  w.str(message.encoding);
  w.u32(message.step);
  w.u32(static_cast<std::uint32_t>(message.data.size()));
  w.bytes(message.data);
}

void encode(Writer& w, const msgs::PointCloud2& message) {
  encode(w, message.header);
  w.u32(message.height);
  w.u32(message.width);
  w.u32(static_cast<std::uint32_t>(message.fields.size()));
  for (const auto& field : message.fields) {
    w.str(field.name);
    w.u32(field.offset);
    w.u8(field.datatype);
    w.u32(field.count);
  }
  w.u8(message.is_bigendian ? 1 : 0);
  w.u32(message.point_step);
  w.u32(message.row_step);
  w.data.reserve(w.data.size() + 5 + message.data.size());  // 1 MB 를 쓴 뒤 1 바이트 (is_dense) 에 버퍼가 두 배로 다시 잡혀 한 번 더 복사됐다 (Pi)
  w.u32(static_cast<std::uint32_t>(message.data.size()));
  w.bytes(message.data);
  w.u8(message.is_dense ? 1 : 0);
}

void encode(Writer& w, const msgs::Imu& message) {
  encode(w, message.header);
  encode(w, message.orientation);
  w.f64s(message.orientation_covariance.data(), message.orientation_covariance.size());
  encode(w, message.angular_velocity);
  w.f64s(message.angular_velocity_covariance.data(), message.angular_velocity_covariance.size());
  encode(w, message.linear_acceleration);
  w.f64s(message.linear_acceleration_covariance.data(), message.linear_acceleration_covariance.size());
}

void encode(Writer& w, const msgs::Odometry& message) {
  encode(w, message.header);
  w.str(message.child_frame_id);
  encode(w, message.pose.pose);
  w.f64s(message.pose.covariance.data(), message.pose.covariance.size());
  encode(w, message.twist.twist);
  w.f64s(message.twist.covariance.data(), message.twist.covariance.size());
}

void encode(Writer& w, const msgs::JointState& message) {
  encode(w, message.header);
  w.u32(static_cast<std::uint32_t>(message.name.size()));
  for (const auto& name : message.name) {
    w.str(name);
  }
  const auto write_doubles = [&](const std::vector<double>& values) {
    w.u32(static_cast<std::uint32_t>(values.size()));
    w.f64s(values.data(), values.size());
  };
  write_doubles(message.position);
  write_doubles(message.velocity);
  write_doubles(message.effort);
}

void encode(Writer& w, const msgs::OccupancyGrid& message) {
  encode(w, message.header);
  w.f64(message.info.map_load_time);
  w.f64(message.info.resolution);
  w.u32(message.info.width);
  w.u32(message.info.height);
  encode(w, message.info.origin);
  w.u32(static_cast<std::uint32_t>(message.data.size()));
  w.bytes(reinterpret_cast<const std::uint8_t*>(message.data.data()), message.data.size());
}

void encode(Writer& w, const msgs::Path& message) {
  encode(w, message.header);
  w.u32(static_cast<std::uint32_t>(message.poses.size()));
  for (const auto& pose : message.poses) {
    encode(w, pose.header);
    encode(w, pose.pose);
  }
}

void encode_properties(Writer& w, const std::vector<msgs::KeyValue>& properties) {
  w.u32(static_cast<std::uint32_t>(properties.size()));
  for (const auto& kv : properties) {
    w.str(kv.key);
    w.str(kv.value);
  }
}

void encode(Writer& w, const msgs::MapMarkers& message) {
  encode(w, message.header);
  w.u32(static_cast<std::uint32_t>(message.markers.size()));
  for (const auto& m : message.markers) {
    w.str(m.name);
    w.str(m.kind);
    w.str(m.frame_id);
    w.str(m.owner);
    encode(w, m.pose);
    encode(w, m.scale);
    encode_properties(w, m.properties);
    w.f64(m.lifetime);
    w.u8(m.persistent ? 1U : 0U);
  }
  w.u32(static_cast<std::uint32_t>(message.zones.size()));
  for (const auto& z : message.zones) {
    w.str(z.name);
    w.str(z.kind);
    w.str(z.frame_id);
    w.str(z.owner);
    w.str(z.shape);
    w.u32(static_cast<std::uint32_t>(z.polygon.size()));
    for (const auto& p : z.polygon) {
      w.f64(p.x);
      w.f64(p.y);
    }
    w.f64(z.min_z);
    w.f64(z.max_z);
    encode(w, z.pose);
    encode(w, z.size);
    encode_properties(w, z.properties);
    w.f64(z.lifetime);
    w.u8(z.persistent ? 1U : 0U);
  }
}

void encode(Writer& w, const msgs::DiagnosticStatus& status) {
  w.u8(static_cast<std::uint8_t>(status.level));
  w.str(status.name);
  w.str(status.message);
  w.str(status.hardware_id);
  w.u32(static_cast<std::uint32_t>(status.values.size()));
  for (const auto& value : status.values) {
    w.str(value.key);
    w.str(value.value);
  }
}

void encode(Writer& w, const msgs::DiagnosticArray& message) {
  encode(w, message.header);
  w.u32(static_cast<std::uint32_t>(message.status.size()));
  for (const auto& status : message.status) {
    encode(w, status);
  }
}

void encode(Writer& w, const msgs::Log& message) {
  w.f64(message.stamp);
  w.u8(static_cast<std::uint8_t>(message.level));
  w.str(message.name);
  w.str(message.msg);
  w.str(message.file);
  w.str(message.function);
  w.u32(message.line);
}

msgs::Header decode_header(Reader& r) {
  msgs::Header header;
  header.stamp = r.f64();
  header.frame_id = r.str();
  return header;
}
msgs::Vector3 decode_vector3(Reader& r) { return {r.f64(), r.f64(), r.f64()}; }
msgs::Quaternion decode_quaternion(Reader& r) { return {r.f64(), r.f64(), r.f64(), r.f64()}; }
msgs::Pose decode_pose(Reader& r) {
  msgs::Pose pose;
  pose.position = {r.f64(), r.f64(), r.f64()};
  pose.orientation = decode_quaternion(r);
  return pose;
}
msgs::Twist decode_twist(Reader& r) {
  msgs::Twist twist;
  twist.linear = decode_vector3(r);
  twist.angular = decode_vector3(r);
  return twist;
}
msgs::Transform decode_transform(Reader& r) {
  msgs::Transform transform;
  transform.translation = decode_vector3(r);
  transform.rotation = decode_quaternion(r);
  return transform;
}

std::optional<msgs::TFMessage> decode_tf(Reader& r) {
  const std::uint32_t count = r.u32();
  msgs::TFMessage message;
  if (count > 10000) {
    return std::nullopt;
  }
  message.transforms.reserve(count);
  for (std::uint32_t i = 0; i < count; ++i) {
    msgs::TransformStamped stamped;
    stamped.header = decode_header(r);
    stamped.child_frame_id = r.str();
    stamped.transform = decode_transform(r);
    message.transforms.push_back(std::move(stamped));
  }
  return r.ok() ? std::optional<msgs::TFMessage>(std::move(message)) : std::nullopt;
}

std::optional<msgs::String> decode_string(Reader& r) {
  msgs::String message{r.str()};
  return r.ok() ? std::optional<msgs::String>(std::move(message)) : std::nullopt;
}

std::optional<msgs::PoseStamped> decode_pose_stamped(Reader& r) {
  msgs::PoseStamped message;
  message.header = decode_header(r);
  message.pose = decode_pose(r);
  return r.ok() ? std::optional<msgs::PoseStamped>(std::move(message)) : std::nullopt;
}

std::optional<msgs::PoseWithCovarianceStamped> decode_pose_covariance(Reader& r) {
  msgs::PoseWithCovarianceStamped message;
  message.header = decode_header(r);
  message.pose.pose = decode_pose(r);
  r.f64s(message.pose.covariance.data(), message.pose.covariance.size());
  return r.ok() ? std::optional<msgs::PoseWithCovarianceStamped>(std::move(message)) : std::nullopt;
}

std::optional<msgs::Bool> decode_bool(Reader& r) {
  const std::uint8_t value = r.u8();
  return r.ok() ? std::optional<msgs::Bool>(msgs::Bool{value != 0}) : std::nullopt;
}

std::optional<msgs::LaserScan> decode_scan(Reader& r) {
  msgs::LaserScan message;
  message.header = decode_header(r);
  message.angle_min = r.f64();
  message.angle_max = r.f64();
  message.angle_increment = r.f64();
  message.range_min = r.f64();
  message.range_max = r.f64();
  const std::uint32_t ranges = r.u32();
  if (ranges > 1000000) {
    return std::nullopt;
  }
  message.ranges.resize(ranges);
  r.f32s(message.ranges.data(), message.ranges.size());
  const std::uint32_t intensities = r.u32();
  if (intensities > 1000000) {
    return std::nullopt;
  }
  message.intensities.resize(intensities);
  r.f32s(message.intensities.data(), message.intensities.size());
  return r.ok() ? std::optional<msgs::LaserScan>(std::move(message)) : std::nullopt;
}

std::optional<msgs::Image> decode_image(Reader& r) {
  msgs::Image message;
  message.header = decode_header(r);
  message.width = r.u32();
  message.height = r.u32();
  message.encoding = r.str();
  message.step = r.u32();
  const std::uint32_t count = r.u32();
  if (!r.ok() || count > static_cast<std::uint32_t>(kMaxFrame) ||
      r.remaining() < count) {
    return std::nullopt;
  }
  message.data.resize(count);
  if (count > 0) {
    std::memcpy(message.data.data(), r.rest(), count);
    r.skip(count);
  }
  if (message.encoding == kDepthZlib) {
    const std::uint64_t raw = static_cast<std::uint64_t>(message.step) * message.height;
    if (raw == 0 || raw > static_cast<std::uint64_t>(kMaxFrame)) return std::nullopt;
    std::vector<std::uint8_t> out(raw);
    uLongf size = raw;
    if (uncompress(out.data(), &size, message.data.data(), message.data.size()) != Z_OK || size != raw) return std::nullopt;
    message.data = std::move(out);
    message.encoding = "16UC1";
  }
  return r.ok() ? std::optional<msgs::Image>(std::move(message)) : std::nullopt;
}

std::optional<msgs::PointCloud2> decode_point_cloud(Reader& r) {
  msgs::PointCloud2 message;
  message.header = decode_header(r);
  message.height = r.u32();
  message.width = r.u32();
  const std::uint32_t fields = r.u32();
  if (!r.ok() || fields > 64) return std::nullopt;
  message.fields.resize(fields);
  for (auto& field : message.fields) {
    field.name = r.str();
    field.offset = r.u32();
    field.datatype = r.u8();
    field.count = r.u32();
  }
  message.is_bigendian = r.u8() != 0;
  message.point_step = r.u32();
  message.row_step = r.u32();
  const std::uint32_t count = r.u32();
  if (!r.ok() || count > static_cast<std::uint32_t>(kMaxFrame) || r.remaining() < count) return std::nullopt;
  message.data.resize(count);
  if (count > 0) {
    std::memcpy(message.data.data(), r.rest(), count);
    r.skip(count);
  }
  message.is_dense = r.u8() != 0;
  return r.ok() ? std::optional<msgs::PointCloud2>(std::move(message)) : std::nullopt;
}

std::optional<msgs::Imu> decode_imu(Reader& r) {
  msgs::Imu message;
  message.header = decode_header(r);
  message.orientation = decode_quaternion(r);
  r.f64s(message.orientation_covariance.data(), message.orientation_covariance.size());
  message.angular_velocity = decode_vector3(r);
  r.f64s(message.angular_velocity_covariance.data(), message.angular_velocity_covariance.size());
  message.linear_acceleration = decode_vector3(r);
  r.f64s(message.linear_acceleration_covariance.data(), message.linear_acceleration_covariance.size());
  return r.ok() ? std::optional<msgs::Imu>(std::move(message)) : std::nullopt;
}

std::optional<msgs::Odometry> decode_odometry(Reader& r) {
  msgs::Odometry message;
  message.header = decode_header(r);
  message.child_frame_id = r.str();
  message.pose.pose = decode_pose(r);
  r.f64s(message.pose.covariance.data(), message.pose.covariance.size());
  message.twist.twist = decode_twist(r);
  r.f64s(message.twist.covariance.data(), message.twist.covariance.size());
  return r.ok() ? std::optional<msgs::Odometry>(std::move(message)) : std::nullopt;
}

std::optional<msgs::JointState> decode_joint_state(Reader& r) {
  msgs::JointState message;
  message.header = decode_header(r);
  const std::uint32_t names = r.u32();
  if (names > 100000) {
    return std::nullopt;
  }
  message.name.reserve(names);
  for (std::uint32_t i = 0; i < names; ++i) {
    message.name.push_back(r.str());
  }
  const auto read_doubles = [&](std::vector<double>& values) {
    const std::uint32_t count = r.u32();
    if (count > 100000) {
      return false;
    }
    values.resize(count);
    r.f64s(values.data(), values.size());
    return true;
  };
  if (!read_doubles(message.position) || !read_doubles(message.velocity) || !read_doubles(message.effort)) {
    return std::nullopt;
  }
  return r.ok() ? std::optional<msgs::JointState>(std::move(message)) : std::nullopt;
}

std::optional<msgs::OccupancyGrid> decode_grid(Reader& r) {
  msgs::OccupancyGrid message;
  message.header = decode_header(r);
  message.info.map_load_time = r.f64();
  message.info.resolution = r.f64();
  message.info.width = r.u32();
  message.info.height = r.u32();
  message.info.origin = decode_pose(r);
  const std::uint32_t count = r.u32();
  if (count > static_cast<std::uint32_t>(kMaxFrame)) {
    return std::nullopt;
  }
  message.data.resize(count);
  const std::uint8_t* data = r.rest();
  if (r.remaining() < count) {
    return std::nullopt;
  }
  std::memcpy(message.data.data(), data, count);
  r.skip(count);
  return r.ok() ? std::optional<msgs::OccupancyGrid>(std::move(message)) : std::nullopt;
}

std::optional<msgs::Path> decode_path(Reader& r) {
  msgs::Path message;
  message.header = decode_header(r);
  const std::uint32_t count = r.u32();
  if (count > 100000) {
    return std::nullopt;
  }
  message.poses.resize(count);
  for (auto& pose : message.poses) {
    pose.header = decode_header(r);
    pose.pose = decode_pose(r);
  }
  return r.ok() ? std::optional<msgs::Path>(std::move(message)) : std::nullopt;
}

bool decode_properties(Reader& r, std::vector<msgs::KeyValue>& out) {
  const std::uint32_t count = r.u32();
  if (count > 10000) return false;
  out.resize(count);
  for (auto& kv : out) {
    kv.key = r.str();
    kv.value = r.str();
  }
  return r.ok();
}

std::optional<msgs::MapMarkers> decode_map_markers(Reader& r) {
  msgs::MapMarkers message;
  message.header = decode_header(r);
  const std::uint32_t markers = r.u32();
  if (markers > 100000) return std::nullopt;
  message.markers.resize(markers);
  for (auto& m : message.markers) {
    m.name = r.str();
    m.kind = r.str();
    m.frame_id = r.str();
    m.owner = r.str();
    m.pose = decode_pose(r);
    m.scale = decode_vector3(r);
    if (!decode_properties(r, m.properties)) return std::nullopt;
    m.lifetime = r.f64();
    m.persistent = r.u8() != 0;
  }
  const std::uint32_t zones = r.u32();
  if (zones > 100000) return std::nullopt;
  message.zones.resize(zones);
  for (auto& z : message.zones) {
    z.name = r.str();
    z.kind = r.str();
    z.frame_id = r.str();
    z.owner = r.str();
    z.shape = r.str();
    const std::uint32_t points = r.u32();
    if (points > 100000) return std::nullopt;
    z.polygon.resize(points);
    for (auto& p : z.polygon) {
      p.x = r.f64();
      p.y = r.f64();
    }
    z.min_z = r.f64();
    z.max_z = r.f64();
    z.pose = decode_pose(r);
    z.size = decode_vector3(r);
    if (!decode_properties(r, z.properties)) return std::nullopt;
    z.lifetime = r.f64();
    z.persistent = r.u8() != 0;
  }
  return r.ok() ? std::optional<msgs::MapMarkers>(std::move(message)) : std::nullopt;
}

bool decode_status_into(Reader& r, msgs::DiagnosticStatus& status) {
  status.level = static_cast<std::int8_t>(r.u8());
  status.name = r.str();
  status.message = r.str();
  status.hardware_id = r.str();
  const std::uint32_t values = r.u32();
  if (values > 10000) {
    return false;
  }
  status.values.resize(values);
  for (auto& value : status.values) {
    value.key = r.str();
    value.value = r.str();
  }
  return true;
}

std::optional<msgs::DiagnosticStatus> decode_diagnostic_status(Reader& r) {
  msgs::DiagnosticStatus status;
  if (!decode_status_into(r, status)) {
    return std::nullopt;
  }
  return r.ok() ? std::optional<msgs::DiagnosticStatus>(std::move(status)) : std::nullopt;
}

std::optional<msgs::DiagnosticArray> decode_diagnostics(Reader& r) {
  msgs::DiagnosticArray message;
  message.header = decode_header(r);
  const std::uint32_t count = r.u32();
  if (count > 10000) {
    return std::nullopt;
  }
  message.status.resize(count);
  for (auto& status : message.status) {
    if (!decode_status_into(r, status)) {
      return std::nullopt;
    }
  }
  return r.ok() ? std::optional<msgs::DiagnosticArray>(std::move(message)) : std::nullopt;
}

std::optional<msgs::Log> decode_log(Reader& r) {
  msgs::Log message;
  message.stamp = r.f64();
  message.level = static_cast<std::int8_t>(r.u8());
  message.name = r.str();
  message.msg = r.str();
  message.file = r.str();
  message.function = r.str();
  message.line = r.u32();
  return r.ok() ? std::optional<msgs::Log>(std::move(message)) : std::nullopt;
}


// ---- ParameterEvent (rcl_interfaces/ParameterEvent) ----
void encode_param(Writer& w, const ParamValue& value) {
  w.u8(static_cast<std::uint8_t>(value.index()));
  std::visit(
      [&](const auto& v) {
        using V = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<V, bool>) {
          w.u8(v ? 1 : 0);
        } else if constexpr (std::is_same_v<V, std::int64_t>) {
          w.i64(v);
        } else if constexpr (std::is_same_v<V, double>) {
          w.f64(v);
        } else if constexpr (std::is_same_v<V, std::string>) {
          w.str(v);
        } else {
          w.u32(static_cast<std::uint32_t>(v.size()));
          for (const auto& item : v) {
            using I = typename V::value_type;  // vector<bool>의 원소는 프록시라 value_type으로 판별한다
            if constexpr (std::is_same_v<I, bool>) {
              w.u8(static_cast<bool>(item) ? 1 : 0);
            } else if constexpr (std::is_same_v<I, std::int64_t>) {
              w.i64(item);
            } else if constexpr (std::is_same_v<I, double>) {
              w.f64(item);
            } else {
              w.str(item);
            }
          }
        }
      },
      value);
}

std::optional<ParamValue> decode_param(Reader& r) {
  const std::uint8_t index = r.u8();
  const auto count = [&]() -> std::optional<std::uint32_t> {
    const std::uint32_t n = r.u32();
    return n > 100000 ? std::nullopt : std::optional<std::uint32_t>(n);
  };
  switch (index) {
    case 0:
      return ParamValue(r.u8() != 0);
    case 1:
      return ParamValue(r.i64());
    case 2:
      return ParamValue(r.f64());
    case 3:
      return ParamValue(r.str());
    case 4: {
      const auto n = count();
      if (!n) return std::nullopt;
      std::vector<bool> v;
      for (std::uint32_t i = 0; i < *n; ++i) v.push_back(r.u8() != 0);
      return ParamValue(std::move(v));
    }
    case 5: {
      const auto n = count();
      if (!n) return std::nullopt;
      std::vector<std::int64_t> v;
      for (std::uint32_t i = 0; i < *n; ++i) v.push_back(r.i64());
      return ParamValue(std::move(v));
    }
    case 6: {
      const auto n = count();
      if (!n) return std::nullopt;
      std::vector<double> v;
      for (std::uint32_t i = 0; i < *n; ++i) v.push_back(r.f64());
      return ParamValue(std::move(v));
    }
    case 7: {
      const auto n = count();
      if (!n) return std::nullopt;
      std::vector<std::string> v;
      for (std::uint32_t i = 0; i < *n; ++i) v.push_back(r.str());
      return ParamValue(std::move(v));
    }
    default:
      return std::nullopt;
  }
}

void encode(Writer& w, const ParameterEvent& event) {
  w.str(event.node);
  w.str(event.name);
  w.u8(event.declared ? 1 : 0);
  w.u8(event.old_value ? 1 : 0);
  if (event.old_value) {
    encode_param(w, *event.old_value);
  }
  encode_param(w, event.new_value);
}

std::optional<ParameterEvent> decode_parameter_event(Reader& r) {
  ParameterEvent event;
  event.node = r.str();
  event.name = r.str();
  event.declared = r.u8() != 0;
  if (r.u8() != 0) {
    event.old_value = decode_param(r);
    if (!event.old_value) return std::nullopt;
  }
  auto value = decode_param(r);
  if (!value) return std::nullopt;
  event.new_value = std::move(*value);
  return event;
}

// ---- JSON (bag export) ----
void jnum(std::string& o, double v) {
  if (!std::isfinite(v)) {
    o += "null";
    return;
  }
  char buffer[32];
  const auto result = std::to_chars(buffer, buffer + sizeof(buffer), v);  // 손실 없이 가장 짧게
  o.append(buffer, result.ptr);
}
void jint(std::string& o, long long v) { o += std::to_string(v); }
void jbool(std::string& o, bool v) { o += v ? "true" : "false"; }
void jstr(std::string& o, std::string_view s) {
  o += '"';
  for (const char c : s) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\r': o += "\\r"; break;
      case '\t': o += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char buffer[8];
          std::snprintf(buffer, sizeof(buffer), "\\u%04x", c);
          o += buffer;
        } else {
          o += c;
        }
    }
  }
  o += '"';
}
// {"a":..,"b":..} — 소멸자가 닫는다.
class JObject {
 public:
  explicit JObject(std::string& out) : out_(out) { out_ += '{'; }
  ~JObject() { out_ += '}'; }
  JObject(const JObject&) = delete;
  JObject& operator=(const JObject&) = delete;
  std::string& key(const char* name) {
    if (!first_) out_ += ',';
    first_ = false;
    out_ += '"';
    out_ += name;
    out_ += "\":";
    return out_;
  }
 private:
  std::string& out_;
  bool first_ = true;
};
template <class C, class F>
void jarray(std::string& o, const C& items, F write) {
  o += '[';
  bool first = true;
  for (const auto& item : items) {
    if (!first) o += ',';
    first = false;
    write(o, item);
  }
  o += ']';
}
const auto jnum_item = [](std::string& o, double v) { jnum(o, v); };

void json(std::string& o, const msgs::Header& h) {
  JObject j(o);
  jnum(j.key("stamp"), h.stamp);
  jstr(j.key("frame_id"), h.frame_id);
}
void json(std::string& o, const msgs::Vector3& v) {
  JObject j(o);
  jnum(j.key("x"), v.x);
  jnum(j.key("y"), v.y);
  jnum(j.key("z"), v.z);
}
void json(std::string& o, const msgs::Point& v) {
  JObject j(o);
  jnum(j.key("x"), v.x);
  jnum(j.key("y"), v.y);
  jnum(j.key("z"), v.z);
}
void json(std::string& o, const msgs::Quaternion& q) {
  JObject j(o);
  jnum(j.key("x"), q.x);
  jnum(j.key("y"), q.y);
  jnum(j.key("z"), q.z);
  jnum(j.key("w"), q.w);
}
void json(std::string& o, const msgs::Pose& p) {
  JObject j(o);
  json(j.key("position"), p.position);
  json(j.key("orientation"), p.orientation);
}
void json(std::string& o, const msgs::Twist& t) {
  JObject j(o);
  json(j.key("linear"), t.linear);
  json(j.key("angular"), t.angular);
}
void json(std::string& o, const msgs::TransformStamped& t) {
  JObject j(o);
  json(j.key("header"), t.header);
  jstr(j.key("child_frame_id"), t.child_frame_id);
  {
    std::string& out = j.key("transform");
    JObject tj(out);
    json(tj.key("translation"), t.transform.translation);
    json(tj.key("rotation"), t.transform.rotation);
  }
}
void json(std::string& o, const msgs::TFMessage& m) {
  JObject j(o);
  jarray(j.key("transforms"), m.transforms, [](std::string& out, const auto& t) { json(out, t); });
}
void json(std::string& o, const msgs::String& m) {
  JObject j(o);
  jstr(j.key("data"), m.data);
}
void json(std::string& o, const msgs::Bool& m) {
  JObject j(o);
  jbool(j.key("data"), m.data);
}
void json(std::string& o, const msgs::Empty&) { o += "{}"; }
void json(std::string& o, const msgs::PoseStamped& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  json(j.key("pose"), m.pose);
}
void json(std::string& o, const msgs::PoseWithCovarianceStamped& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  {
    std::string& out = j.key("pose");
    JObject pj(out);
    json(pj.key("pose"), m.pose.pose);
    jarray(pj.key("covariance"), m.pose.covariance, jnum_item);
  }
}
void json(std::string& o, const msgs::LaserScan& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jnum(j.key("angle_min"), m.angle_min);
  jnum(j.key("angle_max"), m.angle_max);
  jnum(j.key("angle_increment"), m.angle_increment);
  jnum(j.key("range_min"), m.range_min);
  jnum(j.key("range_max"), m.range_max);
  jarray(j.key("ranges"), m.ranges, jnum_item);
  jarray(j.key("intensities"), m.intensities, jnum_item);
}
void json(std::string& o, const msgs::Image& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jint(j.key("width"), m.width);
  jint(j.key("height"), m.height);
  jstr(j.key("encoding"), m.encoding);
  jint(j.key("step"), m.step);
  jint(j.key("data_bytes"), static_cast<long long>(m.data.size()));  // 픽셀은 내보내지 않는다
}
void json(std::string& o, const msgs::PointCloud2& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jint(j.key("height"), m.height);
  jint(j.key("width"), m.width);
  jint(j.key("point_step"), m.point_step);
  jint(j.key("data_bytes"), static_cast<long long>(m.data.size()));  // 점은 내보내지 않는다
}
void json(std::string& o, const msgs::Imu& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  json(j.key("orientation"), m.orientation);
  json(j.key("angular_velocity"), m.angular_velocity);
  json(j.key("linear_acceleration"), m.linear_acceleration);
}
void json(std::string& o, const msgs::Odometry& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jstr(j.key("child_frame_id"), m.child_frame_id);
  json(j.key("pose"), m.pose.pose);
  json(j.key("twist"), m.twist.twist);
}
void json(std::string& o, const msgs::JointState& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jarray(j.key("name"), m.name, [](std::string& out, const std::string& n) { jstr(out, n); });
  jarray(j.key("position"), m.position, jnum_item);
  jarray(j.key("velocity"), m.velocity, jnum_item);
  jarray(j.key("effort"), m.effort, jnum_item);
}
void json(std::string& o, const msgs::OccupancyGrid& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  {
    std::string& out = j.key("info");
    JObject ij(out);
    jnum(ij.key("resolution"), m.info.resolution);
    jint(ij.key("width"), m.info.width);
    jint(ij.key("height"), m.info.height);
    json(ij.key("origin"), m.info.origin);
  }
  jarray(j.key("data"), m.data, [](std::string& out, std::int8_t v) { jint(out, v); });
}
void json(std::string& o, const msgs::Path& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jarray(j.key("poses"), m.poses, [](std::string& out, const auto& p) { json(out, p); });
}
void json_properties(std::string& o, const std::vector<msgs::KeyValue>& properties) {
  JObject j(o);
  for (const auto& kv : properties) {
    jstr(j.key(kv.key.c_str()), kv.value);
  }
}
void json(std::string& o, const msgs::MapMarkers& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jarray(j.key("markers"), m.markers, [](std::string& out, const msgs::MapMarker& v) {
    JObject mj(out);
    jstr(mj.key("name"), v.name);
    jstr(mj.key("kind"), v.kind);
    jstr(mj.key("frame_id"), v.frame_id);
    jstr(mj.key("owner"), v.owner);
    json(mj.key("pose"), v.pose);
    json(mj.key("scale"), v.scale);
    json_properties(mj.key("properties"), v.properties);
    jnum(mj.key("lifetime"), v.lifetime);
    jbool(mj.key("persistent"), v.persistent);
  });
  jarray(j.key("zones"), m.zones, [](std::string& out, const msgs::MapZone& v) {
    JObject zj(out);
    jstr(zj.key("name"), v.name);
    jstr(zj.key("kind"), v.kind);
    jstr(zj.key("frame_id"), v.frame_id);
    jstr(zj.key("owner"), v.owner);
    jstr(zj.key("shape"), v.shape);
    jarray(zj.key("polygon"), v.polygon, [](std::string& po, const msgs::Point& p) { json(po, p); });
    jnum(zj.key("min_z"), v.min_z);
    jnum(zj.key("max_z"), v.max_z);
    json(zj.key("pose"), v.pose);
    json(zj.key("size"), v.size);
    json_properties(zj.key("properties"), v.properties);
    jnum(zj.key("lifetime"), v.lifetime);
    jbool(zj.key("persistent"), v.persistent);
  });
}
void json(std::string& o, const msgs::DiagnosticStatus& s) {
  JObject sj(o);
  jint(sj.key("level"), s.level);
  jstr(sj.key("name"), s.name);
  jstr(sj.key("message"), s.message);
  jstr(sj.key("hardware_id"), s.hardware_id);
  std::string& values = sj.key("values");
  JObject vj(values);
  for (const auto& kv : s.values) {
    jstr(vj.key(kv.key.c_str()), kv.value);
  }
}
void json(std::string& o, const msgs::DiagnosticArray& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jarray(j.key("status"), m.status, [](std::string& out, const msgs::DiagnosticStatus& s) { json(out, s); });
}
void json(std::string& o, const msgs::Log& m) {
  JObject j(o);
  jnum(j.key("stamp"), m.stamp);
  jint(j.key("level"), m.level);
  jstr(j.key("name"), m.name);
  jstr(j.key("msg"), m.msg);
  jstr(j.key("file"), m.file);
  jstr(j.key("function"), m.function);
  jint(j.key("line"), m.line);
}
void json(std::string& o, const ParameterEvent& e) {
  JObject j(o);
  jstr(j.key("node"), e.node);
  jstr(j.key("name"), e.name);
  jbool(j.key("declared"), e.declared);
  if (e.old_value) {
    jstr(j.key("old_value"), param_to_string(*e.old_value));
  }
  jstr(j.key("new_value"), param_to_string(e.new_value));
}

// decode 함수는 T 또는 optional<T>를 돌려준다. 끝까지 읽었는지(reader.ok)는 여기서 한 번만 본다.
// Decode는 캡처 없는 람다 타입 (C++20부터 기본 생성 가능).
template <class T, class Decode>
TopicType entry(Kind kind, Decode) {
  TopicType type{kind, std::type_index(typeid(T)), msgs::message_type_name<T>()};
  type.encode = [](RpcWriter& out, const void* message) { encode(out, *static_cast<const T*>(message)); };
  type.decode = [](const std::uint8_t* data, std::size_t size) -> std::shared_ptr<const void> {
    Reader reader(data, size);
    auto value = Decode{}(reader);
    if (!reader.ok()) {
      return {};
    }
    if constexpr (std::is_same_v<decltype(value), T>) {
      return std::make_shared<const T>(std::move(value));
    } else {
      return value ? std::make_shared<const T>(std::move(*value)) : nullptr;
    }
  };
  type.to_json = [](std::string& out, const void* message) { json(out, *static_cast<const T*>(message)); };
  detail::fill_routing<T>(type);
  return type;
}

// 등록된 타입 표. 내장 타입으로 시작하고 register_topic_type으로 늘어난다.
// 주소가 바뀌지 않도록 deque에 둔다 (찾은 포인터를 오래 들고 있어도 된다).
struct Registry {
  Registry() {
    // Kind 숫자는 브라우저(www/app.js)·bag 파일과 공유하므로 바꾸지 않는다.
    for (auto type : {
             entry<msgs::Twist>(Kind::Twist, [](Reader& r) { return decode_twist(r); }),
             entry<msgs::String>(Kind::String, [](Reader& r) { return decode_string(r); }),
             entry<msgs::TFMessage>(Kind::TF, [](Reader& r) { return decode_tf(r); }),
             entry<msgs::LaserScan>(Kind::Scan, [](Reader& r) { return decode_scan(r); }),
             entry<msgs::Imu>(Kind::Imu, [](Reader& r) { return decode_imu(r); }),
             entry<msgs::Odometry>(Kind::Odometry, [](Reader& r) { return decode_odometry(r); }),
             entry<msgs::JointState>(Kind::JointState, [](Reader& r) { return decode_joint_state(r); }),
             entry<msgs::OccupancyGrid>(Kind::Grid, [](Reader& r) { return decode_grid(r); }),
             entry<msgs::Path>(Kind::Path, [](Reader& r) { return decode_path(r); }),
             entry<msgs::DiagnosticArray>(Kind::Diagnostics, [](Reader& r) { return decode_diagnostics(r); }),
             entry<msgs::Log>(Kind::Log, [](Reader& r) { return decode_log(r); }),
             entry<msgs::PoseStamped>(Kind::Pose, [](Reader& r) { return decode_pose_stamped(r); }),
             entry<msgs::PoseWithCovarianceStamped>(Kind::PoseCov, [](Reader& r) { return decode_pose_covariance(r); }),
             entry<msgs::Empty>(Kind::Empty, [](Reader&) { return msgs::Empty{}; }),
             entry<msgs::Bool>(Kind::Bool, [](Reader& r) { return decode_bool(r); }),
             entry<msgs::Image>(Kind::Image, [](Reader& r) { return decode_image(r); }),
             entry<ParameterEvent>(Kind::ParameterEvent, [](Reader& r) { return decode_parameter_event(r); }),
             entry<msgs::MapMarkers>(Kind::MapMarkers, [](Reader& r) { return decode_map_markers(r); }),
             entry<msgs::DiagnosticStatus>(Kind::DiagnosticStatus, [](Reader& r) { return decode_diagnostic_status(r); }),
             entry<msgs::PointCloud2>(Kind::PointCloud, [](Reader& r) { return decode_point_cloud(r); }),
         }) {
      add_locked(type);
    }
  }

  void add_locked(const TopicType& type) {
    types.push_back(type);
    const TopicType* stored = &types.back();
    by_kind[static_cast<std::uint8_t>(type.kind)] = stored;
    by_type.emplace(type.type, stored);
    by_name.emplace(std::string(type.name), stored);
  }

  std::shared_mutex mutex;
  std::deque<TopicType> types;
  std::array<const TopicType*, 256> by_kind{};
  std::unordered_map<std::type_index, const TopicType*> by_type;
  std::unordered_map<std::string, const TopicType*> by_name;
};

Registry& registry() {
  static Registry instance;
  return instance;
}

}  // namespace

const TopicType* find_topic_type(Kind kind) {
  auto& r = registry();
  std::shared_lock lock(r.mutex);
  return r.by_kind[static_cast<std::uint8_t>(kind)];
}

const TopicType* find_topic_type(std::string_view name) {
  auto& r = registry();
  std::shared_lock lock(r.mutex);
  const auto found = r.by_name.find(std::string(name));
  return found == r.by_name.end() ? nullptr : found->second;
}

const TopicType* find_topic_type(std::type_index type) {
  auto& r = registry();
  std::shared_lock lock(r.mutex);
  const auto found = r.by_type.find(type);
  return found == r.by_type.end() ? nullptr : found->second;
}

std::vector<const TopicType*> topic_types() {
  auto& r = registry();
  std::shared_lock lock(r.mutex);
  std::vector<const TopicType*> result;
  for (const auto& type : r.types) {
    result.push_back(&type);
  }
  return result;
}

void register_topic_type(const TopicType& type) {
  if (type.name.empty() || type.encode == nullptr || type.decode == nullptr || type.publish == nullptr ||
      type.subscribe == nullptr) {
    throw std::invalid_argument("register_topic_type: 이름과 encode/decode/publish/subscribe가 필요하다");
  }
  auto& r = registry();
  std::unique_lock lock(r.mutex);
  const TopicType* by_kind = r.by_kind[static_cast<std::uint8_t>(type.kind)];
  const auto by_type = r.by_type.find(type.type);
  if (by_kind != nullptr && by_kind->type == type.type) {
    return;  // 같은 타입을 같은 kind로 다시 등록: 그대로 둔다
  }
  if (by_kind != nullptr) {
    throw std::invalid_argument("register_topic_type: kind " + std::to_string(static_cast<int>(type.kind)) +
                                "은 이미 " + std::string(by_kind->name) + "이 쓰고 있다");
  }
  if (by_type != r.by_type.end()) {
    throw std::invalid_argument("register_topic_type: " + std::string(type.name) + "은 이미 kind " +
                                std::to_string(static_cast<int>(by_type->second->kind)) + "으로 등록돼 있다");
  }
  if (r.by_name.count(std::string(type.name)) != 0) {
    throw std::invalid_argument("register_topic_type: 이름 '" + std::string(type.name) + "'이 이미 있다");
  }
  r.add_locked(type);
}

}  // namespace srf_engine::net
