#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/msgs/lifecycle_msgs.hpp"
#include "srf_engine/msgs/srf_msgs.hpp"
#include "srf_engine/parameter/parameter_event.hpp"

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

// 브라우저 · bag 으로 가는 depth(16UC1) 는 zlib 으로 줄이고 (encoding "16UC1;zlib") decode 가 되돌린다: 프로세스 안 구독자는 늘 원래 16UC1 을 본다.
// 브라우저(viz-web camera.js)는 DecompressionStream("deflate") 로 푼다. App 사이에서는 쓰지 않는다 (RpcWriter::deflate_depth).
constexpr const char* kDepthZlib = "16UC1;zlib";

void encode(Writer& w, const msgs::Image& message) {
  encode(w, message.header);
  w.u32(message.width);
  w.u32(message.height);
  if (w.deflate_depth && message.encoding == "16UC1" && !message.data.empty()) {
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

// Mesh 는 화면이 받는 큰 것이라 줄여 쓴다 (좌표 16 비트: 블록의 꼭짓점을 담는 상자를 65535 로 나눈 만큼 — 24 cm 면 0.004 mm · 법선 8 비트 · 색 8 비트).
//   header · u32 seq · f32 block_size_m · u8 clear · u8 번호 바이트 수 (2 · 4) · u32 블록 수
//   블록마다 (45 바이트): i32 x y z · u32 꼭짓점 수 · u32 삼각형 수 · u8 있는 것 (1 법선 · 2 색) · f32 가장 작은 자리 x y z · f32 크기 x y z
//   그다음 모든 블록의 것을 값마다 모아서 (압축이 잘 되게): x 낮은 바이트들 · x 높은 바이트들 · y … · z … · 법선 x y z (i8) · 색 r g b a (u8) · 번호 (블록 안에서 앞 번호와의 차, 낮은 바이트들부터)
void encode(Writer& w, const msgs::srf_msgs::Mesh& message) {
  encode(w, message.header);
  w.u32(message.seq);
  w.f32(message.block_size_m);
  w.u8(message.clear ? 1 : 0);
  const std::size_t blocks = std::min(message.blocks.size(), message.block_indices.size());
  const auto has_normals = [](const msgs::srf_msgs::MeshBlock& b) { return b.normals.size() == b.vertices.size(); };
  const auto has_colors = [](const msgs::srf_msgs::MeshBlock& b) { return b.colors.size() == b.vertices.size(); };
  std::size_t vertices = 0, normals = 0, colors = 0, indices = 0, most = 0;
  for (std::size_t b = 0; b < blocks; ++b) {
    const auto& block = message.blocks[b];
    vertices += block.vertices.size(), most = std::max(most, block.vertices.size()), indices += block.triangles.size() / 3 * 3;
    if (has_normals(block)) normals += block.vertices.size();
    if (has_colors(block)) colors += block.vertices.size();
  }
  const std::size_t index_bytes = most > 65536 ? 4 : 2;
  w.u8(static_cast<std::uint8_t>(index_bytes));
  w.u32(static_cast<std::uint32_t>(blocks));
  w.data.reserve(w.data.size() + blocks * 45 + vertices * 6 + normals * 3 + colors * 4 + indices * index_bytes);
  std::vector<std::array<float, 6>> boxes(blocks);
  for (std::size_t b = 0; b < blocks; ++b) {
    const auto& block = message.blocks[b];
    const auto& at = message.block_indices[b];
    auto& box = boxes[b];
    if (!block.vertices.empty()) box = {block.vertices[0].x, block.vertices[0].y, block.vertices[0].z, block.vertices[0].x, block.vertices[0].y, block.vertices[0].z};
    for (const auto& v : block.vertices) {
      const std::array<float, 3> p{v.x, v.y, v.z};
      for (std::size_t k = 0; k < 3; ++k) box[k] = std::min(box[k], p[k]), box[3 + k] = std::max(box[3 + k], p[k]);
    }
    for (std::size_t k = 0; k < 3; ++k) box[3 + k] -= box[k];
    for (const auto i : {at.x, at.y, at.z}) w.u32(static_cast<std::uint32_t>(i));
    w.u32(static_cast<std::uint32_t>(block.vertices.size()));
    w.u32(static_cast<std::uint32_t>(block.triangles.size() / 3));
    w.u8(static_cast<std::uint8_t>((has_normals(block) ? 1 : 0) | (has_colors(block) ? 2 : 0)));
    w.f32s(box.data(), box.size());
  }
  const std::size_t start = w.data.size();
  w.data.resize(start + vertices * 6 + normals * 3 + colors * 4 + indices * index_bytes);
  std::uint8_t* out = w.data.data() + start;
  for (std::size_t axis = 0; axis < 3; ++axis, out += 2 * vertices) {
    std::size_t n = 0;
    for (std::size_t b = 0; b < blocks; ++b)
      for (const auto& v : message.blocks[b].vertices) {
        const float p = axis == 0 ? v.x : axis == 1 ? v.y : v.z, size = boxes[b][3 + axis];
        const float q = size > 0.0F ? (p - boxes[b][axis]) / size * 65535.0F : 0.0F;
        const auto u = static_cast<std::uint16_t>(q > 0.0F ? std::min(q + 0.5F, 65535.0F) : 0.0F);  // NaN 은 0
        out[n] = static_cast<std::uint8_t>(u & 255U), out[vertices + n] = static_cast<std::uint8_t>(u >> 8U), ++n;
      }
  }
  const auto byte = [](float v, float scale) { return static_cast<std::uint8_t>(v > 0.0F ? std::min(v * scale + 0.5F, scale) : 0.0F); };
  std::size_t n = 0;
  for (std::size_t b = 0; b < blocks; ++b)
    if (has_normals(message.blocks[b]))
      for (const auto& v : message.blocks[b].normals) {
        const std::array<float, 3> p{v.x, v.y, v.z};
        for (std::size_t k = 0; k < 3; ++k) out[k * normals + n] = static_cast<std::uint8_t>(p[k] < 0.0F ? -static_cast<int>(byte(-p[k], 127.0F)) : static_cast<int>(byte(p[k], 127.0F)));
        ++n;
      }
  out += 3 * normals, n = 0;
  for (std::size_t b = 0; b < blocks; ++b)
    if (has_colors(message.blocks[b]))
      for (const auto& c : message.blocks[b].colors) {
        const std::array<float, 4> p{c.r, c.g, c.b, c.a};
        for (std::size_t k = 0; k < 4; ++k) out[k * colors + n] = byte(p[k], 255.0F);
        ++n;
      }
  out += 4 * colors, n = 0;
  for (std::size_t b = 0; b < blocks; ++b) {
    std::uint32_t last = 0;
    const auto& triangles = message.blocks[b].triangles;
    for (std::size_t i = 0; i < triangles.size() / 3 * 3; ++i, ++n) {
      const auto index = static_cast<std::uint32_t>(triangles[i]), step = index - last;
      last = index;
      for (std::size_t k = 0; k < index_bytes; ++k) out[k * indices + n] = static_cast<std::uint8_t>(step >> (8 * k));
    }
  }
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

void encode(Writer& w, const std::vector<float>& values) {
  w.u32(static_cast<std::uint32_t>(values.size()));
  w.f32s(values.data(), values.size());
}

void encode(Writer& w, const msgs::Joy& message) {
  encode(w, message.header);
  encode(w, message.axes);
  w.u32(static_cast<std::uint32_t>(message.buttons.size()));
  for (const auto button : message.buttons) w.u32(static_cast<std::uint32_t>(button));
}

void encode(Writer& w, const msgs::JoyFeedback& message) {
  w.u8(message.type);
  w.u8(message.id);
  w.f32(message.intensity);
}

void encode(Writer& w, const msgs::BatteryState& message) {
  encode(w, message.header);
  for (const float value : {message.voltage, message.temperature, message.current, message.charge, message.capacity, message.design_capacity, message.percentage}) w.f32(value);
  w.u8(message.power_supply_status);
  w.u8(message.power_supply_health);
  w.u8(message.power_supply_technology);
  w.u8(message.present ? 1 : 0);
  encode(w, message.cell_voltage);
  encode(w, message.cell_temperature);
  w.str(message.location);
  w.str(message.serial_number);
}

void encode(Writer& w, const msgs::srf_msgs::Audio& message) {
  encode(w, message.header);
  w.u8(message.channels);
  w.u32(message.sample_rate);
  w.str(message.sample_format);
  w.u32(static_cast<std::uint32_t>(message.data.size()));
  w.bytes(message.data);
}

void encode(Writer& w, const msgs::NavSatFix& message) {
  encode(w, message.header);
  w.u8(static_cast<std::uint8_t>(message.status.status));
  w.u16(message.status.service);
  w.f64(message.latitude);
  w.f64(message.longitude);
  w.f64(message.altitude);
  w.f64s(message.position_covariance.data(), message.position_covariance.size());
  w.u8(message.position_covariance_type);
}

void encode(Writer& w, const msgs::CameraInfo& message) {
  encode(w, message.header);
  w.u32(message.height);
  w.u32(message.width);
  w.str(message.distortion_model);
  w.u32(static_cast<std::uint32_t>(message.d.size()));
  w.f64s(message.d.data(), message.d.size());
  w.f64s(message.k.data(), message.k.size());
  w.f64s(message.r.data(), message.r.size());
  w.f64s(message.p.data(), message.p.size());
  w.u32(message.binning_x);
  w.u32(message.binning_y);
  w.u32(message.roi.x_offset);
  w.u32(message.roi.y_offset);
  w.u32(message.roi.height);
  w.u32(message.roi.width);
  w.u8(message.roi.do_rectify ? 1 : 0);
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
  if (!r.ok() || count > static_cast<std::uint32_t>(kMaxMessage) ||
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
    if (raw == 0 || raw > static_cast<std::uint64_t>(kMaxMessage)) return std::nullopt;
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
  if (!r.ok() || count > static_cast<std::uint32_t>(kMaxMessage) || r.remaining() < count) return std::nullopt;
  message.data.resize(count);
  if (count > 0) {
    std::memcpy(message.data.data(), r.rest(), count);
    r.skip(count);
  }
  message.is_dense = r.u8() != 0;
  return r.ok() ? std::optional<msgs::PointCloud2>(std::move(message)) : std::nullopt;
}

std::optional<msgs::srf_msgs::Mesh> decode_mesh(Reader& r) {
  msgs::srf_msgs::Mesh message;
  message.header = decode_header(r);
  message.seq = r.u32();
  message.block_size_m = r.f32();
  message.clear = r.u8() != 0;
  const std::size_t index_bytes = r.u8();
  const std::size_t blocks = r.u32();
  constexpr std::size_t kBlockHead = 45;
  if (!r.ok() || (index_bytes != 2 && index_bytes != 4) || blocks > r.remaining() / kBlockHead) return std::nullopt;
  struct Part {
    std::size_t vertices = 0, indices = 0;
    std::uint8_t has = 0;
    std::array<float, 6> box{};
  };
  std::vector<Part> parts(blocks);
  message.block_indices.resize(blocks), message.blocks.resize(blocks);
  std::size_t vertices = 0, normals = 0, colors = 0, indices = 0;
  for (std::size_t b = 0; b < blocks; ++b) {
    auto& part = parts[b];
    for (auto* i : {&message.block_indices[b].x, &message.block_indices[b].y, &message.block_indices[b].z}) *i = static_cast<std::int32_t>(r.u32());
    part.vertices = r.u32(), part.indices = std::size_t{r.u32()} * 3, part.has = r.u8();
    r.f32s(part.box.data(), part.box.size());
    vertices += part.vertices, indices += part.indices;
    if (part.has & 1U) normals += part.vertices;
    if (part.has & 2U) colors += part.vertices;
  }
  // 수를 믿고 잡기 전에 남은 바이트와 견준다 (32 비트 수 × 블록 수라 64 비트를 넘치지 않는다)
  if (!r.ok() || r.remaining() != vertices * 6 + normals * 3 + colors * 4 + indices * index_bytes) return std::nullopt;
  const std::uint8_t* in = r.rest();
  for (std::size_t b = 0; b < blocks; ++b) message.blocks[b].vertices.resize(parts[b].vertices);
  for (std::size_t axis = 0; axis < 3; ++axis, in += 2 * vertices) {
    std::size_t n = 0;
    for (std::size_t b = 0; b < blocks; ++b)
      for (auto& v : message.blocks[b].vertices) {
        const float p = parts[b].box[axis] + static_cast<float>(in[n] | in[vertices + n] << 8U) / 65535.0F * parts[b].box[3 + axis];
        (axis == 0 ? v.x : axis == 1 ? v.y : v.z) = p, ++n;
      }
  }
  std::size_t n = 0;
  for (std::size_t b = 0; b < blocks; ++b)
    if (parts[b].has & 1U)
      for (std::size_t i = 0; i < parts[b].vertices; ++i, ++n) {
        const auto value = [&](std::size_t k) { return static_cast<float>(static_cast<std::int8_t>(in[k * normals + n])) / 127.0F; };
        message.blocks[b].normals.push_back({value(0), value(1), value(2)});
      }
  in += 3 * normals, n = 0;
  for (std::size_t b = 0; b < blocks; ++b)
    if (parts[b].has & 2U)
      for (std::size_t i = 0; i < parts[b].vertices; ++i, ++n) {
        const auto value = [&](std::size_t k) { return static_cast<float>(in[k * colors + n]) / 255.0F; };
        message.blocks[b].colors.push_back({value(0), value(1), value(2), value(3)});
      }
  in += 4 * colors, n = 0;
  for (std::size_t b = 0; b < blocks; ++b) {
    std::uint32_t last = 0;
    message.blocks[b].triangles.resize(parts[b].indices);
    for (auto& index : message.blocks[b].triangles) {
      for (std::size_t k = 0; k < index_bytes; ++k) last += std::uint32_t{in[k * indices + n]} << (8 * k);
      ++n;
      if (index_bytes == 2) last &= 0xFFFFU;
      if (last >= parts[b].vertices) return std::nullopt;  // 없는 꼭짓점
      index = static_cast<std::int32_t>(last);
    }
  }
  r.skip(r.remaining());
  return message;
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

bool decode_floats(Reader& r, std::vector<float>& out) {
  const std::uint32_t count = r.u32();
  if (!r.ok() || count > r.remaining() / sizeof(float)) return false;
  out.resize(count);
  r.f32s(out.data(), out.size());
  return true;
}

std::optional<msgs::Joy> decode_joy(Reader& r) {
  msgs::Joy message;
  message.header = decode_header(r);
  if (!decode_floats(r, message.axes)) return std::nullopt;
  const std::uint32_t count = r.u32();
  if (!r.ok() || count > r.remaining() / 4) return std::nullopt;
  message.buttons.resize(count);
  for (auto& button : message.buttons) button = static_cast<std::int32_t>(r.u32());
  return message;
}

msgs::JoyFeedback decode_joy_feedback(Reader& r) { return {r.u8(), r.u8(), r.f32()}; }

std::optional<msgs::BatteryState> decode_battery_state(Reader& r) {
  msgs::BatteryState message;
  message.header = decode_header(r);
  for (float* value : {&message.voltage, &message.temperature, &message.current, &message.charge, &message.capacity, &message.design_capacity, &message.percentage}) *value = r.f32();
  message.power_supply_status = r.u8();
  message.power_supply_health = r.u8();
  message.power_supply_technology = r.u8();
  message.present = r.u8() != 0;
  if (!decode_floats(r, message.cell_voltage) || !decode_floats(r, message.cell_temperature)) return std::nullopt;
  message.location = r.str();
  message.serial_number = r.str();
  return message;
}

std::optional<msgs::srf_msgs::Audio> decode_audio(Reader& r) {
  msgs::srf_msgs::Audio message;
  message.header = decode_header(r);
  message.channels = r.u8();
  message.sample_rate = r.u32();
  message.sample_format = r.str();
  const std::uint32_t count = r.u32();
  if (!r.ok() || r.remaining() < count) return std::nullopt;
  message.data.assign(r.rest(), r.rest() + count);
  r.skip(count);
  return message;
}

std::optional<msgs::NavSatFix> decode_nav_sat_fix(Reader& r) {
  msgs::NavSatFix message;
  message.header = decode_header(r);
  message.status.status = static_cast<std::int8_t>(r.u8());
  message.status.service = r.u16();
  message.latitude = r.f64();
  message.longitude = r.f64();
  message.altitude = r.f64();
  r.f64s(message.position_covariance.data(), message.position_covariance.size());
  message.position_covariance_type = r.u8();
  return r.ok() ? std::optional<msgs::NavSatFix>(std::move(message)) : std::nullopt;
}

std::optional<msgs::CameraInfo> decode_camera_info(Reader& r) {
  msgs::CameraInfo message;
  message.header = decode_header(r);
  message.height = r.u32();
  message.width = r.u32();
  message.distortion_model = r.str();
  const std::uint32_t count = r.u32();
  if (!r.ok() || count > 64) return std::nullopt;  // 가장 긴 모델 (rational_polynomial) 도 14 개
  message.d.resize(count);
  r.f64s(message.d.data(), message.d.size());
  r.f64s(message.k.data(), message.k.size());
  r.f64s(message.r.data(), message.r.size());
  r.f64s(message.p.data(), message.p.size());
  message.binning_x = r.u32();
  message.binning_y = r.u32();
  message.roi.x_offset = r.u32();
  message.roi.y_offset = r.u32();
  message.roi.height = r.u32();
  message.roi.width = r.u32();
  message.roi.do_rectify = r.u8() != 0;
  return r.ok() ? std::optional<msgs::CameraInfo>(std::move(message)) : std::nullopt;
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
  if (count > static_cast<std::uint32_t>(kMaxMessage)) {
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


void encode(Writer& w, const msgs::ServiceEvent& event) {
  w.u8(event.event_type);
  w.f64(event.stamp);
  w.u64(event.client_app);
  w.str(event.client_app_name);
  w.str(event.client_node);
  w.i64(event.sequence_number);
  w.str(event.type);
  w.u8(event.contents);
  w.u32(static_cast<std::uint32_t>(event.data.size()));
  w.bytes(event.data);
  w.u8(event.ok ? 1 : 0);
  w.str(event.error);
}
std::optional<msgs::ServiceEvent> decode_service_event(Reader& r) {
  msgs::ServiceEvent event;
  event.event_type = r.u8();
  event.stamp = r.f64();
  event.client_app = r.u64();
  event.client_app_name = r.str();
  event.client_node = r.str();
  event.sequence_number = r.i64();
  event.type = r.str();
  event.contents = r.u8();
  const std::uint32_t size = r.u32();
  if (!r.ok() || size > r.remaining()) return std::nullopt;
  event.data.assign(r.rest(), r.rest() + size);
  r.skip(size);
  event.ok = r.u8() != 0;
  event.error = r.str();
  return r.ok() ? std::optional<msgs::ServiceEvent>(std::move(event)) : std::nullopt;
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

// ---- TransitionEvent (lifecycle_msgs) ----
void encode(Writer& w, const msgs::lifecycle_msgs::TransitionEvent& event) {
  w.f64(event.stamp);
  w.u8(event.transition.id);
  w.str(event.transition.label);
  for (const auto* state : {&event.start_state, &event.goal_state}) w.u8(state->id), w.str(state->label);
  w.str(event.reason);
}

msgs::lifecycle_msgs::TransitionEvent decode_transition_event(Reader& r) {
  msgs::lifecycle_msgs::TransitionEvent event;
  event.stamp = r.f64();
  event.transition.id = r.u8();
  event.transition.label = r.str();
  for (auto* state : {&event.start_state, &event.goal_state}) state->id = r.u8(), state->label = r.str();
  event.reason = r.str();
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
  std::string& key(std::string_view name) {
    if (!first_) out_ += ',';
    first_ = false;
    jstr(out_, name);  // 진단 values · 마커 properties 는 사용자가 정한 글이 키다
    out_ += ':';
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
void json(std::string& o, const msgs::PoseWithCovariance& p) {
  JObject j(o);
  json(j.key("pose"), p.pose);
  jarray(j.key("covariance"), p.covariance, jnum_item);
}
void json(std::string& o, const msgs::TwistWithCovariance& t) {
  JObject j(o);
  json(j.key("twist"), t.twist);
  jarray(j.key("covariance"), t.covariance, jnum_item);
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
  json(j.key("pose"), m.pose);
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
  j.key("data") += json_bytes(m.data.size());
}
void json(std::string& o, const msgs::PointCloud2& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jint(j.key("height"), m.height);
  jint(j.key("width"), m.width);
  jarray(j.key("fields"), m.fields, [](std::string& out, const msgs::PointField& f) {
    JObject fj(out);
    jstr(fj.key("name"), f.name);
    jint(fj.key("offset"), f.offset);
    jint(fj.key("datatype"), f.datatype);
    jint(fj.key("count"), f.count);
  });
  jbool(j.key("is_bigendian"), m.is_bigendian);
  jint(j.key("point_step"), m.point_step);
  jint(j.key("row_step"), m.row_step);
  j.key("data") += json_bytes(m.data.size());
  jbool(j.key("is_dense"), m.is_dense);
}
void json(std::string& o, const msgs::srf_msgs::Mesh& m) {  // 크기만: 면의 바이트를 글로 풀지 않는다
  std::size_t vertices = 0, triangles = 0;
  for (const auto& block : m.blocks) vertices += block.vertices.size(), triangles += block.triangles.size() / 3;
  JObject j(o);
  json(j.key("header"), m.header);
  jnum(j.key("block_size_m"), static_cast<double>(m.block_size_m));
  jbool(j.key("clear"), m.clear);
  jint(j.key("seq"), m.seq);
  jint(j.key("blocks"), m.blocks.size());
  jint(j.key("vertices"), vertices);
  jint(j.key("triangles"), triangles);
}
void json(std::string& o, const msgs::Imu& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  json(j.key("orientation"), m.orientation);
  jarray(j.key("orientation_covariance"), m.orientation_covariance, jnum_item);
  json(j.key("angular_velocity"), m.angular_velocity);
  jarray(j.key("angular_velocity_covariance"), m.angular_velocity_covariance, jnum_item);
  json(j.key("linear_acceleration"), m.linear_acceleration);
  jarray(j.key("linear_acceleration_covariance"), m.linear_acceleration_covariance, jnum_item);
}
void json(std::string& o, const msgs::Joy& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jarray(j.key("axes"), m.axes, jnum_item);
  jarray(j.key("buttons"), m.buttons, [](std::string& out, std::int32_t v) { jint(out, v); });
}
void json(std::string& o, const msgs::JoyFeedback& m) {
  JObject j(o);
  jint(j.key("type"), m.type);
  jint(j.key("id"), m.id);
  jnum(j.key("intensity"), static_cast<double>(m.intensity));
}
void json(std::string& o, const msgs::BatteryState& m) {  // 재지 못한 값 (NaN) 은 null
  JObject j(o);
  json(j.key("header"), m.header);
  jnum(j.key("voltage"), static_cast<double>(m.voltage));
  jnum(j.key("temperature"), static_cast<double>(m.temperature));
  jnum(j.key("current"), static_cast<double>(m.current));
  jnum(j.key("charge"), static_cast<double>(m.charge));
  jnum(j.key("capacity"), static_cast<double>(m.capacity));
  jnum(j.key("design_capacity"), static_cast<double>(m.design_capacity));
  jnum(j.key("percentage"), static_cast<double>(m.percentage));
  jint(j.key("power_supply_status"), m.power_supply_status);
  jint(j.key("power_supply_health"), m.power_supply_health);
  jint(j.key("power_supply_technology"), m.power_supply_technology);
  jbool(j.key("present"), m.present);
  jarray(j.key("cell_voltage"), m.cell_voltage, jnum_item);
  jarray(j.key("cell_temperature"), m.cell_temperature, jnum_item);
  jstr(j.key("location"), m.location);
  jstr(j.key("serial_number"), m.serial_number);
}
void json(std::string& o, const msgs::srf_msgs::Audio& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jint(j.key("channels"), m.channels);
  jint(j.key("sample_rate"), m.sample_rate);
  jstr(j.key("sample_format"), m.sample_format);
  j.key("data") += json_bytes(m.data.size());
}
void json(std::string& o, const msgs::NavSatFix& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  {
    JObject status(j.key("status"));
    jint(status.key("status"), m.status.status);
    jint(status.key("service"), m.status.service);
  }
  jnum(j.key("latitude"), m.latitude);
  jnum(j.key("longitude"), m.longitude);
  jnum(j.key("altitude"), m.altitude);  // 모르면 (NaN) null
  jarray(j.key("position_covariance"), m.position_covariance, jnum_item);
  jint(j.key("position_covariance_type"), m.position_covariance_type);
}
void json(std::string& o, const msgs::CameraInfo& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jint(j.key("height"), m.height);
  jint(j.key("width"), m.width);
  jstr(j.key("distortion_model"), m.distortion_model);
  jarray(j.key("d"), m.d, jnum_item);
  jarray(j.key("k"), m.k, jnum_item);
  jarray(j.key("r"), m.r, jnum_item);
  jarray(j.key("p"), m.p, jnum_item);
  jint(j.key("binning_x"), m.binning_x);
  jint(j.key("binning_y"), m.binning_y);
  JObject roi(j.key("roi"));
  jint(roi.key("x_offset"), m.roi.x_offset);
  jint(roi.key("y_offset"), m.roi.y_offset);
  jint(roi.key("height"), m.roi.height);
  jint(roi.key("width"), m.roi.width);
  jbool(roi.key("do_rectify"), m.roi.do_rectify);
}
void json(std::string& o, const msgs::Odometry& m) {
  JObject j(o);
  json(j.key("header"), m.header);
  jstr(j.key("child_frame_id"), m.child_frame_id);
  json(j.key("pose"), m.pose);
  json(j.key("twist"), m.twist);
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
    jnum(ij.key("map_load_time"), m.info.map_load_time);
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
    jstr(j.key(kv.key), kv.value);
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
    jstr(vj.key(kv.key), kv.value);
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
void json(std::string& o, const msgs::ServiceEvent& e) {
  constexpr const char* kEvents[] = {"REQUEST_SENT", "REQUEST_RECEIVED", "RESPONSE_SENT", "RESPONSE_RECEIVED"};
  constexpr const char* kContents[] = {"INCLUDED", "WITHHELD", "UNKNOWN_TYPE", "NONE"};
  JObject j(o);
  jstr(j.key("event_type"), e.event_type < 4 ? kEvents[e.event_type] : "?");
  jnum(j.key("stamp"), e.stamp);
  jstr(j.key("client_app"), e.client_app == 0 ? e.client_app_name : app_tag(e.client_app_name, e.client_app));
  jstr(j.key("client_node"), e.client_node);
  jint(j.key("sequence_number"), e.sequence_number);
  jstr(j.key("type"), e.type);
  jstr(j.key("contents"), e.contents < 4 ? kContents[e.contents] : "?");
  if (e.contents == msgs::ServiceEvent::INCLUDED) {
    // 토픽으로도 있는 타입 (String · Bool · Empty …) 은 글로, 나머지는 크기만
    //   이벤트 속의 이벤트는 풀지 않는다: 남이 겹쳐 보낸 0.3 MB 가 메모리 740 MB 를 썼다
    const TopicType* codec = e.type == "srf_msgs/ServiceEvent" ? nullptr : find_topic_type(std::string_view(e.type));
    const auto value = codec != nullptr && codec->to_json != nullptr ? codec->decode(e.data.data(), e.data.size()) : nullptr;
    if (value) codec->to_json(j.key("data"), value.get());
    else j.key("data") += json_bytes(e.data.size());
  }
  if (!e.ok) jstr(j.key("error"), e.error);
}
void json(std::string& o, const msgs::lifecycle_msgs::TransitionEvent& e) {
  const auto part = [](std::string& out, const auto& value) {
    JObject j(out);
    jint(j.key("id"), value.id);
    jstr(j.key("label"), value.label);
  };
  JObject j(o);
  jnum(j.key("stamp"), e.stamp);
  part(j.key("transition"), e.transition);
  part(j.key("start_state"), e.start_state);
  part(j.key("goal_state"), e.goal_state);
  jstr(j.key("reason"), e.reason);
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
             entry<msgs::NavSatFix>(Kind::NavSatFix, [](Reader& r) { return decode_nav_sat_fix(r); }),
             entry<msgs::CameraInfo>(Kind::CameraInfo, [](Reader& r) { return decode_camera_info(r); }),
             entry<msgs::srf_msgs::Mesh>(Kind::Mesh, [](Reader& r) { return decode_mesh(r); }),
             entry<msgs::ServiceEvent>(Kind::ServiceEvent, [](Reader& r) { return decode_service_event(r); }),
             entry<msgs::lifecycle_msgs::TransitionEvent>(Kind::TransitionEvent, [](Reader& r) { return decode_transition_event(r); }),
             entry<msgs::Joy>(Kind::Joy, [](Reader& r) { return decode_joy(r); }),
             entry<msgs::JoyFeedback>(Kind::JoyFeedback, [](Reader& r) { return decode_joy_feedback(r); }),
             entry<msgs::BatteryState>(Kind::BatteryState, [](Reader& r) { return decode_battery_state(r); }),
             entry<msgs::srf_msgs::Audio>(Kind::Audio, [](Reader& r) { return decode_audio(r); }),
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

std::string json_bytes(std::size_t size) { return "\"<" + std::to_string(size) + " bytes>\""; }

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
    throw i18n::ErrorOf<std::invalid_argument>("srf-engine.topic_codec.register_topic_type_a_name");
  }
  auto& r = registry();
  std::unique_lock lock(r.mutex);
  const TopicType* by_kind = r.by_kind[static_cast<std::uint8_t>(type.kind)];
  const auto by_type = r.by_type.find(type.type);
  if (by_kind != nullptr && by_kind->type == type.type) {
    return;  // 같은 타입을 같은 kind로 다시 등록: 그대로 둔다
  }
  if (by_kind != nullptr) {
    throw i18n::ErrorOf<std::invalid_argument>("srf-engine.topic_codec.register_topic_type_kind_is", static_cast<int>(type.kind), std::string(by_kind->name).c_str());
  }
  if (by_type != r.by_type.end()) {
    throw i18n::ErrorOf<std::invalid_argument>("srf-engine.topic_codec.register_topic_type_is_already", std::string(type.name).c_str(), static_cast<int>(by_type->second->kind));
  }
  if (r.by_name.count(std::string(type.name)) != 0) {
    throw i18n::ErrorOf<std::invalid_argument>("srf-engine.topic_codec.register_topic_type_the_name", std::string(type.name).c_str());
  }
  r.add_locked(type);
}

}  // namespace srf_engine::net
