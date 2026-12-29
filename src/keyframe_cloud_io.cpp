#include "srf_engine/keyframe_cloud_io.hpp"

#include <zlib.h>
#include <zstd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <utility>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/net/rpc_reader.hpp"
#include "srf_engine/net/rpc_writer.hpp"
#include "srf_engine/util/i18n/error.hpp"

namespace srf_engine {

namespace {

constexpr char kMagic[] = "SRFCLOUD";
constexpr std::uint32_t kVersion = 1;
constexpr std::size_t kFileHead = 16, kPoseHead = 68, kShotHead = kPoseHead + 4, kBodyHead = 12, kPointBytes = 9;
constexpr std::size_t kMaxBody = std::size_t{64} << 20;  // 한 장의 상한 (눌린 것 · 푼 것 모두): 700 만 점
constexpr float kNear = 0.05F, kMaxSlope = 3.0F;         // 카메라로 볼 점: 앞 5 cm 부터, 축에서 72° 안

using Points = std::vector<std::array<float, 3>>;
using Colors = std::vector<std::array<std::uint8_t, 3>>;

bool in_view(const std::array<float, 3>& p) { return p[2] > kNear && std::abs(p[0]) <= kMaxSlope * p[2] && std::abs(p[1]) <= kMaxSlope * p[2]; }

// 카메라 한 장이면 (거의 다 z 앞의 화각 안) 방향 칸마다 가장 가까운 점만 남기고 true. 칸 = 점 간격의 1.5 배: 본 곳은 칸이 다 차고 빈 칸은 진짜 구멍이다
bool thin_view(KeyframeCloud& cloud) {
  float u0 = 1e9F, u1 = -1e9F, v0 = 1e9F, v1 = -1e9F;
  std::size_t seen = 0;
  for (const auto& p : cloud.points) {
    if (!in_view(p)) continue;
    ++seen;
    u0 = std::min(u0, p[0] / p[2]), u1 = std::max(u1, p[0] / p[2]), v0 = std::min(v0, p[1] / p[2]), v1 = std::max(v1, p[1] / p[2]);
  }
  if (seen == 0 || static_cast<double>(seen) < 0.99 * static_cast<double>(cloud.points.size())) return false;
  const double spacing = std::sqrt(std::max(1e-12, double{u1 - u0} * double{v1 - v0}) / static_cast<double>(seen));
  const float step = static_cast<float>(std::max({0.001, 1.5 * spacing, double{u1 - u0} / 2000.0, double{v1 - v0} / 2000.0}));
  const auto cell = [step](float slope) { return static_cast<int>(std::floor(slope / step)); };
  const int i0 = cell(u0), j0 = cell(v0), cols = cell(u1) - i0 + 1, rows = cell(v1) - j0 + 1;
  std::vector<std::uint32_t> nearest(static_cast<std::size_t>(cols) * static_cast<std::size_t>(rows), std::numeric_limits<std::uint32_t>::max());
  const auto range = [&](std::uint32_t n) { return std::hypot(cloud.points[n][0], cloud.points[n][1], cloud.points[n][2]); };
  for (std::uint32_t n = 0; n < cloud.points.size(); ++n) {
    const auto& p = cloud.points[n];
    if (!in_view(p)) continue;
    auto& best = nearest[static_cast<std::size_t>(cell(p[1] / p[2]) - j0) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(cell(p[0] / p[2]) - i0)];
    if (best == std::numeric_limits<std::uint32_t>::max() || range(n) < range(best)) best = n;
  }
  Points points;
  Colors colors;
  for (const std::uint32_t n : nearest)
    if (n != std::numeric_limits<std::uint32_t>::max()) points.push_back(cloud.points[n]), colors.push_back(cloud.colors[n]);
  cloud.points = std::move(points), cloud.colors = std::move(colors), cloud.angle_step = step;
  return true;
}

// at 에 있고 점들의 가운데를 z 로 보는 센서 (구름 ← 센서)
msgs::Transform looking_at(const std::array<float, 3>& at, const Points& points) {
  double d[3] = {0.0, 0.0, 0.0};
  for (const auto& p : points) {
    const double x = p[0] - at[0], y = p[1] - at[1], z = p[2] - at[2], r = std::hypot(x, y, z);
    if (r > 1e-6) d[0] += x / r, d[1] += y / r, d[2] += z / r;
  }
  msgs::Transform out;
  out.translation = {at[0], at[1], at[2]};
  const double n = std::hypot(d[0], d[1], d[2]), flat = std::hypot(d[0], d[1]);
  if (flat > 1e-9 * n) out.rotation = math::from_axis_angle({-d[1] / flat, d[0] / flat, 0.0}, std::acos(std::clamp(d[2] / n, -1.0, 1.0)));  // z × d
  else if (d[2] < 0.0) out.rotation = math::from_axis_angle({1.0, 0.0, 0.0}, math::kPi);
  return out;
}

Points moved(const msgs::Transform& to_from, const Points& points) {
  Points out;
  out.reserve(points.size());
  for (const auto& p : points) {
    const auto q = math::apply(to_from, msgs::Vector3{p[0], p[1], p[2]});
    out.push_back({static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z)});
  }
  return out;
}

std::uint32_t crc(const std::uint8_t* data, std::size_t size) { return static_cast<std::uint32_t>(crc32(0L, data, static_cast<uInt>(size))); }

[[noreturn]] void broken(const i18n::Error& why) { throw i18n::Error(i18n::Both{std::string("keyframe_clouds: ") + why.what(), "keyframe_clouds: " + why.local()}); }

}  // namespace

std::vector<KeyframeCloud> split_keyframe_cloud(const msgs::PointCloud2& cloud, double min_range, double max_range, const std::function<bool(double, double, double)>& drop) {
  Points points, viewpoints;
  Colors colors;
  if (!read_cloud(cloud, points, colors)) return {};
  const bool colored = std::any_of(cloud.fields.begin(), cloud.fields.end(), [](const auto& f) { return f.name == "rgb"; });
  const bool viewed = read_viewpoints(cloud, viewpoints);
  std::map<std::array<float, 3>, KeyframeCloud> sensors;
  for (std::size_t n = 0; n < points.size(); ++n) {
    const auto at = viewed ? viewpoints[n] : std::array<float, 3>{0.0F, 0.0F, 0.0F};
    const double range = std::hypot(points[n][0] - at[0], points[n][1] - at[1], points[n][2] - at[2]);
    if (!std::isfinite(range) || range < std::max(1e-3, min_range) || (max_range > 0.0 && range > max_range)) continue;
    if (drop && drop(points[n][0], points[n][1], points[n][2])) continue;
    auto& sensor = sensors[at];
    sensor.points.push_back(points[n]), sensor.colors.push_back(colored ? colors[n] : std::array<std::uint8_t, 3>{0, 0, 0});
  }
  std::vector<KeyframeCloud> out;
  for (auto& [at, sensor] : sensors) {
    sensor.stamp = cloud.header.stamp;
    if (viewed || !thin_view(sensor)) {  // 합친 구름 · 몸통 좌표의 구름: 보는 쪽으로 돌려 본다. 그래도 화각에 안 들면 (360° 라이다) 솎지 않고 구름의 축 그대로
      KeyframeCloud turned = sensor;
      turned.map_from_sensor = looking_at(at, sensor.points);
      turned.points = moved(math::inverse(turned.map_from_sensor), sensor.points);
      if (thin_view(turned)) {
        sensor = std::move(turned);
      } else {
        sensor.map_from_sensor.translation = {at[0], at[1], at[2]};
        for (auto& p : sensor.points) p = {p[0] - at[0], p[1] - at[1], p[2] - at[2]};
      }
    }
    out.push_back(std::move(sensor));
  }
  return out;
}

PackedKeyframeCloud pack_keyframe_cloud(const KeyframeCloud& cloud) {
  const std::size_t n = cloud.points.size();
  if (cloud.colors.size() != n) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.keyframe_cloud_io.pack_keyframe_cloud_the_numbers");
  if (kBodyHead + n * kPointBytes > kMaxBody) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.keyframe_cloud_io.pack_keyframe_cloud_too_many", n);
  float far = 0.0F;
  for (const auto& p : cloud.points)
    for (const float v : p) far = std::max(far, std::abs(v));
  const float unit = std::max(1e-5F, far / 32000.0F);  // 4 m 까지면 0.13 mm
  net::RpcWriter raw;
  raw.f32(cloud.angle_step), raw.f32(unit), raw.u32(static_cast<std::uint32_t>(n));
  raw.data.resize(kBodyHead + n * kPointBytes);
  std::uint8_t* plane = raw.data.data() + kBodyHead;
  for (std::size_t k = 0; k < 3; ++k, plane += 2 * n) {
    std::uint16_t before = 0;
    for (std::size_t i = 0; i < n; ++i) {
      const auto value = static_cast<std::uint16_t>(static_cast<std::int16_t>(std::lround(cloud.points[i][k] / unit)));
      const auto step = static_cast<std::int16_t>(static_cast<std::uint16_t>(value - before));
      const auto folded = static_cast<std::uint16_t>(step < 0 ? -2 * step - 1 : 2 * step);  // 작은 음수도 작은 수로 (zigzag)
      plane[i] = static_cast<std::uint8_t>(folded & 255U), plane[n + i] = static_cast<std::uint8_t>(folded >> 8U);
      before = value;
    }
  }
  for (std::size_t k = 0; k < 3; ++k, plane += n)
    for (std::size_t i = 0; i < n; ++i) plane[i] = static_cast<std::uint8_t>(cloud.colors[i][k] - (i > 0 ? cloud.colors[i - 1][k] : 0));

  std::vector<std::uint8_t> body(ZSTD_compressBound(raw.data.size()));
  const std::unique_ptr<ZSTD_CCtx, decltype(&ZSTD_freeCCtx)> context(ZSTD_createCCtx(), &ZSTD_freeCCtx);
  ZSTD_CCtx_setParameter(context.get(), ZSTD_c_compressionLevel, 1);
  ZSTD_CCtx_setParameter(context.get(), ZSTD_c_checksumFlag, 1);
  const std::size_t size = ZSTD_compress2(context.get(), body.data(), body.size(), raw.data.data(), raw.data.size());
  if (ZSTD_isError(size)) throw std::runtime_error(std::string("pack_keyframe_cloud: ") + ZSTD_getErrorName(size));
  body.resize(size), body.shrink_to_fit();
  return {cloud.stamp, cloud.map_from_sensor, std::make_shared<const std::vector<std::uint8_t>>(std::move(body))};
}

KeyframeCloud unpack_keyframe_cloud(const PackedKeyframeCloud& cloud) {
  KeyframeCloud out;
  out.stamp = cloud.stamp, out.map_from_sensor = cloud.map_from_sensor;
  const unsigned long long size = ZSTD_getFrameContentSize(cloud.body->data(), cloud.body->size());  // 모름 · 오류는 아주 큰 수다
  if (size < kBodyHead || size > kMaxBody) broken(i18n::Error("srf-engine.keyframe_cloud_io.the_body_has_a_wrong"));
  std::vector<std::uint8_t> raw(static_cast<std::size_t>(size));
  if (ZSTD_decompress(raw.data(), raw.size(), cloud.body->data(), cloud.body->size()) != size) broken(i18n::Error("srf-engine.keyframe_cloud_io.the_body_is_damaged"));  // 체크섬도 여기서 본다
  net::RpcReader b(raw.data(), kBodyHead);
  out.angle_step = b.f32();
  const float unit = b.f32();
  const std::size_t n = b.u32();
  if (raw.size() != kBodyHead + n * kPointBytes || !(out.angle_step >= 0.0F && out.angle_step < 10.0F) || !(unit > 0.0F && unit < 1.0F)) broken(i18n::Error("srf-engine.keyframe_cloud_io.the_body_has_a_wrong_2"));
  out.points.resize(n), out.colors.resize(n);
  const std::uint8_t* plane = raw.data() + kBodyHead;
  for (std::size_t k = 0; k < 3; ++k, plane += 2 * n) {
    std::uint16_t value = 0;
    for (std::size_t i = 0; i < n; ++i) {
      const unsigned folded = plane[i] | static_cast<unsigned>(plane[n + i]) << 8U;
      value = static_cast<std::uint16_t>(value + (folded & 1U ? ~(folded >> 1U) : folded >> 1U));
      out.points[i][k] = static_cast<float>(static_cast<std::int16_t>(value)) * unit;
    }
  }
  for (std::size_t k = 0; k < 3; ++k, plane += n)
    for (std::size_t i = 0; i < n; ++i) out.colors[i][k] = static_cast<std::uint8_t>(plane[i] + (i > 0 ? out.colors[i - 1][k] : 0));
  return out;
}

bool write_keyframe_clouds(const std::string& path, const std::vector<PackedKeyframeCloud>& clouds) {
  const std::string temp = path + ".tmp";
  bool written = false;
  {
    std::ofstream out(temp, std::ios::binary | std::ios::trunc);
    const auto put = [&out](const std::vector<std::uint8_t>& bytes) { out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size())); };
    net::RpcWriter head;
    head.bytes(reinterpret_cast<const std::uint8_t*>(kMagic), 8), head.u32(kVersion), head.u32(static_cast<std::uint32_t>(clouds.size()));
    put(head.data);
    for (const auto& cloud : clouds) {
      net::RpcWriter shot;
      const auto& t = cloud.map_from_sensor;
      for (const double v : {cloud.stamp, t.translation.x, t.translation.y, t.translation.z, t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w}) shot.f64(v);
      shot.u32(static_cast<std::uint32_t>(cloud.body->size()));
      shot.u32(crc(shot.data.data(), kPoseHead));
      put(shot.data), put(*cloud.body);
    }
    out.close();
    written = !out.fail();
  }
  if (written && std::rename(temp.c_str(), path.c_str()) == 0) return true;
  std::remove(temp.c_str());
  return false;
}

void KeyframeCloudReader::feed(const std::uint8_t* data, std::size_t size) {
  buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(at_)), at_ = 0;
  buffer_.insert(buffer_.end(), data, data + size);
}

std::optional<KeyframeCloud> KeyframeCloudReader::next() {
  if (!headed_) {
    if (buffer_.size() < kFileHead) return std::nullopt;
    if (std::memcmp(buffer_.data(), kMagic, 8) != 0) broken(i18n::Error("srf-engine.keyframe_cloud_io.not_a_file_of_this"));
    net::RpcReader head(buffer_.data() + 8, 8);
    if (const auto version = head.u32(); version != kVersion) broken(i18n::Error("srf-engine.keyframe_cloud_io.version_is_unknown_known", version, kVersion));
    total_ = head.u32(), headed_ = true, at_ = kFileHead;
  }
  if (read_ == total_ || buffer_.size() - at_ < kShotHead) return std::nullopt;
  const std::uint8_t* shot = buffer_.data() + at_;
  net::RpcReader r(shot, kShotHead);
  double v[8];
  r.f64s(v, 8);
  const std::size_t packed = r.u32();
  if (r.u32() != crc(shot, kPoseHead)) broken(i18n::Error("srf-engine.keyframe_cloud_io.the_head_of_shot_is", static_cast<std::size_t>(read_)));
  const double norm = std::sqrt(v[4] * v[4] + v[5] * v[5] + v[6] * v[6] + v[7] * v[7]);
  if (!std::all_of(v, v + 8, [](double x) { return std::isfinite(x); }) || std::abs(norm - 1.0) > 0.01 || packed > kMaxBody) broken(i18n::Error("srf-engine.keyframe_cloud_io.the_pose_or_size_of", static_cast<std::size_t>(read_)));
  const msgs::Transform pose{{v[1], v[2], v[3]}, {v[4], v[5], v[6], v[7]}};
  if (buffer_.size() - at_ - kShotHead < packed) return std::nullopt;

  KeyframeCloud out = unpack_keyframe_cloud({v[0], pose, std::make_shared<const std::vector<std::uint8_t>>(shot + kShotHead, shot + kShotHead + packed)});
  at_ += kShotHead + packed, ++read_;
  return out;
}

bool read_keyframe_clouds(const std::string& path, const std::function<bool(KeyframeCloud&&, std::size_t total)>& each) {
  std::ifstream in(path, std::ios::binary);
  if (!in) broken(i18n::Error("srf-engine.keyframe_cloud_io.cannot_open", path.c_str()));
  KeyframeCloudReader reader;
  std::vector<char> part(std::size_t{1} << 20);
  while (in) {
    in.read(part.data(), static_cast<std::streamsize>(part.size()));
    reader.feed(reinterpret_cast<const std::uint8_t*>(part.data()), static_cast<std::size_t>(in.gcount()));
    while (auto cloud = reader.next())
      if (!each(std::move(*cloud), reader.total())) return false;
  }
  if (!reader.done()) broken(i18n::Error("srf-engine.keyframe_cloud_io.the_file_ends_too_early", path.c_str()));
  return true;
}

}  // namespace srf_engine
