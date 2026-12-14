#include "srf_engine/nodes/map/map_marker.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "srf_engine/qos.hpp"
#include "srf_engine/tf/math.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/util/strings.hpp"
#include "srf_engine/util/yaml.hpp"

namespace srf_engine::nodes {

namespace {

// YAML 스칼라 → 문자열 (properties 값, 이름). 숫자는 쓴 그대로에 가깝게.
std::string scalar_text(const Json& value) {
  if (value.is_string()) return value.as_string();
  if (value.is_bool()) return value.as_bool() ? "true" : "false";
  if (value.is_number()) {
    std::ostringstream out;
    out << std::setprecision(15) << value.as_double();
    return out.str();
  }
  if (value.is_null()) return {};
  throw std::runtime_error("문자열·숫자가 와야 한다: " + value.dump());
}

std::vector<double> numbers(const Json& value, std::size_t min_size) {
  if (!value.is_array()) throw std::runtime_error("[숫자, ...] 가 와야 한다: " + value.dump());
  std::vector<double> out;
  for (const auto& item : value.as_array()) {
    if (!item.is_number()) throw std::runtime_error("숫자가 와야 한다: " + item.dump());
    out.push_back(item.as_double());
  }
  if (out.size() < min_size) throw std::runtime_error("숫자가 " + std::to_string(min_size) + "개 이상이어야 한다: " + value.dump());
  return out;
}

std::vector<msgs::KeyValue> properties_from(const Json& value) {
  if (!value.is_object()) throw std::runtime_error("properties 는 {키: 값, ...} 이다: " + value.dump());
  std::vector<msgs::KeyValue> out;
  for (const auto& [key, item] : value.as_object()) out.push_back({key, scalar_text(item)});
  return out;
}

bool needs_quotes(const std::string& s) {
  return s.empty() || s.find_first_of(":,[]{}#\"'\n") != std::string::npos || s.front() == ' ' || s.back() == ' ';
}

std::string quoted(const std::string& s) {
  if (!needs_quotes(s)) return s;
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    out += c == '\n' ? ' ' : c;
  }
  return out + "\"";
}

std::string num(double v) {
  std::ostringstream out;
  out.precision(10);
  out << v;
  return out.str();
}

std::string properties_to(const std::vector<msgs::KeyValue>& properties) {
  std::string out = "{";
  for (std::size_t i = 0; i < properties.size(); ++i) {
    out += (i ? ", " : "") + quoted(properties[i].key) + ": " + quoted(properties[i].value);
  }
  return out + "}";
}

}  // namespace

// ---- 도우미 ----

std::optional<std::string> marker_property(const std::vector<msgs::KeyValue>& properties, const std::string& key) {
  for (const auto& kv : properties) {
    if (kv.key == key) return kv.value;
  }
  return std::nullopt;
}

std::optional<double> marker_property_number(const std::vector<msgs::KeyValue>& properties, const std::string& key) {
  const auto value = marker_property(properties, key);
  if (!value) return std::nullopt;
  try {
    return std::stod(*value);
  } catch (...) {
    return std::nullopt;
  }
}

namespace {

bool polygon_contains(const std::vector<msgs::Point>& p, double x, double y) {
  if (p.size() < 3) return false;
  bool inside = false;  // 짝홀 규칙
  for (std::size_t i = 0, j = p.size() - 1; i < p.size(); j = i++) {
    if (((p[i].y > y) != (p[j].y > y)) && (x < (p[j].x - p[i].x) * (y - p[i].y) / (p[j].y - p[i].y) + p[i].x)) {
      inside = !inside;
    }
  }
  return inside;
}

// 점을 구역 중심 기준(회전 반영) 좌표로
msgs::Vector3 to_local(const msgs::Pose& center, double x, double y, double z) {
  msgs::Transform t;
  t.translation = {center.position.x, center.position.y, center.position.z};
  t.rotation = center.orientation;
  return srf_engine::tfmath::apply(srf_engine::tfmath::inverse(t), msgs::Vector3{x, y, z});
}

}  // namespace

bool zone_contains(const msgs::MapZone& zone, double x, double y, std::optional<double> z) {
  if (zone.shape == "box") {
    if (!z) return polygon_contains(zone_footprint(zone), x, y);
    const auto l = to_local(zone.pose, x, y, *z);
    return std::abs(l.x) <= zone.size.x / 2 && std::abs(l.y) <= zone.size.y / 2 && std::abs(l.z) <= zone.size.z / 2;
  }
  if (zone.shape == "sphere") {
    const auto& c = zone.pose.position;
    const double r = zone.size.x;
    const double dz = z ? *z - c.z : 0.0;
    return (x - c.x) * (x - c.x) + (y - c.y) * (y - c.y) + dz * dz <= r * r;
  }
  if (zone.shape == "path") return false;  // 길은 선이라 안쪽이 없다
  if (z && (zone.min_z != 0.0 || zone.max_z != 0.0) && (*z < zone.min_z || *z > zone.max_z)) return false;
  return polygon_contains(zone.polygon, x, y);
}

std::vector<msgs::Point> zone_footprint(const msgs::MapZone& zone) {
  if (zone.shape == "polygon") return zone.polygon;
  if (zone.shape == "path") return {};  // 넓이 없음 (costmap keepout 등에 안 쓴다)
  std::vector<msgs::Point> out;
  msgs::Transform t;
  t.translation = {zone.pose.position.x, zone.pose.position.y, zone.pose.position.z};
  t.rotation = zone.pose.orientation;
  if (zone.shape == "box") {
    // 여덟 꼭짓점을 바닥에 비춘 볼록 껍질 (기운 상자도 맞게)
    std::vector<msgs::Point> corners;
    for (const int sx : {-1, 1})
      for (const int sy : {-1, 1})
        for (const int sz : {-1, 1}) {
          const auto w = srf_engine::tfmath::apply(t, msgs::Vector3{sx * zone.size.x / 2, sy * zone.size.y / 2, sz * zone.size.z / 2});
          corners.push_back({w.x, w.y, 0.0});
        }
    std::sort(corners.begin(), corners.end(), [](const auto& a, const auto& b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    const auto cross = [](const msgs::Point& o, const msgs::Point& a, const msgs::Point& b) {
      return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    };
    std::vector<msgs::Point> hull;  // 단조 사슬
    for (int pass = 0; pass < 2; ++pass) {
      const std::size_t start = hull.size();
      for (const auto& p : corners) {
        while (hull.size() >= start + 2 && cross(hull[hull.size() - 2], hull.back(), p) <= 0) hull.pop_back();
        hull.push_back(p);
      }
      hull.pop_back();
      std::reverse(corners.begin(), corners.end());
    }
    return hull;
  }
  if (zone.shape == "sphere") {
    for (int i = 0; i < 24; ++i) {
      const double a = 2 * 3.14159265358979323846 * i / 24;
      out.push_back({zone.pose.position.x + zone.size.x * std::cos(a), zone.pose.position.y + zone.size.x * std::sin(a), 0.0});
    }
  }
  return out;
}

std::vector<const msgs::MapZone*> zones_at(const msgs::MapMarkers& markers, double x, double y,
                                           const std::string& kind) {
  std::vector<const msgs::MapZone*> out;
  for (const auto& zone : markers.zones) {
    if ((kind.empty() || zone.kind == kind) && zone_contains(zone, x, y)) out.push_back(&zone);
  }
  return out;
}

const msgs::MapMarker* find_marker(const msgs::MapMarkers& markers, const std::string& name) {
  for (const auto& marker : markers.markers) {
    if (marker.name == name) return &marker;
  }
  return nullptr;
}

const msgs::MapZone* find_zone(const msgs::MapMarkers& markers, const std::string& name) {
  for (const auto& zone : markers.zones) {
    if (zone.name == name) return &zone;
  }
  return nullptr;
}

std::optional<double> speed_limit_at(const msgs::MapMarkers& markers, double x, double y) {
  std::optional<double> limit;
  for (const auto* zone : zones_at(markers, x, y, "speed")) {
    if (const auto v = marker_property_number(zone->properties, "speed_limit"); v && *v >= 0.0) {
      limit = limit ? std::min(*limit, *v) : *v;
    }
  }
  return limit;
}

// ---- 파일 (YAML 부분집합: 이 파일 형식만) ----

std::string markers_to_yaml(const msgs::MapMarkers& markers) {
  std::ostringstream out;
  out << "# srf map markers (map_marker). 단위: m, rad. 자세 = position + orientation[x,y,z,w]\n";
  out << "markers:\n";
  for (const auto& m : markers.markers) {
    if (!m.persistent) continue;
    const auto& p = m.pose.position;
    const auto& q = m.pose.orientation;
    out << "  - name: " << quoted(m.name) << "\n"
        << "    kind: " << quoted(m.kind) << "\n"
        << "    frame_id: " << quoted(m.frame_id) << "\n"
        << (m.owner.empty() ? "" : "    owner: " + quoted(m.owner) + "\n")
        << "    position: [" << num(p.x) << ", " << num(p.y) << ", " << num(p.z) << "]\n"
        << "    orientation: [" << num(q.x) << ", " << num(q.y) << ", " << num(q.z) << ", " << num(q.w) << "]\n";
    if (m.scale.x != 0.0 || m.scale.y != 0.0 || m.scale.z != 0.0) {
      out << "    scale: [" << num(m.scale.x) << ", " << num(m.scale.y) << ", " << num(m.scale.z) << "]\n";
    }
    if (!m.properties.empty()) out << "    properties: " << properties_to(m.properties) << "\n";
  }
  out << "zones:\n";
  for (const auto& z : markers.zones) {
    if (!z.persistent) continue;
    out << "  - name: " << quoted(z.name) << "\n"
        << "    kind: " << quoted(z.kind) << "\n"
        << "    frame_id: " << quoted(z.frame_id) << "\n"
        << (z.owner.empty() ? "" : "    owner: " + quoted(z.owner) + "\n")
        << "    shape: " << quoted(z.shape) << "\n";
    if (z.shape == "polygon" || z.shape == "path") {
      out << "    polygon: [";
      for (std::size_t i = 0; i < z.polygon.size(); ++i) {
        out << (i ? ", " : "") << "[" << num(z.polygon[i].x) << ", " << num(z.polygon[i].y) << "]";
      }
      out << "]\n";
      if (z.min_z != 0.0 || z.max_z != 0.0) out << "    z: [" << num(z.min_z) << ", " << num(z.max_z) << "]\n";
    } else {
      const auto& p = z.pose.position;
      const auto& q = z.pose.orientation;
      out << "    position: [" << num(p.x) << ", " << num(p.y) << ", " << num(p.z) << "]\n"
          << "    orientation: [" << num(q.x) << ", " << num(q.y) << ", " << num(q.z) << ", " << num(q.w) << "]\n"
          << "    size: [" << num(z.size.x) << ", " << num(z.size.y) << ", " << num(z.size.z) << "]\n";
    }
    if (!z.properties.empty()) out << "    properties: " << properties_to(z.properties) << "\n";
  }
  return out.str();
}

msgs::MapMarkers markers_from_yaml(const std::string& text) {
  const Json doc = srf_engine::yaml::parse(text);  // 문법 오류는 srf_engine::yaml::Error (줄 번호)
  msgs::MapMarkers result;
  if (doc.is_null()) return result;
  if (!doc.is_object()) throw std::runtime_error("markers.yaml: 최상위는 markers / zones 맵이다");
  for (const auto& [key, value] : doc.as_object()) {
    if (key != "markers" && key != "zones") throw std::runtime_error("markers.yaml: 알 수 없는 최상위 키: " + key);
    if (!value.is_null() && !value.is_array()) throw std::runtime_error("markers.yaml: " + key + " 는 목록(- ...)이다");
  }
  const auto items = [&](const char* section) {
    static const Json::Array kEmpty;
    return doc.contains(section) && doc[section].is_array() ? doc[section].as_array() : kEmpty;
  };
  std::size_t index = 0;
  for (const auto& item : items("markers")) {
    ++index;
    try {
      if (!item.is_object()) throw std::runtime_error("항목은 - name: ... 맵이다");
      msgs::MapMarker marker;
      marker.pose.orientation.w = 1.0;
      for (const auto& [key, value] : item.as_object()) {
        if (key == "name") marker.name = scalar_text(value);
        else if (key == "kind") marker.kind = scalar_text(value);
        else if (key == "frame_id") marker.frame_id = scalar_text(value);
        else if (key == "owner") marker.owner = scalar_text(value);
        else if (key == "position") {
          const auto v = numbers(value, 2);
          marker.pose.position = {v[0], v[1], v.size() > 2 ? v[2] : 0.0};
        } else if (key == "orientation") {
          const auto v = numbers(value, 4);
          marker.pose.orientation = {v[0], v[1], v[2], v[3]};
        } else if (key == "yaw") {
          if (!value.is_number()) throw std::runtime_error("yaw 는 숫자다");
          marker.pose.orientation = srf_engine::tfmath::from_yaw(value.as_double());
        } else if (key == "scale") {
          const auto v = numbers(value, 2);
          marker.scale = {v[0], v[1], v.size() > 2 ? v[2] : 0.0};
        } else if (key == "properties") marker.properties = properties_from(value);
        else throw std::runtime_error("마커에 모르는 키: " + key);
      }
      result.markers.push_back(std::move(marker));
    } catch (const std::exception& error) {
      throw std::runtime_error("markers.yaml markers " + std::to_string(index) + "번째 항목: " + error.what());
    }
  }
  index = 0;
  for (const auto& item : items("zones")) {
    ++index;
    try {
      if (!item.is_object()) throw std::runtime_error("항목은 - name: ... 맵이다");
      msgs::MapZone zone;
      zone.pose.orientation.w = 1.0;
      for (const auto& [key, value] : item.as_object()) {
        if (key == "name") zone.name = scalar_text(value);
        else if (key == "kind") zone.kind = scalar_text(value);
        else if (key == "frame_id") zone.frame_id = scalar_text(value);
        else if (key == "owner") zone.owner = scalar_text(value);
        else if (key == "polygon") {
          if (!value.is_array()) throw std::runtime_error("polygon 은 [[x, y], ...] 이다");
          for (const auto& point : value.as_array()) {
            const auto v = numbers(point, 2);
            zone.polygon.push_back({v[0], v[1], 0.0});
          }
        } else if (key == "z") {
          const auto v = numbers(value, 2);
          zone.min_z = v[0];
          zone.max_z = v[1];
        } else if (key == "shape") {
          zone.shape = scalar_text(value);
          if (zone.shape != "polygon" && zone.shape != "box" && zone.shape != "sphere" && zone.shape != "path") {
            throw std::runtime_error("shape은 polygon | box | sphere | path: " + zone.shape);
          }
        } else if (key == "position") {
          const auto v = numbers(value, 2);
          zone.pose.position = {v[0], v[1], v.size() > 2 ? v[2] : 0.0};
        } else if (key == "orientation") {
          const auto v = numbers(value, 4);
          zone.pose.orientation = {v[0], v[1], v[2], v[3]};
        } else if (key == "yaw") {
          if (!value.is_number()) throw std::runtime_error("yaw 는 숫자다");
          zone.pose.orientation = srf_engine::tfmath::from_yaw(value.as_double());
        } else if (key == "size") {
          const auto v = numbers(value, 1);
          zone.size = {v[0], v.size() > 1 ? v[1] : 0.0, v.size() > 2 ? v[2] : 0.0};
        } else if (key == "properties") zone.properties = properties_from(value);
        else throw std::runtime_error("구역에 모르는 키: " + key);
      }
      result.zones.push_back(std::move(zone));
    } catch (const std::exception& error) {
      throw std::runtime_error("markers.yaml zones " + std::to_string(index) + "번째 항목: " + error.what());
    }
  }
  return result;
}

msgs::MapMarkers load_markers(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("열 수 없다: " + path);
  std::stringstream text;
  text << file.rdbuf();
  return markers_from_yaml(text.str());
}

void save_markers(const msgs::MapMarkers& markers, const std::string& path) {
  const std::filesystem::path target(path);
  if (target.has_parent_path()) std::filesystem::create_directories(target.parent_path());
  const auto temp = target.string() + ".tmp";
  {
    std::ofstream file(temp);
    if (!file) throw std::runtime_error("쓸 수 없다: " + path);
    file << markers_to_yaml(markers);
  }
  std::filesystem::rename(temp, target);  // 쓰다 끊겨도 원본이 깨지지 않게
}

// ---- 노드 ----

MapMarker::MapMarker(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      file_(declare_parameter<std::string>("file", std::string(""))),
      topic_name_(declare_parameter<std::string>("topic_name", std::string("map_markers"))),
      frame_id_(declare_parameter<std::string>("frame_id", std::string("map"))),
      autosave_(declare_parameter<bool>("autosave", true)) {
  if (!file_.value().empty()) {
    current_file_ = file_.value();
    if (std::filesystem::exists(current_file_)) {
      markers_ = load_markers(current_file_);
      logger().info("마커 %zu개 · 구역 %zu개 (%s)", markers_.markers.size(), markers_.zones.size(), current_file_.c_str());
    }
  }
  const std::string base = this->name();
  create_service<msgs::MapMarkers, msgs::Bool>(base + "/upsert", [this](const msgs::MapMarkers& request) {
    upsert(request);
    return msgs::Bool{true};
  });
  create_service<msgs::String, msgs::Bool>(base + "/remove", [this](const msgs::String& request) {
    std::vector<std::string> names;
    std::string name;
    std::istringstream stream(request.data);
    while (std::getline(stream, name, ',')) {
      std::istringstream inner(name);
      for (std::string part; std::getline(inner, part);) {
        if (!srf_engine::strings::trim(part).empty()) names.push_back(srf_engine::strings::trim(part));
      }
    }
    return msgs::Bool{remove(names)};
  });
  create_service<msgs::MapMarkers, msgs::Bool>(base + "/set", [this](const msgs::MapMarkers& request) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      markers_ = msgs::MapMarkers{};
      expires_.clear();
    }
    upsert(request);
    autosave();  // 비운 것도 파일에 (upsert는 persistent가 없으면 저장하지 않으므로)
    return msgs::Bool{true};
  });
  create_service<msgs::Empty, msgs::Empty>(base + "/clear", [this](const msgs::Empty&) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      markers_ = msgs::MapMarkers{};
      expires_.clear();
      current_file_.clear();
    }
    publish();
    return msgs::Empty{};
  });
  create_service<msgs::String, msgs::Bool>(base + "/load", [this](const msgs::String& request) {
    try {
      msgs::MapMarkers loaded = std::filesystem::exists(request.data) ? load_markers(request.data) : msgs::MapMarkers{};
      {
        std::lock_guard<std::mutex> lock(mutex_);
        markers_ = std::move(loaded);
        expires_.clear();
        current_file_ = request.data;
      }
      publish();
      logger().info("마커 불러옴: %s", request.data.c_str());
      return msgs::Bool{true};
    } catch (const std::exception& error) {
      logger().error("마커 불러오기 실패: %s", error.what());
      return msgs::Bool{false};
    }
  });
  create_service<msgs::String, msgs::Bool>(base + "/save", [this](const msgs::String& request) {
    std::string path;
    msgs::MapMarkers copy;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      path = request.data.empty() ? current_file_ : request.data;
      copy = markers_;
    }
    if (path.empty()) {
      logger().warn("마커 저장: 파일이 없다 (지도를 먼저 불러오거나 경로를 준다)");
      return msgs::Bool{false};
    }
    try {
      save_markers(copy, path);
      std::lock_guard<std::mutex> lock(mutex_);
      current_file_ = path;
      return msgs::Bool{true};
    } catch (const std::exception& error) {
      logger().error("마커 저장 실패: %s", error.what());
      return msgs::Bool{false};
    }
  });
  create_timer(0.5, [this] { expire(); });
  publish();
}

msgs::MapMarkers MapMarker::markers() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return markers_;
}

MapMarker::~MapMarker() {
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
}

void MapMarker::upsert(const msgs::MapMarkers& incoming) {
  const bool persistent =
      std::any_of(incoming.markers.begin(), incoming.markers.end(), [](const auto& m) { return m.persistent; }) ||
      std::any_of(incoming.zones.begin(), incoming.zones.end(), [](const auto& z) { return z.persistent; });
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double t = now();
    for (const auto& m : incoming.markers) {
      auto found = std::find_if(markers_.markers.begin(), markers_.markers.end(),
                                [&](const msgs::MapMarker& e) { return e.name == m.name; });
      if (found != markers_.markers.end()) *found = m;
      else markers_.markers.push_back(m);
      if (m.lifetime > 0.0) expires_["m:" + m.name] = t + m.lifetime;
      else expires_.erase("m:" + m.name);
    }
    for (const auto& z : incoming.zones) {
      auto found = std::find_if(markers_.zones.begin(), markers_.zones.end(),
                                [&](const msgs::MapZone& e) { return e.name == z.name; });
      if (found != markers_.zones.end()) *found = z;
      else markers_.zones.push_back(z);
      if (z.lifetime > 0.0) expires_["z:" + z.name] = t + z.lifetime;
      else expires_.erase("z:" + z.name);
    }
  }
  publish();
  if (persistent) {
    autosave();
  }
}

void MapMarker::autosave() {
  if (!autosave_.value()) {
    return;
  }
  std::lock_guard<std::mutex> save_lock(save_mutex_);  // 스냅샷도 이 안에서 떠야 늦게 온 저장이 항상 최신이다
  std::string path;
  msgs::MapMarkers copy;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    path = current_file_;
    copy = markers_;
  }
  if (path.empty()) {
    return;  // 지도를 아직 불러오지 않았다 (지도를 저장하면 그때 같이 저장된다)
  }
  try {
    save_markers(copy, path);
  } catch (const std::exception& error) {
    logger().error("마커 자동 저장 실패: %s", error.what());
  }
}

bool MapMarker::remove(const std::vector<std::string>& names) {
  bool removed = false;
  bool persistent = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& name : names) {
      for (const auto& m : markers_.markers) persistent = persistent || (m.name == name && m.persistent);
      for (const auto& z : markers_.zones) persistent = persistent || (z.name == name && z.persistent);
      const auto before = markers_.markers.size() + markers_.zones.size();
      std::erase_if(markers_.markers, [&](const msgs::MapMarker& m) { return m.name == name; });
      std::erase_if(markers_.zones, [&](const msgs::MapZone& z) { return z.name == name; });
      removed = removed || before != markers_.markers.size() + markers_.zones.size();
      expires_.erase("m:" + name);
      expires_.erase("z:" + name);
    }
  }
  if (removed) publish();
  if (removed && persistent) autosave();
  return removed;
}

void MapMarker::expire() {
  std::vector<std::string> names;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double t = now();
    for (const auto& [key, when] : expires_) {
      if (when <= t) names.push_back(key.substr(2));
    }
  }
  if (!names.empty()) remove(names);
}

void MapMarker::publish() {
  msgs::MapMarkers copy;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    copy = markers_;
  }
  copy.header = msgs::Header{now(), frame_id_.value()};
  Node::publish(topic_name_.value(), std::move(copy), QOS_LATCHED);
}

}  // namespace srf_engine::nodes
