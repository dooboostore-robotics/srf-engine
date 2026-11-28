#include "srf/nodes/map/map_marker.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "srf/qos.hpp"
#include "srf/tf/math.hpp"

namespace srf::nodes {

namespace {

std::string trim(std::string s) {
  const auto not_space = [](unsigned char c) { return !std::isspace(c); };
  s.erase(s.begin(), std::find_if(s.begin(), s.end(), not_space));
  s.erase(std::find_if(s.rbegin(), s.rend(), not_space).base(), s.end());
  return s;
}

std::string unquote(std::string s) {
  s = trim(std::move(s));
  if (s.size() >= 2 && ((s.front() == '"' && s.back() == '"') || (s.front() == '\'' && s.back() == '\''))) {
    std::string out;
    for (std::size_t i = 1; i + 1 < s.size(); ++i) {
      if (s[i] == '\\' && i + 2 < s.size()) {
        ++i;
      }
      out += s[i];
    }
    return out;
  }
  return s;
}

// 쉼표로 나눈다 (따옴표·괄호 안의 쉼표는 무시).
std::vector<std::string> split_top(const std::string& s) {
  std::vector<std::string> out;
  std::string cur;
  int depth = 0;
  char quote = 0;
  for (const char c : s) {
    if (quote != 0) {
      cur += c;
      if (c == quote) quote = 0;
      continue;
    }
    if (c == '"' || c == '\'') {
      quote = c;
    } else if (c == '[' || c == '{') {
      ++depth;
    } else if (c == ']' || c == '}') {
      --depth;
    } else if (c == ',' && depth == 0) {
      out.push_back(trim(cur));
      cur.clear();
      continue;
    }
    cur += c;
  }
  if (!trim(cur).empty()) out.push_back(trim(cur));
  return out;
}

std::string strip_brackets(std::string s, char open, char close) {
  s = trim(std::move(s));
  if (s.size() >= 2 && s.front() == open && s.back() == close) {
    return s.substr(1, s.size() - 2);
  }
  throw std::runtime_error(std::string("'") + open + "...' 형식이 아니다: " + s);
}

std::vector<double> numbers(const std::string& s) {
  std::vector<double> out;
  for (const auto& part : split_top(strip_brackets(s, '[', ']'))) {
    out.push_back(std::stod(part));
  }
  return out;
}

std::vector<msgs::KeyValue> properties_from(const std::string& s) {
  std::vector<msgs::KeyValue> out;
  for (const auto& part : split_top(strip_brackets(s, '{', '}'))) {
    const auto colon = part.find(':');
    if (colon == std::string::npos) {
      throw std::runtime_error("properties 항목은 키: 값 이다: " + part);
    }
    out.push_back({unquote(part.substr(0, colon)), unquote(part.substr(colon + 1))});
  }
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
  return srf::tfmath::apply(srf::tfmath::inverse(t), msgs::Vector3{x, y, z});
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
  if (z && (zone.min_z != 0.0 || zone.max_z != 0.0) && (*z < zone.min_z || *z > zone.max_z)) return false;
  return polygon_contains(zone.polygon, x, y);
}

std::vector<msgs::Point> zone_footprint(const msgs::MapZone& zone) {
  if (zone.shape == "polygon") return zone.polygon;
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
          const auto w = srf::tfmath::apply(t, msgs::Vector3{sx * zone.size.x / 2, sy * zone.size.y / 2, sz * zone.size.z / 2});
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
        << "    shape: " << quoted(z.shape) << "\n";
    if (z.shape == "polygon") {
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
  msgs::MapMarkers result;
  enum class Section { None, Markers, Zones } section = Section::None;
  msgs::MapMarker* marker = nullptr;
  msgs::MapZone* zone = nullptr;
  std::istringstream lines(text);
  std::string line;
  int number = 0;
  while (std::getline(lines, line)) {
    ++number;
    std::string body = line;
    if (const auto hash = body.find(" #"); hash != std::string::npos) body = body.substr(0, hash);
    if (trim(body).empty() || trim(body)[0] == '#') continue;
    try {
      if (body[0] != ' ' && body[0] != '-') {  // 최상위 키
        const std::string key = trim(body.substr(0, body.find(':')));
        section = key == "markers" ? Section::Markers : key == "zones" ? Section::Zones : Section::None;
        if (section == Section::None) throw std::runtime_error("알 수 없는 최상위 키: " + key);
        continue;
      }
      std::string item = trim(body);
      if (item.rfind("- ", 0) == 0) {  // 새 항목
        item = trim(item.substr(2));
        if (section == Section::Markers) {
          result.markers.emplace_back();
          marker = &result.markers.back();
          marker->pose.orientation.w = 1.0;
          zone = nullptr;
        } else if (section == Section::Zones) {
          result.zones.emplace_back();
          zone = &result.zones.back();
          zone->pose.orientation.w = 1.0;
          marker = nullptr;
        }
      }
      const auto colon = item.find(':');
      if (colon == std::string::npos) throw std::runtime_error("키: 값 형식이 아니다");
      const std::string key = trim(item.substr(0, colon));
      const std::string value = trim(item.substr(colon + 1));
      if (marker != nullptr) {
        if (key == "name") marker->name = unquote(value);
        else if (key == "kind") marker->kind = unquote(value);
        else if (key == "frame_id") marker->frame_id = unquote(value);
        else if (key == "position") {
          const auto v = numbers(value);
          marker->pose.position = {v.at(0), v.at(1), v.size() > 2 ? v[2] : 0.0};
        } else if (key == "orientation") {
          const auto v = numbers(value);
          marker->pose.orientation = {v.at(0), v.at(1), v.at(2), v.at(3)};
        } else if (key == "yaw") {
          marker->pose.orientation = srf::tfmath::from_yaw(std::stod(value));
        } else if (key == "scale") {
          const auto v = numbers(value);
          marker->scale = {v.at(0), v.at(1), v.size() > 2 ? v[2] : 0.0};
        } else if (key == "properties") marker->properties = properties_from(value);
        else throw std::runtime_error("마커에 모르는 키: " + key);
      } else if (zone != nullptr) {
        if (key == "name") zone->name = unquote(value);
        else if (key == "kind") zone->kind = unquote(value);
        else if (key == "frame_id") zone->frame_id = unquote(value);
        else if (key == "polygon") {
          for (const auto& point : split_top(strip_brackets(value, '[', ']'))) {
            const auto v = numbers(point);
            zone->polygon.push_back({v.at(0), v.at(1), 0.0});
          }
        } else if (key == "z") {
          const auto v = numbers(value);
          zone->min_z = v.at(0);
          zone->max_z = v.at(1);
        } else if (key == "shape") {
          zone->shape = unquote(value);
          if (zone->shape != "polygon" && zone->shape != "box" && zone->shape != "sphere") {
            throw std::runtime_error("shape은 polygon | box | sphere: " + zone->shape);
          }
        } else if (key == "position") {
          const auto v = numbers(value);
          zone->pose.position = {v.at(0), v.at(1), v.size() > 2 ? v[2] : 0.0};
        } else if (key == "orientation") {
          const auto v = numbers(value);
          zone->pose.orientation = {v.at(0), v.at(1), v.at(2), v.at(3)};
        } else if (key == "yaw") {
          zone->pose.orientation = srf::tfmath::from_yaw(std::stod(value));
        } else if (key == "size") {
          const auto v = numbers(value);
          zone->size = {v.at(0), v.size() > 1 ? v[1] : 0.0, v.size() > 2 ? v[2] : 0.0};
        } else if (key == "properties") zone->properties = properties_from(value);
        else throw std::runtime_error("구역에 모르는 키: " + key);
      } else {
        throw std::runtime_error("항목(- name: ...) 밖의 값");
      }
    } catch (const std::exception& error) {
      throw std::runtime_error("markers.yaml " + std::to_string(number) + "번째 줄: " + error.what());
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
        if (!trim(part).empty()) names.push_back(trim(part));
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

}  // namespace srf::nodes
