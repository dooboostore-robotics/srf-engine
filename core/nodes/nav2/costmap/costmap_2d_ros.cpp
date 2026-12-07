#include "srf/nodes/nav2/costmap/costmap_2d_ros.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

#include "srf/tf/math.hpp"
#include "srf/msgs/nav2_msgs.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/qos.hpp"

namespace srf::nodes::nav2 {

namespace {

bool valid_layer(const std::string& name) {
  return name == "static_layer" || name == "obstacle_layer" || name == "inflation_layer" ||
         name == "keepout_filter" || name == "speed_filter";
}

}  // namespace

Costmap2DROS::Costmap2DROS(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      global_frame_(declare_parameter<std::string>("global_frame", "map")),
      robot_base_frame_(declare_parameter<std::string>("robot_base_frame", "base_footprint")),
      plugins_(declare_parameter<std::vector<std::string>>(
          "plugins", {"static_layer", "inflation_layer"},
          [](const std::vector<std::string>& values) {
            return std::all_of(values.begin(), values.end(), valid_layer);
          })),
      robot_radius_(declare_parameter<double>("robot_radius", 0.1, [](double value) { return value > 0.0; })),
      footprint_(declare_parameter<std::string>("footprint", "[]",
                                                [](const std::string& value) {
                                                  return value.empty() || value == "[]" ||
                                                         make_footprint_from_string(value).has_value();
                                                })),
      inflation_radius_(declare_parameter<double>("inflation_radius", 0.55,
                                                  [](double value) { return value > 0.0; })),
      cost_scaling_factor_(declare_parameter<double>("cost_scaling_factor", 3.0,
                                                     [](double value) { return value > 0.0; })),
      track_unknown_space_(declare_parameter<bool>("track_unknown_space", true)),
      map_topic_(declare_parameter<std::string>("map_topic", "map")),
      rolling_window_(declare_parameter<bool>("rolling_window", false)),
      width_(declare_parameter<double>("width", 3.0, [](double value) { return value > 0.0; })),
      height_(declare_parameter<double>("height", 3.0, [](double value) { return value > 0.0; })),
      resolution_(declare_parameter<double>("resolution", 0.05, [](double value) { return value > 0.0; })),
      update_frequency_(declare_parameter<double>("update_frequency", 5.0,
                                                  [](double value) { return value > 0.0; })),
      scan_period_(declare_parameter<double>("scan_period", 0.0, [](double value) { return value >= 0.0; })),
      observation_sources_(declare_parameter<std::vector<std::string>>("observation_sources", {"scan"})),
      obstacle_max_range_(declare_parameter<double>("obstacle_max_range", 2.5,
                                                    [](double value) { return value > 0.0; })),
      raytrace_max_range_(declare_parameter<double>("raytrace_max_range", 3.0,
                                                   [](double value) { return value > 0.0; })),
      markers_topic_(declare_parameter<std::string>("markers_topic", "map_markers")),
      speed_limit_topic_(declare_parameter<std::string>("speed_limit_topic", "speed_limit")) {
  listener_ = std::make_unique<TransformListener>(buffer_, *this);
  // 서비스 <name>/set_publish (std_srvs/SetBool): 계획·회피는 이 costmap 을 계속 쓰므로 계산은 두고 발행만 켜고 끈다.
  // 끄면 빈 격자(0x0)를 한 번 내서 화면의 마지막 격자를 지우고 그 뒤로는 내지 않는다. 켜면 바로 현재 격자를 낸다.
  const std::string base = this->name();  // 생성자 인자 name 과 같은 이름이라 this-> 로
  create_service<msgs::SetBoolRequest, msgs::SetBoolResponse>(base + "/set_publish", [this, base](const msgs::SetBoolRequest& request) {
    publish_enabled_.store(request.data);
    if (request.data) {
      publish_costmap();
    } else {
      msgs::OccupancyGrid empty;
      empty.header = msgs::Header{now(), global_frame_.value()};
      publish(base + "/costmap", std::move(empty), QOS_LATCHED);
    }
    return msgs::SetBoolResponse{true, request.data ? "publishing" : "not publishing"};
  });
  if (has_layer("static_layer")) {
    map_subscription_ = subscribe<msgs::OccupancyGrid>(
        map_topic_.value(), [this](const msgs::OccupancyGrid& map) { on_map(map); }, QOS_LATCHED);
  }
  if (has_layer("keepout_filter") || has_layer("speed_filter")) {
    markers_subscription_ = subscribe<msgs::MapMarkers>(
        markers_topic_.value(),
        [this](const msgs::MapMarkers& markers) {
          {
            std::lock_guard<std::mutex> lock(mutex_);
            markers_ = markers;
          }
          if (has_layer("keepout_filter")) {
            rebuild();  // 구역이 바뀌면 바로 칠한다
          }
        },
        QOS_LATCHED);
  }
  if (has_layer("obstacle_layer")) {
    for (const auto& source : observation_sources_.value()) {
      const auto topic = declare_parameter<std::string>(source + ".topic", source).value();
      scan_subscriptions_.push_back(subscribe<msgs::LaserScan>(
          topic, [this, source](const msgs::LaserScan& scan) { on_scan(source, scan); }, QOS_SENSOR_DATA));
    }
  }
  if (rolling_window_.value() || has_layer("obstacle_layer")) {
    update_timer_ = create_timer(1.0 / update_frequency_.value(), [this] { rebuild(); });
  }
  if (has_layer("speed_filter")) {  // 로봇이 움직이면 들어간 구역이 바뀐다 → 주기적으로
    speed_timer_ = create_timer(1.0 / update_frequency_.value(), [this] {
      std::optional<msgs::MapMarkers> markers;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        markers = markers_;
      }
      if (markers) {
        update_speed_limit(*markers);
      }
    });
  }
  logger().info("costmap '%s': frame=%s plugins=%zu rolling=%s", this->name().c_str(),
                global_frame_.value().c_str(), plugins_.value().size(),
                rolling_window_.value() ? "true" : "false");
}

Costmap2DROS::~Costmap2DROS() {
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
}

bool Costmap2DROS::has_layer(const std::string& layer) const {
  const auto values = plugins_.value();
  return std::find(values.begin(), values.end(), layer) != values.end();
}

std::shared_ptr<const Costmap> Costmap2DROS::costmap() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return costmap_;
}

std::vector<msgs::Point> Costmap2DROS::get_robot_footprint() const {
  const std::string value = footprint_.value();
  if (value.empty() || value == "[]") {
    return {};
  }
  return make_footprint_from_string(value).value_or(std::vector<msgs::Point>{});
}

double Costmap2DROS::get_inscribed_radius() const {
  const auto footprint = get_robot_footprint();
  return footprint.empty() ? robot_radius_.value() : calculate_min_and_max_distances(footprint).first;
}

double Costmap2DROS::get_circumscribed_radius() const {
  const auto footprint = get_robot_footprint();
  return footprint.empty() ? robot_radius_.value() : calculate_min_and_max_distances(footprint).second;
}

double Costmap2DROS::costmap_resolution() const {
  if (rolling_window_.value()) {
    return resolution_.value();
  }
  return map_ ? map_->info.resolution : resolution_.value();
}

std::optional<msgs::Pose2D> Costmap2DROS::get_robot_pose() const {
  try {
    const msgs::TransformStamped transform =
        buffer_.lookup_transform(global_frame_.value(), robot_base_frame_.value());
    return msgs::Pose2D{transform.transform.translation.x, transform.transform.translation.y,
                        tfmath::yaw_of(transform.transform.rotation)};
  } catch (const TransformException&) {
    return std::nullopt;
  }
}

void Costmap2DROS::on_map(const msgs::OccupancyGrid& map) {
  const bool empty = map.info.width == 0 || map.info.height == 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (empty) {
      map_.reset();
      if (!rolling_window_.value()) {
        costmap_.reset();
      }
    } else {
      map_ = map;
    }
  }
  if (empty && !rolling_window_.value()) {
    publish_costmap();
    return;
  }
  rebuild();
}

void Costmap2DROS::on_scan(const std::string& source, const msgs::LaserScan& scan) {
  (void)source;
  if (scan_period_.value() > 0.0) {
    const double current = now();
    if (current - last_scan_time_ < scan_period_.value()) {
      return;
    }
    last_scan_time_ = current;
  }
  const double resolution = costmap_resolution();
  if (!(resolution > 0.0)) {
    return;
  }
  msgs::TransformStamped transform;
  try {
    transform = buffer_.lookup_transform(global_frame_.value(), scan.header.frame_id,
                                         scan.header.stamp == 0.0 ? std::nullopt
                                                                  : std::optional<double>(scan.header.stamp));
  } catch (const TransformException&) {
    try {
      transform = buffer_.lookup_transform(global_frame_.value(), scan.header.frame_id);
    } catch (const TransformException&) {
      return;
    }
  }
  const double yaw = tfmath::yaw_of(transform.transform.rotation);
  const double ox = transform.transform.translation.x;
  const double oy = transform.transform.translation.y;
  const int origin_i = static_cast<int>(std::floor(ox / resolution));
  const int origin_j = static_cast<int>(std::floor(oy / resolution));
  std::set<std::pair<int, int>> marks;
  std::set<std::pair<int, int>> clears;
  for (std::size_t index = 0; index < scan.ranges.size(); ++index) {
    const float range = scan.ranges[index];
    const bool hit = std::isfinite(range) && range >= scan.range_min && range <= scan.range_max;
    const double reach = std::min(hit ? static_cast<double>(range) : scan.range_max, raytrace_max_range_.value());
    const double angle = yaw + scan.angle_min + static_cast<double>(index) * scan.angle_increment;
    const int end_i = static_cast<int>(std::floor((ox + reach * std::cos(angle)) / resolution));
    const int end_j = static_cast<int>(std::floor((oy + reach * std::sin(angle)) / resolution));
    std::vector<std::pair<int, int>> line;
    line_cell(origin_i, origin_j, end_i, end_j, line);
    clears.insert(line.begin(), line.end());
    if (hit && range <= obstacle_max_range_.value()) {
      marks.emplace(static_cast<int>(std::floor((ox + range * std::cos(angle)) / resolution)),
                    static_cast<int>(std::floor((oy + range * std::sin(angle)) / resolution)));
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& cell : clears) {
    if (marks.count(cell) == 0) {
      obstacles_.erase(cell);
    }
  }
  obstacles_.insert(marks.begin(), marks.end());
}

void Costmap2DROS::rebuild() {
  msgs::OccupancyGrid map_copy;
  bool has_map = false;
  std::set<std::pair<int, int>> obstacles;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (map_) {
      map_copy = *map_;
      has_map = true;
    }
    obstacles = obstacles_;
  }
  std::shared_ptr<Costmap> costmap;
  if (rolling_window_.value()) {
    const auto pose = get_robot_pose();
    if (!pose) {
      return;
    }
    const double resolution = resolution_.value();
    const int width = std::max(1, static_cast<int>(std::lround(width_.value() / resolution)));
    const int height = std::max(1, static_cast<int>(std::lround(height_.value() / resolution)));
    const double origin_x =
        std::floor((pose->x - width_.value() / 2.0) / resolution) * resolution;
    const double origin_y =
        std::floor((pose->y - height_.value() / 2.0) / resolution) * resolution;
    costmap = std::make_shared<Costmap>(resolution, width, height, origin_x, origin_y);
    if (has_layer("static_layer") && has_map && map_copy.header.frame_id == global_frame_.value()) {
      const Costmap static_map = Costmap::from_occupancy_grid(map_copy, track_unknown_space_.value());
      for (int j = 0; j < height; ++j) {
        for (int i = 0; i < width; ++i) {
          const auto world = costmap->map_to_world(i, j);
          const auto cell = static_map.world_to_map(world.first, world.second);
          costmap->set_cost(i, j, cell ? static_map.cost(cell->first, cell->second) : FREE_SPACE);
        }
      }
    }
  } else if (has_layer("static_layer") && has_map) {
    costmap = std::make_shared<Costmap>(Costmap::from_occupancy_grid(map_copy, track_unknown_space_.value()));
  } else {
    return;
  }
  if (!costmap || !costmap->valid()) {
    return;
  }
  if (has_layer("obstacle_layer")) {
    // obstacles_는 global_frame의 (0,0) 기준 resolution 격자다. 지도 origin이 격자에 맞지 않아도
    // 되도록 칸 중심을 world로 바꾼 뒤 이 costmap의 칸으로 다시 찾는다.
    const double stored_resolution = costmap_resolution();
    for (const auto& [ci, cj] : obstacles) {
      const double x = (static_cast<double>(ci) + 0.5) * stored_resolution;
      const double y = (static_cast<double>(cj) + 0.5) * stored_resolution;
      const auto cell = costmap->world_to_map(x, y);
      if (cell) {
        costmap->set_cost(cell->first, cell->second, LETHAL_OBSTACLE);
      }
    }
  }
  std::optional<msgs::MapMarkers> markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  if (markers && has_layer("keepout_filter")) {
    apply_keepout(*costmap, *markers);
  }
  costmap->footprint = get_robot_footprint();
  if (has_layer("inflation_layer")) {
    // Nav2 와 같이 inscribed 반경 안은 INSCRIBED, 그 밖은 지수로 줄어든다 (footprint 가 없으면 robot_radius)
    costmap->inflate(get_inscribed_radius(), inflation_radius_.value(), cost_scaling_factor_.value());
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    costmap_ = std::move(costmap);
  }
  publish_costmap();
}

namespace {

// 구역 바닥 다각형을 global 프레임으로 (같은 프레임이면 그대로, 아니면 TF).
std::optional<std::vector<msgs::Point>> footprint_in(const Buffer& buffer, const msgs::MapZone& zone,
                                                     const std::string& frame) {
  auto points = zone_footprint(zone);
  if (zone.frame_id.empty() || zone.frame_id == frame) {
    return points;
  }
  try {
    const auto t = buffer.lookup_transform(frame, zone.frame_id).transform;
    for (auto& p : points) {
      p = tfmath::apply(t, p);
    }
    return points;
  } catch (const std::exception&) {
    return std::nullopt;  // 아직 TF가 없다
  }
}

bool inside(const std::vector<msgs::Point>& p, double x, double y) {
  bool in = false;
  for (std::size_t i = 0, j = p.size() - 1; i < p.size(); j = i++) {
    if (((p[i].y > y) != (p[j].y > y)) && (x < (p[j].x - p[i].x) * (y - p[i].y) / (p[j].y - p[i].y) + p[i].x)) {
      in = !in;
    }
  }
  return in;
}

}  // namespace

void Costmap2DROS::apply_keepout(Costmap& costmap, const msgs::MapMarkers& markers) {
  // cell (kind "cell") 테두리는 벽이다. gate (kind "gate") 와 겹친 곳만 열린다 → 셀 사이는 gate 로만 지난다
  std::vector<std::vector<msgs::Point>> gates;
  for (const auto& zone : markers.zones) {
    if (zone.kind != "gate") continue;
    if (auto polygon = footprint_in(buffer_, zone, global_frame_.value()); polygon && polygon->size() >= 3) gates.push_back(*polygon);
  }
  const double step = costmap.resolution / 2;
  for (const auto& zone : markers.zones) {
    if (zone.kind != "cell") continue;
    const auto polygon = footprint_in(buffer_, zone, global_frame_.value());
    if (!polygon || polygon->size() < 3) continue;
    for (std::size_t i = 0; i < polygon->size(); ++i) {
      const auto& a = (*polygon)[i];
      const auto& b = (*polygon)[(i + 1) % polygon->size()];
      const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / step)));
      for (int k = 0; k <= n; ++k) {
        const double x = a.x + (b.x - a.x) * k / n;
        const double y = a.y + (b.y - a.y) * k / n;
        if (std::any_of(gates.begin(), gates.end(), [&](const auto& g) { return inside(g, x, y); })) continue;
        if (const auto cell = costmap.world_to_map(x, y)) costmap.set_cost(cell->first, cell->second, LETHAL_OBSTACLE);
      }
    }
  }
  for (const auto& zone : markers.zones) {
    if (zone.kind != "keepout") {
      continue;
    }
    const auto polygon = footprint_in(buffer_, zone, global_frame_.value());
    if (!polygon || polygon->size() < 3) {
      continue;
    }
    double min_x = 1e18, min_y = 1e18, max_x = -1e18, max_y = -1e18;
    for (const auto& p : *polygon) {
      min_x = std::min(min_x, p.x);
      min_y = std::min(min_y, p.y);
      max_x = std::max(max_x, p.x);
      max_y = std::max(max_y, p.y);
    }
    const double r = costmap.resolution;
    for (double y = min_y + r / 2; y <= max_y; y += r) {  // 칸 중심이 구역 안이면 막는다
      for (double x = min_x + r / 2; x <= max_x; x += r) {
        if (const auto cell = costmap.world_to_map(x, y); cell && inside(*polygon, x, y)) {
          costmap.set_cost(cell->first, cell->second, LETHAL_OBSTACLE);
        }
      }
    }
  }
}

void Costmap2DROS::update_speed_limit(const msgs::MapMarkers& markers) {
  const auto pose = get_robot_pose();
  if (!pose) {
    return;
  }
  std::optional<double> limit;
  for (const auto& zone : markers.zones) {
    if (zone.kind != "speed") {
      continue;
    }
    const auto value = marker_property_number(zone.properties, "speed_limit");
    const auto polygon = footprint_in(buffer_, zone, global_frame_.value());
    if (value && polygon && polygon->size() >= 3 && inside(*polygon, pose->x, pose->y)) {
      limit = limit ? std::min(*limit, *value) : *value;
    }
  }
  const double next = limit.value_or(0.0);  // 0 = 제한 없음 (Nav2 SpeedLimit 규약)
  if (next == last_speed_limit_) {
    return;
  }
  last_speed_limit_ = next;
  msgs::nav2::SpeedLimit message;
  message.header = msgs::Header{now(), global_frame_.value()};
  message.speed_limit = next;
  publish(speed_limit_topic_.value(), message, QOS_LATCHED);
}

void Costmap2DROS::publish_costmap() {
  if (!publish_enabled_.load()) return;
  const auto current = costmap();
  msgs::OccupancyGrid message;
  if (current) {
    message = current->to_message(msgs::Header{now(), global_frame_.value()});
  } else {
    message.header = msgs::Header{now(), global_frame_.value()};
  }
  publish(name() + "/costmap", std::move(message), QOS_LATCHED);
}

}  // namespace srf::nodes::nav2
