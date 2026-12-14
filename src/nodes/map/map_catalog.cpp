#include "srf/nodes/map/map_catalog.hpp"

#include "srf/nodes/map/map_marker.hpp"

#include "srf/msgs/nav2_srv.hpp"
#include "srf/msgs/rcl_interfaces.hpp"

#include <algorithm>
#include <ctime>
#include <filesystem>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>

#include "srf/qos.hpp"
#include "srf/tf/math.hpp"
#include "srf/util/base64.hpp"
#include "srf/util/json.hpp"

namespace srf::nodes {

namespace {

std::string timestamp_name() {
  const std::time_t now = std::time(nullptr);
  std::tm local{};
#if defined(_WIN32)
  localtime_s(&local, &now);
#else
  localtime_r(&now, &local);
#endif
  char buffer[64] = {};
  std::strftime(buffer, sizeof(buffer), "map_%Y%m%d_%H%M%S", &local);
  return buffer;
}

}  // namespace

MapCatalog::MapCatalog(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)) {
  const auto positive = [](const double& value) { return value > 0.0; };
  maps_directory_ = declare_parameter<std::string>("maps_directory", std::string(""));
  map_frame_ = declare_parameter<std::string>("map_frame", std::string("map"));
  list_period_ = declare_parameter<double>("list_period", 1.0, positive);
  map_server_ = declare_parameter<std::string>("map_server", std::string("map_server"));
  map_saver_ = declare_parameter<std::string>("map_saver", std::string("map_saver"));
  map_list_topic_ = declare_parameter<std::string>("map_list_topic", std::string("map_list"));
  map_name_topic_ = declare_parameter<std::string>("map_name_topic", std::string("map_name"));
  map_status_topic_ = declare_parameter<std::string>("map_status_topic", std::string("map_status"));
  cartographer_node_ =
      declare_parameter<std::string>("cartographer_node", std::string("cartographer_node"));
  map_marker_ = declare_parameter<std::string>("map_marker", std::string("map_marker"));
  start_marker_role_ = declare_parameter<std::string>("start_marker_role", std::string("start"));
  state_file_ = declare_parameter<std::string>("state_file", std::string(""));
  restore_ = declare_parameter<std::string>("restore", std::string("map_and_pose"), [](const std::string& v) {
    return v == "map_and_pose" || v == "map" || v == "off";
  });
  startup_map_ = declare_parameter<std::string>("startup_map", std::string(""));
  default_map_ = declare_parameter<std::string>("default_map", std::string(""));
  robot_base_frame_ = declare_parameter<std::string>("robot_base_frame", std::string("base_footprint"));
  pose_save_period_ = declare_parameter<double>("pose_save_period", 1.0, positive);
  pose_save_distance_ = declare_parameter<double>("pose_save_distance", 0.05, positive);
  pose_save_angle_ = declare_parameter<double>("pose_save_angle", 3.0 * 3.14159265358979323846 / 180.0, positive);
  pose_settle_ = declare_parameter<double>("pose_settle", 5.0, [](const double& v) { return v >= 0.0; });

  create_service<msgs::nav2::LoadMapRequest, msgs::nav2::LoadMapResponse>(
      this->name() + "/load_map", [this](const msgs::nav2::LoadMapRequest& request) { return on_load(request); });
  create_service<msgs::nav2::SaveMapRequest, msgs::nav2::SaveMapResponse>(
      this->name() + "/save_map", [this](const msgs::nav2::SaveMapRequest& request) { return on_save(request); });
  create_service<msgs::nav2::DeleteMapRequest, msgs::nav2::DeleteMapResponse>(
      this->name() + "/delete_map", [this](const msgs::nav2::DeleteMapRequest& request) { return on_delete(request); });
  create_service<msgs::Empty, msgs::Empty>(
      this->name() + "/unload_map", [this](const msgs::Empty& request) { return on_unload(request); });
  create_service<msgs::String, msgs::String>(
      this->name() + "/get_map_image", [this](const msgs::String& request) { return on_get_image(request); });
  create_service<msgs::String, msgs::String>(
      this->name() + "/put_map_image", [this](const msgs::String& request) { return on_put_image(request); });
  create_service<msgs::String, msgs::Bool>(
      this->name() + "/set_slam_mode", [this](const msgs::String& request) { return on_set_slam_mode(request); });
  create_timer(list_period_.value(), [this] { refresh(); });
  refresh();
  publish_status("ready");
  publish_map_name();
  if (!state_file_.value().empty()) {
    tf_buffer_ = std::make_unique<Buffer>();
    tf_listener_ = std::make_unique<TransformListener>(*tf_buffer_, *this);
    // 사람이 준 위치(화면 2D Pose)·내가 알린 위치를 바로 적는다
    initial_pose_subscription_ = subscribe<msgs::PoseWithCovarianceStamped>(
        "initialpose", [this](const msgs::PoseWithCovarianceStamped& message) {
          if (loaded_name().empty() || message.header.frame_id != map_frame_.value()) return;
          set_state_pose(message.pose.pose, "initialpose");
          settle_until_ = now() + pose_settle_.value();
        });
    track_timer_ = create_timer(pose_save_period_.value(), [this] { track_pose(); });
    // 켤 때: 다른 노드(map_server·cartographer)가 다 뜬 뒤 마지막 지도·위치로
    if (restore_.value() != "off") {
      restore_timer_ = create_timer(1.0, [this] {
        if (restore_started_.exchange(true)) return;  // 한 번만
        restore();
      });
    }
  }
  logger().info("MapCatalog: maps=%s state=%s restore=%s", directory().string().c_str(), state_file_.value().c_str(),
                restore_.value().c_str());
}

MapCatalog::~MapCatalog() {
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
}

void MapCatalog::restore() {
  std::string name = startup_map_.value();
  std::optional<msgs::Pose> pose;
  Json saved;
  if (std::filesystem::exists(state_file_.value())) {
    try {
      std::ifstream file(state_file_.value());
      std::stringstream text;
      text << file.rdbuf();
      saved = Json::parse(text.str()).value_or(Json());
    } catch (const std::exception& error) {
      logger().warn("지도 상태 파일을 못 읽었다: %s", error.what());
    }
  }
  if (name.empty()) name = saved["map"].as_string();
  if (!name.empty() && !std::filesystem::exists(directory() / name / "map.yaml")) {
    logger().warn("마지막 지도 '%s' 가 없다 — default_map 으로", name.c_str());
    name.clear();
  }
  if (name.empty()) name = default_map_.value();
  if (name.empty()) {
    logger().info("불러올 지도가 없다 (지도 상태 파일·default_map 없음)");
    return;
  }
  // 위치는 같은 지도에서 적은 것만 (다른 지도의 좌표는 뜻이 없다)
  if (restore_.value() == "map_and_pose" && saved["map"].as_string() == name && saved["pose"].is_object()) {
    msgs::Pose p;
    p.position = {saved["pose"]["x"].as_double(), saved["pose"]["y"].as_double(), 0.0};
    p.orientation = tfmath::from_yaw(saved["pose"]["yaw"].as_double());
    pose = p;
  }
  logger().info("마지막 지도로 시작: %s (%s)", name.c_str(), pose ? "마지막 위치" : "출발 마커");
  (void)load_map(name, pose);
}

std::optional<msgs::Pose> MapCatalog::current_pose() const {
  if (!tf_buffer_) return std::nullopt;
  try {
    const auto t = tf_buffer_->lookup_transform(map_frame_.value(), robot_base_frame_.value());
    msgs::Pose pose;
    pose.position = {t.transform.translation.x, t.transform.translation.y, 0.0};
    pose.orientation = t.transform.rotation;
    return pose;
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

void MapCatalog::track_pose() {
  if (loaded_name().empty() || !tf_buffer_ || now() < settle_until_) return;
  const auto current = current_pose();
  if (!current) return;
  const msgs::Pose pose = *current;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (state_pose_) {
      const double moved = std::hypot(pose.position.x - state_pose_->position.x, pose.position.y - state_pose_->position.y);
      const double turned = std::abs(std::remainder(tfmath::yaw_of(pose.orientation) - tfmath::yaw_of(state_pose_->orientation), 2.0 * 3.14159265358979323846));
      if (moved < pose_save_distance_.value() && turned < pose_save_angle_.value()) return;
    }
  }
  set_state_pose(pose, "tracked");
}

void MapCatalog::set_state_map(const std::string& name) {
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (state_map_ != name) state_pose_.reset();  // 다른 지도의 위치는 버린다
    state_map_ = name;
  }
  save_state();
}

void MapCatalog::set_state_pose(const msgs::Pose& pose, const std::string& source) {
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_pose_ = pose;
    state_pose_source_ = source;
  }
  save_state();
}

void MapCatalog::save_state() {
  if (state_file_.value().empty()) return;
  Json state = Json::object();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state["map"] = state_map_;
    if (state_pose_) {
      state["pose"]["x"] = state_pose_->position.x;
      state["pose"]["y"] = state_pose_->position.y;
      state["pose"]["yaw"] = tfmath::yaw_of(state_pose_->orientation);
      state["pose"]["frame"] = map_frame_.value();
      state["pose_source"] = state_pose_source_;
    } else {
      state["pose"] = Json();
    }
  }
  const std::time_t wall = std::time(nullptr);
  std::tm local{};
  localtime_r(&wall, &local);
  char stamp[32];
  std::strftime(stamp, sizeof(stamp), "%Y-%m-%d %H:%M:%S", &local);
  state["updated"] = stamp;
  const std::filesystem::path path(state_file_.value());
  std::error_code ec;
  if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path(), ec);
  const auto temp = path.string() + ".tmp";
  {
    std::ofstream file(temp);
    file << state.dump() << "\n";
  }
  std::filesystem::rename(temp, path, ec);  // 쓰다가 꺼져도 앞 파일이 남는다
  if (ec) logger().warn("지도 상태 저장 실패 %s: %s", path.string().c_str(), ec.message().c_str());
}

// 지도 마커를 지도와 같이 불러오기·저장·비우기. map_marker 노드가 없으면 한 번만 알리고 넘어간다.
void MapCatalog::sync_markers(const std::string& action, const std::string& name) {
  const std::string node = map_marker_.value();
  if (node.empty()) {
    return;
  }
  try {
    if (action == "clear") {
      call_service<msgs::Empty, msgs::Empty>(node + "/clear", msgs::Empty{});
      return;
    }
    const std::string path = (directory() / name / "markers.yaml").string();
    const auto result = call_service<msgs::String, msgs::Bool>(node + "/" + action, msgs::String{path});
    if (!result.data) {
      logger().warn("지도 마커 %s 실패: %s", action.c_str(), path.c_str());
    }
  } catch (const std::exception& error) {
    if (!marker_warned_) {
      marker_warned_ = true;
      logger().warn("지도 마커를 묶지 못했다 (%s 노드가 없나?): %s", node.c_str(), error.what());
    }
  }
}

// 지도 폴더 markers.yaml 에 role=start 마커가 있으면 그 자리를 initialpose 로 (2D Pose Estimate 와 같다).
// 막 지도를 바꾼 직후에는 odom TF 가 늦을 수 있어 0.5초마다 몇 번 다시 보낸다 (같은 자리라 반복해도 무해).
void MapCatalog::announce_start(const std::string& name, const std::optional<msgs::Pose>& restored) {
  const auto send = [this](msgs::PoseWithCovarianceStamped initial) {
    initial_pose_sends_.store(0);
    // 호출마다 세대 번호를 붙인다: 옛 타이머 (옛 자세를 들고 있다) 가 안 죽고 남아 같은 횟수 카운터를 쓰면 새 자세와 번갈아 보낸다
    const int generation = initial_pose_generation_.fetch_add(1) + 1;
    initial_pose_timer_ = create_timer(0.5, [this, initial, generation] {
      if (generation != initial_pose_generation_.load()) return;  // 더 새 자세가 있다
      if (initial_pose_sends_.load() >= 6) return;  // 한 번만 6회 (자기 Timer 취소는 move-assign과 경쟁)
      msgs::PoseWithCovarianceStamped message = initial;
      message.header.stamp = now();
      publish("initialpose", message);
      initial_pose_sends_.fetch_add(1);
    });
  };
  if (restored) {  // 꺼지기 전 마지막 위치 — 꺼진 동안 밀렸을 수 있어 출발 마커보다 넓게 (σ 10 cm · 5°)
    msgs::PoseWithCovarianceStamped initial;
    initial.header.frame_id = map_frame_.value();
    initial.pose.pose = *restored;
    initial.pose.covariance[0] = initial.pose.covariance[7] = 0.10 * 0.10;
    initial.pose.covariance[35] = (5.0 * 3.14159265358979323846 / 180.0) * (5.0 * 3.14159265358979323846 / 180.0);
    logger().info("마지막 위치 (%.2f, %.2f) 를 initialpose 로", restored->position.x, restored->position.y);
    send(initial);
    return;
  }
  const std::string role = start_marker_role_.value();
  const auto path = directory() / name / "markers.yaml";
  if (role.empty() || !std::filesystem::exists(path)) return;
  std::optional<msgs::MapMarker> start;
  try {
    for (const auto& marker : load_markers(path.string()).markers) {
      if (marker_property(marker.properties, "role") == role) start = marker;
    }
  } catch (const std::exception& error) {
    logger().warn("출발 위치 마커를 못 읽었다: %s", error.what());
    return;
  }
  if (!start) return;
  msgs::PoseWithCovarianceStamped initial;
  initial.header.frame_id = start->frame_id.empty() ? map_frame_.value() : start->frame_id;
  initial.pose.pose = start->pose;
  // 지도에 적어 둔 출발 위치는 정확하다: σ 5 cm · 3° (Cartographer 가 이 범위 안에서만 맞춘다 — 0 이면 넓게 찾는다)
  initial.pose.covariance[0] = initial.pose.covariance[7] = 0.05 * 0.05;
  initial.pose.covariance[35] = (3.0 * 3.14159265358979323846 / 180.0) * (3.0 * 3.14159265358979323846 / 180.0);
  logger().info("출발 위치 '%s' (%.2f, %.2f) 를 initialpose 로", start->name.c_str(), start->pose.position.x,
                start->pose.position.y);
  send(initial);
}

std::filesystem::path MapCatalog::directory() const {
  const std::string value = maps_directory_.value();
  return value.empty() ? std::filesystem::current_path() : std::filesystem::path(value);
}

std::filesystem::path MapCatalog::map_path(const std::string& name) const {
  return directory() / name / "map";
}

bool MapCatalog::safe_name(const std::string& name) {
  return !name.empty() && name != "." && name != ".." && name.find('/') == std::string::npos &&
         name.find('\\') == std::string::npos;
}

std::string MapCatalog::loaded_name() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return loaded_name_;
}

std::vector<std::string> MapCatalog::names() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return names_;
}

std::string MapCatalog::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return status_;
}

void MapCatalog::refresh() {
  std::vector<std::string> found;
  std::error_code error;
  const auto base = directory();
  if (std::filesystem::exists(base, error)) {
    for (const auto& entry : std::filesystem::directory_iterator(base, error)) {
      if (error) {
        break;
      }
      if (!entry.is_directory(error)) {
        continue;
      }
      std::error_code exists_error;
      if (std::filesystem::exists(entry.path() / "map.yaml", exists_error)) {
        found.push_back(entry.path().filename().string());
      }
    }
  }
  std::sort(found.begin(), found.end());
  bool changed = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (found != names_) {
      names_ = found;
      changed = true;
    }
  }
  if (changed) {
    publish_list();
  }
}

void MapCatalog::publish_list() {
  std::vector<std::string> names;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    names = names_;
  }
  std::ostringstream text;
  for (std::size_t index = 0; index < names.size(); ++index) {
    if (index != 0) {
      text << '\n';
    }
    text << names[index];
  }
  publish(map_list_topic_.value(), msgs::String{text.str()}, QOS_LATCHED);
}

void MapCatalog::publish_map_name() {
  publish(map_name_topic_.value(), msgs::String{loaded_name()}, QOS_LATCHED);
}

void MapCatalog::publish_status(const std::string& text) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    status_ = text;
  }
  publish(map_status_topic_.value(), msgs::String{text}, QOS_LATCHED);
}

bool MapCatalog::set_slam_mode(const std::string& mode) {
  msgs::rcl_interfaces::SetParametersRequest request;
  msgs::rcl_interfaces::Parameter parameter;
  parameter.name = "mode";
  parameter.value.type =
      static_cast<std::uint8_t>(msgs::rcl_interfaces::ParameterType::String);
  parameter.value.string_value = mode;
  request.parameters.push_back(std::move(parameter));
  try {
    const auto response = call_service<msgs::rcl_interfaces::SetParametersRequest,
                                       msgs::rcl_interfaces::SetParametersResponse>(
        cartographer_node_.value() + "/set_parameters", request);
    if (!response.results.empty() && !response.results.front().successful) {
      logger().warn("Cartographer mode=%s 실패: %s", mode.c_str(),
                    response.results.front().reason.c_str());
      return false;
    }
    return true;
  } catch (const std::exception& error) {
    logger().warn("Cartographer mode=%s 실패: %s", mode.c_str(), error.what());
    return false;
  }
}


msgs::nav2::LoadMapResponse MapCatalog::on_load(const msgs::nav2::LoadMapRequest& request) {
  std::string name = request.map_url;
  const std::string suffix = "/map.yaml";
  if (name.size() > suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
    name = name.substr(0, name.size() - suffix.size());
  }
  // 지금 불러와 있는 지도를 다시 불러오는 것 (예: 탐사로 만들어 저장한 지도를 바로 localization 으로): 좌표계가 그대로라 추적해 둔
  // 로봇의 마지막 자세가 그 지도의 자세다. 지도에 적힌 출발 마커 (옛 지도에서 복사된 좌표일 수 있다) 대신 이 자세로 시작한다.
  std::optional<msgs::Pose> current;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool same_map = !loaded_name_.empty() && loaded_name_ == name;
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    if (same_map && state_map_ == name && state_pose_) current = state_pose_;
  }
  return load_map(name, current);
}

msgs::nav2::LoadMapResponse MapCatalog::load_map(const std::string& name, const std::optional<msgs::Pose>& restored) {
  msgs::nav2::LoadMapResponse response;
  if (!safe_name(name)) {
    publish_status("invalid map name: " + name);
    response.result = msgs::nav2::LoadMapResponse::RESULT_INVALID_MAP_DATA;
    return response;
  }
  const std::filesystem::path yaml = directory() / name / "map.yaml";
  if (!std::filesystem::exists(yaml)) {
    publish_status("map not found: " + name);
    response.result = msgs::nav2::LoadMapResponse::RESULT_MAP_DOES_NOT_EXIST;
    return response;
  }
  try {
    msgs::nav2::LoadMapRequest load;
    load.map_url = name + "/map.yaml";
    response = call_service<msgs::nav2::LoadMapRequest, msgs::nav2::LoadMapResponse>(
        map_server_.value() + "/load_map", load);
    if (response.result != msgs::nav2::LoadMapResponse::RESULT_SUCCESS) {
      publish_status("load failed: " + name + " (" + std::to_string(response.result) + ")");
      return response;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      loaded_name_ = name;
    }
    set_slam_mode("localization");
    sync_markers("load", name);
    set_state_map(name);
    if (restored) set_state_pose(*restored, "restored");
    settle_until_ = now() + pose_settle_.value();
    announce_start(name, restored);
    publish_map_name();
    publish_status("loaded " + name);
    refresh();
  } catch (const std::exception& error) {
    response.result = msgs::nav2::LoadMapResponse::RESULT_UNDEFINED_FAILURE;
    publish_status("load failed: " + std::string(error.what()));
  }
  return response;
}

msgs::nav2::SaveMapResponse MapCatalog::on_save(const msgs::nav2::SaveMapRequest& request) {
  msgs::nav2::SaveMapResponse response;
  std::string name = request.map_url;
  const std::string suffix = "/map";
  if (name.size() > suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
    name = name.substr(0, name.size() - suffix.size());
  }
  if (name.empty()) {
    name = timestamp_name();
  }
  if (!safe_name(name)) {
    publish_status("invalid map name: " + name);
    return response;
  }
  try {
    msgs::nav2::SaveMapRequest save = request;
    save.map_url = name + "/map";
    response = call_service<msgs::nav2::SaveMapRequest, msgs::nav2::SaveMapResponse>(
        map_saver_.value() + "/save_map", save);
    if (!response.result) {
      publish_status("save failed: " + name);
      return response;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      loaded_name_ = name;
    }
    sync_markers("save", name);
    set_state_map(name);  // 만든 지도 = 지금 지도 (같은 좌표계라 위치도 이어 적는다)
    // 탐사(mapping) 중에는 지도 이름이 없어 track_pose 가 자세를 적지 않았다: 저장하는 지금 자세를 바로 읽어 적는다.
    // (이 지도를 곧바로 불러오면 출발 마커 대신 이 자세로 시작한다)
    if (const auto pose = current_pose()) set_state_pose(*pose, "saved");
    publish_map_name();
    publish_status("saved " + name);
    refresh();
  } catch (const std::exception& error) {
    publish_status("save failed: " + std::string(error.what()));
  }
  return response;
}

namespace {
std::string read_file(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}
std::string json_reply(bool ok, const std::string& message) {
  Json reply = Json::object();
  reply["ok"] = ok;
  reply["message"] = message;
  return reply.dump();
}
}  // namespace

msgs::String MapCatalog::on_get_image(const msgs::String& request) {
  const Json params = Json::parse(request.data).value_or(Json::object());
  const std::string name = params["name"].as_string();
  if (!safe_name(name) || !std::filesystem::exists(directory() / name / "map.pgm")) {
    return msgs::String{json_reply(false, "map not found: " + name)};
  }
  const std::string pgm = read_file(directory() / name / "map.pgm");
  const std::size_t offset = std::min<std::size_t>(static_cast<std::size_t>(params["offset"].as_int(0)), pgm.size());
  const std::size_t length = std::min<std::size_t>(static_cast<std::size_t>(params["length"].as_int(30000)), 30000);
  Json reply = Json::object();
  reply["ok"] = true;
  reply["total"] = static_cast<std::int64_t>(pgm.size());
  if (offset == 0) {
    try {  // 출발 위치 (role=start 마커) — 지도 편집기가 그려 준다
      for (const auto& marker : load_markers((directory() / name / "markers.yaml").string()).markers) {
        if (marker_property(marker.properties, "role") != start_marker_role_.value()) continue;
        Json start = Json::object();
        start["x"] = marker.pose.position.x;
        start["y"] = marker.pose.position.y;
        start["yaw"] = tfmath::yaw_of(marker.pose.orientation);
        reply["start"] = start;
      }
    } catch (const std::exception&) {  // markers.yaml 이 없거나 깨졌으면 출발 위치만 없다
    }
  }
  if (offset == 0) reply["yaml"] = read_file(directory() / name / "map.yaml");
  const std::size_t count = std::min(length, pgm.size() - offset);
  reply["pgm"] = base64::encode(reinterpret_cast<const std::uint8_t*>(pgm.data()) + offset, count);
  return msgs::String{reply.dump()};
}

msgs::String MapCatalog::on_put_image(const msgs::String& request) {
  const Json params = Json::parse(request.data).value_or(Json::object());
  const std::string name = params["name"].as_string();
  const std::string from = params["from"].as_string();
  const std::string yaml = params["yaml"].as_string();  // 비어 있으면 map.yaml 은 그대로 (새 지도면 from 것을 복사)
  if (!safe_name(name)) return msgs::String{json_reply(false, "invalid map name: " + name)};
  const auto bytes = base64::decode(params["pgm"].as_string());
  if (!bytes) return msgs::String{json_reply(false, "base64 가 아니다")};
  const auto offset = static_cast<std::size_t>(params["offset"].as_int(0));
  const auto total = static_cast<std::size_t>(params["total"].as_int(0));  // 0 = map.yaml 만 저장
  std::string whole;
  if (total > 0) {
    // 조각을 순서대로 모은다 (offset 0 이면 새로 시작)
    std::lock_guard<std::mutex> lock(image_mutex_);
    if (offset == 0) { image_name_ = name; image_bytes_.clear(); }
    if (image_name_ != name || image_bytes_.size() != offset) return msgs::String{json_reply(false, "조각 순서가 어긋났다")};
    image_bytes_.append(reinterpret_cast<const char*>(bytes->data()), bytes->size());
    if (image_bytes_.size() < total) return msgs::String{json_reply(true, "조각 받음")};
    whole.swap(image_bytes_);
    image_name_.clear();
    if (whole.size() != total || whole.size() < 3 || whole[0] != 'P' || whole[1] != '5') {
      return msgs::String{json_reply(false, "map.pgm (P5) 이 아니다")};
    }
  }
  if (!yaml.empty() && (yaml.find("image:") == std::string::npos || yaml.find("resolution:") == std::string::npos ||
                        yaml.find("origin:") == std::string::npos)) {
    return msgs::String{json_reply(false, "map.yaml 에 image·resolution·origin 이 있어야 한다")};
  }
  const std::filesystem::path dir = directory() / name;
  try {
    const bool exists = std::filesystem::exists(dir / "map.yaml");
    if (exists) {
      // map.pgm 은 크기가 달라지면 안 된다 (같은 칸 수로만 고친다). 원본은 .bak 으로 남긴다.
      if (total > 0 && std::filesystem::file_size(dir / "map.pgm") != whole.size()) {
        return msgs::String{json_reply(false, "크기가 원래 지도와 다르다")};
      }
      for (const char* file : {"map.pgm", "map.yaml"}) {
        std::filesystem::copy_file(dir / file, dir / (std::string(file) + ".bak"), std::filesystem::copy_options::overwrite_existing);
      }
    } else {
      if (!safe_name(from) || !std::filesystem::exists(directory() / from / "map.yaml")) {
        return msgs::String{json_reply(false, "새 이름으로 저장하려면 원본 지도(from)가 필요하다")};
      }
      std::filesystem::create_directories(dir);
      for (const char* file : {"map.pgm", "map.yaml", "markers.yaml"}) {
        if (std::filesystem::exists(directory() / from / file)) {
          std::filesystem::copy_file(directory() / from / file, dir / file, std::filesystem::copy_options::overwrite_existing);
        }
      }
    }
    const auto write = [&dir](const char* file, const std::string& content) {
      const auto tmp = dir / (std::string(file) + ".tmp");
      {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        out.write(content.data(), static_cast<std::streamsize>(content.size()));
        if (!out) throw std::runtime_error(std::string(file) + " 쓰기 실패");
      }
      std::filesystem::rename(tmp, dir / file);
    };
    if (total > 0) write("map.pgm", whole);
    if (!yaml.empty()) write("map.yaml", yaml);
  } catch (const std::exception& error) {
    return msgs::String{json_reply(false, error.what())};
  }
  const Json& start = params["start"];
  const bool move_start = start.is_object();
  if (move_start) {
    try {  // role=start 마커 (없으면 robot_home 을 만든다) 를 옮긴다
      const auto path = (dir / "markers.yaml").string();
      msgs::MapMarkers markers = std::filesystem::exists(path) ? load_markers(path) : msgs::MapMarkers{};
      msgs::MapMarker* found = nullptr;
      for (auto& marker : markers.markers) {
        if (marker_property(marker.properties, "role") == start_marker_role_.value()) found = &marker;
      }
      if (!found) {
        markers.markers.push_back({});
        found = &markers.markers.back();
        found->name = "robot_home";
        found->kind = "home";
        found->properties.push_back({"role", start_marker_role_.value()});
      }
      found->pose.position.x = start["x"].as_double();
      found->pose.position.y = start["y"].as_double();
      found->pose.orientation = tfmath::from_yaw(start["yaw"].as_double());
      save_markers(markers, path);
    } catch (const std::exception& error) {
      return msgs::String{json_reply(false, std::string("출발 위치 저장 실패: ") + error.what())};
    }
  }
  const bool reload = loaded_name() == name;
  // 출발 위치를 옮겼으면 그 자리에서 시작하게 다시 불러온다. 칸만 고쳤으면 로봇 자세는 이어서.
  if (reload) {
    if (move_start) load_map(name, std::nullopt); else on_load(msgs::nav2::LoadMapRequest{name});
  }
  refresh();
  publish_status("edited " + name);
  return msgs::String{json_reply(true, reload ? "저장하고 다시 불러왔다" : "저장했다")};
}

msgs::nav2::DeleteMapResponse MapCatalog::on_delete(const msgs::nav2::DeleteMapRequest& request) {
  msgs::nav2::DeleteMapResponse response;
  std::string name = request.map_url;
  const std::string suffix = "/map.yaml";
  if (name.size() > suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
    name = name.substr(0, name.size() - suffix.size());
  }
  if (!safe_name(name)) {
    response.message = "invalid map name: " + name;
    publish_status(response.message);
    return response;
  }
  bool was_loaded = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (loaded_name_ == name) {
      loaded_name_.clear();
      was_loaded = true;
    }
  }
  std::error_code error;
  const auto removed = std::filesystem::remove_all(directory() / name, error);
  if (error) {
    response.message = "delete failed: " + name + " (" + error.message() + ")";
    publish_status(response.message);
    return response;
  }
  if (removed == 0) {
    response.message = "map not found: " + name;
    publish_status(response.message);
    return response;
  }
  if (was_loaded) {
    try {
      call_service<msgs::Empty, msgs::Empty>(map_server_.value() + "/unload_map", msgs::Empty{});
    } catch (const std::exception& exception) {
      logger().warn("map_server unload 실패: %s", exception.what());
    }
    set_slam_mode("idle");
    sync_markers("clear", name);
    set_state_map("");
    publish_map_name();
  }
  response.result = true;
  response.message = "deleted " + name;
  publish_status(response.message);
  refresh();
  return response;
}

msgs::Empty MapCatalog::on_unload(const msgs::Empty&) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    loaded_name_.clear();
  }
  try {
    call_service<msgs::Empty, msgs::Empty>(map_server_.value() + "/unload_map", msgs::Empty{});
  } catch (const std::exception& error) {
    logger().warn("map_server unload 실패: %s", error.what());
  }
  set_slam_mode("idle");
  sync_markers("clear", {});
  set_state_map("");
  publish_map_name();
  publish_status("map unloaded");
  refresh();
  return msgs::Empty{};
}

msgs::Bool MapCatalog::on_set_slam_mode(const msgs::String& request) {
  const std::string& mode = request.data;
  if (mode != "mapping" && mode != "localization" && mode != "idle") {
    publish_status("invalid slam mode: " + mode);
    return msgs::Bool{false};
  }
  const bool applied = set_slam_mode(mode);
  if (applied && mode == "mapping") {
    // 새 지도는 좌표계가 다르다: 옛 지도의 마커를 비우고 그 파일과의 연결도 끊는다.
    // (끊지 않으면 SLAM 중에 찍은 마커가 옛 지도의 markers.yaml 에 자동 저장된다.)
    // SLAM 중 마커는 메모리에만 있고, 이 지도를 저장할 때 그 폴더에 같이 저장된다.
    sync_markers("clear", {});
    // 새 SLAM은 빈 지도에서 시작한다. 예전에 load한 지도가 map_server에 남아 있으면
    // costmap/웹 UI가 옛 지도를 계속 보여주므로 함께 내린다.
    bool had_loaded = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      had_loaded = !loaded_name_.empty();
      loaded_name_.clear();
    }
    if (had_loaded) {
      try {
        (void)call_service<msgs::Empty, msgs::Empty>(map_server_.value() + "/unload_map",
                                                     msgs::Empty{});
      } catch (const std::exception& error) {
        logger().warn("mapping 전환: map_server unload 실패: %s", error.what());
      }
      publish_map_name();
    }
    set_state_map("");  // 새 지도를 만드는 중 — 저장하면 그 이름이 지금 지도가 된다
  }
  publish_status(applied ? "slam mode: " + mode : "slam mode 실패: " + mode);
  return msgs::Bool{applied};
}

}  // namespace srf::nodes
