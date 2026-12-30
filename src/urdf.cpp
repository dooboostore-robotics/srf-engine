#include "srf_engine/urdf.hpp"
#include "srf_engine/util/i18n/error.hpp"

#include <cctype>
#include <cstdlib>
#include <memory>
#include <set>
#include <sstream>
#include <utility>

namespace srf_engine {

namespace {

struct XmlNode {
  std::string name;
  std::map<std::string, std::string> attributes;
  std::vector<std::unique_ptr<XmlNode>> children;
};

void skip_space(std::string_view text, std::size_t& pos) {
  while (pos < text.size() && std::isspace(static_cast<unsigned char>(text[pos])) != 0) {
    ++pos;
  }
}

void skip_comment(std::string_view text, std::size_t& pos) {
  const std::size_t end = text.find("-->", pos + 4);
  if (end == std::string_view::npos) {
    throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.xml_a_comment_is_not");
  }
  pos = end + 3;
}

void skip_until(std::string_view text, std::size_t& pos, std::string_view terminator, const char* what) {
  const std::size_t end = text.find(terminator, pos);
  if (end == std::string_view::npos) {
    throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.xml_not_closed", what);
  }
  pos = end + terminator.size();
}

std::string decode_entities(std::string_view value) {
  std::string out;
  out.reserve(value.size());
  for (std::size_t i = 0; i < value.size(); ++i) {
    if (value[i] != '&') {
      out += value[i];
      continue;
    }
    const std::size_t semi = value.find(';', i + 1);
    if (semi == std::string_view::npos) {
      out += value[i];
      continue;
    }
    const std::string_view entity = value.substr(i + 1, semi - i - 1);
    if (entity == "amp") {
      out += '&';
    } else if (entity == "lt") {
      out += '<';
    } else if (entity == "gt") {
      out += '>';
    } else if (entity == "quot") {
      out += '"';
    } else if (entity == "apos") {
      out += '\'';
    } else {
      out += value.substr(i, semi - i + 1);
    }
    i = semi;
  }
  return out;
}

std::string parse_name(std::string_view text, std::size_t& pos) {
  const std::size_t start = pos;
  while (pos < text.size()) {
    const char c = text[pos];
    if (std::isspace(static_cast<unsigned char>(c)) != 0 || c == '/' || c == '>') {
      break;
    }
    ++pos;
  }
  if (pos == start) {
    throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.xml_a_tag_has_no");
  }
  return std::string(text.substr(start, pos - start));
}

XmlNode parse_xml(std::string_view text) {
  std::size_t pos = 0;
  std::vector<XmlNode*> stack;
  XmlNode document;
  document.name = "#document";
  stack.push_back(&document);

  while (pos < text.size()) {
    if (text[pos] != '<') {
      ++pos;  // 텍스트는 쓰지 않는다
      continue;
    }
    if (text.compare(pos, 4, "<!--") == 0) {
      skip_comment(text, pos);
      continue;
    }
    if (text.compare(pos, 2, "<?") == 0) {
      skip_until(text, pos, "?>", "the XML declaration");
      continue;
    }
    if (text.compare(pos, 2, "<!") == 0) {
      skip_until(text, pos, ">", "DOCTYPE");
      continue;
    }
    if (text.compare(pos, 2, "</") == 0) {
      pos += 2;
      skip_space(text, pos);
      const std::string name = parse_name(text, pos);
      skip_space(text, pos);
      if (pos >= text.size() || text[pos] != '>') {
        throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.xml_wrong_closing_tag", name.c_str());
      }
      ++pos;
      if (stack.size() <= 1 || stack.back()->name != name) {
        throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.xml_tags_do_not_match", name.c_str());
      }
      stack.pop_back();
      continue;
    }

    ++pos;  // '<'
    skip_space(text, pos);
    const std::string name = parse_name(text, pos);
    auto node = std::make_unique<XmlNode>();
    node->name = name;
    bool self_closing = false;
    while (pos < text.size()) {
      skip_space(text, pos);
      if (pos >= text.size()) {
        break;
      }
      if (text[pos] == '/') {
        ++pos;
        if (pos < text.size() && text[pos] == '>') {
          ++pos;
          self_closing = true;
        }
        break;
      }
      if (text[pos] == '>') {
        ++pos;
        break;
      }
      const std::size_t key_start = pos;
      while (pos < text.size() && text[pos] != '=' && std::isspace(static_cast<unsigned char>(text[pos])) == 0 &&
             text[pos] != '>' && text[pos] != '/') {
        ++pos;
      }
      const std::string key(text.substr(key_start, pos - key_start));
      skip_space(text, pos);
      std::string value;
      if (pos < text.size() && text[pos] == '=') {
        ++pos;
        skip_space(text, pos);
        if (pos >= text.size() || (text[pos] != '"' && text[pos] != '\'')) {
          throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.xml_the_value_does_not", name.c_str(), key.c_str());
        }
        const char quote = text[pos++];
        const std::size_t value_start = pos;
        while (pos < text.size() && text[pos] != quote) {
          ++pos;
        }
        if (pos >= text.size()) {
          throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.xml_the_value_is_not", name.c_str(), key.c_str());
        }
        value = decode_entities(text.substr(value_start, pos - value_start));
        ++pos;
      }
      if (!key.empty()) {
        node->attributes[key] = value;
      } else {
        ++pos;
      }
    }
    XmlNode* raw = node.get();
    stack.back()->children.push_back(std::move(node));
    if (!self_closing) {
      stack.push_back(raw);
    }
  }
  if (stack.size() != 1) {
    throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.xml_the_tag_is_not", stack.back()->name.c_str());
  }
  if (document.children.size() != 1) {
    throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.xml_there_must_be_exactly");
  }
  XmlNode root = std::move(*document.children.front());
  return root;
}

const XmlNode* child(const XmlNode& node, const std::string& name) {
  for (const auto& item : node.children) {
    if (item->name == name) {
      return item.get();
    }
  }
  return nullptr;
}

std::vector<const XmlNode*> children(const XmlNode& node, const std::string& name) {
  std::vector<const XmlNode*> result;
  for (const auto& item : node.children) {
    if (item->name == name) {
      result.push_back(item.get());
    }
  }
  return result;
}

const std::string& attribute(const XmlNode& node, const std::string& name, bool required = false) {
  static const std::string empty;
  auto it = node.attributes.find(name);
  if (it == node.attributes.end()) {
    if (required) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.has_no_attribute", node.name.c_str(), name.c_str());
    }
    return empty;
  }
  return it->second;
}

std::array<double, 3> floats3(const std::string& text, const std::array<double, 3>& fallback, const std::string& where) {
  if (text.empty()) {
    return fallback;
  }
  std::istringstream stream(text);
  std::array<double, 3> result{};
  if (!(stream >> result[0] >> result[1] >> result[2])) {
    throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.not_three_numbers", where.c_str(), text.c_str());
  }
  std::string extra;
  if (stream >> extra) {
    throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.too_many_numbers", where.c_str(), text.c_str());
  }
  return result;
}

double number(const std::string& text, const std::string& where) {
  if (text.empty()) {
    throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.no_value", where.c_str());
  }
  char* end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  if (end == text.c_str() || *end != '\0') {
    throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.not_a_number", where.c_str(), text.c_str());
  }
  return value;
}

UrdfGeometry parse_geometry(const XmlNode& geometry, const std::string& where) {
  UrdfGeometry result;
  if (const XmlNode* box = child(geometry, "box"); box != nullptr) {
    result.type = UrdfGeometryType::Box;
    result.size = floats3(attribute(*box, "size"), {0.0, 0.0, 0.0}, where + " box size");
  } else if (const XmlNode* cylinder = child(geometry, "cylinder"); cylinder != nullptr) {
    result.type = UrdfGeometryType::Cylinder;
    result.radius = number(attribute(*cylinder, "radius"), where + " cylinder radius");
    result.length = number(attribute(*cylinder, "length"), where + " cylinder length");
  } else if (const XmlNode* sphere = child(geometry, "sphere"); sphere != nullptr) {
    result.type = UrdfGeometryType::Sphere;
    result.radius = number(attribute(*sphere, "radius"), where + " sphere radius");
  } else if (const XmlNode* mesh = child(geometry, "mesh"); mesh != nullptr) {
    result.type = UrdfGeometryType::Mesh;
    result.filename = attribute(*mesh, "filename");
    result.scale = floats3(attribute(*mesh, "scale"), {1.0, 1.0, 1.0}, where + " mesh scale");
  }
  return result;
}

std::vector<UrdfVisual> parse_visuals(const XmlNode& link, const std::string& tag, const std::string& where) {
  std::vector<UrdfVisual> result;
  for (const XmlNode* item : children(link, tag)) {
    UrdfVisual visual;
    if (const XmlNode* origin = child(*item, "origin"); origin != nullptr) {
      visual.xyz = floats3(attribute(*origin, "xyz"), {0.0, 0.0, 0.0}, where + " origin xyz");
      visual.rpy = floats3(attribute(*origin, "rpy"), {0.0, 0.0, 0.0}, where + " origin rpy");
    }
    if (const XmlNode* geometry = child(*item, "geometry"); geometry != nullptr) {
      visual.geometry = parse_geometry(*geometry, where);
    }
    if (const XmlNode* material = child(*item, "material"); material != nullptr) {
      visual.material = attribute(*material, "name");
    }
    result.push_back(std::move(visual));
  }
  return result;
}

}  // namespace

UrdfRobot parse_urdf(std::string_view text, const std::map<std::string, std::string>& xacro_args) {
  std::string source(text);
  for (const auto& [key, value] : xacro_args) {
    const std::string pattern = "${" + key + "}";
    std::size_t pos = 0;
    while ((pos = source.find(pattern, pos)) != std::string::npos) {
      source.replace(pos, pattern.size(), value);
      pos += value.size();
    }
  }
  const XmlNode root = parse_xml(source);
  if (root.name != "robot") {
    throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.the_top_tag_is_not", root.name.c_str());
  }

  UrdfRobot robot;
  robot.name = attribute(root, "name");

  // 재질: 최상위 <material>과, visual 안에 색을 직접 적은 <material>(URDF 규격상 허용). 같은 이름이면 최상위가 우선.
  const auto read_material = [&robot](const XmlNode& material, bool overwrite) {
    const std::string name = attribute(material, "name");
    const XmlNode* color = child(material, "color");
    if (name.empty() || (color == nullptr && !overwrite)) {
      return;
    }
    std::array<double, 4> rgba{1.0, 1.0, 1.0, 1.0};
    if (color != nullptr) {
      const std::string text_value = attribute(*color, "rgba");
      std::istringstream stream(text_value);
      if (!(stream >> rgba[0] >> rgba[1] >> rgba[2] >> rgba[3])) {
        throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.material_cannot_read_the_color", name.c_str(), text_value.c_str());
      }
    }
    if (overwrite) {
      robot.materials[name] = rgba;
    } else {
      robot.materials.emplace(name, rgba);
    }
  };
  for (const XmlNode* material : children(root, "material")) {
    read_material(*material, true);
  }
  for (const XmlNode* link : children(root, "link")) {
    for (const XmlNode* visual : children(*link, "visual")) {
      if (const XmlNode* material = child(*visual, "material"); material != nullptr) {
        read_material(*material, false);
      }
    }
  }

  for (const XmlNode* link : children(root, "link")) {
    const std::string name = attribute(*link, "name");
    if (name.empty()) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.a_link_has_no_name");
    }
    if (robot.find_link(name) != nullptr) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.two_links_have_the_same", name.c_str());
    }
    UrdfLink parsed;
    parsed.name = name;
    parsed.visuals = parse_visuals(*link, "visual", "link " + name);
    parsed.collisions = parse_visuals(*link, "collision", "link " + name);
    if (const XmlNode* inertial = child(*link, "inertial"); inertial != nullptr) {
      if (const XmlNode* mass = child(*inertial, "mass"); mass != nullptr) parsed.mass = number(attribute(*mass, "value"), "link " + name + " mass");
      if (const XmlNode* origin = child(*inertial, "origin"); origin != nullptr) parsed.center_of_mass = floats3(attribute(*origin, "xyz"), {0.0, 0.0, 0.0}, "link " + name + " inertial origin xyz");
    }
    robot.links.push_back(std::move(parsed));
  }

  static const std::array<const char*, 6> joint_types = {"fixed", "continuous", "revolute",
                                                         "prismatic", "floating", "planar"};
  for (const XmlNode* joint : children(root, "joint")) {
    UrdfJoint parsed;
    parsed.name = attribute(*joint, "name");
    parsed.type = attribute(*joint, "type");
    if (parsed.name.empty()) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.a_joint_has_no_name");
    }
    bool known_type = false;
    for (const char* type : joint_types) {
      known_type = known_type || parsed.type == type;
    }
    if (!known_type) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.joint_wrong_type", parsed.name.c_str(), parsed.type.c_str());
    }
    const XmlNode* parent = child(*joint, "parent");
    const XmlNode* child_link = child(*joint, "child");
    if (parent == nullptr || child_link == nullptr) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.joint_no_parent_or_child", parsed.name.c_str());
    }
    parsed.parent = attribute(*parent, "link");
    parsed.child = attribute(*child_link, "link");
    if (parsed.parent.empty() || parsed.child.empty()) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.joint_no_parent_link_or", parsed.name.c_str());
    }
    if (const XmlNode* origin = child(*joint, "origin"); origin != nullptr) {
      parsed.xyz = floats3(attribute(*origin, "xyz"), {0.0, 0.0, 0.0}, "joint " + parsed.name + " origin xyz");
      parsed.rpy = floats3(attribute(*origin, "rpy"), {0.0, 0.0, 0.0}, "joint " + parsed.name + " origin rpy");
    }
    if (const XmlNode* axis = child(*joint, "axis"); axis != nullptr) {
      parsed.axis = floats3(attribute(*axis, "xyz"), {1.0, 0.0, 0.0}, "joint " + parsed.name + " axis");
    }
    if (const XmlNode* limit = child(*joint, "limit"); limit != nullptr) {
      const std::string lower = attribute(*limit, "lower");
      const std::string upper = attribute(*limit, "upper");
      const std::string velocity = attribute(*limit, "velocity");
      const std::string effort = attribute(*limit, "effort");
      parsed.has_limits = !lower.empty() && !upper.empty();
      if (parsed.has_limits) {
        parsed.lower = std::stod(lower);
        parsed.upper = std::stod(upper);
      }
      if (!velocity.empty()) {
        parsed.velocity = std::stod(velocity);
      }
      if (!effort.empty()) {
        parsed.effort = std::stod(effort);
      }
    }
    robot.joints.push_back(std::move(parsed));
  }

  if (robot.links.empty()) {
    throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.there_is_no_link");
  }
  std::map<std::string, std::string> parent_of;
  std::set<std::string> joint_names;
  for (const auto& joint : robot.joints) {
    if (!joint_names.insert(joint.name).second) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.two_joints_have_the_same", joint.name.c_str());
    }
    if (robot.find_link(joint.parent) == nullptr) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.joint_points_to_a_missing", joint.name.c_str(), joint.parent.c_str());
    }
    if (robot.find_link(joint.child) == nullptr) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.joint_points_to_a_missing", joint.name.c_str(), joint.child.c_str());
    }
    if (parent_of.count(joint.child) != 0) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.link_has_more_than_one", joint.child.c_str());
    }
    parent_of[joint.child] = joint.parent;
  }
  std::vector<std::string> roots;
  for (const auto& link : robot.links) {
    if (parent_of.count(link.name) == 0) {
      roots.push_back(link.name);
    }
  }
  if (roots.size() != 1) {
    throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.there_must_be_exactly_one");
  }
  robot.root = roots.front();
  for (const auto& link : robot.links) {
    std::string node = link.name;
    std::size_t hops = 0;
    while (parent_of.count(node) != 0) {
      node = parent_of[node];
      if (++hops > robot.links.size()) {
        throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.link_the_joints_go_in", link.name.c_str());
      }
    }
    if (node != robot.root) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.link_is_not_connected_to", link.name.c_str(), robot.root.c_str());
    }
    if (link.name.find("${") != std::string::npos) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.a_name_still_holds_an", link.name.c_str());
    }
  }
  for (const auto& joint : robot.joints) {
    if (joint.name.find("${") != std::string::npos) {
      throw i18n::ErrorOf<UrdfError>("srf-engine.urdf.a_name_still_holds_an", joint.name.c_str());
    }
  }
  return robot;
}

}  // namespace srf_engine
