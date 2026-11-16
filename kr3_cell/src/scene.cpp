#include "kr3_cell/scene.hpp"

#include <algorithm>
#include <fstream>
#include <set>
#include <sstream>

#include "shape_msgs/msg/solid_primitive.hpp"
#include "yaml-cpp/yaml.h"

namespace kr3_cell
{
namespace
{
size_t dims_for(const std::string & type)
{
  if (type == "box") {return 3;}
  if (type == "cylinder") {return 2;}
  if (type == "sphere") {return 1;}
  return 0;
}

std::vector<SceneItem> parse_items(const YAML::Node & list, const char * what)
{
  std::vector<SceneItem> out;
  if (!list) {return out;}
  if (!list.IsSequence()) {throw SceneError(std::string(what) + " must be a list");}
  for (const auto & n : list) {
    SceneItem it;
    if (!n["id"] || !n["type"] || !n["size"] || !n["position"]) {
      throw SceneError(std::string(what) + ": every item needs id, type, size, position");
    }
    it.id = n["id"].as<std::string>();
    it.type = n["type"].as<std::string>();
    it.size = n["size"].as<std::vector<double>>();
    auto pos = n["position"].as<std::vector<double>>();
    if (pos.size() != 3) {throw SceneError(it.id + ": position needs 3 values");}
    std::copy(pos.begin(), pos.end(), it.position.begin());
    if (n["orientation"]) {
      auto q = n["orientation"].as<std::vector<double>>();
      if (q.size() != 4) {throw SceneError(it.id + ": orientation needs 4 values (x y z w)");}
      std::copy(q.begin(), q.end(), it.orientation.begin());
    }
    out.push_back(std::move(it));
  }
  return out;
}
}  // namespace

Scene parse_scene(const std::string & text)
{
  Scene s;
  try {
    YAML::Node root = YAML::Load(text);
    if (root["frame"]) {s.frame = root["frame"].as<std::string>();}
    s.fixtures = parse_items(root["fixtures"], "fixtures");
    s.objects = parse_items(root["objects"], "objects");
  } catch (const YAML::Exception & e) {
    throw SceneError(std::string("YAML error: ") + e.what());
  }
  validate(s);
  return s;
}

Scene load_scene(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {throw SceneError("cannot open scene file '" + path + "'");}
  std::stringstream ss;
  ss << f.rdbuf();
  return parse_scene(ss.str());
}

void validate(const Scene & scene)
{
  std::set<std::string> ids;
  auto check = [&](const SceneItem & it) {
      if (!ids.insert(it.id).second) {throw SceneError("duplicate id '" + it.id + "'");}
      const size_t n = dims_for(it.type);
      if (n == 0) {throw SceneError(it.id + ": unknown type " + it.type);}
      if (it.size.size() != n) {
        throw SceneError(it.id + ": " + it.type + " needs " + std::to_string(n) + " dimensions");
      }
    };
  for (const auto & it : scene.fixtures) {check(it);}
  for (const auto & it : scene.objects) {check(it);}
}

moveit_msgs::msg::CollisionObject make_object(const SceneItem & item, const std::string & frame,
                                              int8_t operation)
{
  using SP = shape_msgs::msg::SolidPrimitive;
  moveit_msgs::msg::CollisionObject co;
  co.header.frame_id = frame;
  co.id = item.id;
  SP prim;
  prim.type = item.type == "box" ? SP::BOX : item.type == "cylinder" ? SP::CYLINDER : SP::SPHERE;
  prim.dimensions.assign(item.size.begin(), item.size.end());
  co.pose.position.x = item.position[0];   // object pose in `frame`
  co.pose.position.y = item.position[1];
  co.pose.position.z = item.position[2];
  co.pose.orientation.x = item.orientation[0];
  co.pose.orientation.y = item.orientation[1];
  co.pose.orientation.z = item.orientation[2];
  co.pose.orientation.w = item.orientation[3];
  geometry_msgs::msg::Pose ident;          // primitive centred on the object pose
  ident.orientation.w = 1.0;
  co.primitives = {prim};
  co.primitive_poses = {ident};
  co.operation = operation;
  return co;
}

std::vector<moveit_msgs::msg::CollisionObject> scene_objects(const Scene & scene)
{
  std::vector<moveit_msgs::msg::CollisionObject> out;
  for (const auto & it : scene.fixtures) {out.push_back(make_object(it, scene.frame));}
  for (const auto & it : scene.objects) {out.push_back(make_object(it, scene.frame));}
  return out;
}

double grasp_width(const SceneItem & item)
{
  if (item.type == "box") {return std::min(item.size[0], item.size[1]);}
  if (item.type == "cylinder") {return 2.0 * item.size[1];}
  return 2.0 * item.size[0];
}

double item_height(const SceneItem & item)
{
  if (item.type == "box") {return item.size[2];}
  if (item.type == "cylinder") {return item.size[0];}
  return 2.0 * item.size[0];
}

}  // namespace kr3_cell
