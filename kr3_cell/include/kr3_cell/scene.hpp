// Cell scene file (YAML) -> moveit_msgs CollisionObjects. No node code, unit tested.
#pragma once

#include <array>
#include <stdexcept>
#include <string>
#include <vector>

#include "moveit_msgs/msg/collision_object.hpp"

namespace kr3_cell
{

struct SceneItem
{
  std::string id;
  std::string type;                 // box | cylinder | sphere
  std::vector<double> size;         // box [x,y,z], cylinder [height, radius], sphere [radius]
  std::array<double, 3> position{};
  std::array<double, 4> orientation{0.0, 0.0, 0.0, 1.0};  // x, y, z, w
};

struct Scene
{
  std::string frame{"world"};
  std::vector<SceneItem> fixtures;  // static collision geometry
  std::vector<SceneItem> objects;   // pickable objects with known poses
};

class SceneError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

Scene load_scene(const std::string & path);        // throws SceneError
Scene parse_scene(const std::string & yaml_text);  // throws SceneError
void validate(const Scene & scene);                // throws SceneError

moveit_msgs::msg::CollisionObject make_object(
  const SceneItem & item, const std::string & frame,
  int8_t operation = moveit_msgs::msg::CollisionObject::ADD);
std::vector<moveit_msgs::msg::CollisionObject> scene_objects(const Scene & scene);

// Smallest horizontal width the fingers would close on [m].
double grasp_width(const SceneItem & item);
// Height of the item along z [m] (box z, cylinder height, sphere diameter).
double item_height(const SceneItem & item);

}  // namespace kr3_cell
