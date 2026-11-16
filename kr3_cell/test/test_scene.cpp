#include <gtest/gtest.h>

#include <set>
#include <string>

#include "kr3_cell/scene.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"

using namespace kr3_cell;

namespace
{
const std::string CFG = std::string(KR3_CELL_SOURCE_DIR) + "/config/cell.yaml";

const SceneItem & find(const std::vector<SceneItem> & v, const std::string & id)
{
  for (const auto & i : v) {
    if (i.id == id) {return i;}
  }
  throw std::runtime_error("missing " + id);
}
}  // namespace

TEST(Scene, DefaultSceneLoads)
{
  auto scene = load_scene(CFG);
  auto objs = scene_objects(scene);
  std::set<std::string> ids;
  for (const auto & o : objs) {ids.insert(o.id);}
  for (const char * id : {"table", "back_wall", "tray", "block_1", "block_2", "block_3"}) {
    EXPECT_TRUE(ids.count(id)) << id;
  }
  const auto & table = objs.front();
  EXPECT_EQ(table.id, "table");
  EXPECT_EQ(table.primitives[0].type, shape_msgs::msg::SolidPrimitive::BOX);
  EXPECT_EQ(table.operation, moveit_msgs::msg::CollisionObject::ADD);
  EXPECT_EQ(table.header.frame_id, "world");
}

TEST(Scene, ObjectsRestOnTrayAndFitGripper)
{
  auto scene = load_scene(CFG);
  ASSERT_FALSE(scene.objects.empty());
  for (const auto & o : scene.objects) {
    EXPECT_NEAR(o.position[2] - item_height(o) / 2.0, 0.006, 1e-6) << o.id << " 1 mm above tray";
    EXPECT_LT(grasp_width(o), 0.05) << o.id;  // default stroke
  }
}

TEST(Scene, ObjectPoseIsOnTheObject)
{
  auto scene = load_scene(CFG);
  auto b1 = make_object(find(scene.objects, "block_1"), scene.frame);
  EXPECT_NEAR(b1.pose.position.y, -0.12, 1e-12);
  EXPECT_DOUBLE_EQ(b1.pose.orientation.w, 1.0);
  EXPECT_DOUBLE_EQ(b1.primitive_poses[0].orientation.w, 1.0);
  EXPECT_DOUBLE_EQ(b1.primitive_poses[0].position.x, 0.0);
}

TEST(Scene, Widths)
{
  SceneItem box{"b", "box", {0.04, 0.03, 0.05}, {}, {0, 0, 0, 1}};
  SceneItem cyl{"c", "cylinder", {0.05, 0.014}, {}, {0, 0, 0, 1}};
  EXPECT_DOUBLE_EQ(grasp_width(box), 0.03);
  EXPECT_DOUBLE_EQ(grasp_width(cyl), 0.028);
  EXPECT_DOUBLE_EQ(item_height(cyl), 0.05);
}

TEST(Scene, ValidationErrors)
{
  EXPECT_THROW(parse_scene("objects:\n  - {id: a, type: box, size: [1, 1], position: [0, 0, 0]}\n"),
    SceneError);
  EXPECT_THROW(parse_scene("objects:\n  - {id: a, type: cone, size: [1], position: [0, 0, 0]}\n"),
    SceneError);
  EXPECT_THROW(parse_scene("fixtures:\n  - {id: a, type: sphere, size: [1], position: [0, 0, 0]}\n"
    "objects:\n  - {id: a, type: sphere, size: [1], position: [0, 0, 0]}\n"), SceneError);
  EXPECT_THROW(parse_scene("objects:\n  - {id: a, type: sphere, size: [1], position: [0, 0]}\n"),
    SceneError);
  EXPECT_THROW(parse_scene("objects: [ {id: a"), SceneError);
  EXPECT_THROW(load_scene("/nonexistent/cell.yaml"), SceneError);
}

TEST(Scene, Orientation)
{
  auto s = parse_scene("frame: base\nobjects:\n  - {id: r, type: box, size: [0.1, 0.1, 0.1], "
      "position: [0, 0, 0], orientation: [0, 0, 0.7071068, 0.7071068]}\n");
  auto co = make_object(s.objects[0], s.frame);
  EXPECT_EQ(co.header.frame_id, "base");
  EXPECT_NEAR(co.pose.orientation.z, 0.7071068, 1e-9);
}
