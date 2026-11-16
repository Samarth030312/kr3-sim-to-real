#include "kr3_gz/scene_model.hpp"

#include <cmath>
#include <sstream>

#include <Eigen/Geometry>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace kr3_gz
{
namespace
{
using Prim = shape_msgs::msg::SolidPrimitive;

Eigen::Isometry3d iso(const geometry_msgs::msg::Pose & p)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translate(Eigen::Vector3d(p.position.x, p.position.y, p.position.z));
  Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
  if (q.norm() < 1e-9) q = Eigen::Quaterniond::Identity();
  t.rotate(q.normalized());
  return t;
}

const Prim * first_prim(const moveit_msgs::msg::CollisionObject & co)
{
  return co.primitives.empty() ? nullptr : &co.primitives.front();
}

std::string geometry(const Prim & p)
{
  std::ostringstream g;
  if (p.type == Prim::BOX && p.dimensions.size() >= 3) {
    g << "<box><size>" << p.dimensions[0] << " " << p.dimensions[1] << " " << p.dimensions[2] << "</size></box>";
  } else if (p.type == Prim::CYLINDER && p.dimensions.size() >= 2) {
    g << "<cylinder><length>" << p.dimensions[0] << "</length><radius>" << p.dimensions[1] << "</radius></cylinder>";
  } else if (p.type == Prim::SPHERE && !p.dimensions.empty()) {
    g << "<sphere><radius>" << p.dimensions[0] << "</radius></sphere>";
  }
  return g.str();
}
}  // namespace

std::optional<Pose> world_pose(const moveit_msgs::msg::CollisionObject & co)
{
  Eigen::Isometry3d t = iso(co.pose);
  if (!co.primitive_poses.empty()) t = t * iso(co.primitive_poses.front());
  Pose out;
  out.p = {t.translation().x(), t.translation().y(), t.translation().z()};
  const Eigen::Quaterniond q(t.rotation());
  out.q = {q.x(), q.y(), q.z(), q.w()};
  return out;
}

bool is_dynamic(const moveit_msgs::msg::CollisionObject & co, const ModelParams & mp)
{
  const Prim * p = first_prim(co);
  if (!p) return false;
  if (p->type == Prim::BOX && p->dimensions.size() >= 3) {
    return p->dimensions[0] <= mp.dynamic_max_width && p->dimensions[1] <= mp.dynamic_max_width;
  }
  if (p->type == Prim::CYLINDER && p->dimensions.size() >= 2) return 2.0 * p->dimensions[1] <= mp.dynamic_max_width;
  if (p->type == Prim::SPHERE && !p->dimensions.empty()) return 2.0 * p->dimensions[0] <= mp.dynamic_max_width;
  return false;
}

double mass_of(const moveit_msgs::msg::CollisionObject & co, const ModelParams & mp)
{
  const Prim * p = first_prim(co);
  if (!p) return 0.0;
  double v = 0.0;
  if (p->type == Prim::BOX && p->dimensions.size() >= 3) v = p->dimensions[0] * p->dimensions[1] * p->dimensions[2];
  if (p->type == Prim::CYLINDER && p->dimensions.size() >= 2) v = M_PI * p->dimensions[1] * p->dimensions[1] * p->dimensions[0];
  if (p->type == Prim::SPHERE && !p->dimensions.empty()) v = 4.0 / 3.0 * M_PI * std::pow(p->dimensions[0], 3);
  return mp.density * v;
}

std::string sdf_for(const moveit_msgs::msg::CollisionObject & co, bool dynamic, const ModelParams & mp,
                    bool collide)
{
  const Prim * p = first_prim(co);
  if (!p) return "";
  const std::string g = geometry(*p);
  if (g.empty()) return "";
  std::ostringstream s;
  s << "<?xml version=\"1.0\"?><sdf version=\"1.8\"><model name=\"" << co.id << "\">"
    << "<static>" << (dynamic ? "false" : "true") << "</static><link name=\"link\">";
  if (dynamic) {
    const double m = mass_of(co, mp);
    double ixx = 0, iyy = 0, izz = 0;
    if (p->type == Prim::BOX) {
      const double x = p->dimensions[0], y = p->dimensions[1], z = p->dimensions[2];
      ixx = m * (y * y + z * z) / 12; iyy = m * (x * x + z * z) / 12; izz = m * (x * x + y * y) / 12;
    } else if (p->type == Prim::CYLINDER) {
      const double h = p->dimensions[0], r = p->dimensions[1];
      ixx = iyy = m * (3 * r * r + h * h) / 12; izz = m * r * r / 2;
    } else {
      ixx = iyy = izz = 0.4 * m * p->dimensions[0] * p->dimensions[0];
    }
    s << "<inertial><mass>" << m << "</mass><inertia><ixx>" << ixx << "</ixx><iyy>" << iyy << "</iyy><izz>"
      << izz << "</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>";
  }
  if (collide) {
    s << "<collision name=\"collision\"><geometry>" << g << "</geometry><surface><friction><ode><mu>" << mp.mu
      << "</mu><mu2>" << mp.mu << "</mu2></ode></friction></surface></collision>";
  }
  s << "<visual name=\"visual\"><geometry>" << g << "</geometry><material>"
    << (dynamic ? "<ambient>0.9 0.45 0.1 1</ambient><diffuse>0.9 0.45 0.1 1</diffuse>"
                : "<ambient>0.6 0.6 0.62 1</ambient><diffuse>0.6 0.6 0.62 1</diffuse>")
    << "</material></visual></link></model></sdf>";
  return s.str();
}

double distance(const Pose & a, const Pose & b)
{
  const double dx = a.p[0] - b.p[0], dy = a.p[1] - b.p[1], dz = a.p[2] - b.p[2];
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace kr3_gz
