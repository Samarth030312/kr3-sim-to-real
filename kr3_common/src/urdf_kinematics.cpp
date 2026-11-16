#include "kr3_common/urdf_kinematics.hpp"

#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace kr3_common
{
namespace
{

std::vector<double> parse_doubles(const char * s, std::size_t n, double fallback)
{
  std::vector<double> out(n, fallback);
  if (s == nullptr) {
    return out;
  }
  std::istringstream is(s);
  for (std::size_t i = 0; i < n; ++i) {
    if (!(is >> out[i])) {
      throw std::runtime_error(std::string("cannot parse numbers from '") + s + "'");
    }
  }
  return out;
}

Mat4 parse_origin(const tinyxml2::XMLElement * e)
{
  Mat4 t = Mat4::Identity();
  if (e == nullptr) {
    return t;
  }
  const auto xyz = parse_doubles(e->Attribute("xyz"), 3, 0.0);
  const auto rpy = parse_doubles(e->Attribute("rpy"), 3, 0.0);
  t.block<3, 3>(0, 0) = rpy_to_matrix(rpy[0], rpy[1], rpy[2]);
  t.block<3, 1>(0, 3) = Vec3(xyz[0], xyz[1], xyz[2]);
  return t;
}

std::optional<double> opt_attr(const tinyxml2::XMLElement * e, const char * name)
{
  if (e == nullptr || e->Attribute(name) == nullptr) {
    return std::nullopt;
  }
  return std::stod(e->Attribute(name));
}

}  // namespace

UrdfKinematics::UrdfKinematics(const std::string & urdf_xml)
{
  tinyxml2::XMLDocument doc;
  if (doc.Parse(urdf_xml.c_str()) != tinyxml2::XML_SUCCESS) {
    throw std::runtime_error(std::string("URDF parse error: ") + doc.ErrorStr());
  }
  const auto * robot = doc.FirstChildElement("robot");
  if (robot == nullptr) {
    throw std::runtime_error("URDF has no <robot> element");
  }
  robot_name_ = robot->Attribute("name") ? robot->Attribute("name") : "";
  for (auto * l = robot->FirstChildElement("link"); l; l = l->NextSiblingElement("link")) {
    links_.emplace_back(l->Attribute("name"));
  }
  for (auto * je = robot->FirstChildElement("joint"); je; je = je->NextSiblingElement("joint")) {
    Joint j;
    j.name = je->Attribute("name");
    j.type = je->Attribute("type");
    j.parent = je->FirstChildElement("parent")->Attribute("link");
    j.child = je->FirstChildElement("child")->Attribute("link");
    j.origin = parse_origin(je->FirstChildElement("origin"));
    if (const auto * ax = je->FirstChildElement("axis")) {
      const auto a = parse_doubles(ax->Attribute("xyz"), 3, 0.0);
      j.axis = Vec3(a[0], a[1], a[2]);
    }
    const auto * lim = je->FirstChildElement("limit");
    j.lower = opt_attr(lim, "lower");
    j.upper = opt_attr(lim, "upper");
    j.velocity = opt_attr(lim, "velocity");
    if (const auto * m = je->FirstChildElement("mimic")) {
      j.mimic = std::string(m->Attribute("joint"));
      j.multiplier = opt_attr(m, "multiplier").value_or(1.0);
      j.offset = opt_attr(m, "offset").value_or(0.0);
    }
    parent_joint_[j.child] = j.name;
    joint_order_.push_back(j.name);
    joints_[j.name] = j;
  }
}

UrdfKinematics UrdfKinematics::from_file(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {
    throw std::runtime_error("cannot open " + path);
  }
  std::stringstream ss;
  ss << f.rdbuf();
  return UrdfKinematics(ss.str());
}

bool UrdfKinematics::has_link(const std::string & name) const
{
  return std::find(links_.begin(), links_.end(), name) != links_.end();
}

std::vector<std::string> UrdfKinematics::movable_joints() const
{
  std::vector<std::string> out;
  for (const auto & n : joint_order_) {
    const Joint & j = joints_.at(n);
    if ((j.type == "revolute" || j.type == "continuous" || j.type == "prismatic") && !j.mimic) {
      out.push_back(n);
    }
  }
  return out;
}

std::vector<const Joint *> UrdfKinematics::chain(const std::string & base, const std::string & tip) const
{
  std::vector<const Joint *> out;
  std::string link = tip;
  while (link != base) {
    auto it = parent_joint_.find(link);
    if (it == parent_joint_.end()) {
      throw std::out_of_range("'" + base + "' is not an ancestor of '" + tip + "'");
    }
    const Joint & j = joints_.at(it->second);
    out.push_back(&j);
    link = j.parent;
  }
  std::reverse(out.begin(), out.end());
  return out;
}

double UrdfKinematics::value(const Joint & j, const JointValues & q) const
{
  if (j.mimic) {
    auto it = q.find(*j.mimic);
    return j.multiplier * (it == q.end() ? 0.0 : it->second) + j.offset;
  }
  auto it = q.find(j.name);
  return it == q.end() ? 0.0 : it->second;
}

Mat4 UrdfKinematics::joint_transform(const Joint & j, const JointValues & q) const
{
  Mat4 m = Mat4::Identity();
  if (j.type == "revolute" || j.type == "continuous") {
    m.block<3, 3>(0, 0) = Eigen::AngleAxisd(value(j, q), j.axis.normalized()).toRotationMatrix();
  } else if (j.type == "prismatic") {
    m.block<3, 1>(0, 3) = j.axis.normalized() * value(j, q);
  }
  return j.origin * m;
}

Mat4 UrdfKinematics::to_root(const std::string & link, const JointValues & q) const
{
  Mat4 t = Mat4::Identity();
  std::string l = link;
  for (auto it = parent_joint_.find(l); it != parent_joint_.end(); it = parent_joint_.find(l)) {
    const Joint & j = joints_.at(it->second);
    t = joint_transform(j, q) * t;
    l = j.parent;
  }
  return t;
}

Mat4 UrdfKinematics::fk(const JointValues & q, const std::string & base, const std::string & tip) const
{
  for (const auto & n : {base, tip}) {
    if (!has_link(n)) {
      throw std::out_of_range("unknown link '" + n + "'");
    }
  }
  return to_root(base, q).inverse() * to_root(tip, q);
}

bool UrdfKinematics::within_limits(const JointValues & q, double margin) const
{
  for (const auto & [name, v] : q) {
    auto it = joints_.find(name);
    if (it == joints_.end() || !it->second.lower || !it->second.upper) {
      continue;
    }
    if (v < *it->second.lower + margin || v > *it->second.upper - margin) {
      return false;
    }
  }
  return true;
}

}  // namespace kr3_common
