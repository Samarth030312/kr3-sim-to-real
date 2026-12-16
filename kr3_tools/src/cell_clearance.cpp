// cell_clearance - how close did the arm come to each obstacle of a cell, over a recorded run.
// The check before an application runs on the real arm in a cell that is not the simulated one
// (envelope stage 3, docs/envelope_stage3.md "Real-cell clearance").
//
//   ros2 run kr3_tools cell_clearance <bag> <cell.yaml> [--margin 0.05] [--exclude id,id]
//                                     [--tool-link LINK] [--tool-radius 0.04] [--tool-offset x,y,z]
//                                     [--urdf FILE] [--every 5]
//   ros2 run kr3_tools cell_clearance --from-corners corners.csv > cell_real.yaml
//
// cell.yaml: the kr3_cell scene format; only `fixtures` of type box are obstacles (cylinders are
// taken as their bounding box), optional `yaw` [deg] about z. Frame = base_link.
// The arm: capsules upper arm, forearm, wrist, flange -> tool link (kr3_common/clearance.hpp).
// URDF from the bag's /robot_description (what the run used) unless --urdf is given; tool link
// defaults to gripper_tcp when the URDF has it, else tool0; --tool-offset x,y,z [mm] ends the tool
// capsule at that point in the KUKA flange frame instead (a TOOL_DATA TCP, e.g. 36.7,0.2,32.4). Every `every`-th /joint_states sample.
// Prints CSV per obstacle: obstacle,min_clearance_mm,segment,t_s,a1..a6_deg,pass
// Exit 0 if every obstacle keeps >= margin, 2 if not, 1 on errors.
//
// --from-corners: obstacles measured on the smartPAD (tool 0, base 0, display Cartesian, mm): one
// line per obstacle `id,x1,y1,z1,x2,y2,z2` with two opposite corners (any order); lines with #
// are comments. Prints the cell YAML (fixtures, axis-aligned boxes in metres).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>

#include "kr3_common/clearance.hpp"
#include "kr3_metrics/bag_tools.hpp"

using kr3_common::Box;
using kr3_common::Vec3;

namespace
{
std::vector<Box> read_obstacles(const std::string & path, const std::set<std::string> & exclude)
{
  const YAML::Node root = YAML::LoadFile(path);
  std::vector<Box> out;
  for (const auto & n : root["fixtures"]) {
    const auto id = n["id"].as<std::string>();
    if (exclude.count(id)) continue;
    const auto type = n["type"].as<std::string>();
    const auto sz = n["size"].as<std::vector<double>>();
    const auto p = n["position"].as<std::vector<double>>();
    Box b;
    b.id = id;
    b.center = Vec3(p.at(0), p.at(1), p.at(2));
    if (type == "box") {
      b.size = Vec3(sz.at(0), sz.at(1), sz.at(2));
    } else if (type == "cylinder") {  // [height, radius]
      b.size = Vec3(2 * sz.at(1), 2 * sz.at(1), sz.at(0));
    } else {
      throw std::runtime_error("fixture " + id + ": type " + type + " not supported");
    }
    if (n["yaw"]) b.yaw = n["yaw"].as<double>() * M_PI / 180.0;
    out.push_back(b);
  }
  if (out.empty()) throw std::runtime_error("no fixtures in " + path);
  return out;
}

struct Worst
{
  double c = 1e9;
  std::string seg;
  double t = 0;
  std::vector<double> q;
};

int from_corners(const std::string & path)
{
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot read " + path);
  std::printf("# real cell, measured on the smartPAD (tool 0, base 0): %s\nframe: world\nfixtures:\n", path.c_str());
  int n = 0;
  for (std::string line; std::getline(f, line);) {
    if (line.empty() || line[0] == '#') continue;
    std::stringstream ss(line);
    std::string id, cell;
    std::getline(ss, id, ',');
    double v[6];
    for (double & x : v) {
      if (!std::getline(ss, cell, ',')) throw std::runtime_error("need id + 6 numbers: " + line);
      x = std::stod(cell) * 1e-3;
    }
    const Vec3 a(v[0], v[1], v[2]), b(v[3], v[4], v[5]);
    const Vec3 c = 0.5 * (a + b), s = (a - b).cwiseAbs();
    std::printf("  - {id: %s, type: box, size: [%.3f, %.3f, %.3f], position: [%.3f, %.3f, %.3f]}\n", id.c_str(),
                s.x(), s.y(), s.z(), c.x(), c.y(), c.z());
    ++n;
  }
  if (n == 0) throw std::runtime_error("no obstacles in " + path);
  return 0;
}

int run(int argc, char ** argv)
{
  if (argc == 3 && std::string(argv[1]) == "--from-corners") return from_corners(argv[2]);
  if (argc < 3) {
    std::fprintf(stderr,
                 "usage: cell_clearance <bag> <cell.yaml> [--margin 0.05] [--exclude id,id] [--tool-link L]\n"
                 "                      [--tool-radius 0.04] [--tool-offset x,y,z] [--urdf FILE] [--every 5]\n"
                 "       cell_clearance --from-corners corners.csv\n");
    return 1;
  }
  const std::string bag = argv[1], cell = argv[2];
  double margin = 0.05, tool_radius = 0.04;
  int every = 5;
  std::string tool_link, urdf_file;
  Vec3 tool_offset = Vec3::Zero();
  bool has_offset = false;
  std::set<std::string> exclude;
  for (int i = 3; i + 1 < argc; i += 2) {
    const std::string k = argv[i], v = argv[i + 1];
    if (k == "--margin") margin = std::atof(v.c_str());
    else if (k == "--tool-radius") tool_radius = std::atof(v.c_str());
    else if (k == "--tool-link") tool_link = v;
    else if (k == "--urdf") urdf_file = v;
    else if (k == "--tool-offset") {
      std::stringstream ss(v);
      std::string c;
      for (int j = 0; j < 3; ++j) {
        if (!std::getline(ss, c, ',')) throw std::invalid_argument("--tool-offset x,y,z [mm]");
        tool_offset[j] = std::stod(c) * 1e-3;
      }
      has_offset = true;
    }
    else if (k == "--every") every = std::max(1, std::atoi(v.c_str()));
    else if (k == "--exclude") {
      std::stringstream ss(v);
      for (std::string id; std::getline(ss, id, ',');) exclude.insert(id);
    } else {
      throw std::invalid_argument("unknown option " + k);
    }
  }
  const auto obstacles = read_obstacles(cell, exclude);

  rosbag2_storage::StorageOptions so;
  so.uri = bag;
  so.storage_id = kr3_metrics::detect_storage(bag);
  rosbag2_cpp::Reader reader;
  reader.open(so, {"", ""});
  rclcpp::Serialization<sensor_msgs::msg::JointState> js_ser;
  rclcpp::Serialization<std_msgs::msg::String> str_ser;

  std::string urdf;
  if (!urdf_file.empty()) {
    std::ifstream f(urdf_file);
    urdf.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
  }
  std::unique_ptr<kr3_common::UrdfKinematics> kin;
  std::vector<kr3_common::Segment> segs;
  std::vector<Worst> worst(obstacles.size());
  std::vector<std::pair<int64_t, sensor_msgs::msg::JointState>> pending;  // before the URDF arrives
  int64_t t0 = -1;
  size_t n = 0, used = 0;

  auto evaluate = [&](int64_t stamp, const sensor_msgs::msg::JointState & m) {
    kr3_common::JointValues q;
    for (size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) q[m.name[i]] = m.position[i];
    for (int j = 1; j <= 6; ++j) {
      if (!q.count("joint_a" + std::to_string(j))) return;
    }
    const auto caps = kr3_common::arm_capsules(*kin, q, segs);
    for (size_t k = 0; k < obstacles.size(); ++k) {
      const auto h = kr3_common::min_clearance(caps, obstacles[k]);
      if (h.clearance < worst[k].c) {
        worst[k] = {h.clearance, h.segment, (stamp - t0) * 1e-9, {}};
        for (int j = 1; j <= 6; ++j) worst[k].q.push_back(q["joint_a" + std::to_string(j)] * 180.0 / M_PI);
      }
    }
    ++used;
  };
  auto make_kin = [&]() {
    kin = std::make_unique<kr3_common::UrdfKinematics>(urdf);
    if (tool_link.empty()) tool_link = has_offset ? "flange" : (kin->has_link("gripper_tcp") ? "gripper_tcp" : "tool0");
    segs = kr3_common::kr3_segments(tool_link, tool_radius, tool_offset);
    for (const auto & [stamp, m] : pending) evaluate(stamp, m);
    pending.clear();
  };
  if (!urdf.empty()) make_kin();

  while (reader.has_next()) {
    auto bm = reader.read_next();
    if (bm->topic_name == "/robot_description" && !kin) {
      rclcpp::SerializedMessage sm(*bm->serialized_data);
      std_msgs::msg::String s;
      str_ser.deserialize_message(&sm, &s);
      urdf = s.data;
      make_kin();
      continue;
    }
    if (bm->topic_name != "/joint_states") continue;
    if (t0 < 0) t0 = bm->time_stamp;
    if (n++ % static_cast<size_t>(every) != 0) continue;
    rclcpp::SerializedMessage sm(*bm->serialized_data);
    sensor_msgs::msg::JointState m;
    js_ser.deserialize_message(&sm, &m);
    if (kin) evaluate(bm->time_stamp, m);
    else pending.emplace_back(bm->time_stamp, m);
  }
  if (!kin) throw std::runtime_error("no /robot_description in the bag: give --urdf");
  if (used == 0) throw std::runtime_error("no /joint_states with all six joints");

  std::printf("# %zu samples, tool link %s + (%.1f %.1f %.1f) mm r %.0f mm, margin %.0f mm\n", used, tool_link.c_str(),
              tool_offset.x() * 1e3, tool_offset.y() * 1e3, tool_offset.z() * 1e3, tool_radius * 1e3, margin * 1e3);
  std::printf("obstacle,min_clearance_mm,segment,t_s,a1_deg,a2_deg,a3_deg,a4_deg,a5_deg,a6_deg,pass\n");
  bool ok = true;
  for (size_t k = 0; k < obstacles.size(); ++k) {
    const auto & w = worst[k];
    const bool pass = w.c >= margin;
    ok = ok && pass;
    std::printf("%s,%.1f,%s,%.2f", obstacles[k].id.c_str(), w.c * 1e3, w.seg.c_str(), w.t);
    for (double a : w.q) std::printf(",%.2f", a);
    std::printf(",%s\n", pass ? "PASS" : "FAIL");
  }
  return ok ? 0 : 2;
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    return run(argc, argv);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "cell_clearance: %s\n", e.what());
    return 1;
  }
}
