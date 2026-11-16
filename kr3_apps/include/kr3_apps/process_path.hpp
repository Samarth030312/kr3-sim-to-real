// Process-path engine shared by welding and dispensing.
//
// One "path" = approach (Pilz PTP) -> touch (LIN) -> process ON (digital output, ignition delay)
// -> segments at process travel speed (Pilz LIN for lines, Pilz CIRC for arcs, dense LIN for
// weave) -> process OFF -> retreat (LIN).
//
// The achieved TCP path (TF) is compared with the nominal path while the process is on; the
// bead is published as markers from the ACHIEVED path, so what you see is what the robot did.
#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "kr3_apps/path_geometry.hpp"
#include "kr3_apps/task_recorder.hpp"
#include "kr3_pick_place/motion.hpp"

namespace kr3_apps
{

struct ProcessParams
{
  std::string name{"weld"};            // "weld" | "dispense": step labels, marker namespace
  double travel_speed{0.008};          // [m/s] process speed along the path
  double cartesian_max_vel{0.25};      // Pilz max_trans_vel [m/s] (pilz cartesian limits)
  double approach_height{0.05};        // above the first/last path point [m]
  double approach_scaling{0.2};        // velocity scaling for touch/retreat near the work
  double standoff{0.0};                // TCP offset above the nominal path along +z [m]
  double work_angle_deg{0.0};
  double travel_angle_deg{10.0};       // + push / - drag
  double ignition_delay_s{0.2};        // arc ignition / flow start before travel
  double crater_fill_s{0.2};           // dwell at the end before process off
  std::string io_topic{"/io/arc_on"};
  std::string marker_topic{"/weld/bead"};
  double bead_width{0.005};            // marker width [m]
  std::array<float, 4> bead_rgba{0.30f, 0.30f, 0.33f, 1.0f};
  int weave_points_per_period{12};
};

struct IoEvent
{
  double t_s;
  bool on;
  Vec3 tcp;  // TCP position at the event
};

struct PathResult
{
  std::string id;
  bool ok{false};
  std::string failed_step;
  std::string detail;
  PathStats deviation;           // achieved vs nominal (or weave) path while process on
  double length_m{0.0};          // nominal path length
  double process_time_s{0.0};    // process ON duration
  double mean_speed_mps{0.0};    // achieved path length / process time
  std::vector<IoEvent> io;       // ON/OFF events of this path
  size_t samples{0};
};

class ProcessPath
{
public:
  ProcessPath(rclcpp::Node::SharedPtr node, kr3_pick_place::Motion & motion, TaskRecorder & rec,
              ProcessParams params);

  // Run consecutive segments as ONE process path (process stays on across segments).
  PathResult run(const std::string & id, const std::vector<Seam> & segments);

  const ProcessParams & params() const { return p_; }
  std::string json(const std::vector<PathResult> & results) const;

private:
  void set_io(bool on);
  void publish_bead(const std::string & id, const std::vector<Vec3> & pts);
  Eigen::Quaterniond orientation_for(const Seam & s) const;
  Vec3 up(const Vec3 & p) const { return p + Vec3(0, 0, p_.standoff); }

  rclcpp::Node::SharedPtr node_;
  kr3_pick_place::Motion & motion_;
  TaskRecorder & rec_;
  ProcessParams p_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr io_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr bead_pub_;
  visualization_msgs::msg::MarkerArray beads_;
  rclcpp::Time t0_;
  std::vector<IoEvent> current_io_;
  int marker_id_{0};
};

// Weld/dispense job file (YAML):
//   process: {travel_speed, approach_height, standoff, work_angle_deg, travel_angle_deg, ...}
//   paths:
//     - id: seam_1
//       segments:
//         - {type: line, start: [x,y,z], end: [x,y,z], weave: {amplitude: a, frequency: f}}
//         - {type: arc, start: [...], mid: [...], end: [...]}
struct ProcessJob
{
  ProcessParams params;
  std::vector<std::pair<std::string, std::vector<Seam>>> paths;
};
ProcessJob load_job(const std::string & path, ProcessParams defaults);

}  // namespace kr3_apps
