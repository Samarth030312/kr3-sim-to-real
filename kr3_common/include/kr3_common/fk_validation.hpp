// Phase 1 FK validation: URDF forward kinematics vs smartPAD readings.
//
// Input rows: a1..a6 [deg] (smartPAD axis values) and x, y, z [mm], a, b, c [deg]
// (smartPAD Cartesian flange pose with TOOL 0 / BASE 0, i.e. $FLANGE in $ROBROOT).
// Exit gate (roadmap P1): max position error < 1 mm and max orientation error < 0.1 deg
// over at least 15 poses.
#pragma once

#include <array>
#include <map>
#include <string>
#include <vector>

#include "kr3_common/urdf_kinematics.hpp"

namespace kr3_common::fk
{

inline const std::array<std::string, 6> kJoints{
  "joint_a1", "joint_a2", "joint_a3", "joint_a4", "joint_a5", "joint_a6"};
inline const std::array<std::string, 12> kCsvFields{
  "a1", "a2", "a3", "a4", "a5", "a6", "x", "y", "z", "a", "b", "c"};

constexpr double kGatePosMm = 1.0;
constexpr double kGateRotDeg = 0.1;
constexpr int kGateMinPoses = 15;

using Row = std::map<std::string, double>;

struct PoseError
{
  int index;
  double pos_err_mm, rot_err_deg, dx_mm, dy_mm, dz_mm;
};

struct Summary
{
  int n;
  double max_pos_mm, rms_pos_mm, max_rot_deg;
  bool passed;
  std::string text() const;
};

/// Reads a CSV with the 12 columns above; lines starting with '#' are comments.
/// Throws std::runtime_error on missing columns or bad numbers.
std::vector<Row> read_rows(const std::string & path);
JointValues joints_from_row(const Row & row);
std::vector<PoseError> compare(const UrdfKinematics & kin, const std::vector<Row> & rows,
                               const std::string & base = "base", const std::string & tip = "flange");
Summary summarize(const std::vector<PoseError> & errors);
/// Rows read with a tool active (smartPAD shows the TCP of $TOOL, BASE 0): replaces x..c by the
/// flange pose, flange = display * tool^-1. `tool` = the controller's TOOL_DATA[n] (mm, deg).
std::vector<Row> remove_tool(const std::vector<Row> & rows, const KukaFrame & tool);
/// smartPAD-style rows computed from the model itself (self-tests and templates only).
std::vector<Row> synthesize_rows(const UrdfKinematics & kin,
                                 const std::vector<std::array<double, 6>> & joint_sets_deg,
                                 const std::string & base = "base", const std::string & tip = "flange");
void write_rows_csv(const std::string & path, const std::vector<Row> & rows, const std::string & header_comment);
void write_errors_csv(const std::string & path, const std::vector<PoseError> & errors);

}  // namespace kr3_common::fk
