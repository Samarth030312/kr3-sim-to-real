// Phase 1 FK validation: URDF forward kinematics vs smartPAD readings.
//
//   fk_validate poses.csv --out fk_validation.csv
//   fk_validate --make-template poses_template.csv
//
// poses.csv columns: a1..a6 [deg] (smartPAD axis values), x,y,z [mm], a,b,c [deg]
// (smartPAD Cartesian pose with TOOL 0 / BASE 0 = $FLANGE in $ROBROOT). Lines starting with
// '#' are comments. Exit code 0 only if the P1 gate passes (>=15 poses, <1 mm, <0.1 deg).
// Errors that grow with reach -> a link length; a constant offset -> the base frame;
// errors in one joint's sign -> an axis direction.
#include <array>
#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "kr3_common/fk_validation.hpp"
#include "proc.hpp"

namespace fk = kr3_common::fk;

namespace
{
// spread over the workspace, away from A5 = 0 (wrist singularity)
const std::vector<std::array<double, 6>> kTemplatePoses{
  {0, -90, 90, 0, 45, 0}, {30, -80, 80, 20, 60, 10}, {-30, -100, 100, -20, 50, -10},
  {60, -60, 70, 45, 70, 90}, {-60, -110, 120, -45, 40, -90}, {90, -90, 60, 0, 30, 0},
  {-90, -70, 110, 30, 80, 45}, {120, -100, 90, -30, 60, -45}, {-120, -80, 100, 60, 45, 120},
  {15, -120, 140, 0, 35, 0}, {-15, -50, 50, 90, 90, 180}, {45, -130, 130, -90, 60, -180},
  {-45, -40, 30, 10, 100, 30}, {150, -90, 90, 0, 50, 0}, {-150, -90, 90, 0, -50, 0},
  {0, -90, 90, 120, -60, 200}, {10, -60, 100, -120, -45, -200}, {0, -110, 70, 0, 25, 0}};

int usage(int rc)
{
  std::fprintf(rc ? stderr : stdout,
               "usage: fk_validate [poses.csv] [--urdf FILE] [--base base] [--tip tool0]\n"
               "                   [--out errors.csv] [--make-template FILE]\n"
               "                   [--tool x,y,z,a,b,c]   readings taken with this TOOL_DATA active\n");
  return rc;
}
}  // namespace

int main(int argc, char ** argv)
{
  // tip tool0: the frame whose orientation matches the smartPAD Cartesian display (tool and base
  // $NULLFRAME). Measured 2026-11-08 on 12 poses: a constant 90.0 deg orientation error against
  // the URDF "flange" link, < 0.08 deg against "tool0" (11 of 12 poses).
  std::string csv, urdf_path, base = "base", tip = "tool0", out, make_template, tool_str;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&](std::string & dst) {
      if (i + 1 >= argc) { return false; }
      dst = argv[++i];
      return true;
    };
    if (a == "-h" || a == "--help") { return usage(0); }
    if (a == "--urdf") { if (!next(urdf_path)) { return usage(2); } }
    else if (a == "--base") { if (!next(base)) { return usage(2); } }
    else if (a == "--tip") { if (!next(tip)) { return usage(2); } }
    else if (a == "--out") { if (!next(out)) { return usage(2); } }
    else if (a == "--tool") { if (!next(tool_str)) { return usage(2); } }
    else if (a == "--make-template") { if (!next(make_template)) { return usage(2); } }
    else if (!a.empty() && a[0] != '-' && csv.empty()) { csv = a; }
    else {
      std::fprintf(stderr, "unknown argument '%s'\n", a.c_str());
      return usage(2);
    }
  }
  try {
    std::string urdf;
    if (!urdf_path.empty()) {
      urdf = kr3_tools::capture("cat '" + urdf_path + "'");
    } else {
      const std::string share = ament_index_cpp::get_package_share_directory("kr3_description");
      int rc = 0;
      urdf = kr3_tools::capture("xacro " + share + "/urdf/kr3r540.urdf.xacro gripper:=none 2>/dev/null", &rc);
      if (rc != 0) { throw std::runtime_error("xacro failed"); }
    }
    const kr3_common::UrdfKinematics kin(urdf);

    if (!make_template.empty()) {
      const auto rows = fk::synthesize_rows(kin, kTemplatePoses, base, tip);
      fk::write_rows_csv(make_template, rows,
                         "# SYNTHETIC rows computed from the URDF itself - NOT measurements.\n"
                         "# Replace x,y,z,a,b,c with the values read on the smartPAD at each pose.\n");
      std::printf("wrote %zu template rows to %s\n", rows.size(), make_template.c_str());
      return 0;
    }
    if (csv.empty()) {
      std::fprintf(stderr, "csv is required (or use --make-template)\n");
      return usage(2);
    }
    auto rows = fk::read_rows(csv);
    if (!tool_str.empty()) {  // readings taken with a tool active: x,y,z,a,b,c of TOOL_DATA[n]
      double t[6];
      char extra;
      if (std::sscanf(tool_str.c_str(), "%lf,%lf,%lf,%lf,%lf,%lf%c", &t[0], &t[1], &t[2], &t[3], &t[4], &t[5], &extra) != 6) {
        std::fprintf(stderr, "--tool needs x,y,z,a,b,c (mm, deg)\n");
        return usage(2);
      }
      rows = fk::remove_tool(rows, {t[0], t[1], t[2], t[3], t[4], t[5]});
      std::printf("readings converted from tool TCP (%s) to the flange\n", tool_str.c_str());
    }
    const auto errors = fk::compare(kin, rows, base, tip);
    for (const auto & e : errors) {
      std::printf("pose %2d: pos %7.3f mm (dx %+.3f dy %+.3f dz %+.3f)  rot %.4f deg\n",
                  e.index, e.pos_err_mm, e.dx_mm, e.dy_mm, e.dz_mm, e.rot_err_deg);
    }
    const auto s = fk::summarize(errors);
    std::printf("%s\n", s.text().c_str());
    if (!out.empty()) { fk::write_errors_csv(out, errors); }
    return s.passed ? 0 : 1;
  } catch (const std::exception & e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 3;
  }
}
