#include "kr3_common/fk_validation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace kr3_common::fk
{
namespace
{

std::vector<std::string> split(const std::string & line, char sep)
{
  std::vector<std::string> out;
  std::string cell;
  std::istringstream is(line);
  while (std::getline(is, cell, sep)) {
    const auto b = cell.find_first_not_of(" \t\r");
    const auto e = cell.find_last_not_of(" \t\r");
    out.push_back(b == std::string::npos ? "" : cell.substr(b, e - b + 1));
  }
  return out;
}

bool is_comment_or_blank(const std::string & line)
{
  const auto b = line.find_first_not_of(" \t\r");
  return b == std::string::npos || line[b] == '#';
}

}  // namespace

std::string Summary::text() const
{
  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "n=%d  pos err max %.3f mm  rms %.3f mm  rot err max %.4f deg  -> P1 gate %s "
                "(needs n>=%d, <%.1f mm, <%.1f deg)",
                n, max_pos_mm, rms_pos_mm, max_rot_deg, passed ? "PASS" : "FAIL",
                kGateMinPoses, kGatePosMm, kGateRotDeg);
  return buf;
}

std::vector<Row> read_rows(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {
    throw std::runtime_error("cannot open " + path);
  }
  std::string line;
  std::vector<std::string> header;
  while (std::getline(f, line)) {
    if (!is_comment_or_blank(line)) {
      header = split(line, ',');
      break;
    }
  }
  std::vector<std::string> missing;
  for (const auto & k : kCsvFields) {
    if (std::find(header.begin(), header.end(), k) == header.end()) {
      missing.push_back(k);
    }
  }
  if (!missing.empty()) {
    std::string m;
    for (const auto & k : missing) { m += k + " "; }
    throw std::runtime_error("CSV missing columns: " + m);
  }
  std::vector<Row> rows;
  while (std::getline(f, line)) {
    if (is_comment_or_blank(line)) {
      continue;
    }
    const auto cells = split(line, ',');
    Row r;
    for (const auto & k : kCsvFields) {
      const auto idx = std::find(header.begin(), header.end(), k) - header.begin();
      if (static_cast<std::size_t>(idx) >= cells.size()) {
        throw std::runtime_error("short CSV row: " + line);
      }
      r[k] = std::stod(cells[idx]);
    }
    rows.push_back(r);
  }
  return rows;
}

JointValues joints_from_row(const Row & row)
{
  JointValues q;
  for (std::size_t i = 0; i < kJoints.size(); ++i) {
    q[kJoints[i]] = deg2rad(row.at("a" + std::to_string(i + 1)));
  }
  return q;
}

std::vector<PoseError> compare(const UrdfKinematics & kin, const std::vector<Row> & rows,
                               const std::string & base, const std::string & tip)
{
  std::vector<PoseError> out;
  for (std::size_t i = 0; i < rows.size(); ++i) {
    const Row & r = rows[i];
    const Mat4 t_urdf = kin.fk(joints_from_row(r), base, tip);
    const Mat4 t_kuka = kuka_frame_to_matrix({r.at("x"), r.at("y"), r.at("z"), r.at("a"), r.at("b"), r.at("c")});
    const Vec3 d = (t_urdf.block<3, 1>(0, 3) - t_kuka.block<3, 1>(0, 3)) * 1000.0;
    out.push_back({static_cast<int>(i), d.norm(),
                   rotation_angle_deg(t_kuka.block<3, 3>(0, 0), t_urdf.block<3, 3>(0, 0)),
                   d.x(), d.y(), d.z()});
  }
  return out;
}

Summary summarize(const std::vector<PoseError> & errors)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  if (errors.empty()) {
    return {0, nan, nan, nan, false};
  }
  double max_p = 0, sum_sq = 0, max_r = 0;
  for (const auto & e : errors) {
    max_p = std::max(max_p, e.pos_err_mm);
    max_r = std::max(max_r, e.rot_err_deg);
    sum_sq += e.pos_err_mm * e.pos_err_mm;
  }
  const int n = static_cast<int>(errors.size());
  const bool passed = n >= kGateMinPoses && max_p < kGatePosMm && max_r < kGateRotDeg;
  return {n, max_p, std::sqrt(sum_sq / n), max_r, passed};
}

std::vector<Row> remove_tool(const std::vector<Row> & rows, const KukaFrame & tool)
{
  const Mat4 tool_inv = kuka_frame_to_matrix(tool).inverse();
  std::vector<Row> out = rows;
  for (Row & r : out) {
    const Mat4 tcp = kuka_frame_to_matrix({r.at("x"), r.at("y"), r.at("z"), r.at("a"), r.at("b"), r.at("c")});
    const KukaFrame f = matrix_to_kuka_frame(tcp * tool_inv);
    r["x"] = f.x; r["y"] = f.y; r["z"] = f.z;
    r["a"] = f.a; r["b"] = f.b; r["c"] = f.c;
  }
  return out;
}

std::vector<Row> synthesize_rows(const UrdfKinematics & kin,
                                 const std::vector<std::array<double, 6>> & joint_sets_deg,
                                 const std::string & base, const std::string & tip)
{
  std::vector<Row> rows;
  for (const auto & qd : joint_sets_deg) {
    JointValues q;
    Row row;
    for (std::size_t i = 0; i < 6; ++i) {
      q[kJoints[i]] = deg2rad(qd[i]);
      row["a" + std::to_string(i + 1)] = qd[i];
    }
    const KukaFrame f = matrix_to_kuka_frame(kin.fk(q, base, tip));
    row["x"] = f.x; row["y"] = f.y; row["z"] = f.z;
    row["a"] = f.a; row["b"] = f.b; row["c"] = f.c;
    rows.push_back(row);
  }
  return rows;
}

void write_rows_csv(const std::string & path, const std::vector<Row> & rows, const std::string & header_comment)
{
  std::ofstream f(path);
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
  f << header_comment;
  for (std::size_t i = 0; i < kCsvFields.size(); ++i) {
    f << (i ? "," : "") << kCsvFields[i];
  }
  f << "\n";
  char buf[64];
  for (const auto & r : rows) {
    for (std::size_t i = 0; i < kCsvFields.size(); ++i) {
      std::snprintf(buf, sizeof(buf), "%.3f", r.at(kCsvFields[i]));
      f << (i ? "," : "") << buf;
    }
    f << "\n";
  }
}

void write_errors_csv(const std::string & path, const std::vector<PoseError> & errors)
{
  std::ofstream f(path);
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
  f << "index,pos_err_mm,rot_err_deg,dx_mm,dy_mm,dz_mm\n";
  char buf[256];
  for (const auto & e : errors) {
    std::snprintf(buf, sizeof(buf), "%d,%.4f,%.5f,%.4f,%.4f,%.4f\n", e.index, e.pos_err_mm,
                  e.rot_err_deg, e.dx_mm, e.dy_mm, e.dz_mm);
    f << buf;
  }
}

}  // namespace kr3_common::fk
