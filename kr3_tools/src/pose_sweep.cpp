// pose_sweep - random multi-axis poses around the start, all six axes moving together (P4 data).
//
//   ros2 run kr3_tools pose_sweep --ros-args -p poses:=100 -p amp_deg:=4.0 -p speed:=0.15
//     -p seed:=1 -p report_file:=/runs/pose_sweep.json
//
// The start is where the arm stands when the tool begins (the RSI start at L2/L3: the envelope is
// measured from there). Every pose draws each axis uniformly in [-amp, +amp] deg around the start
// and drives there on one synchronized cosine profile: all axes start and arrive together, the
// fastest axis peaks at `speed` rad/s (peak = pi/2 x mean). After `settle_s` the end error per axis
// is measured. The last move returns to the start. The cell must be ARMED (kuka_cli arm).
// Pass: every goal reached and every end error < 0.1 deg (exit 0), else exit 1.
// amp_deg must stay below the driver envelope (rsi_max_corr_deg, 5 deg at L3 today).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

using namespace std::chrono_literals;
using FJT = control_msgs::action::FollowJointTrajectory;

namespace
{
const std::vector<std::string> kArm = {"joint_a1", "joint_a2", "joint_a3", "joint_a4", "joint_a5", "joint_a6"};
constexpr double kDeg = 180.0 / M_PI;
constexpr double kDt = 0.02;  // trajectory sample spacing [s]
}  // namespace

static int run(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("pose_sweep");
  const int poses = static_cast<int>(node->declare_parameter<int>("poses", 50));
  const double amp = node->declare_parameter<double>("amp_deg", 4.0) / kDeg;
  const double speed = node->declare_parameter<double>("speed", 0.15);
  const double settle = node->declare_parameter<double>("settle_s", 0.6);
  const int seed = static_cast<int>(node->declare_parameter<int>("seed", 1));
  const auto report = node->declare_parameter<std::string>("report_file", "");
  if (poses < 1 || amp <= 0.0 || amp > 30.0 / kDeg || speed <= 0.0 || speed > 0.5) {
    std::fprintf(stderr, "pose_sweep: need poses >= 1, 0 < amp_deg <= 30, 0 < speed <= 0.5\n");
    return 2;
  }

  std::mutex mtx;
  std::map<std::string, double> pos;
  auto sub = node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(), [&](sensor_msgs::msg::JointState::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lk(mtx);
      for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) pos[m->name[i]] = m->position[i];
    });
  auto fjt = rclcpp_action::create_client<FJT>(node, "/joint_trajectory_controller/follow_joint_trajectory");
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread spin([&] { exec.spin(); });
  auto now_pos = [&]() {
    std::lock_guard<std::mutex> lk(mtx);
    std::vector<double> q;
    q.reserve(kArm.size());
    for (const auto & j : kArm) q.push_back(pos.count(j) ? pos.at(j) : NAN);
    return q;
  };
  auto finish = [&](int rc) {
    exec.cancel();
    spin.join();
    rclcpp::shutdown();
    return rc;
  };

  for (int i = 0; i < 100 && std::isnan(now_pos()[0]); ++i) std::this_thread::sleep_for(50ms);
  if (std::isnan(now_pos()[0]) || !fjt->wait_for_action_server(5s)) {
    std::fprintf(stderr, "pose_sweep: no joint states or no trajectory controller (is the cell ARMED?)\n");
    return finish(2);
  }
  const auto start = now_pos();
  std::mt19937 rng(static_cast<unsigned>(seed));
  std::uniform_real_distribution<double> u(-amp, amp);

  struct Result { std::vector<double> target; double duration, err_max; bool ok; };
  std::vector<Result> results;
  bool all_ok = true;
  for (int k = 0; k <= poses && rclcpp::ok(); ++k) {
    std::vector<double> target(6);
    for (int j = 0; j < 6; ++j) target[j] = (k == poses) ? start[j] : start[j] + u(rng);  // last: home
    const auto q0 = now_pos();
    double dmax = 0;
    for (int j = 0; j < 6; ++j) dmax = std::max(dmax, std::abs(target[j] - q0[j]));
    const double T = std::max(0.4, M_PI / 2.0 * dmax / speed);
    FJT::Goal g;
    g.trajectory.joint_names = kArm;
    const int steps = static_cast<int>(std::ceil(T / kDt - 1e-9));
    for (int s = 1; s <= steps; ++s) {
      const double t = std::min(s * kDt, T), x = t / T;
      const double sx = 0.5 * (1.0 - std::cos(M_PI * x)), vx = 0.5 * M_PI / T * std::sin(M_PI * x);
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      for (int j = 0; j < 6; ++j) {
        pt.positions.push_back(q0[j] + (target[j] - q0[j]) * sx);
        pt.velocities.push_back((target[j] - q0[j]) * vx);
      }
      pt.time_from_start = rclcpp::Duration::from_seconds(t);
      g.trajectory.points.push_back(pt);
    }
    auto gh_future = fjt->async_send_goal(g);
    bool ok = gh_future.wait_for(5s) == std::future_status::ready && gh_future.get();
    if (ok) {
      auto res = fjt->async_get_result(gh_future.get());
      ok = res.wait_for(std::chrono::duration<double>(T + 5.0)) == std::future_status::ready &&
           res.get().code == rclcpp_action::ResultCode::SUCCEEDED;
    }
    std::this_thread::sleep_for(std::chrono::duration<double>(settle));
    const auto q = now_pos();
    double err = 0;
    for (int j = 0; j < 6; ++j) err = std::max(err, std::abs(q[j] - target[j]));
    ok = ok && err * kDeg < 0.1;
    all_ok = all_ok && ok;
    results.push_back({target, T, err * kDeg, ok});
    RCLCPP_INFO(node->get_logger(), "pose %d/%d%s: %.2f s, max end error %.4f deg%s", k + 1, poses + 1,
                k == poses ? " (start)" : "", T, err * kDeg, ok ? "" : "  FAILED");
    if (!ok) break;
  }
  if (!report.empty()) {
    std::ofstream f(report);
    f << "{\"tool\": \"pose_sweep\", \"amp_deg\": " << amp * kDeg << ", \"speed_rad_s\": " << speed
      << ", \"seed\": " << seed << ", \"poses\": [";
    for (size_t i = 0; i < results.size(); ++i) {
      f << (i ? ", " : "") << "{\"target_deg\": [";
      for (int j = 0; j < 6; ++j) f << (j ? ", " : "") << results[i].target[j] * kDeg;
      f << "], \"duration_s\": " << results[i].duration << ", \"end_error_deg\": " << results[i].err_max
        << ", \"ok\": " << (results[i].ok ? "true" : "false") << "}";
    }
    f << "]}\n";
  }
  double worst = 0;
  for (const auto & r : results) worst = std::max(worst, r.err_max);
  std::printf("pose_sweep: %zu moves, max end error %.4f deg -> %s\n", results.size(), worst, all_ok ? "PASS" : "FAIL");
  return finish(all_ok ? 0 : 1);
}

int main(int argc, char ** argv)
{
  try {
    return run(argc, argv);
  } catch (const std::exception & e) {  // e.g. a parameter given with the wrong type (amp_deg:=18)
    std::fprintf(stderr, "pose_sweep: fatal: %s\n", e.what());
  } catch (...) {
    std::fprintf(stderr, "pose_sweep: fatal: unknown exception\n");
  }
  try {
    if (rclcpp::ok()) rclcpp::shutdown();
  } catch (...) {
  }
  return 2;
}
