// L0 end-to-end welding: torch on the KR3, 3-seam weld job (2 lines + 1 arc) at 8 mm/s with
// Pilz LIN/CIRC, arc-on/off I/O sequence, achieved-path deviation < 1 mm, a weave seam, and
// recorded data (CSV, JSON, rosbag2).
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <mutex>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <std_msgs/msg/bool.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "app_fixture.hpp"
#include "kr3_apps/process_path.hpp"
#include "kr3_pick_place/pick_place.hpp"

namespace fs = std::filesystem;
using namespace kr3_apps;

static std::unique_ptr<kr3_apps_test::LaunchedApp> g_launch;
static std::unique_ptr<kr3_apps_test::SpinningNode> g_node;
static std::unique_ptr<kr3_pick_place::Motion> g_motion;
static std::unique_ptr<TaskRecorder> g_rec;

struct IoLog
{
  std::mutex m;
  std::vector<bool> events;
};
static IoLog g_io;

static std::string share() { return ament_index_cpp::get_package_share_directory("kr3_apps"); }

TEST(Welding, T01_ThreeSeamJob)
{
  auto job = load_job(share() + "/config/welding_job.yaml", {});
  ASSERT_EQ(job.paths.size(), 3u);
  ProcessPath engine(g_node->node, *g_motion, *g_rec, job.params);
  std::vector<PathResult> results;
  for (const auto & [id, segs] : job.paths) {
    auto r = engine.run(id, segs);
    std::cout << id << ": ok=" << r.ok << " dev max " << r.deviation.max_mm << " mm rms "
              << r.deviation.rms_mm << " mm, speed " << r.mean_speed_mps * 1000 << " mm/s, "
              << r.samples << " samples, " << r.process_time_s << " s " << r.failed_step << " "
              << r.detail << std::endl;
    results.push_back(r);
    EXPECT_TRUE(r.ok) << id << " failed at " << r.failed_step << ": " << r.detail;
    EXPECT_GT(r.samples, 20u) << id;
    EXPECT_LT(r.deviation.max_mm, 1.0) << id;
    // arc on exactly once, at the seam start; arc off at the seam end
    ASSERT_GE(r.io.size(), 2u);
    const auto & on = r.io[r.io.size() - 2];
    const auto & off = r.io.back();
    EXPECT_TRUE(on.on);
    EXPECT_FALSE(off.on);
    EXPECT_LT((on.tcp - segs.front().start).norm(), 1e-3) << id << " arc-on away from the seam start";
    EXPECT_LT((off.tcp - segs.back().end).norm(), 1e-3) << id << " arc-off away from the seam end";
    // weld travel speed: 8 mm/s nominal (accel/decel lowers the mean slightly)
    EXPECT_GT(r.mean_speed_mps, 0.005) << id;
    EXPECT_LT(r.mean_speed_mps, 0.0095) << id;
  }
  g_rec->write_summary({{"paths", engine.json(results)}});
  // the independent I/O listener saw ON/OFF pairs for every seam, in order
  std::lock_guard<std::mutex> lk(g_io.m);
  int ons = 0;
  bool last = false;
  for (bool e : g_io.events) {
    if (e && !last) ++ons;
    last = e;
  }
  EXPECT_EQ(ons, 3);
  EXPECT_FALSE(last);
}

TEST(Welding, T02_WeaveSeam)
{
  auto job = load_job(share() + "/config/welding_weave_job.yaml", {});
  ProcessPath engine(g_node->node, *g_motion, *g_rec, job.params);
  auto r = engine.run(job.paths[0].first, job.paths[0].second);
  std::cout << "weave: ok=" << r.ok << " dev max " << r.deviation.max_mm << " mm rms " << r.deviation.rms_mm
            << " mm (vs. weave path)" << std::endl;
  EXPECT_TRUE(r.ok) << r.failed_step << ": " << r.detail;
  EXPECT_LT(r.deviation.max_mm, 1.0);
  // the achieved path really weaves: lateral excursion about the amplitude
  const auto pts = g_rec->samples_of("weld:seam_weave:process");
  double ymin = 1, ymax = -1;
  for (const auto & p : pts) {
    ymin = std::min(ymin, p.y());
    ymax = std::max(ymax, p.y());
  }
  EXPECT_NEAR(ymax - ymin, 0.003, 0.0008);
}

TEST(Welding, T03_DataRecorded)
{
  g_rec->write_summary();
  g_rec->close();
  ASSERT_TRUE(fs::exists(g_rec->csv_path()));
  ASSERT_TRUE(fs::exists(g_rec->summary_path()));
  std::ifstream csv(g_rec->csv_path());
  std::string header, line;
  std::getline(csv, header);
  EXPECT_NE(header.find("err_mm"), std::string::npos);
  size_t rows = 0, weld_rows = 0;
  while (std::getline(csv, line)) {
    ++rows;
    if (line.find(":process") != std::string::npos) ++weld_rows;
  }
  EXPECT_GT(rows, 500u);
  EXPECT_GT(weld_rows, 200u);
  EXPECT_TRUE(fs::exists(g_rec->bag_path() + "/metadata.yaml")) << "rosbag2 not written";
  std::cout << "data: " << g_rec->run_dir() << std::endl;
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  g_launch = std::make_unique<kr3_apps_test::LaunchedApp>(
    "welding.launch.xml", std::vector<std::string>{"max_speed:=1.0"}, "welding");
  g_node = std::make_unique<kr3_apps_test::SpinningNode>("kr3_welding_test");
  auto sub = g_node->node->create_subscription<std_msgs::msg::Bool>(
    "/io/arc_on", rclcpp::QoS(50).reliable(), [](std_msgs::msg::Bool::SharedPtr m) {
      std::lock_guard<std::mutex> lk(g_io.m);
      g_io.events.push_back(m->data);
    });
  g_motion = std::make_unique<kr3_pick_place::Motion>(g_node->node, "manipulator", "world", "tool0", "torch_tcp");
  RecorderOptions ro;
  ro.app = "welding";
  ro.run_dir = kr3_apps_test::log_dir() + "/welding_run";
  ro.tcp_link = "torch_tcp";
  ro.record_bag = true;
  ro.extra_bag_topics = {"/io/arc_on|std_msgs/msg/Bool"};
  int rc = 1;
  try {
    fs::remove_all(ro.run_dir);
    g_rec = std::make_unique<TaskRecorder>(g_node->node, ro);
    g_motion->wait_ready(120.0);
    if (!g_motion->ptp_joints(kr3_pick_place::kHome).ok) throw std::runtime_error("HOME failed");
    rc = RUN_ALL_TESTS();
  } catch (const std::exception & e) {
    std::cerr << "setup failed: " << e.what() << " (see " << g_launch->log() << ")" << std::endl;
  }
  g_node->stop();  // no callbacks may run while the objects below are destroyed
  g_rec.reset();
  g_motion.reset();
  sub.reset();
  g_node.reset();
  g_launch.reset();
  rclcpp::shutdown();
  return rc;
}
