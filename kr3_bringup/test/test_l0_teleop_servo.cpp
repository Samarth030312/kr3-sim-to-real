// End-to-end teleop: MoveIt Servo -> forward_position_controller. The supervisor gates the
// forward controller exactly like the trajectory controller. Built three times: L0 (mock),
// L1 (KR3_TELEOP_MODE "gz", Gazebo physics) and L2 (KR3_TELEOP_MODE "rsisim", RSI protocol).
#ifndef KR3_TELEOP_MODE
#define KR3_TELEOP_MODE "mock"
#endif
#include <gtest/gtest.h>

#include <control_msgs/msg/joint_jog.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <Eigen/Core>

#include "stack_fixture.hpp"

using kr3_test::Probe;

static std::unique_ptr<kr3_test::LaunchedStack> g_stack;
static std::unique_ptr<Probe> g_probe;
static std::shared_ptr<tf2_ros::Buffer> g_tf;
static std::shared_ptr<tf2_ros::TransformListener> g_tfl;
static rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr g_twist;
static rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr g_joint;

class Teleop : public ::testing::Test
{
protected:
  Probe & p() { return *g_probe; }
  std::optional<Eigen::Vector3d> tool0()
  {
    try {
      auto t = g_tf->lookupTransform("base_link", "tool0", tf2::TimePointZero);
      return Eigen::Vector3d(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
    } catch (...) {
      return std::nullopt;
    }
  }
  void jog(double vx, double seconds)
  {
    if (!g_twist) {
      g_twist = p().node->create_publisher<geometry_msgs::msg::TwistStamped>("/servo_node/delta_twist_cmds", 10);
    }
    auto pub = g_twist;
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      geometry_msgs::msg::TwistStamped m;
      m.header.stamp = p().node->now();
      m.header.frame_id = "base_link";
      m.twist.linear.x = vx;
      pub->publish(m);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
};

TEST_F(Teleop, T01_ForwardControllerGatedOn)
{
  // the trajectory controller's spawner may finish after the cell arms on a slow host (CI):
  // wait for both controllers, then check the gate kept the trajectory controller inactive
  ASSERT_TRUE(Probe::wait_for([&] {
    return p().mode() == "ARMED" && p().controller_state("forward_position_controller") == "active" &&
      (p().controller_state("joint_trajectory_controller") == "inactive" ||
       p().controller_state("joint_trajectory_controller") == "active");
  }, 90));
  EXPECT_EQ(p().controller_state("joint_trajectory_controller"), "inactive");
}

TEST_F(Teleop, T02_CartesianJogMovesToolAlongX)
{
  auto cli = p().client<std_srvs::srv::Trigger>("/servo_node/start_servo");
  auto res = p().call<std_srvs::srv::Trigger>(cli, std::make_shared<std_srvs::srv::Trigger::Request>(), 30);
  ASSERT_TRUE(res && res->success);
  ASSERT_TRUE(Probe::wait_for([&] { return tool0().has_value(); }, 10));
  const auto start = *tool0();
  jog(0.5, 2.0);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  const Eigen::Vector3d d = *tool0() - start;
  // direction and straightness, not speed: Servo slows near the wrist singularity of the start
  // pose, and L1 runs slightly below real time (L1 moved 18 mm in 2 s of wall time)
  EXPECT_GT(d.x(), 0.01) << d.transpose();
  EXPECT_LT(std::abs(d.y()), 0.005);
  EXPECT_LT(std::abs(d.z()), 0.005);
}

TEST_F(Teleop, T02b_ToolStopsWhenCommandsStop)
{
  // Servo halts after incoming_command_timeout (0.1 s): the tool must be still afterwards
  ASSERT_TRUE(Probe::wait_for([&] { return tool0().has_value(); }, 10));
  jog(0.5, 1.0);
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  const auto a = *tool0();
  std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  EXPECT_LT((*tool0() - a).norm(), 2e-4) << "tool drifted after the last command";
}

TEST_F(Teleop, T02c_JointJogMovesOnlyThatJoint)
{
  if (!g_joint) {
    g_joint = p().node->create_publisher<control_msgs::msg::JointJog>("/servo_node/delta_joint_cmds", 10);
  }
  ASSERT_TRUE(Probe::wait_for([&] { return p().have_joint("joint_a1"); }, 10));
  const double a1 = p().joint("joint_a1"), a2 = p().joint("joint_a2"), a3 = p().joint("joint_a3");
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < end) {
    control_msgs::msg::JointJog j;
    j.header.stamp = p().node->now();
    j.header.frame_id = "base_link";
    j.joint_names = {"joint_a1"};
    j.velocities = {0.5};  // unitless command, scaled by servo.yaml
    g_joint->publish(j);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  EXPECT_GT(std::abs(p().joint("joint_a1") - a1), 0.02);
  EXPECT_LT(std::abs(p().joint("joint_a2") - a2), 1e-3);
  EXPECT_LT(std::abs(p().joint("joint_a3") - a3), 1e-3);
}

TEST_F(Teleop, T03_ShadowStopsTeleop)
{
  ASSERT_TRUE(Probe::wait_for([&] { return p().mode() == "ARMED"; }, 5));
  ASSERT_TRUE(p().request_mode("SHADOW", "operator disarms").accepted);
  ASSERT_TRUE(Probe::wait_for([&] {
    return p().controller_state("forward_position_controller") == "inactive";
  }, 10));
  const auto start = *tool0();
  jog(0.5, 1.0);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_LT((*tool0() - start).norm(), 1e-4);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  g_stack = std::make_unique<kr3_test::LaunchedStack>(
    std::vector<std::string>{std::string("mode:=") + KR3_TELEOP_MODE, "moveit:=false", "gripper:=none",
                             "scene:=false", "teleop:=true", "gz_gui:=false"},
    std::string("teleop_servo_") + KR3_TELEOP_MODE);
  g_probe = std::make_unique<Probe>("kr3_servo_probe");
  // L1: Servo runs on simulated time and drops a command whose stamp is older than
  // incoming_command_timeout. Wall-clock stamps (~1.8e9 s) look newer than simulated "now"
  // forever, so Servo kept executing the last twist after the probe stopped sending.
  if (std::string(KR3_TELEOP_MODE) == "gz") {
    g_probe->node->set_parameter(rclcpp::Parameter("use_sim_time", true));
  }
  g_tf = std::make_shared<tf2_ros::Buffer>(g_probe->node->get_clock());
  g_tfl = std::make_shared<tf2_ros::TransformListener>(*g_tf, g_probe->node, false);
  const int rc = RUN_ALL_TESTS();
  g_probe->stop();  // executor joined before TF listener / publisher are destroyed
  g_twist.reset();
  g_joint.reset();
  g_tfl.reset();
  g_tf.reset();
  g_probe.reset();
  g_stack.reset();
  rclcpp::shutdown();
  return rc;
}
