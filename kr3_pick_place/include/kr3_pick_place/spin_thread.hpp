// SpinThread - a MultiThreadedExecutor spinning one node in a background thread.
//
// Shutdown rule (ROS 2 Humble): destroying a subscription/client/timer while an executor
// thread is blocked in rmw_wait on a wait set that contains it is a use-after-free. Always
// call stop() (cancel + join) BEFORE destroying the ROS objects that live on the node, e.g.
//
//   SpinThread spin(node);
//   std::unique_ptr<PickPlace> app = ...;   // work
//   spin.stop();                            // 1. no executor thread left
//   app.reset();                            // 2. now entities may be destroyed
#pragma once

#include <memory>
#include <thread>

#include <rclcpp/rclcpp.hpp>

namespace kr3_pick_place
{

class SpinThread
{
public:
  explicit SpinThread(rclcpp::Node::SharedPtr node, size_t threads = 4)
  : exec_(std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), threads))
  {
    exec_->add_node(std::move(node));
    thread_ = std::thread([this] { exec_->spin(); });
  }
  SpinThread(const SpinThread &) = delete;
  SpinThread & operator=(const SpinThread &) = delete;
  ~SpinThread() { stop(); }

  void stop()
  {
    exec_->cancel();
    if (thread_.joinable()) thread_.join();
  }

private:
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> exec_;
  std::thread thread_;
};

}  // namespace kr3_pick_place
