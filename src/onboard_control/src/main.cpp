/**
 * @file main.cpp
 * @brief 启动多线程机载控制执行器，使服务响应不会阻塞固定周期控制。
 */
#include <memory>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>

#include "onboard_control/onboard_control_node.hpp"

/** 配置非法时明确报告参数并正常退出，避免在启动阶段产生 core。 */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<onboard_control::OnboardControlNode> node;
  try {
    node = std::make_shared<onboard_control::OnboardControlNode>();
  } catch (const std::invalid_argument & error) {
    RCLCPP_ERROR(rclcpp::get_logger("onboard_control_node"), "机载参数非法：%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(
    rclcpp::ExecutorOptions(), 4);
  executor->add_node(node);
  // SIGINT/SIGTERM 先停止新回调并排空已接收的通知，再由 rcl_shutdown 关闭发布上下文。
  auto context = node->get_node_base_interface()->get_context();
  context->add_pre_shutdown_callback(
    [runner = std::weak_ptr(executor), owner = std::weak_ptr(node)] {
      if (auto active = runner.lock()) {active->cancel();}
      if (auto active = owner.lock()) {active->drain_outputs();}
    });
  executor->spin();
  executor->remove_node(node);
  rclcpp::shutdown();
  return 0;
}
