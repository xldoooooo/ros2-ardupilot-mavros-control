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
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  executor.remove_node(node);
  rclcpp::shutdown();
  return 0;
}
