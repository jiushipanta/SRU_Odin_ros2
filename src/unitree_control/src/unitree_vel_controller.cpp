/*
 * Copyright 2025 Manifold Tech Ltd.(www.manifoldtech.com.co)
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include <atomic>
#include <chrono>
#include <cstdio>
#include <functional>
#include <memory>
#include <net/if.h>
#include <stdexcept>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <unitree/robot/go2/sport/sport_client.hpp>
#include <unitree/robot/channel/channel_factory.hpp>

namespace
{
constexpr char kDefaultNetworkInterface[] = "eth0";
constexpr auto kStopSettleDelay = std::chrono::milliseconds(300);
constexpr auto kStandDownRetryDelay = std::chrono::milliseconds(500);
constexpr auto kStandDownCompletionDelay = std::chrono::seconds(3);
constexpr int kStandDownMaxAttempts = 3;
}

class UnitreeVelController final : public rclcpp::Node
{
public:
  UnitreeVelController()
  : Node("unitree_cmd_vel_controller"), should_exit_(false)
  {
    network_interface_ = declare_parameter<std::string>(
      "network_interface", kDefaultNetworkInterface);

    if (if_nametoindex(network_interface_.c_str()) == 0) {
      throw std::runtime_error(
        "network interface does not exist: " + network_interface_);
    }

    unitree::robot::ChannelFactory::Instance()->Init(
      0, network_interface_);

    // SportClient construction depends on an initialized ChannelFactory.
    sport_client_ = std::make_unique<unitree::robot::go2::SportClient>();
    sport_client_->SetTimeout(10.0f);
    sport_client_->Init();

    robot_commands_started_ = true;

    sport_client_->StandUp();
    std::this_thread::sleep_for(std::chrono::seconds(1));
    sport_client_->BalanceStand();
    std::this_thread::sleep_for(std::chrono::seconds(1));

    const int free_walk_result = sport_client_->FreeWalk();
    if (free_walk_result == 0) {
      RCLCPP_INFO(get_logger(), "Switched to AI Walk mode.");
    } else {
      RCLCPP_ERROR(
        get_logger(), "Failed to switch to AI Walk mode: %d", free_walk_result);
    }

    const int free_avoid_result = sport_client_->FreeAvoid(false);
    if (free_avoid_result == 0) {
      RCLCPP_INFO(get_logger(), "Disabled obstacle avoidance.");
    } else {
      RCLCPP_ERROR(
        get_logger(), "Failed to disable obstacle avoidance: %d", free_avoid_result);
    }

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel",
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      std::bind(
        &UnitreeVelController::cmdVelCallback, this,
        std::placeholders::_1));

    change_walk_mode_srv_ = create_service<std_srvs::srv::SetBool>(
      "unitree/classic_walk_mode",
      std::bind(
        &UnitreeVelController::changeWalkMode, this,
        std::placeholders::_1, std::placeholders::_2));
  }

  ~UnitreeVelController() override
  {
    safeShutdown();
  }

  void safeShutdown()
  {
    if (should_exit_.exchange(true) || !robot_commands_started_) {
      return;
    }

    std::fprintf(stderr, "[unitree_control] Initiating safe shutdown...\n");
    std::fflush(stderr);

    const int stop_move_result = sport_client_->StopMove();
    std::fprintf(
      stderr, "[unitree_control] StopMove result: %d\n", stop_move_result);
    std::fflush(stderr);

    std::this_thread::sleep_for(kStopSettleDelay);

    int stand_down_result = -1;
    for (int attempt = 1; attempt <= kStandDownMaxAttempts; ++attempt) {
      stand_down_result = sport_client_->StandDown();
      std::fprintf(
        stderr,
        "[unitree_control] StandDown attempt %d/%d result: %d\n",
        attempt, kStandDownMaxAttempts, stand_down_result);
      std::fflush(stderr);

      if (stand_down_result == 0) {
        break;
      }
      if (attempt < kStandDownMaxAttempts) {
        std::this_thread::sleep_for(kStandDownRetryDelay);
      }
    }

    if (stand_down_result == 0) {
      std::fprintf(
        stderr,
        "[unitree_control] Waiting for StandDown motion to complete...\n");
      std::fflush(stderr);
      std::this_thread::sleep_for(kStandDownCompletionDelay);
      std::fprintf(
        stderr, "[unitree_control] Safe shutdown sequence completed.\n");
    } else {
      std::fprintf(
        stderr,
        "[unitree_control] StandDown failed after %d attempts; "
        "falling back to damping mode.\n",
        kStandDownMaxAttempts);
      std::fflush(stderr);

      const int damp_result = sport_client_->Damp();
      std::fprintf(
        stderr, "[unitree_control] Damp fallback result: %d\n", damp_result);
      std::fflush(stderr);

      if (damp_result == 0) {
        std::fprintf(
          stderr,
          "[unitree_control] Waiting for the robot to settle in damping mode...\n");
        std::fflush(stderr);
        std::this_thread::sleep_for(kStandDownCompletionDelay);
        std::fprintf(
          stderr,
          "[unitree_control] Safe shutdown completed using damping fallback.\n");
      } else {
        std::fprintf(
          stderr,
          "[unitree_control] Damp fallback also failed; "
          "the robot may remain standing.\n");
      }
    }
    std::fflush(stderr);
  }

private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    sport_client_->Move(
      static_cast<float>(msg->linear.x),
      static_cast<float>(msg->linear.y),
      static_cast<float>(msg->angular.z));
  }

  void changeWalkMode(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
  {
    RCLCPP_INFO(
      get_logger(), "Switching to %s mode",
      request->data ? "ClassicWalk" : "AI Walk");

    const int result = sport_client_->ClassicWalk(request->data);
    response->success = (result == 0);
    response->message = response->success
      ? "Switch walk mode succeeded."
      : "Switch walk mode failed with error code " + std::to_string(result);

    if (!response->success) {
      RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
    }
  }

  std::unique_ptr<unitree::robot::go2::SportClient> sport_client_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr change_walk_mode_srv_;
  std::string network_interface_;
  std::atomic<bool> should_exit_;
  bool robot_commands_started_{false};
};

int main(int argc, char ** argv)
{
  try {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<UnitreeVelController>();

    // Run robot safety commands before rcl_shutdown invalidates the ROS/DDS context.
    auto context = node->get_node_base_interface()->get_context();
    context->add_pre_shutdown_callback([node]() { node->safeShutdown(); });

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & ex) {
    std::fprintf(
      stderr, "Controller initialization failed: %s\n", ex.what());
  } catch (...) {
    std::fprintf(
      stderr, "Controller initialization failed with an unknown exception.\n");
  }

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 1;
}
