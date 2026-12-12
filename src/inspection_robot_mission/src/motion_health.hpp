#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <vector>

#include "action_msgs/msg/goal_status_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_srvs/srv/trigger.hpp"

// A sample must advance on the simulation clock AND continue to arrive on the
// wall clock so a paused simulator cannot report a stopped robot indefinitely
class MotionHealth
{
  using Clock = std::chrono::steady_clock;
  using Trigger = std_srvs::srv::Trigger;
  using Manage = nav2_msgs::srv::ManageLifecycleNodes;
  using Odom = nav_msgs::msg::Odometry;
  using Joints = sensor_msgs::msg::JointState;
  using Fitness = std_msgs::msg::Float32;
  using Status = action_msgs::msg::GoalStatusArray;

  struct Samples
  {
    int64_t last = 0, since = 0;
    Clock::time_point received;

    void add(int64_t stamp, bool valid)
    {
      if (stamp <= last || stamp - last > 250000000 || !valid || !recent()) {
        since = 0;
      }
      received = Clock::now();
      last = stamp;
      if (valid && !since) {since = stamp;}
    }

    bool recent() const
    {
      return Clock::now() - received < std::chrono::milliseconds(250);
    }

    bool stable(int64_t now) const
    {
      return recent() && since > 0 && last - since >= 300000000 &&
             now >= last && now - last <= 250000000;
    }
  };

public:
  MotionHealth(rclcpp::Node & node, const std::vector<double> & home, bool activate)
  : node_(node)
  {
    odom_ = node.create_subscription<Odom>("/odom", 10, [this](Odom::SharedPtr msg) {
        const auto & twist = msg->twist.twist;
        base_.add(rclcpp::Time(msg->header.stamp).nanoseconds(),
          std::hypot(twist.linear.x, twist.linear.y) <= 0.02 && std::abs(twist.angular.z) <= 0.05);
      });
    joints_ = node.create_subscription<Joints>(
      "/joint_states", 10, [this, home](Joints::SharedPtr msg) {
        bool valid = true;
        for (size_t i = 0; i < home.size(); ++i) {
          auto it = std::find(msg->name.begin(), msg->name.end(), "joint" + std::to_string(i + 1));
          size_t j = std::distance(msg->name.begin(), it);
          valid = valid && it != msg->name.end() && j < msg->velocity.size() &&
            j < msg->position.size() && std::abs(msg->position[j] - home[i]) < 0.08 &&
            std::abs(msg->velocity[j]) < 0.05;
        }
        arm_.add(rclcpp::Time(msg->header.stamp).nanoseconds(), valid);
      });
    // The localizer republishes TF even when a fit is rejected
    fitness_ = node.create_subscription<Fitness>(
      "/localization/fitness", 1, [this](Fitness::SharedPtr msg) {
        if (std::isfinite(msg->data)) {last_fit_ = Clock::now();}
      });
    for (const auto & name : {"navigate_to_pose", "spin", "drive_on_heading"}) {
      nav_busy_[name] = false;
      status_.push_back(node.create_subscription<Status>(
        std::string("/") + name + "/_action/status", rclcpp::QoS(1).transient_local(),
        [this, name](Status::SharedPtr msg) {
          nav_busy_[name] = std::any_of(
            msg->status_list.begin(), msg->status_list.end(), [](const auto & goal) {
              return goal.status >= 1 && goal.status <= 3;
            });
        }));
    }
    if (activate) {
      startup_ = node.create_client<Manage>("/lifecycle_manager_navigation/manage_nodes");
    }
    nav_ = node.create_client<Trigger>("/lifecycle_manager_navigation/is_active");
    poll_ = node.create_wall_timer(std::chrono::milliseconds(500), [this]() {
        if (!nav_->service_is_ready()) {return;}
        // Wait for discovery and live localization before requesting transitions
        // No fixed launch delay and no automatic reset of a running Nav2 stack
        if (startup_ && !startup_sent_) {
          if (!startup_->service_is_ready() || !localized() || !base_stopped()) {return;}
          auto req = std::make_shared<Manage::Request>();
          req->command = Manage::Request::STARTUP;
          startup_sent_ = true;
          startup_->async_send_request(req, [this](rclcpp::Client<Manage>::SharedFuture response) {
              if (!response.get()->success) {
                RCLCPP_ERROR(node_.get_logger(), "Nav2 启动失败，请检查生命周期节点日志");
              }
            });
          return;
        }
        nav_->prune_pending_requests();
        nav_->async_send_request(std::make_shared<Trigger::Request>(),
          [this](rclcpp::Client<Trigger>::SharedFuture response) {
            last_active_ = response.get()->success ? Clock::now() : Clock::time_point{};
          });
      });
  }

  bool localized() const
  {
    return Clock::now() - last_fit_ < std::chrono::seconds(1);
  }

  bool navigation_ready() const
  {
    return Clock::now() - last_active_ < std::chrono::seconds(2);
  }

  bool base_stopped() const
  {
    return base_.stable(node_.now().nanoseconds()) &&
           std::none_of(nav_busy_.begin(), nav_busy_.end(), [](const auto & p) {return p.second;});
  }

  bool stowed() const {return arm_.stable(node_.now().nanoseconds());}

  void reset()
  {
    base_.since = 0;
    arm_.since = 0;
  }

private:
  rclcpp::Node & node_;
  Samples base_, arm_;
  Clock::time_point last_fit_, last_active_;
  std::map<std::string, bool> nav_busy_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  rclcpp::Subscription<Joints>::SharedPtr joints_;
  rclcpp::Subscription<Fitness>::SharedPtr fitness_;
  std::vector<rclcpp::Subscription<Status>::SharedPtr> status_;
  bool startup_sent_ = false;
  rclcpp::Client<Manage>::SharedPtr startup_;
  rclcpp::Client<Trigger>::SharedPtr nav_;
  rclcpp::TimerBase::SharedPtr poll_;
};
