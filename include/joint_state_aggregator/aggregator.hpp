#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <urdf_model/model.h>

namespace joint_state_aggregator
{
using JointState = sensor_msgs::msg::JointState;

struct Timing
{
  bool retain_stale = false;
  bool publish_unchanged = false;
  bool stamp_with_now = false;
};

class StateCache
{
public:
  enum class Result { accepted, invalid, conflict, older };
  explicit StateCache(double timeout, Timing timing = {});
  bool set_description(const std::string & xml);
  Result update(const JointState & msg, size_t source, rclcpp::Time now);
  std::unique_ptr<JointState> snapshot(rclcpp::Time now);

private:
  struct Sample
  {
    size_t source;
    rclcpp::Time stamp;
    double position;
    double velocity;
    double effort;
  };
  void expire(rclcpp::Time now);

  std::map<std::string, Sample> samples_;
  std::multimap<size_t, urdf::JointConstSharedPtr> mimics_;
  Timing timing_;
  rclcpp::Duration timeout_;
  rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};
  bool changed_{false};
};

class Aggregator : public rclcpp::Node
{
public:
  explicit Aggregator(const rclcpp::NodeOptions & options);

private:
  StateCache cache_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_;
  rclcpp::Publisher<JointState>::SharedPtr publisher_;
  std::vector<rclcpp::Subscription<JointState>::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace joint_state_aggregator
