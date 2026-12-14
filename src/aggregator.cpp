#include "joint_state_aggregator/aggregator.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include <rclcpp/create_timer.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <urdf_parser/urdf_parser.h>

namespace joint_state_aggregator
{
namespace
{
double positive(double value)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("publish_rate and source_timeout must be finite and positive");
  }
  return value;
}

double optional_value(const std::vector<double> & values, size_t index)
{
  return values.empty() || !std::isfinite(values[index]) ?
         std::numeric_limits<double>::quiet_NaN() : values[index];
}
}  // namespace

StateCache::StateCache(double timeout, Timing timing)
: timing_(timing), timeout_(rclcpp::Duration::from_seconds(positive(timeout))) {}

bool StateCache::set_description(const std::string & xml)
{
  const auto model = urdf::parseURDF(xml);
  if (!model) {
    return false;
  }
  // Order parents before children and reject cycles before replacing the live model.
  decltype(mimics_) rules;
  for (const auto & [name, joint] : model->joints_) {
    urdf::JointConstSharedPtr parent = joint;
    size_t depth = 0;
    while (parent->mimic) {
      parent = model->getJoint(parent->mimic->joint_name);
      if (!parent || ++depth > model->joints_.size()) {
        return false;
      }
    }
    if (depth) {
      rules.emplace(depth, joint);
    }
  }
  mimics_.swap(rules);
  changed_ = true;
  return true;
}

void StateCache::expire(rclcpp::Time now)
{
  if (now < last_time_) {
    samples_.clear();
    changed_ = false;
  }
  last_time_ = now;
  if (timing_.retain_stale) {
    return;
  }
  for (auto it = samples_.begin(); it != samples_.end(); ) {
    it = now - it->second.stamp >= timeout_ ? samples_.erase(it) : std::next(it);
  }
}

StateCache::Result StateCache::update(const JointState & msg, size_t source, rclcpp::Time now)
{
  expire(now);
  const auto count = msg.name.size();
  if (count == 0 || msg.position.size() != count ||
    (!msg.velocity.empty() && msg.velocity.size() != count) ||
    (!msg.effort.empty() && msg.effort.size() != count) ||
    msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000U ||
    now.nanoseconds() == 0)
  {
    return Result::invalid;
  }
  std::set<std::string> names;
  for (const auto & name : msg.name) {
    if (name.empty() || !names.insert(name).second) {
      return Result::invalid;
    }
  }

  const rclcpp::Time input(msg.header.stamp);
  // A simulator can deliver measurements slightly ahead of /clock.
  if (input - now >= timeout_) {
    return Result::invalid;
  }
  const auto stamp = input.nanoseconds() == 0 ? now : std::min(input, now);
  if (now - stamp >= timeout_) {
    return Result::older;
  }

  auto result = Result::accepted;
  for (size_t i = 0; i < count; ++i) {
    if (!std::isfinite(msg.position[i])) {
      continue;
    }
    const auto & name = msg.name[i];
    const auto it = samples_.find(name);
    if (it != samples_.end()) {
      // Keep the first live owner until it expires. Other joints may still be useful.
      if (it->second.source != source && now - it->second.stamp < timeout_) {
        result = Result::conflict;
        continue;
      }
      if (stamp < it->second.stamp) {
        if (result == Result::accepted) {
          result = Result::older;
        }
        continue;
      }
    }
    samples_.insert_or_assign(name, Sample{
        source, stamp, msg.position[i], optional_value(msg.velocity, i),
        optional_value(msg.effort, i)});
    changed_ = true;
  }
  return result;
}

std::unique_ptr<JointState> StateCache::snapshot(rclcpp::Time now)
{
  expire(now);
  if (samples_.empty() || (!changed_ && !timing_.publish_unchanged)) {
    return nullptr;
  }
  changed_ = false;
  auto msg = std::make_unique<JointState>();
  // Derived values never acquire ownership or outlive their parent.
  decltype(samples_) expanded;
  if (!mimics_.empty()) {
    expanded = samples_;
    for (const auto & [depth, joint] : mimics_) {
      const auto & rule = *joint->mimic;
      const auto parent = expanded.find(rule.joint_name);
      if (parent == expanded.end()) {
        continue;
      }
      auto sample = parent->second;
      sample.position = sample.position * rule.multiplier + rule.offset;
      sample.velocity *= rule.multiplier;
      sample.effort = std::numeric_limits<double>::quiet_NaN();
      expanded.try_emplace(joint->name, sample);
    }
  }
  const auto & states = mimics_.empty() ? samples_ : expanded;
  const auto count = states.size();
  msg->name.reserve(count);
  msg->position.reserve(count);
  msg->velocity.reserve(count);
  msg->effort.reserve(count);
  rclcpp::Time newest(0, 0, RCL_ROS_TIME);
  for (const auto & [name, sample] : states) {
    newest = std::max(newest, sample.stamp);
    msg->name.push_back(name);
    msg->position.push_back(sample.position);
    msg->velocity.push_back(sample.velocity);
    msg->effort.push_back(sample.effort);
  }
  for (auto * field : {&msg->velocity, &msg->effort}) {
    if (std::none_of(field->begin(), field->end(), [](double v) {return std::isfinite(v);})) {
      field->clear();
    }
  }
  msg->header.stamp = timing_.stamp_with_now ? now : newest;
  return msg;
}

Aggregator::Aggregator(const rclcpp::NodeOptions & options)
: Node("joint_state_aggregator", options),
  cache_(declare_parameter("source_timeout", 0.5), Timing{
      declare_parameter("retain_stale", false),
      declare_parameter("publish_unchanged", false),
      declare_parameter("stamp_with_now", false)})
{
  const auto rate = positive(declare_parameter("publish_rate", 50.0));
  const auto sources = declare_parameter("source_list", std::vector<std::string>{});
  if (sources.empty()) {
    throw std::invalid_argument("source_list requires at least one topic");
  }
  const auto description_topic = declare_parameter("description_topic", "robot_description");
  if (declare_parameter("compute_mimic_joints", false)) {
    description_ = create_subscription<std_msgs::msg::String>(
      description_topic, rclcpp::QoS(1).transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        if (!cache_.set_description(msg->data)) {
          RCLCPP_WARN(get_logger(), "Invalid URDF or mimic chain, keeping previous rules");
        }
      });
  }
  publisher_ = create_publisher<JointState>("joint_states", 10);
  std::set<std::string> topics{publisher_->get_topic_name()};
  for (const auto & topic : sources) {
    const auto callback = [this, index = subscriptions_.size(), topic](
      JointState::ConstSharedPtr msg) {
        const auto result = cache_.update(*msg, index, now());
        if (result == StateCache::Result::conflict) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Ignoring overlapping joints from %s while another source is active", topic.c_str());
        } else if (result == StateCache::Result::invalid) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Invalid joint state or timestamp on %s", topic.c_str());
        } else if (result == StateCache::Result::older) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Ignoring stale or out-of-order measurements on %s", topic.c_str());
        }
      };
    auto sub = create_subscription<JointState>(topic, rclcpp::SensorDataQoS(), callback);
    if (!topics.insert(sub->get_topic_name()).second) {
      throw std::invalid_argument("Repeated input or feedback topic: " + topic);
    }
    subscriptions_.push_back(std::move(sub));
  }
  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate), [this]() {
      if (auto msg = cache_.snapshot(now())) {
        publisher_->publish(std::move(msg));
      }
    });
}
}  // namespace joint_state_aggregator

RCLCPP_COMPONENTS_REGISTER_NODE(joint_state_aggregator::Aggregator)
