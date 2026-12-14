#include <cmath>
#include <limits>
#include <gtest/gtest.h>
#include "joint_state_aggregator/aggregator.hpp"

namespace joint_state_aggregator
{
using Result = StateCache::Result;

rclcpp::Time at(int ms)
{
  return rclcpp::Time(ms * 1000000LL, RCL_ROS_TIME);
}

JointState sample(std::string name, int ms, double pos = 1.0)
{
  JointState msg;
  msg.header.stamp = at(ms);
  msg.name = {name};
  msg.position = {pos};
  return msg;
}

TEST(Cache, OptionalSourcesAndMixedMeasurements)
{
  StateCache cache(0.5);
  EXPECT_FALSE(cache.snapshot(at(1000)));
  auto arm = sample("elbow_joint", 990);
  arm.velocity = {0.25};
  cache.update(arm, 0, at(1000));
  auto first = cache.snapshot(at(1010));
  ASSERT_TRUE(first);
  EXPECT_EQ(first->name, arm.name);
  EXPECT_EQ(first->header.stamp, arm.header.stamp);
  EXPECT_FALSE(cache.snapshot(at(1020)));
  auto base = sample("axis_joint", 1020, 0.4);
  base.effort = {3.0};
  cache.update(base, 4, at(1030));
  cache.update(sample("wheel", 1000), 1, at(1030));
  auto state = cache.snapshot(at(1040));
  ASSERT_TRUE(state);
  EXPECT_EQ(state->header.stamp, base.header.stamp);
  EXPECT_EQ(state->name, (std::vector<std::string>{"axis_joint", "elbow_joint", "wheel"}));
  EXPECT_EQ(state->position, (std::vector<double>{0.4, 1.0, 1.0}));
  ASSERT_EQ(state->velocity.size(), 3u);
  EXPECT_TRUE(std::isnan(state->velocity[0]));
  EXPECT_EQ(state->velocity[1], 0.25);
  ASSERT_EQ(state->effort.size(), 3u);
  EXPECT_TRUE(std::isnan(state->effort[1]));
  cache.update(sample("elbow_joint", 1050), 0, at(1050));
  EXPECT_TRUE(cache.snapshot(at(1050))->velocity.empty());
}

TEST(Cache, ExpiryIsPerJointAndOwnerCanChange)
{
  StateCache cache(0.5);
  cache.update(sample("a", 1000), 0, at(1000));
  auto other = sample("a", 1200, 2.0);
  other.name.push_back("b");
  other.position.push_back(4.0);
  EXPECT_EQ(cache.update(other, 1, at(1200)), Result::conflict);
  EXPECT_EQ(cache.snapshot(at(1200))->position, (std::vector<double>{1.0, 4.0}));
  cache.update(sample("c", 1500), 0, at(1500));
  EXPECT_EQ(cache.snapshot(at(1500))->name, (std::vector<std::string>{"b", "c"}));
  EXPECT_EQ(cache.update(sample("a", 1600), 1, at(1600)), Result::accepted);
  EXPECT_EQ(cache.snapshot(at(1600))->name.size(), 3u);
  EXPECT_FALSE(cache.snapshot(at(2200)));
}

TEST(Cache, TimingAndClockReset)
{
  StateCache cache(0.5);
  cache.update(sample("a", 1000), 0, at(1000));
  EXPECT_EQ(cache.update(sample("a", 990), 0, at(1010)), Result::older);
  EXPECT_EQ(cache.update(sample("b", 500), 1, at(1010)), Result::older);
  EXPECT_EQ(cache.update(sample("b", 2000), 1, at(1010)), Result::invalid);
  EXPECT_EQ(rclcpp::Time(cache.snapshot(at(1020))->header.stamp), at(1000));
  cache.update(sample("b", 0), 1, at(50));
  auto state = cache.snapshot(at(60));
  ASSERT_TRUE(state);
  EXPECT_EQ(state->name, (std::vector<std::string>{"b"}));
  EXPECT_EQ(rclcpp::Time(state->header.stamp), at(50));
  cache.update(sample("b", 90), 1, at(80));
  EXPECT_EQ(rclcpp::Time(cache.snapshot(at(80))->header.stamp), at(80));
}

TEST(Cache, MalformedAndUnavailable)
{
  EXPECT_THROW(StateCache(0.0), std::invalid_argument);
  StateCache cache(0.5);
  auto msg = sample("a", 1000);
  msg.name.push_back("a");
  EXPECT_EQ(cache.update(msg, 0, at(1000)), Result::invalid);
  msg.position.push_back(1.0);
  EXPECT_EQ(cache.update(msg, 0, at(1000)), Result::invalid);
  msg.name.back() = "b";
  msg.velocity = {0.1};
  EXPECT_EQ(cache.update(msg, 0, at(1000)), Result::invalid);
  EXPECT_FALSE(cache.snapshot(at(1000)));
  msg.velocity.clear();
  msg.position.front() = std::numeric_limits<double>::quiet_NaN();
  cache.update(msg, 0, at(1000));
  EXPECT_EQ(cache.snapshot(at(1000))->name, (std::vector<std::string>{"b"}));
}

TEST(Cache, PartialUpdatesDoNotKeepMissingJointsAlive)
{
  StateCache cache(0.5);
  auto msg = sample("arm", 1000);
  msg.name.push_back("finger");
  msg.position.push_back(0.5);
  cache.update(msg, 0, at(1000));
  cache.update(sample("arm", 1400), 0, at(1400));
  auto state = cache.snapshot(at(1500));
  ASSERT_TRUE(state);
  EXPECT_EQ(state->name, (std::vector<std::string>{"arm"}));
  EXPECT_EQ(rclcpp::Time(state->header.stamp), at(1400));
  EXPECT_FALSE(cache.snapshot(at(1510)));
  EXPECT_FALSE(cache.snapshot(at(1900)));
}

TEST(Cache, RetentionDoesNotLockOwnershipOrForcePublishing)
{
  StateCache cache(0.5, Timing{true, false, false});
  cache.update(sample("a", 1000), 0, at(1000));
  ASSERT_TRUE(cache.snapshot(at(1000)));
  EXPECT_FALSE(cache.snapshot(at(2000)));
  cache.update(sample("b", 2000), 1, at(2000));
  EXPECT_EQ(cache.snapshot(at(2000))->name.size(), 2u);
  EXPECT_EQ(cache.update(sample("a", 2100, 3.0), 2, at(2100)), Result::accepted);
  EXPECT_EQ(cache.snapshot(at(2100))->position.front(), 3.0);
  EXPECT_FALSE(cache.snapshot(at(50)));
}

TEST(Cache, PeriodicOutputAndStampAreIndependent)
{
  StateCache cache(0.5, Timing{false, true, false});
  EXPECT_FALSE(cache.snapshot(at(800)));
  cache.update(sample("a", 1000), 0, at(1000));
  ASSERT_TRUE(cache.snapshot(at(1010)));
  EXPECT_EQ(rclcpp::Time(cache.snapshot(at(1200))->header.stamp), at(1000));
  EXPECT_FALSE(cache.snapshot(at(1500)));
  StateCache periodic(0.5, Timing{true, true, true});
  periodic.update(sample("a", 1000), 0, at(1000));
  ASSERT_TRUE(periodic.snapshot(at(1010)));
  EXPECT_EQ(rclcpp::Time(periodic.snapshot(at(3000))->header.stamp), at(3000));
}

TEST(Cache, MimicChainAndMeasuredOverride)
{
  const std::string xml = R"(<robot name="test">
    <link name="base"/><link name="one"/><link name="two"/><link name="three"/>
    <joint name="motor" type="continuous"><parent link="base"/><child link="one"/></joint>
    <joint name="finger" type="continuous"><parent link="one"/><child link="two"/>
      <mimic joint="motor" multiplier="-2" offset="1"/></joint>
    <joint name="distal" type="continuous"><parent link="two"/><child link="three"/>
      <mimic joint="finger" multiplier="0.5"/></joint></robot>)";
  StateCache cache(0.5);
  auto motor = sample("motor", 1000, 0.25);
  motor.velocity = {2.0};
  motor.effort = {1.0};
  cache.update(motor, 0, at(1000));
  EXPECT_EQ(cache.snapshot(at(1000))->name.size(), 1u);
  ASSERT_TRUE(cache.set_description(xml));
  auto state = cache.snapshot(at(1010));
  ASSERT_TRUE(state);
  EXPECT_EQ(state->name, (std::vector<std::string>{"distal", "finger", "motor"}));
  EXPECT_EQ(state->position, (std::vector<double>{0.25, 0.5, 0.25}));
  EXPECT_EQ(state->velocity, (std::vector<double>{-2.0, -4.0, 2.0}));
  EXPECT_TRUE(std::isnan(state->effort.front()));
  auto cycle = xml;
  cycle.replace(cycle.find("joint=\"motor\""), 13, "joint=\"distal\"");
  EXPECT_FALSE(cache.set_description(cycle));
  cache.update(sample("finger", 1100, 0.8), 1, at(1100));
  EXPECT_EQ(cache.snapshot(at(1100))->position, (std::vector<double>{0.4, 0.8, 0.25}));
  cache.update(sample("axis_joint", 1700), 2, at(1700));
  EXPECT_EQ(cache.snapshot(at(1700))->name, (std::vector<std::string>{"axis_joint"}));
}
}  // namespace joint_state_aggregator
