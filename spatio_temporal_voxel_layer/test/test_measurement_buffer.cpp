// Copyright (c) 2026, Carroll Guertin
//
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Lesser General Public
// License as published by the Free Software Foundation; either
// version 2.1 of the License, or (at your option) any later version.

#include <memory>
#include <vector>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "spatio_temporal_voxel_layer/measurement_buffer.hpp"

namespace
{

constexpr int64_t kSecond = 1000000000;

class ClearingOnlyBuffer : public ::testing::Test
{
protected:
  void SetUp() override
  {
    clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    ASSERT_EQ(RCL_RET_OK, rcl_enable_ros_time_override(clock_->get_clock_handle()));
    SetTime(100.0);
    tf_ = std::make_shared<nav2::TransformBuffer>(clock_);
  }

  void SetTime(double seconds)
  {
    ASSERT_EQ(
      RCL_RET_OK, rcl_set_ros_time_override(
        clock_->get_clock_handle(), static_cast<int64_t>(seconds * kSecond)));
  }

  // A source with marking: false and clearing: true
  std::unique_ptr<buffer::MeasurementBuffer> MakeBuffer(
    double observation_persistence, double expected_update_rate)
  {
    return std::make_unique<buffer::MeasurementBuffer>(
      "camera_clear", "camera/points", observation_persistence, expected_update_rate,
      0.0, 2.0, 3.0, *tf_, "camera", "", 0.2, 0.1, 7.0, 0.7, 0.0, 0.0, 1.04, 5.0,
      false, true, 0.05, buffer::Filters::PASSTHROUGH, 0, true, false, DEPTH_CAMERA,
      clock_, rclcpp::get_logger("test_measurement_buffer"));
  }

  sensor_msgs::msg::PointCloud2 CloudStampedNow()
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "camera";
    cloud.header.stamp = clock_->now();
    return cloud;
  }

  static size_t CountReadings(buffer::MeasurementBuffer & buffer)
  {
    std::vector<observation::MeasurementReading> readings;
    buffer.GetReadings(readings);
    return readings.size();
  }

  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<nav2::TransformBuffer> tf_;
};

TEST_F(ClearingOnlyBuffer, KeepsReadingsForTheObservationPersistence)
{
  auto buffer = MakeBuffer(0.5, 0.0);
  buffer->BufferROSCloud(CloudStampedNow());
  EXPECT_EQ(1u, CountReadings(*buffer));

  SetTime(100.4);
  buffer->BufferROSCloud(CloudStampedNow());
  EXPECT_EQ(2u, CountReadings(*buffer));

  // the first is now 0.6 s old, the second 0.2 s
  SetTime(100.6);
  EXPECT_EQ(1u, CountReadings(*buffer));

  SetTime(101.0);
  EXPECT_EQ(0u, CountReadings(*buffer));
}

TEST_F(ClearingOnlyBuffer, KeepsOnlyTheLatestReadingWithoutPersistence)
{
  auto buffer = MakeBuffer(0.0, 0.0);
  buffer->BufferROSCloud(CloudStampedNow());
  SetTime(100.1);
  buffer->BufferROSCloud(CloudStampedNow());
  EXPECT_EQ(1u, CountReadings(*buffer));
}

TEST_F(ClearingOnlyBuffer, IsCurrentWhileCloudsArrive)
{
  auto buffer = MakeBuffer(0.0, 0.5);
  for (double time = 100.0; time < 103.0; time += 0.1) {
    SetTime(time);
    buffer->BufferROSCloud(CloudStampedNow());
    ASSERT_TRUE(buffer->UpdatedAtExpectedRate()) << "at " << time - 100.0 << " s";
  }

  // and no longer once they stop
  SetTime(104.0);
  EXPECT_FALSE(buffer->UpdatedAtExpectedRate());
}

}  // namespace
