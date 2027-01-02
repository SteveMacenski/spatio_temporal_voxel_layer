// Turn the whole layer on and off at runtime with the "enabled" parameter.

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/tf2_factories.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "spatio_temporal_voxel_layer/spatio_temporal_voxel_layer.hpp"

using namespace std::chrono_literals;

class EnabledParameterTest : public ::testing::Test
{
protected:
  void start(const bool enabled)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
    {
      {"stvl.enabled", enabled},
      {"stvl.voxel_decay", 15.0},
      {"stvl.update_footprint_enabled", false},
      {"stvl.observation_sources", "camera"},
      {"stvl.camera.topic", "/enabled_test_cloud"},
    });
    node_ = std::make_shared<nav2::LifecycleNode>("enabled_test", options);
    tf_ = nav2::create_transform_buffer(node_);
    tf_->setUsingDedicatedThread(true);
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = "camera";
    transform.transform.rotation.w = 1.0;
    tf_->setTransform(transform, "test", true);

    costmap_ = std::make_unique<nav2_costmap_2d::LayeredCostmap>("map", false, false);
    layer_ = std::make_shared<spatio_temporal_voxel_layer::SpatioTemporalVoxelLayer>();
    costmap_->resizeMap(100, 100, 0.05, -2.5, -2.5);
    layer_->initialize(costmap_.get(), "stvl", tf_.get(), node_, nullptr);
    costmap_->addPlugin(layer_);
    layer_->activate();

    publisher_ = rclcpp::create_publisher<sensor_msgs::msg::PointCloud2>(
      *node_, "/enabled_test_cloud", rclcpp::SensorDataQoS());
    executor_.add_node(node_->get_node_base_interface());
  }

  void TearDown() override
  {
    layer_->deactivate();
  }

  // Show one obstacle at (1, 1) and update the costmap until the obstacle cell has this
  // cost and the costmap is current, or for two seconds.
  bool reaches(const unsigned char cost)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "camera";
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(1);
    *sensor_msgs::PointCloud2Iterator<float>(cloud, "x") = 1.02f;
    *sensor_msgs::PointCloud2Iterator<float>(cloud, "y") = 1.02f;
    *sensor_msgs::PointCloud2Iterator<float>(cloud, "z") = 0.5f;

    unsigned int x = 0, y = 0;
    costmap_->getCostmap()->worldToMap(1.02, 1.02, x, y);
    for (int i = 0; i < 40; ++i) {
      cloud.header.stamp = node_->now();
      publisher_->publish(cloud);
      executor_.spin_some();
      costmap_->updateMap(0.0, 0.0, 0.0);
      if (costmap_->getCostmap()->getCost(x, y) == cost && costmap_->isCurrent()) {
        return true;
      }
      rclcpp::sleep_for(50ms);
    }
    return false;
  }

  void setEnabled(const bool enabled)
  {
    ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("stvl.enabled", enabled)).successful);
  }

  nav2::LifecycleNode::SharedPtr node_;
  nav2::TransformBuffer::SharedPtr tf_;
  std::unique_ptr<nav2_costmap_2d::LayeredCostmap> costmap_;
  std::shared_ptr<spatio_temporal_voxel_layer::SpatioTemporalVoxelLayer> layer_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

TEST_F(EnabledParameterTest, StartedDisabled)
{
  start(false);
  EXPECT_FALSE(reaches(nav2_costmap_2d::LETHAL_OBSTACLE));
  setEnabled(true);
  EXPECT_TRUE(reaches(nav2_costmap_2d::LETHAL_OBSTACLE));
  setEnabled(false);
  EXPECT_TRUE(reaches(nav2_costmap_2d::FREE_SPACE));
}

TEST_F(EnabledParameterTest, StartedEnabled)
{
  start(true);
  EXPECT_TRUE(reaches(nav2_costmap_2d::LETHAL_OBSTACLE));
  setEnabled(false);
  EXPECT_TRUE(reaches(nav2_costmap_2d::FREE_SPACE));
  setEnabled(true);
  EXPECT_TRUE(reaches(nav2_costmap_2d::LETHAL_OBSTACLE));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
