/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2010-2012, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *
 */

/*
 * Author: Paul Bovbel
 * Some Additions: Torsten Heverhagen
 */

#include "pointcloud_to_laserscan/pointcloud_to_laserscan_node.hpp"
#include "Histogram.h"

#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>

#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
#include "tf2_ros/create_timer_ros.h"

namespace pointcloud_to_laserscan
{

PointCloudToLaserScanNode::PointCloudToLaserScanNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("pointcloud_to_laserscan", options)
{
  target_frame_ = this->declare_parameter("target_frame", "base_footprint");
  tolerance_ = this->declare_parameter("transform_tolerance", 0.01);
  // TODO(hidmic): adjust default input queue size based on actual concurrency levels
  // achievable by the associated executor
  input_queue_size_ = this->declare_parameter(
    "queue_size", 50);
  min_height_ = this->declare_parameter("min_height", std::numeric_limits<double>::min());
  max_height_ = this->declare_parameter("max_height", std::numeric_limits<double>::max());
  angle_min_ = this->declare_parameter("angle_min", -M_PI);
  angle_max_ = this->declare_parameter("angle_max", M_PI);
  angle_increment_ = this->declare_parameter("angle_increment", M_PI / 180.0);
  scan_time_ = this->declare_parameter("scan_time", 1.0 / 30.0);
  range_min_ = this->declare_parameter("range_min", 0.0);
  range_max_ = this->declare_parameter("range_max", std::numeric_limits<double>::max());
  inf_epsilon_ = this->declare_parameter("inf_epsilon", 1.0);
  use_inf_ = this->declare_parameter("use_inf", true);
  k = this->declare_parameter("k", 24);
  mean_delta = this->declare_parameter("mean_delta", 2);
  mean_N_threshold = this->declare_parameter("mean_N_threshold", 100);
  xyz_min_dist = this->declare_parameter("xyz_min_dist", 0.05);
  xyz_min = this->declare_parameter("xyz_min", -2.0);
  xyz_max = this->declare_parameter("xyz_max", 2.0);
  window_x_min = this->declare_parameter("window_x_min", 0.0);
  window_x_max = this->declare_parameter("window_x_max", 2.0);
  window_y_min = this->declare_parameter("window_y_min", -1.5);
  window_y_max = this->declare_parameter("window_y_max", 1.5);
  xyz_bin_width = this->declare_parameter("xyz_bin_width", 0.05);
  angle_bin_width = this->declare_parameter("angle_bin_width", 1.0);
  initial_beta = this->declare_parameter("initial_beta", 20.0);
  initial_gamma = this->declare_parameter("initial_gamma", 0.0);
  angle_jump_multiplier = this->declare_parameter("angle_jump_multiplier", 1.0);
  RCLCPP_INFO(
        this->get_logger(),
        "xyz_min_dist, xyz_bin_width (%f, %f). angle_bin_width, k: (%f, %i)",
        xyz_min_dist, xyz_bin_width, angle_bin_width, k);
  pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
  pub_pcl = this->create_publisher<sensor_msgs::msg::PointCloud2>("debug_pcl", rclcpp::SensorDataQoS());

  using std::placeholders::_1;
  // if pointcloud target frame specified, we need to filter by transform availability
  if (!target_frame_.empty()) {
    tf2_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
      this->get_node_base_interface(), this->get_node_timers_interface());
    tf2_->setCreateTimerInterface(timer_interface);
    tf2_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf2_);
    message_filter_ = std::make_unique<MessageFilter>(
      sub_, *tf2_, target_frame_, input_queue_size_,
      this->get_node_logging_interface(),
      this->get_node_clock_interface());
    message_filter_->registerCallback(
      std::bind(&PointCloudToLaserScanNode::cloudCallback, this, _1));
  } else {  // otherwise setup direct subscription
    sub_.registerCallback(std::bind(&PointCloudToLaserScanNode::cloudCallback, this, _1));
  }

  subscription_listener_thread_ = std::thread(
    std::bind(&PointCloudToLaserScanNode::subscriptionListenerThreadLoop, this));
  last_beta = initial_beta;
  last_gamma = initial_gamma;
}

PointCloudToLaserScanNode::~PointCloudToLaserScanNode()
{
  alive_.store(false);
  subscription_listener_thread_.join();
}

void PointCloudToLaserScanNode::subscriptionListenerThreadLoop()
{
  rclcpp::Context::SharedPtr context = this->get_node_base_interface()->get_context();

  const std::chrono::milliseconds timeout(100);
  while (rclcpp::ok(context) && alive_.load()) {
    int subscription_count = pub_->get_subscription_count() +
      pub_->get_intra_process_subscription_count();
    if (subscription_count > 0) {
      if (!sub_.getSubscriber()) {
        RCLCPP_INFO(
          this->get_logger(),
          "Got a subscriber to laserscan, starting pointcloud subscriber");
        rclcpp::SensorDataQoS qos;
        qos.keep_last(input_queue_size_);
		    qos.reliability (RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT);
        sub_.subscribe(this, "rslidar_points", qos.get_rmw_qos_profile() );
      }
    } else if (sub_.getSubscriber()) {
      RCLCPP_INFO(
        this->get_logger(),
        "No subscribers to laserscan, shutting down pointcloud subscriber");
      sub_.unsubscribe();
    }
    rclcpp::Event::SharedPtr event = this->get_graph_event();
    this->wait_for_graph_change(event, timeout);
  }
  sub_.unsubscribe();
}

void PointCloudToLaserScanNode::cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_msg)
{
 // build laserscan output
  auto scan_msg = std::make_unique<sensor_msgs::msg::LaserScan>();
  scan_msg->header = cloud_msg->header;
  if (!target_frame_.empty()) {
    scan_msg->header.frame_id = target_frame_;
  }

  scan_msg->angle_min = angle_min_;
  scan_msg->angle_max = angle_max_;
  scan_msg->angle_increment = angle_increment_;
  scan_msg->time_increment = 0.0;
  scan_msg->scan_time = scan_time_;
  scan_msg->range_min = range_min_;
  scan_msg->range_max = range_max_;

  // determine amount of rays to create
  uint32_t ranges_size = std::ceil(
    (scan_msg->angle_max - scan_msg->angle_min) / scan_msg->angle_increment);

  // determine if laserscan rays with no obstacle data will evaluate to infinity or max_range
  if (use_inf_) {
    scan_msg->ranges.assign(ranges_size, std::numeric_limits<double>::infinity());
  } else {
    scan_msg->ranges.assign(ranges_size, scan_msg->range_max + inf_epsilon_);
  }

 
  // Transform cloud if necessary
  if (scan_msg->header.frame_id != cloud_msg->header.frame_id) {
    try {
      auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
      tf2_->transform(*cloud_msg, *cloud, target_frame_, tf2::durationFromSec(tolerance_)); 
        geometry_msgs::msg::TransformStamped t = tf2_->lookupTransform(target_frame_,
                                                        cloud_msg->header.frame_id, 
                                                        tf2::TimePointZero, 
                                                        tf2::durationFromSec(tolerance_));
      const float z_lidar = t.transform.translation.z;
      removeGround(*cloud, z_lidar);
      cloud_msg = cloud;
    } catch (tf2::TransformException & ex) {
      RCLCPP_ERROR_STREAM(this->get_logger(), "Transform failure: " << ex.what());
      return;
    }
  }

  pub_pcl->publish(std::move(*cloud_msg));
  // Iterate through pointcloud
  for (sensor_msgs::PointCloud2ConstIterator<float> iter_x(*cloud_msg, "x"),
    iter_y(*cloud_msg, "y"), iter_z(*cloud_msg, "z");
    iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
  {
    if (!is_in_window(*iter_x, *iter_y, *iter_z)) continue;
   
    if (*iter_z > max_height_ || *iter_z < min_height_) {
      RCLCPP_DEBUG(
        this->get_logger(),
        "rejected for height %f not in range (%f, %f)\n",
        *iter_z, min_height_, max_height_);
      continue;
    }

    double range = hypot(*iter_x, *iter_y);
    if (range < range_min_) {
      RCLCPP_DEBUG(
        this->get_logger(),
        "rejected for range %f below minimum value %f. Point: (%f, %f, %f)",
        range, range_min_, *iter_x, *iter_y, *iter_z);
      continue;
    }
    if (range > range_max_) {
      RCLCPP_DEBUG(
        this->get_logger(),
        "rejected for range %f above maximum value %f. Point: (%f, %f, %f)",
        range, range_max_, *iter_x, *iter_y, *iter_z);
      continue;
    }

    double angle = atan2(*iter_y, *iter_x);
    //RCLCPP_INFO(
    //    this->get_logger(),
    //    "angle, range (%f, %f). Point: (%f, %f, %f)",
    //    angle, range, *iter_x, *iter_y, *iter_z);

    if (angle < scan_msg->angle_min || angle > scan_msg->angle_max) {
      RCLCPP_DEBUG(
        this->get_logger(),
        "rejected for angle %f not in range (%f, %f)\n",
        angle, scan_msg->angle_min, scan_msg->angle_max);
      continue;
    }

    // overwrite range at laserscan ray if new range is smaller
    int index = (angle - scan_msg->angle_min) / scan_msg->angle_increment;
    if (range < scan_msg->ranges[index]) {
      scan_msg->ranges[index] = range;
    }
  }
  pub_->publish(std::move(scan_msg));
}

void PointCloudToLaserScanNode::removeGround(sensor_msgs::msg::PointCloud2 & cloud, const float z_lidar)
{
  Histogram angle_xz_hist(angle_bin_width, -90, 90);
  Histogram angle_yz_hist(angle_bin_width, -90, 90);

  float toRadians = M_PI / 180;
  float toDegrees = 180 / M_PI;
  // Iterate through pointcloud x
  int point_i = 1;
  for (sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x"), iter_y(cloud, "y"), iter_z(cloud, "z"); iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, point_i++)
  {
    if (is_in_window(*iter_x, *iter_y, *iter_z)) {
      int temp_k = 3;
      float z_k = *(iter_z + temp_k);
      float z = *(iter_z);
      float y_k = *(iter_y + temp_k);
      float y = *(iter_y);
      float x_k = *(iter_x + temp_k);
      float x = *(iter_x);
      for(int i = temp_k + 1; (iter_x + i) != iter_x.end() && is_in_window(x_k, y_k, z_k) && (abs(x_k - x) < xyz_min_dist); i++) {
        z_k = *(iter_z + i);
        y_k = *(iter_y + i);
        x_k = *(iter_x + i);
      }
      if(is_in_window(x_k, y_k, z_k) && (abs(x_k - x) > xyz_min_dist)) {
        if(point_i / 96 == (point_i + temp_k) / 96){
          angle_xz_hist.add(atanf((z_k - z) / (x_k - x)) * toDegrees);
        } else {
          angle_xz_hist.add(-atanf((z_k - z) / (x_k - x)) * toDegrees);
        }
      }
    }
  }

  int i_angle_x = angle_xz_hist.get_bin(last_beta);   // get_bin_index_of_maximum();
  if(angle_xz_hist.get_N_mean(i_angle_x, mean_delta) < angle_jump_multiplier * angle_xz_hist.get_N(angle_xz_hist.get_bin_index_of_maximum())) {
    RCLCPP_INFO(this->get_logger(),
        "beta jumped (%i, %i);",
        angle_xz_hist.get_N_mean(i_angle_x, mean_delta),
        angle_xz_hist.get_N(angle_xz_hist.get_bin_index_of_maximum()));
    i_angle_x = angle_xz_hist.get_bin_index_of_maximum();
  } 
  float beta = last_beta * toRadians;
  if(angle_xz_hist.get_N_mean(i_angle_x, mean_delta) > mean_N_threshold) {
    beta = angle_xz_hist.get_mean(i_angle_x, mean_delta) * toRadians;
    last_beta = beta * toDegrees;
  } else {
    RCLCPP_INFO(this->get_logger(),
          "beta not resolvable(%i);",
          angle_xz_hist.get_N_mean(i_angle_x, mean_delta));
  }

// rotate pointcloud around y with beta
  for (sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x"), iter_y(cloud, "y"), iter_z(cloud, "z"); iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
  {
    if (std::isnan(*iter_x) || std::isnan(*iter_y) || std::isnan(*iter_z)) continue;

    float x =  *iter_x;
    float y =  *iter_y;
    float z =  *iter_z;
    // rotate around y axis
    *iter_x = x * cos(beta) + z * sin(beta);
    *iter_z = x * -sin(beta) + z * cos(beta);
  }

  // Iterate through pointcloud y
  point_i = 1;
  for (sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x"), iter_y(cloud, "y"), iter_z(cloud, "z"); iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, point_i++)
  {
    if (is_in_window(*iter_x, *iter_y, *iter_z)) {
      int temp_k = 3;
      float z_k = *(iter_z + temp_k);
      float z = *(iter_z);
      float y_k = *(iter_y + temp_k);
      float y = *(iter_y);
      float x_k = *(iter_x + temp_k);
      float x = *(iter_x);
      for(int i = temp_k + 1; (iter_y + i) != iter_y.end() && is_in_window(x_k, y_k, z_k) && (abs(y_k - y) < xyz_min_dist); i++) {
        z_k = *(iter_z + i);
        y_k = *(iter_y + i);
        x_k = *(iter_x + i);
      }
      if (is_in_window(x_k, y_k, z_k) && (abs(y_k - y) > xyz_min_dist)) {
        if(point_i / 96 == (point_i + temp_k) / 96){
          angle_yz_hist.add(-atanf((z_k - z) / (y_k - y)) * toDegrees);
        } else {
          angle_yz_hist.add(atanf((z_k - z) / (y_k - y)) * toDegrees);
        }
      }
    }
  }

  int i_angle_y = angle_yz_hist.get_bin(last_gamma); 
  if(angle_yz_hist.get_N_mean(i_angle_y, mean_delta) < angle_jump_multiplier * angle_yz_hist.get_N(angle_yz_hist.get_bin_index_of_maximum())) {
    RCLCPP_INFO(this->get_logger(),
        "gamma jumped (%i, %i);",
        angle_yz_hist.get_N_mean(i_angle_y, mean_delta),
        angle_yz_hist.get_N(angle_yz_hist.get_bin_index_of_maximum()));
    i_angle_y = angle_yz_hist.get_bin_index_of_maximum();
  }
  float gamma = last_gamma * toRadians;
  if(angle_yz_hist.get_N_mean(i_angle_y, mean_delta) > mean_N_threshold) {
    gamma = angle_yz_hist.get_mean(i_angle_y, mean_delta) * toRadians;
    last_gamma = gamma * toDegrees;
  } else {
    RCLCPP_INFO(this->get_logger(),
      "gamma not resolvable(%i);",
      angle_yz_hist.get_N_mean(i_angle_y, mean_delta));
  }
  Histogram z_hist(xyz_bin_width, xyz_min, xyz_max);

  // Iterate through pointcloud
  for (sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x"), iter_y(cloud, "y"), iter_z(cloud, "z"); iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
  {
    if (std::isnan(*iter_x) || std::isnan(*iter_y) || std::isnan(*iter_z)) continue;

    float x =  *iter_x;
    float y =  *iter_y;
    float z =  *iter_z;
    // rotate around x axis
    *iter_y = y * cos(gamma) + z * -sin(gamma);
    *iter_z = y * sin(gamma) + z * cos(gamma);
    z_hist.add(*iter_z);
  }

  int i_z_max = z_hist.get_bin_index_of_maximum();
  float z_zero_level = z_hist.get_mean(i_z_max, mean_delta);
  
  RCLCPP_INFO(this->get_logger(),
        "beta(%f), gamma(%f), z(%f), N(%i, %i, %i), max(%i, %i), at edge(%f, %f)",
        last_beta, last_gamma, z_zero_level, 
        angle_xz_hist.get_N_mean(angle_xz_hist.get_bin(last_beta), mean_delta),
        angle_yz_hist.get_N_mean(angle_yz_hist.get_bin(last_gamma), mean_delta),
        z_hist.get_N(z_hist.get_bin(z_zero_level)),
        angle_xz_hist.get_N(angle_xz_hist.get_bin_index_of_maximum()),
        angle_yz_hist.get_N(angle_yz_hist.get_bin_index_of_maximum()),
        angle_xz_hist.get_edge(angle_xz_hist.get_bin_index_of_maximum()),
        angle_yz_hist.get_edge(angle_yz_hist.get_bin_index_of_maximum()));
  // Iterate through pointcloud
  for (sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x"), iter_y(cloud, "y"), iter_z(cloud, "z"); iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
  {
    if (std::isnan(*iter_x) || std::isnan(*iter_y) || std::isnan(*iter_z)) continue;
    *iter_z = *iter_z - z_zero_level;
  }

}


bool PointCloudToLaserScanNode::is_in_window(float x, float y, float z)
{
  /*RCLCPP_INFO(this->get_logger(),
        "xyz(%f, %f, %f), %i",
        x,y,z, ((x > window_x_min)
    && (x < window_x_max) 
  ));*/
  return !(std::isnan(x) || std::isnan(y) || std::isnan(z)) 
    && (x > window_x_min)
    && (x < window_x_max)
    && (y > window_y_min)
    && (y < window_y_max);
}
} // namespace pointcloud_to_laserscan
#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(pointcloud_to_laserscan::PointCloudToLaserScanNode)
