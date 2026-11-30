//
// The MIT License (MIT)
//
// Copyright (c) 2022 Livox. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//

#include "livox_mid360_driver/driver_node.h"

#include <algorithm>
#include <chrono>

#include "livox_mid360_driver/lidar_publisher.h"
#include "livox_mid360_driver/livox_lidar_source.h"
#include "livox_mid360_driver/version.h"

namespace livox_ros {

DriverNode::DriverNode(const rclcpp::NodeOptions & node_options)
: Node("livox_driver_node", node_options)
{
  DRIVER_INFO(*this, "Livox Mid-360 ROS 2 driver version: %s",
              LIVOX_MID360_DRIVER_VERSION_STRING);

  int xfer_format = declare_parameter("xfer_format", static_cast<int>(kPointCloud2Msg));
  int multi_topic = declare_parameter("multi_topic", 0);
  int data_src = declare_parameter("data_src", static_cast<int>(kSourceRawLidar));
  double publish_freq = declare_parameter("publish_freq", 10.0);
  std::string frame_id = declare_parameter("frame_id", "livox_frame");
  std::string user_config_path = declare_parameter("user_config_path", "");
  std::string imu_frame_id = declare_parameter("imu_frame_id", "");
  std::string imu_acc_unit = declare_parameter("imu_acc_unit", "m/s2");

  if (xfer_format != kPointCloud2Msg && xfer_format != kLivoxCustomMsg) {
    DRIVER_ERROR(*this, "Unsupported xfer_format (%d): use 0 (PointCloud2) or 1 (CustomMsg). "
                 "Falling back to PointCloud2.", xfer_format);
    xfer_format = kPointCloud2Msg;
  }
  publish_freq = std::min(std::max(publish_freq, 0.5), 100.0);

  if (imu_frame_id.empty()) {
    imu_frame_id = frame_id;
  }
  // The sensor reports acceleration in g; sensor_msgs/Imu expects m/s^2 (REP 103).
  double imu_acc_scale = kStandardGravity;
  if (imu_acc_unit == "g") {
    imu_acc_scale = 1.0;
  } else if (imu_acc_unit != "m/s2") {
    DRIVER_ERROR(*this, "Unsupported imu_acc_unit (%s): use \"m/s2\" or \"g\". "
                 "Falling back to m/s2.", imu_acc_unit.c_str());
    imu_acc_unit = "m/s2";
  }
  DRIVER_INFO(*this, "IMU frame_id: %s, acceleration unit: %s",
              imu_frame_id.c_str(), imu_acc_unit.c_str());

  future_ = exit_signal_.get_future();

  publisher_ = std::make_unique<LidarPublisher>(xfer_format, multi_topic, publish_freq, frame_id,
                                                imu_frame_id, imu_acc_scale);
  publisher_->SetRosNode(this);

  if (data_src == kSourceRawLidar) {
    DRIVER_INFO(*this, "Data source is raw lidar.");
    DRIVER_INFO(*this, "Config file: %s", user_config_path.c_str());

    LivoxLidarSource *lidar_source = LivoxLidarSource::GetInstance(publish_freq);
    publisher_->RegisterDataSource(lidar_source);

    if (lidar_source->Init(user_config_path)) {
      DRIVER_INFO(*this, "Livox lidar source initialized.");
    } else {
      DRIVER_ERROR(*this, "Failed to initialize the livox lidar source.");
    }
  } else {
    DRIVER_ERROR(*this, "Invalid data_src (%d), please check the launch file", data_src);
  }

  pointclouddata_poll_thread_ = std::make_shared<std::thread>(&DriverNode::PointCloudDataPollThread, this);
  imudata_poll_thread_ = std::make_shared<std::thread>(&DriverNode::ImuDataPollThread, this);
}

DriverNode::~DriverNode() {
  exit_signal_.set_value();
  if (publisher_->data_source_) {
    publisher_->data_source_->RequestExit();
  }
  pointclouddata_poll_thread_->join();
  imudata_poll_thread_->join();
}

void DriverNode::PointCloudDataPollThread()
{
  // Initial delay before polling, cut short if the node is shutting down.
  std::future_status status = future_.wait_for(std::chrono::seconds(3));
  if (status == std::future_status::ready) {
    return;
  }
  do {
    publisher_->DistributePointCloudData();
    status = future_.wait_for(std::chrono::microseconds(0));
  } while (status == std::future_status::timeout);
}

void DriverNode::ImuDataPollThread()
{
  // Initial delay before polling, cut short if the node is shutting down.
  std::future_status status = future_.wait_for(std::chrono::seconds(3));
  if (status == std::future_status::ready) {
    return;
  }
  do {
    publisher_->DistributeImuData();
    status = future_.wait_for(std::chrono::microseconds(0));
  } while (status == std::future_status::timeout);
}

}  // namespace livox_ros

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(livox_ros::DriverNode)
