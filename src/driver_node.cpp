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

#include "livox_mid360_driver/common/driver_metrics.h"
#include "livox_mid360_driver/common/pub_handler.h"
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
  bool enable_metrics = declare_parameter("enable_metrics", true);
  double min_range = declare_parameter("min_range", 0.1);
  int noise_tag_mask = declare_parameter("noise_tag_mask", 0x0F);
  double metrics_period = declare_parameter("metrics_period", 1.0);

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

  if (enable_metrics) {
    metrics_period = std::min(std::max(metrics_period, 0.1), 60.0);
    metrics_pub_ = create_publisher<livox_mid360_driver::msg::DriverMetrics>("livox/metrics", 10);
    driver_metrics().SetEnabled(true);
    metrics_timer_ = create_wall_timer(std::chrono::duration<double>(metrics_period),
                                       [this]() { PublishMetrics(); });
    DRIVER_INFO(*this, "Publishing driver metrics on livox/metrics every %.1f s", metrics_period);
  }

  // Point filter, same rules as the old fnc_tools livox_relay: below min_range (incl. no-returns
  // at 0,0,0) and noise-tagged points are dropped while converting packets.
  if (min_range < 0.0) {
    min_range = 0.0;
  }
  if (noise_tag_mask < 0 || noise_tag_mask > 0xFF) {
    DRIVER_ERROR(*this, "Unsupported noise_tag_mask (%d): use 0..255. Falling back to 0x0F.",
                 noise_tag_mask);
    noise_tag_mask = 0x0F;
  }
  PointFilter point_filter;
  point_filter.min_range = min_range;
  point_filter.noise_tag_mask = static_cast<uint8_t>(noise_tag_mask);
  pub_handler().SetPointFilter(point_filter);
  DRIVER_INFO(*this, "Point filter: min_range %.2f m, noise_tag_mask 0x%02X", min_range,
              noise_tag_mask);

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

void DriverNode::PublishMetrics()
{
  const DriverMetricsSnapshot snap = driver_metrics().TakeSnapshot();
  const double window = snap.window_s > 0.0 ? snap.window_s : 1.0;

  livox_mid360_driver::msg::DriverMetrics msg;
  msg.header.stamp = now();
  msg.window_s = snap.window_s;
  msg.raw_queue_max = snap.raw_queue_max;
  msg.packet_process_us_mean = snap.packet_process_us.Mean();
  msg.packet_process_us_max = snap.packet_process_us.max;

  for (const LidarStats &s : snap.lidars) {
    const LidarWindowStats &w = s.window;
    livox_mid360_driver::msg::LidarMetrics m;
    m.handle = s.handle;
    m.ip = IpNumToString(s.handle);
    m.time_sync = s.time_sync;

    m.point_packet_rate = w.point_packets / window;
    m.point_rate = w.points / window;
    m.point_packets_lost = w.point_packets_lost;
    m.point_packets_total = s.point_packets_total;
    m.point_packets_lost_total = s.point_packets_lost_total;
    m.imu_packet_rate = w.imu_packets / window;
    m.imu_packets_lost = w.imu_packets_lost;
    m.imu_packets_total = s.imu_packets_total;
    m.imu_packets_lost_total = s.imu_packets_lost_total;

    m.points_filtered_range_rate = w.points_filtered_range / window;
    m.points_filtered_noise_rate = w.points_filtered_noise / window;

    m.frame_rate = w.frames_stored / window;
    m.frame_points_mean = w.frame_points.Mean();
    m.frame_span_ms_mean = w.frame_span_ms.Mean();
    m.frame_span_ms_max = w.frame_span_ms.max;
    m.frames_dropped = w.frames_dropped;
    m.frames_dropped_total = s.frames_dropped_total;
    m.ring_used_max = w.ring_used_max;
    m.ring_capacity = s.ring_capacity;

    m.publish_rate = w.frames_published / window;
    m.convert_ms_mean = w.convert_ms.Mean();
    m.convert_ms_max = w.convert_ms.max;
    m.publish_call_ms_mean = w.publish_call_ms.Mean();
    m.publish_call_ms_max = w.publish_call_ms.max;
    m.pipeline_ms_mean = w.pipeline_ms.Mean();
    m.pipeline_ms_max = w.pipeline_ms.max;
    m.cloud_age_ms_mean = w.cloud_age_ms.Mean();
    m.cloud_age_ms_max = w.cloud_age_ms.max;

    m.imu_publish_rate = w.imu_published / window;
    m.imu_queue_max = w.imu_queue_max;
    m.imu_age_ms_mean = w.imu_age_ms.Mean();
    m.imu_age_ms_max = w.imu_age_ms.max;

    if (w.frames_dropped > 0 || w.point_packets_lost > 0 || w.imu_packets_lost > 0) {
      DRIVER_WARN(*this, "lidar %s: %lu point packets lost, %lu imu packets lost, "
                  "%lu frames dropped in the last %.1f s", m.ip.c_str(),
                  static_cast<unsigned long>(w.point_packets_lost),
                  static_cast<unsigned long>(w.imu_packets_lost),
                  static_cast<unsigned long>(w.frames_dropped), snap.window_s);
    }
    msg.lidars.push_back(std::move(m));
  }
  metrics_pub_->publish(msg);
}

void DriverNode::PointCloudDataPollThread()
{
  // No start-up delay: everything is initialized before this thread starts, and frames are
  // queued from the first packet on (a delay overflowed the ring buffer and dropped them).
  std::future_status status;
  do {
    publisher_->DistributePointCloudData();
    status = future_.wait_for(std::chrono::microseconds(0));
  } while (status == std::future_status::timeout);
}

void DriverNode::ImuDataPollThread()
{
  // No start-up delay: everything is initialized before this thread starts, and frames are
  // queued from the first packet on (a delay overflowed the ring buffer and dropped them).
  std::future_status status;
  do {
    publisher_->DistributeImuData();
    status = future_.wait_for(std::chrono::microseconds(0));
  } while (status == std::future_status::timeout);
}

}  // namespace livox_ros

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(livox_ros::DriverNode)
