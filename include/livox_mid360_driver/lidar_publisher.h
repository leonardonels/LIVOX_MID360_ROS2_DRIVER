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

#ifndef LIVOX_MID360_DRIVER_LIDAR_PUBLISHER_H_
#define LIVOX_MID360_DRIVER_LIDAR_PUBLISHER_H_

#include "livox_mid360_driver/driver_node.h"
#include "livox_mid360_driver/lidar_data_source.h"

namespace livox_ros {

/** Point cloud message format published on livox/lidar (the xfer_format parameter). */
typedef enum {
  kPointCloud2Msg = 0,
  kLivoxCustomMsg = 1,
  kLivoxImuMsg = 3,
} TransferType;

template <typename MessageT> using Publisher = rclcpp::Publisher<MessageT>;
using PublisherPtr = std::shared_ptr<rclcpp::PublisherBase>;
using PointCloud2 = sensor_msgs::msg::PointCloud2;
using PointField = sensor_msgs::msg::PointField;
using CustomMsg = livox_mid360_driver::msg::CustomMsg;
using CustomPoint = livox_mid360_driver::msg::CustomPoint;
using ImuMsg = sensor_msgs::msg::Imu;

/** Drains the per-lidar queues of a LidarDataSource and publishes them as ROS messages. */
class LidarPublisher final {
 public:
  /** imu_acc_scale multiplies the raw accelerometer values (sensor unit: g). */
  LidarPublisher(int format, int multi_topic, double frq, std::string &frame_id,
                 const std::string &imu_frame_id, double imu_acc_scale);
  ~LidarPublisher();

  int RegisterDataSource(LidarDataSource *data_source);
  void DistributePointCloudData(void);
  void DistributeImuData(void);
  void PrepareExit(void);

  void SetRosNode(livox_ros::DriverNode *node) { cur_node_ = node; }

 public:
  LidarDataSource *data_source_;

 private:
  void PollingLidarPointCloudData(uint8_t index, LidarDevice *lidar);
  void PollingLidarImuData(uint8_t index, LidarDevice *lidar);

  void PublishPointcloud2(LidarDataQueue *queue, uint8_t index);
  void PublishCustomPointcloud(LidarDataQueue *queue, uint8_t index);
  void PublishImuData(LidarImuDataQueue& imu_data_queue, const uint8_t index);

  void InitPointcloud2MsgHeader(PointCloud2& cloud);
  void InitPointcloud2Msg(const StoragePacket& pkg, PointCloud2& cloud, uint64_t& timestamp);
  void PublishPointcloud2Data(const uint8_t index, const PointCloud2& cloud);

  void InitCustomMsg(CustomMsg& livox_msg, const StoragePacket& pkg, uint8_t index);
  void FillPointsToCustomMsg(CustomMsg& livox_msg, const StoragePacket& pkg);
  void PublishCustomPointData(const CustomMsg& livox_msg, const uint8_t index);

  void InitImuMsg(const ImuData& imu_data, ImuMsg& imu_msg, uint64_t& timestamp);

  /** Steady clock in ns if metrics are enabled, else 0 (skips the clock read). */
  static uint64_t SteadyNowIfMetrics();
  void RecordFramePublished(uint8_t index, const StoragePacket& pkg, uint64_t t_start,
                            uint64_t t_converted);

  PublisherPtr CreatePublisher(uint8_t msg_type, std::string &topic_name, uint32_t queue_size);
  PublisherPtr GetCurrentPublisher(uint8_t index);
  PublisherPtr GetCurrentImuPublisher(uint8_t index);

 private:
  uint8_t transfer_format_;
  uint8_t use_multi_topic_;
  double publish_frq_;
  uint32_t publish_period_ns_;
  std::string frame_id_;
  std::string imu_frame_id_;
  double imu_acc_scale_;

  PublisherPtr private_pub_[kMaxSourceLidar];
  PublisherPtr global_pub_;
  PublisherPtr private_imu_pub_[kMaxSourceLidar];
  PublisherPtr global_imu_pub_;

  livox_ros::DriverNode *cur_node_;
};

}  // namespace livox_ros

#endif  // LIVOX_MID360_DRIVER_LIDAR_PUBLISHER_H_
