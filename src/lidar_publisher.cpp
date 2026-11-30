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

#include "livox_mid360_driver/lidar_publisher.h"

#include <cstring>
#include <iostream>

#include "livox_mid360_driver/common/common.h"
#include "livox_mid360_driver/common/lidar_data_queue.h"
#include "livox_mid360_driver/common/driver_metrics.h"

namespace livox_ros {

LidarPublisher::LidarPublisher(int format, int multi_topic, double frq, std::string &frame_id,
                               const std::string &imu_frame_id, double imu_acc_scale)
    : transfer_format_(format),
      use_multi_topic_(multi_topic),
      publish_frq_(frq),
      frame_id_(frame_id),
      imu_frame_id_(imu_frame_id),
      imu_acc_scale_(imu_acc_scale) {
  publish_period_ns_ = kNsPerSecond / publish_frq_;
  data_source_ = nullptr;
}

LidarPublisher::~LidarPublisher() {
  PrepareExit();
}

int LidarPublisher::RegisterDataSource(LidarDataSource *data_source) {
  if (data_source_ == nullptr) {
    data_source_ = data_source;
    return 0;
  } else {
    return -1;
  }
}

void LidarPublisher::DistributePointCloudData(void) {
  if (!data_source_) {
    std::cout << "data source is not registered" << std::endl;
    return;
  }
  if (data_source_->IsRequestExit()) {
    std::cout << "DistributePointCloudData is RequestExit" << std::endl;
    return;
  }

  data_source_->pcd_semaphore_.Wait();
  for (uint32_t i = 0; i < data_source_->lidar_count_; i++) {
    uint32_t lidar_id = i;
    LidarDevice *lidar = &data_source_->lidars_[lidar_id];
    LidarDataQueue *p_queue = &lidar->data;
    if ((kConnectStateSampling != lidar->connect_state) || (p_queue == nullptr)) {
      continue;
    }
    PollingLidarPointCloudData(lidar_id, lidar);
  }
}

void LidarPublisher::DistributeImuData(void) {
  if (!data_source_) {
    std::cout << "data source is not registered" << std::endl;
    return;
  }
  if (data_source_->IsRequestExit()) {
    std::cout << "DistributeImuData is RequestExit" << std::endl;
    return;
  }

  data_source_->imu_semaphore_.Wait();
  for (uint32_t i = 0; i < data_source_->lidar_count_; i++) {
    uint32_t lidar_id = i;
    LidarDevice *lidar = &data_source_->lidars_[lidar_id];
    LidarImuDataQueue *p_queue = &lidar->imu_data;
    if ((kConnectStateSampling != lidar->connect_state) || (p_queue == nullptr)) {
      continue;
    }
    PollingLidarImuData(lidar_id, lidar);
  }
}

void LidarPublisher::PollingLidarPointCloudData(uint8_t index, LidarDevice *lidar) {
  LidarDataQueue *p_queue = &lidar->data;
  if (p_queue == nullptr || p_queue->storage_packet == nullptr) {
    return;
  }

  while (!data_source_->IsRequestExit() && !QueueIsEmpty(p_queue)) {
    if (kPointCloud2Msg == transfer_format_) {
      PublishPointcloud2(p_queue, index);
    } else if (kLivoxCustomMsg == transfer_format_) {
      PublishCustomPointcloud(p_queue, index);
    } else {
      // unreachable: DriverNode only accepts PointCloud2/CustomMsg; drop data to avoid spinning
      StoragePacket pkg;
      QueuePop(p_queue, &pkg);
    }
  }
}

void LidarPublisher::PollingLidarImuData(uint8_t index, LidarDevice *lidar) {
  LidarImuDataQueue& p_queue = lidar->imu_data;
  while (!data_source_->IsRequestExit() && !p_queue.Empty()) {
    PublishImuData(p_queue, index);
  }
}

void LidarPublisher::PrepareExit(void) {
  if (data_source_) {
    data_source_->PrepareExit();
    data_source_ = nullptr;
  }
}

void LidarPublisher::PublishPointcloud2(LidarDataQueue *queue, uint8_t index) {
  while(!QueueIsEmpty(queue)) {
    StoragePacket pkg;
    QueuePop(queue, &pkg);
    if (pkg.points.empty()) {
      printf("Publish point cloud2 failed, the pkg points is empty.\n");
      continue;
    }

    const uint64_t t_start = SteadyNowIfMetrics();
    PointCloud2 cloud;
    uint64_t timestamp = 0;
    InitPointcloud2Msg(pkg, cloud, timestamp);
    const uint64_t t_converted = SteadyNowIfMetrics();
    PublishPointcloud2Data(index, cloud);
    RecordFramePublished(index, pkg, t_start, t_converted);
  }
}

void LidarPublisher::PublishCustomPointcloud(LidarDataQueue *queue, uint8_t index) {
  while(!QueueIsEmpty(queue)) {
    StoragePacket pkg;
    QueuePop(queue, &pkg);
    if (pkg.points.empty()) {
      printf("Publish custom point cloud failed, the pkg points is empty.\n");
      continue;
    }

    const uint64_t t_start = SteadyNowIfMetrics();
    CustomMsg livox_msg;
    InitCustomMsg(livox_msg, pkg, index);
    FillPointsToCustomMsg(livox_msg, pkg);
    const uint64_t t_converted = SteadyNowIfMetrics();
    PublishCustomPointData(livox_msg, index);
    RecordFramePublished(index, pkg, t_start, t_converted);
  }
}

void LidarPublisher::InitPointcloud2MsgHeader(PointCloud2& cloud) {
  cloud.header.frame_id.assign(frame_id_);
  cloud.height = 1;
  cloud.width = 0;
  cloud.fields.resize(7);
  cloud.fields[0].offset = 0;
  cloud.fields[0].name = "x";
  cloud.fields[0].count = 1;
  cloud.fields[0].datatype = PointField::FLOAT32;
  cloud.fields[1].offset = 4;
  cloud.fields[1].name = "y";
  cloud.fields[1].count = 1;
  cloud.fields[1].datatype = PointField::FLOAT32;
  cloud.fields[2].offset = 8;
  cloud.fields[2].name = "z";
  cloud.fields[2].count = 1;
  cloud.fields[2].datatype = PointField::FLOAT32;
  cloud.fields[3].offset = 12;
  cloud.fields[3].name = "intensity";
  cloud.fields[3].count = 1;
  cloud.fields[3].datatype = PointField::FLOAT32;
  cloud.fields[4].offset = 16;
  cloud.fields[4].name = "tag";
  cloud.fields[4].count = 1;
  cloud.fields[4].datatype = PointField::UINT8;
  cloud.fields[5].offset = 17;
  cloud.fields[5].name = "line";
  cloud.fields[5].count = 1;
  cloud.fields[5].datatype = PointField::UINT8;
  cloud.fields[6].offset = 18;
  cloud.fields[6].name = "timestamp";
  cloud.fields[6].count = 1;
  cloud.fields[6].datatype = PointField::FLOAT64;
  cloud.point_step = sizeof(LivoxPointXyzrtlt);
}

void LidarPublisher::InitPointcloud2Msg(const StoragePacket& pkg, PointCloud2& cloud, uint64_t& timestamp) {
  InitPointcloud2MsgHeader(cloud);

  cloud.point_step = sizeof(LivoxPointXyzrtlt);

  cloud.width = pkg.points_num;
  cloud.row_step = cloud.width * cloud.point_step;

  cloud.is_bigendian = false;
  cloud.is_dense     = true;

  if (!pkg.points.empty()) {
    timestamp = pkg.base_time;
  }

  cloud.header.stamp = rclcpp::Time(timestamp);

  std::vector<LivoxPointXyzrtlt> points;
  for (size_t i = 0; i < pkg.points_num; ++i) {
    LivoxPointXyzrtlt point;
    point.x = pkg.points[i].x;
    point.y = pkg.points[i].y;
    point.z = pkg.points[i].z;
    point.reflectivity = pkg.points[i].intensity;
    point.tag = pkg.points[i].tag;
    point.line = pkg.points[i].line;
    point.timestamp = static_cast<double>(pkg.points[i].offset_time);
    points.push_back(std::move(point));
  }
  cloud.data.resize(pkg.points_num * sizeof(LivoxPointXyzrtlt));
  memcpy(cloud.data.data(), points.data(), pkg.points_num * sizeof(LivoxPointXyzrtlt));
}

void LidarPublisher::PublishPointcloud2Data(const uint8_t index, const PointCloud2& cloud) {
  Publisher<PointCloud2>::SharedPtr publisher_ptr =
    std::dynamic_pointer_cast<Publisher<PointCloud2>>(GetCurrentPublisher(index));

  publisher_ptr->publish(cloud);
}

void LidarPublisher::InitCustomMsg(CustomMsg& livox_msg, const StoragePacket& pkg, uint8_t index) {
  livox_msg.header.frame_id.assign(frame_id_);

  uint64_t timestamp = 0;
  if (!pkg.points.empty()) {
    timestamp = pkg.base_time;
  }
  livox_msg.timebase = timestamp;

  livox_msg.header.stamp = rclcpp::Time(timestamp);

  livox_msg.point_num = pkg.points_num;
  if (data_source_->lidars_[index].lidar_type == kLivoxLidarType) {
    livox_msg.lidar_id = data_source_->lidars_[index].handle;
  } else {
    printf("Init custom msg lidar id failed, the index:%u.\n", index);
    livox_msg.lidar_id = 0;
  }
}

void LidarPublisher::FillPointsToCustomMsg(CustomMsg& livox_msg, const StoragePacket& pkg) {
  uint32_t points_num = pkg.points_num;
  const std::vector<PointXyzlt>& points = pkg.points;
  for (uint32_t i = 0; i < points_num; ++i) {
    CustomPoint point;
    point.x = points[i].x;
    point.y = points[i].y;
    point.z = points[i].z;
    point.reflectivity = points[i].intensity;
    point.tag = points[i].tag;
    point.line = points[i].line;
    point.offset_time = static_cast<uint32_t>(points[i].offset_time - pkg.base_time);

    livox_msg.points.push_back(std::move(point));
  }
}

void LidarPublisher::PublishCustomPointData(const CustomMsg& livox_msg, const uint8_t index) {
  Publisher<CustomMsg>::SharedPtr publisher_ptr = std::dynamic_pointer_cast<Publisher<CustomMsg>>(GetCurrentPublisher(index));

  publisher_ptr->publish(livox_msg);
}

void LidarPublisher::InitImuMsg(const ImuData& imu_data, ImuMsg& imu_msg, uint64_t& timestamp) {
  imu_msg.header.frame_id = imu_frame_id_;

  timestamp = imu_data.time_stamp;
  imu_msg.header.stamp = rclcpp::Time(timestamp);  // to ros time stamp

  // TODO(imu-covariance): all covariances are left at 0, i.e. "known exactly". In particular
  // orientation stays at the msg default (identity quaternion) while the sensor provides no
  // orientation at all: per REP 145 set orientation_covariance[0] = -1 to mark it unavailable.
  // angular_velocity/linear_acceleration covariances should come from the IMU datasheet noise
  // densities. Check downstream consumers (e.g. robot_localization) before changing.

  imu_msg.angular_velocity.x = imu_data.gyro_x;  // rad/s
  imu_msg.angular_velocity.y = imu_data.gyro_y;
  imu_msg.angular_velocity.z = imu_data.gyro_z;
  imu_msg.linear_acceleration.x = imu_data.acc_x * imu_acc_scale_;  // sensor: g
  imu_msg.linear_acceleration.y = imu_data.acc_y * imu_acc_scale_;
  imu_msg.linear_acceleration.z = imu_data.acc_z * imu_acc_scale_;
}

void LidarPublisher::PublishImuData(LidarImuDataQueue& imu_data_queue, const uint8_t index) {
  ImuData imu_data;
  if (!imu_data_queue.Pop(imu_data)) {
    return;
  }

  ImuMsg imu_msg;
  uint64_t timestamp;
  InitImuMsg(imu_data, imu_msg, timestamp);

  Publisher<ImuMsg>::SharedPtr publisher_ptr = std::dynamic_pointer_cast<Publisher<ImuMsg>>(GetCurrentImuPublisher(index));

  publisher_ptr->publish(imu_msg);

  if (driver_metrics().Enabled()) {
    driver_metrics().OnImuPublished(imu_data.handle, DriverMetrics::SystemNowNs() -
                                    static_cast<int64_t>(imu_data.time_stamp));
  }
}

uint64_t LidarPublisher::SteadyNowIfMetrics() {
  return driver_metrics().Enabled() ? DriverMetrics::SteadyNowNs() : 0;
}

void LidarPublisher::RecordFramePublished(uint8_t index, const StoragePacket& pkg,
                                          uint64_t t_start, uint64_t t_converted) {
  DriverMetrics &metrics = driver_metrics();
  if (!metrics.Enabled() || t_start == 0) {
    return;  // metrics off, or switched on mid-frame
  }
  const uint64_t t_published = DriverMetrics::SteadyNowNs();
  const uint64_t pipeline_ns = pkg.stored_steady_ns ? t_published - pkg.stored_steady_ns : 0;
  const int64_t age_ns = DriverMetrics::SystemNowNs() -
                         static_cast<int64_t>(pkg.points.back().offset_time);
  metrics.OnFramePublished(data_source_->lidars_[index].handle, t_converted - t_start,
                           t_published - t_converted, pipeline_ns, age_ns);
}

std::shared_ptr<rclcpp::PublisherBase> LidarPublisher::CreatePublisher(uint8_t msg_type,
    std::string &topic_name, uint32_t queue_size) {
    if (kPointCloud2Msg == msg_type) {
      DRIVER_INFO(*cur_node_,
          "%s publish use PointCloud2 format", topic_name.c_str());
      return cur_node_->create_publisher<PointCloud2>(topic_name, queue_size);
    } else if (kLivoxCustomMsg == msg_type) {
      DRIVER_INFO(*cur_node_,
          "%s publish use livox custom format", topic_name.c_str());
      return cur_node_->create_publisher<CustomMsg>(topic_name, queue_size);
    }
    else if (kLivoxImuMsg == msg_type)  {
      DRIVER_INFO(*cur_node_,
          "%s publish use imu format", topic_name.c_str());
      return cur_node_->create_publisher<ImuMsg>(topic_name,
          queue_size);
    } else {
      PublisherPtr null_publisher(nullptr);
      return null_publisher;
    }
}

std::shared_ptr<rclcpp::PublisherBase> LidarPublisher::GetCurrentPublisher(uint8_t handle) {
  uint32_t queue_size = kMinEthPacketQueueSize;
  if (use_multi_topic_) {
    if (!private_pub_[handle]) {
      char name_str[48];
      memset(name_str, 0, sizeof(name_str));

      std::string ip_string = IpNumToString(data_source_->lidars_[handle].handle);
      snprintf(name_str, sizeof(name_str), "livox/lidar_%s",
          ReplacePeriodByUnderline(ip_string).c_str());
      std::string topic_name(name_str);
      queue_size = queue_size * 2; // queue size is 64 for only one lidar
      private_pub_[handle] = CreatePublisher(transfer_format_, topic_name, queue_size);
    }
    return private_pub_[handle];
  } else {
    if (!global_pub_) {
      std::string topic_name("livox/lidar");
      queue_size = queue_size * 8; // shared queue size is 256, for all lidars
      global_pub_ = CreatePublisher(transfer_format_, topic_name, queue_size);
    }
    return global_pub_;
  }
}

std::shared_ptr<rclcpp::PublisherBase> LidarPublisher::GetCurrentImuPublisher(uint8_t handle) {
  uint32_t queue_size = kMinEthPacketQueueSize;
  if (use_multi_topic_) {
    if (!private_imu_pub_[handle]) {
      char name_str[48];
      memset(name_str, 0, sizeof(name_str));
      std::string ip_string = IpNumToString(data_source_->lidars_[handle].handle);
      snprintf(name_str, sizeof(name_str), "livox/imu_%s",
          ReplacePeriodByUnderline(ip_string).c_str());
      std::string topic_name(name_str);
      queue_size = queue_size * 2; // queue size is 64 for only one lidar
      private_imu_pub_[handle] = CreatePublisher(kLivoxImuMsg, topic_name,
          queue_size);
    }
    return private_imu_pub_[handle];
  } else {
    if (!global_imu_pub_) {
      std::string topic_name("livox/imu");
      queue_size = queue_size * 8; // shared queue size is 256, for all lidars
      global_imu_pub_ = CreatePublisher(kLivoxImuMsg, topic_name, queue_size);
    }
    return global_imu_pub_;
  }
}

}  // namespace livox_ros
