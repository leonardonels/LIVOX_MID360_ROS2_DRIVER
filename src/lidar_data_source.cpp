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

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <chrono>
#include <algorithm>

#include "livox_mid360_driver/lidar_data_source.h"
#include "livox_mid360_driver/common/lidar_data_queue.h"
#include "livox_mid360_driver/common/driver_metrics.h"

namespace livox_ros {

CacheIndex LidarDataSource::cache_index_;

/* Member function --------------------------------------------------------- */
LidarDataSource::LidarDataSource(const double publish_freq, const uint8_t data_src)
    : lidar_count_(kMaxSourceLidar),
      pcd_semaphore_(0),
      imu_semaphore_(0),
      publish_freq_(publish_freq),
      data_src_(data_src),
      request_exit_(false) {
  ResetAllLidars(data_src_);
}

LidarDataSource::~LidarDataSource() {
  lidar_count_ = 0;
  ResetAllLidars(0);
}

void LidarDataSource::ResetLidar(LidarDevice *lidar, uint8_t data_src) {
  DeInitQueue(&lidar->data);
  lidar->imu_data.Clear();

  lidar->data_src = data_src;
  lidar->connect_state = kConnectStateOff;
}

void LidarDataSource::ResetAllLidars(uint8_t data_src) {
  lidar_count_ = kMaxSourceLidar;
  for (uint32_t i = 0; i < kMaxSourceLidar; i++) {
    ResetLidar(&lidars_[i], data_src);
  }
}

void LidarDataSource::RequestExit() {
  request_exit_ = true;
  // Wake the poll threads blocked in Wait(); without data no Signal() would ever come.
  pcd_semaphore_.Signal();
  imu_semaphore_.Signal();
}

void LidarDataSource::StorageImuData(ImuData* imu_data) {
  uint32_t device_num = 0;
  if (imu_data->lidar_type == kLivoxLidarType) {
    device_num = imu_data->handle;
  } else {
    printf("Storage imu data failed, unknown lidar type:%u.\n", imu_data->lidar_type);
    return;
  }

  uint8_t index = 0;
  int ret = cache_index_.GetIndex(imu_data->lidar_type, device_num, index);
  if (ret != 0) {
    printf("Storage point data failed, can not get index, lidar type:%u, device_num:%u.\n", imu_data->lidar_type, device_num);
    return;
  }

  LidarDevice *p_lidar = &lidars_[index];
  if (p_lidar->connect_state != kConnectStateSampling) {
    return;  // not configured yet, see PushLidarData
  }
  LidarImuDataQueue* imu_queue = &p_lidar->imu_data;
  imu_queue->Push(imu_data);
  if (driver_metrics().Enabled()) {
    driver_metrics().OnImuStored(imu_data->handle, imu_queue->Size());
  }
  if (!imu_queue->Empty()) {
    if (imu_semaphore_.GetCount() <= 0) {
      imu_semaphore_.Signal();
    }
  }
}

void LidarDataSource::StoragePointData(PointFrame* frame) {
  if (frame == nullptr) {
    return;
  }

  uint8_t lidar_number = frame->lidar_num;
  for (uint i = 0; i < lidar_number; ++i) {
    PointPacket& lidar_point = frame->lidar_point[i];

    uint64_t base_time = frame->base_time[i];

    uint8_t index = 0;
    int8_t ret = cache_index_.GetIndex(lidar_point.lidar_type, lidar_point.handle, index);
    if (ret != 0) {
      printf("Storage point data failed, lidar type:%u, handle:%u.\n", lidar_point.lidar_type, lidar_point.handle);
      continue;
    }
    PushLidarData(&lidar_point, index, base_time);
  }
}

void LidarDataSource::PushLidarData(PointPacket* lidar_data, const uint8_t index, const uint64_t base_time) {
  if (lidar_data == nullptr) {
    return;
  }

  LidarDevice *p_lidar = &lidars_[index];
  // A lidar keeps streaming after the driver exits, so data arrives before the SDK reports the
  // device and the driver configures it. Publishing only starts once it is configured: queuing
  // until then only filled the ring buffer with stale frames (dropped once full).
  if (p_lidar->connect_state != kConnectStateSampling) {
    return;
  }
  LidarDataQueue *queue = &p_lidar->data;

  if (nullptr == queue->storage_packet) {
    uint32_t queue_size = CalculatePacketQueueSize(publish_freq_);
    InitQueue(queue, queue_size);
    printf("Lidar[%u] storage queue size: %u\n", index, queue_size);
  }

  DriverMetrics &metrics = driver_metrics();
  const bool dropped = QueueIsFull(queue);
  if (metrics.Enabled()) {
    uint64_t span_ns = 0;
    if (lidar_data->points_num > 1) {
      const uint64_t first = lidar_data->points[0].offset_time;
      const uint64_t last = lidar_data->points[lidar_data->points_num - 1].offset_time;
      span_ns = last > first ? last - first : 0;
    }
    metrics.OnFrameStored(lidar_data->handle, lidar_data->points_num, span_ns, dropped,
                          QueueUsedSize(queue) + (dropped ? 0 : 1), queue->size);
  }

  if (!dropped) {
    QueuePushAny(queue, (uint8_t *)lidar_data, base_time,
                 metrics.Enabled() ? DriverMetrics::SteadyNowNs() : 0);
    if (!QueueIsEmpty(queue)) {
      if (pcd_semaphore_.GetCount() <= 0) {
        pcd_semaphore_.Signal();
      }
    }
  } else {
    if (pcd_semaphore_.GetCount() <= 0) {
        pcd_semaphore_.Signal();
    }
  }
}

void LidarDataSource::PrepareExit(void) {}

}  // namespace livox_ros
