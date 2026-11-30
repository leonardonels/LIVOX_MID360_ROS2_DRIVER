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

/** Livox LiDAR data source, data from dependent lidar */

#ifndef LIVOX_MID360_ROS2_DRIVER_LIVOX_LIDAR_SOURCE_H_
#define LIVOX_MID360_ROS2_DRIVER_LIVOX_LIDAR_SOURCE_H_

#include <memory>
#include <mutex>
#include <vector>

#include "livox_mid360_ros2_driver/lidar_data_source.h"
#include "livox_mid360_ros2_driver/common/common.h"

#include "livox_lidar_def.h"

#include "rapidjson/document.h"

namespace livox_ros {

class LivoxLidarSource final : public LidarDataSource {
 public:
  static LivoxLidarSource *GetInstance(double publish_freq) {
    static LivoxLidarSource lidar_source(publish_freq);
    return &lidar_source;
  }

  bool Init(const std::string& path_name);
  bool Start();

  int DeInit(void);
 private:
  LivoxLidarSource(double publish_freq);
  LivoxLidarSource(const LivoxLidarSource &) = delete;
  ~LivoxLidarSource();
  LivoxLidarSource &operator=(const LivoxLidarSource &) = delete;

  bool ParseSummaryConfig();

  bool InitLidars();
  bool InitLivoxLidar();    // for new SDK

  bool LivoxLidarStart();

  void SetLidarPubHandle();

  virtual void PrepareExit(void);

 public:
  std::mutex config_mutex_;

 private:
  std::string path_;
  LidarSummaryInfo lidar_summary_info_;

  volatile bool is_initialized_;
};

}  // namespace livox_ros

#endif  // LIVOX_MID360_ROS2_DRIVER_LIVOX_LIDAR_SOURCE_H_
