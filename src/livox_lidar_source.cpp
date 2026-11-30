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

#include "livox_mid360_driver/livox_lidar_source.h"

#include <stdio.h>
#include <string.h>
#include <memory>
#include <mutex>
#include <thread>

#include "livox_lidar_api.h"
#include "livox_mid360_driver/common/common.h"
#include "livox_mid360_driver/common/pub_handler.h"

#include "livox_mid360_driver/config/summary_config_parser.h"
#include "livox_mid360_driver/config/lidar_config_parser.h"

#include "livox_mid360_driver/callbacks/lidar_common_callback.h"
#include "livox_mid360_driver/callbacks/livox_lidar_callback.h"

namespace livox_ros {

/** For callback use only */
LivoxLidarSource *g_livox_lidar_source = nullptr;

LivoxLidarSource::LivoxLidarSource(double publish_freq)
    : LidarDataSource(publish_freq, kSourceRawLidar),
      is_initialized_(false) {
  ResetAllLidars(kSourceRawLidar);
}

LivoxLidarSource::~LivoxLidarSource() {}

bool LivoxLidarSource::Init(const std::string& path_name) {
  if (is_initialized_) {
    printf("Livox lidar source is already initialized!\n");
    return false;
  }

  if (g_livox_lidar_source == nullptr) {
    g_livox_lidar_source = this;
  }

  path_ = path_name;
  if (!InitLidars()) {
    return false;
  }
  SetLidarPubHandle();
  if (!Start()) {
    return false;
  }
  is_initialized_ = true;
  return true;
}

bool LivoxLidarSource::InitLidars() {
  if (!ParseSummaryConfig()) {
    return false;
  }
  std::cout << "config lidar type: " << static_cast<int>(lidar_summary_info_.lidar_type) << std::endl;

  if (lidar_summary_info_.lidar_type & kLivoxLidarType) {
    if (!InitLivoxLidar()) {
      return false;
    }
  }
  return true;
}

bool LivoxLidarSource::Start() {
  if (lidar_summary_info_.lidar_type & kLivoxLidarType) {
    if (!LivoxLidarStart()) {
      return false;
    }
  }
  return true;
}

bool LivoxLidarSource::ParseSummaryConfig() {
  return SummaryConfigParser(path_).ParseSummaryInfo(lidar_summary_info_);
}

bool LivoxLidarSource::InitLivoxLidar() {
  DisableLivoxSdkConsoleLogger();

  // parse user config
  LivoxLidarConfigParser parser(path_);
  std::vector<UserLivoxLidarConfig> user_configs;
  if (!parser.Parse(user_configs)) {
    std::cout << "failed to parse user-defined config" << std::endl;
  }

  // SDK initialization
  if (!LivoxLidarSdkInit(path_.c_str())) {
    std::cout << "Failed to init livox lidar sdk." << std::endl;
    return false;
  }

  // fill in lidar devices
  for (auto& config : user_configs) {
    uint8_t index = 0;
    int8_t ret = g_livox_lidar_source->cache_index_.GetFreeIndex(kLivoxLidarType, config.handle, index);
    if (ret != 0) {
      std::cout << "failed to get free index, lidar ip: " << IpNumToString(config.handle) << std::endl;
      continue;
    }
    LidarDevice *p_lidar = &(g_livox_lidar_source->lidars_[index]);
    p_lidar->lidar_type = kLivoxLidarType;
    p_lidar->livox_config = config;
    p_lidar->handle = config.handle;
    p_lidar->user_configured = true;

    LidarExtParameter lidar_param;
    lidar_param.handle = config.handle;
    lidar_param.lidar_type = kLivoxLidarType;
    if (config.pcl_data_type == kLivoxLidarCartesianCoordinateLowData) {
      // temporary resolution
      lidar_param.param.roll  = config.extrinsic_param.roll;
      lidar_param.param.pitch = config.extrinsic_param.pitch;
      lidar_param.param.yaw   = config.extrinsic_param.yaw;
      lidar_param.param.x     = config.extrinsic_param.x / 10;
      lidar_param.param.y     = config.extrinsic_param.y / 10;
      lidar_param.param.z     = config.extrinsic_param.z / 10;
    } else {
      lidar_param.param.roll  = config.extrinsic_param.roll;
      lidar_param.param.pitch = config.extrinsic_param.pitch;
      lidar_param.param.yaw   = config.extrinsic_param.yaw;
      lidar_param.param.x     = config.extrinsic_param.x;
      lidar_param.param.y     = config.extrinsic_param.y;
      lidar_param.param.z     = config.extrinsic_param.z;
    }
    pub_handler().AddLidarsExtParam(lidar_param);
  }

  SetLivoxLidarInfoChangeCallback(LivoxLidarCallback::LidarInfoChangeCallback, g_livox_lidar_source);
  return true;
}

void LivoxLidarSource::SetLidarPubHandle() {
  pub_handler().SetPointCloudsCallback(LidarCommonCallback::OnLidarPointClounCb, g_livox_lidar_source);
  pub_handler().SetImuDataCallback(LidarCommonCallback::LidarImuDataCallback, g_livox_lidar_source);

  double publish_freq = LidarDataSource::GetPublishFrequency();
  pub_handler().SetPointCloudConfig(publish_freq);
}

bool LivoxLidarSource::LivoxLidarStart() {
  return true;
}

int LivoxLidarSource::DeInit(void) {
  if (!is_initialized_) {
    printf("Livox lidar source is not initialized\n");
    return -1;
  }

  if (lidar_summary_info_.lidar_type & kLivoxLidarType) {
    LivoxLidarSdkUninit();
    printf("Livox Lidar SDK Deinit completely!\n");
  }

  return 0;
}

void LivoxLidarSource::PrepareExit(void) { DeInit(); }

}  // namespace livox_ros
