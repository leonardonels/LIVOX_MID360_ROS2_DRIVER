#include "livox_mid360_driver/common/driver_metrics.h"

#include <algorithm>

namespace livox_ros {

namespace {

constexpr double kNsPerMs = 1e6;
constexpr double kNsPerUs = 1e3;

// udp_cnt is a 16-bit per-stream packet counter. A forward gap below half the range is counted
// as lost packets; anything else (duplicate, reordering, lidar restart) just resyncs.
constexpr uint16_t kMaxCountedGap = 0x8000;

uint64_t CountLost(bool &has_last, uint16_t &last, uint16_t cnt) {
  uint64_t lost = 0;
  if (has_last) {
    uint16_t gap = static_cast<uint16_t>(cnt - last - 1);
    if (gap < kMaxCountedGap) {
      lost = gap;
    }
  }
  has_last = true;
  last = cnt;
  return lost;
}

}  // namespace

DriverMetrics &driver_metrics() {
  static DriverMetrics metrics;
  return metrics;
}

void DriverMetrics::SetEnabled(bool enabled) {
  std::lock_guard<std::mutex> lock(mutex_);
  window_start_ = std::chrono::steady_clock::now();
  enabled_.store(enabled);
}

uint64_t DriverMetrics::SteadyNowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

int64_t DriverMetrics::SystemNowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}

LidarStats &DriverMetrics::Lidar(uint32_t handle) {
  LidarStats &stats = lidars_[handle];
  stats.handle = handle;
  return stats;
}

void DriverMetrics::OnPacket(uint32_t handle, bool imu, uint16_t udp_cnt, uint8_t time_type,
                             uint32_t points) {
  if (!Enabled()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  LidarStats &s = Lidar(handle);
  if (imu) {
    uint64_t lost = CountLost(s.has_imu_cnt, s.last_imu_cnt, udp_cnt);
    ++s.imu_packets_total;
    s.imu_packets_lost_total += lost;
    ++s.window.imu_packets;
    s.window.imu_packets_lost += lost;
  } else {
    uint64_t lost = CountLost(s.has_point_cnt, s.last_point_cnt, udp_cnt);
    s.time_sync = time_type;
    ++s.point_packets_total;
    s.point_packets_lost_total += lost;
    ++s.window.point_packets;
    s.window.point_packets_lost += lost;
    s.window.points += points;
  }
}

void DriverMetrics::OnPointsFiltered(uint32_t handle, uint32_t range, uint32_t noise) {
  if (!Enabled()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  LidarWindowStats &w = Lidar(handle).window;
  w.points_filtered_range += range;
  w.points_filtered_noise += noise;
}

void DriverMetrics::OnRawQueueDepth(size_t depth) {
  if (!Enabled()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  raw_queue_max_ = std::max(raw_queue_max_, static_cast<uint32_t>(depth));
}

void DriverMetrics::OnPacketProcessed(uint64_t elapsed_ns) {
  if (!Enabled()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  packet_process_us_.Add(elapsed_ns / kNsPerUs);
}

void DriverMetrics::OnFrameStored(uint32_t handle, uint32_t points, uint64_t span_ns, bool dropped,
                                  uint32_t ring_used, uint32_t ring_capacity) {
  if (!Enabled()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  LidarStats &s = Lidar(handle);
  s.ring_capacity = ring_capacity;
  s.window.ring_used_max = std::max(s.window.ring_used_max, ring_used);
  if (dropped) {
    ++s.window.frames_dropped;
    ++s.frames_dropped_total;
    return;
  }
  ++s.window.frames_stored;
  s.window.frame_points.Add(points);
  s.window.frame_span_ms.Add(span_ns / kNsPerMs);
}

void DriverMetrics::OnFramePublished(uint32_t handle, uint64_t convert_ns, uint64_t publish_call_ns,
                                     uint64_t pipeline_ns, int64_t age_ns) {
  if (!Enabled()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  LidarWindowStats &w = Lidar(handle).window;
  ++w.frames_published;
  w.convert_ms.Add(convert_ns / kNsPerMs);
  w.publish_call_ms.Add(publish_call_ns / kNsPerMs);
  w.pipeline_ms.Add(pipeline_ns / kNsPerMs);
  w.cloud_age_ms.Add(age_ns / kNsPerMs);
}

void DriverMetrics::OnImuStored(uint32_t handle, size_t queue_depth) {
  if (!Enabled()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  LidarWindowStats &w = Lidar(handle).window;
  w.imu_queue_max = std::max(w.imu_queue_max, static_cast<uint32_t>(queue_depth));
}

void DriverMetrics::OnImuPublished(uint32_t handle, int64_t age_ns) {
  if (!Enabled()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  LidarWindowStats &w = Lidar(handle).window;
  ++w.imu_published;
  w.imu_age_ms.Add(age_ns / kNsPerMs);
}

DriverMetricsSnapshot DriverMetrics::TakeSnapshot() {
  DriverMetricsSnapshot snap;
  auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(mutex_);
  snap.window_s = std::chrono::duration<double>(now - window_start_).count();
  snap.raw_queue_max = raw_queue_max_;
  snap.packet_process_us = packet_process_us_;
  snap.lidars.reserve(lidars_.size());
  for (auto &entry : lidars_) {
    snap.lidars.push_back(entry.second);
    entry.second.window = LidarWindowStats();
  }
  window_start_ = now;
  raw_queue_max_ = 0;
  packet_process_us_ = MeanMax();
  return snap;
}

}  // namespace livox_ros
