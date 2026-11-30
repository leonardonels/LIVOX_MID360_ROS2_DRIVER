// Performance metrics of the driver pipeline (published on livox/metrics by DriverNode).
//
// Every stage reports into the global driver_metrics() instance; DriverNode periodically takes a
// snapshot, which returns the stats of the elapsed window and starts a new one. All On*() calls
// are no-ops until SetEnabled(true). The event rate is a few thousand per second (one per UDP
// packet, frame and IMU sample), so a single mutex is plenty.

#ifndef LIVOX_MID360_DRIVER_COMMON_DRIVER_METRICS_H_
#define LIVOX_MID360_DRIVER_COMMON_DRIVER_METRICS_H_

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <vector>

namespace livox_ros {

/** Count, mean and max of a sampled value. */
struct MeanMax {
  uint64_t count = 0;
  double sum = 0.0;
  double max = 0.0;

  void Add(double v) {
    max = (count == 0 || v > max) ? v : max;
    sum += v;
    ++count;
  }
  double Mean() const { return count ? sum / static_cast<double>(count) : 0.0; }
};

/** Per-lidar stats of one window (reset at every snapshot). */
struct LidarWindowStats {
  // network (SDK callback)
  uint64_t point_packets = 0;
  uint64_t point_packets_lost = 0;
  uint64_t points = 0;
  uint64_t imu_packets = 0;
  uint64_t imu_packets_lost = 0;
  // point filter (min_range, noise_tag_mask)
  uint64_t points_filtered_range = 0;
  uint64_t points_filtered_noise = 0;
  // frame building
  uint64_t frames_stored = 0;
  uint64_t frames_dropped = 0;
  MeanMax frame_points;
  MeanMax frame_span_ms;
  uint32_t ring_used_max = 0;
  // point cloud publishing
  uint64_t frames_published = 0;
  MeanMax convert_ms;
  MeanMax publish_call_ms;
  MeanMax pipeline_ms;
  MeanMax cloud_age_ms;
  // imu publishing
  uint64_t imu_published = 0;
  uint32_t imu_queue_max = 0;
  MeanMax imu_age_ms;
};

struct LidarStats {
  uint32_t handle = 0;
  uint8_t time_sync = 0;       /**< time_type of the last point packet (0 none, 1 PTP, 2 GPS) */
  uint32_t ring_capacity = 0;

  uint64_t point_packets_total = 0;
  uint64_t point_packets_lost_total = 0;
  uint64_t imu_packets_total = 0;
  uint64_t imu_packets_lost_total = 0;
  uint64_t frames_dropped_total = 0;

  LidarWindowStats window;

  // udp_cnt tracking for loss detection, separate per stream
  bool has_point_cnt = false;
  bool has_imu_cnt = false;
  uint16_t last_point_cnt = 0;
  uint16_t last_imu_cnt = 0;
};

struct DriverMetricsSnapshot {
  double window_s = 0.0;
  uint32_t raw_queue_max = 0;
  MeanMax packet_process_us;
  std::vector<LidarStats> lidars;
};

class DriverMetrics {
 public:
  void SetEnabled(bool enabled);
  bool Enabled() const { return enabled_.load(std::memory_order_relaxed); }

  /** SDK callback: one UDP packet (points = 0 for IMU packets). */
  void OnPacket(uint32_t handle, bool imu, uint16_t udp_cnt, uint8_t time_type, uint32_t points);
  /** SDK callback: raw packet queue depth right after a push. */
  void OnRawQueueDepth(size_t depth);
  /** Processing thread: points of one packet dropped by min_range / noise_tag_mask. */
  void OnPointsFiltered(uint32_t handle, uint32_t range, uint32_t noise);
  /** Processing thread: decode + frame check time of one packet. */
  void OnPacketProcessed(uint64_t elapsed_ns);
  /** Frame handed to the per-lidar ring buffer (or dropped because it was full). */
  void OnFrameStored(uint32_t handle, uint32_t points, uint64_t span_ns, bool dropped,
                     uint32_t ring_used, uint32_t ring_capacity);
  /** Point cloud message published. age_ns may be negative if the clocks disagree. */
  void OnFramePublished(uint32_t handle, uint64_t convert_ns, uint64_t publish_call_ns,
                        uint64_t pipeline_ns, int64_t age_ns);
  void OnImuStored(uint32_t handle, size_t queue_depth);
  void OnImuPublished(uint32_t handle, int64_t age_ns);

  /** Returns the stats of the window since the previous call and starts a new window. */
  DriverMetricsSnapshot TakeSnapshot();

  static uint64_t SteadyNowNs();
  /** Host wall clock, the clock the driver uses for packet timestamps when not time-synced. */
  static int64_t SystemNowNs();

 private:
  LidarStats &Lidar(uint32_t handle);  // caller holds mutex_

  std::atomic<bool> enabled_{false};
  std::mutex mutex_;
  std::map<uint32_t, LidarStats> lidars_;
  uint32_t raw_queue_max_ = 0;
  MeanMax packet_process_us_;
  std::chrono::steady_clock::time_point window_start_ = std::chrono::steady_clock::now();
};

DriverMetrics &driver_metrics();

}  // namespace livox_ros

#endif  // LIVOX_MID360_DRIVER_COMMON_DRIVER_METRICS_H_
