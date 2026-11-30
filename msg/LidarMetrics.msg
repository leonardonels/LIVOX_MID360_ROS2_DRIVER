# Performance metrics of one lidar over the last window (DriverMetrics.window_s).
# Rates and window counts cover the window; *_total fields are cumulative since driver start.
# Mean/max values are 0 when there was no sample in the window.

uint32 handle                   # SDK handle (lidar IP as uint32)
string ip

uint8 TIME_SYNC_NONE=0
uint8 TIME_SYNC_PTP=1
uint8 TIME_SYNC_GPS=2
uint8 time_sync                 # time_type of the last point packet

# --- Network (SDK callback). Loss = gaps in the per-stream packet counter udp_cnt.
float64 point_packet_rate       # packets/s
float64 point_rate              # points/s
uint64 point_packets_lost
uint64 point_packets_total
uint64 point_packets_lost_total
float64 imu_packet_rate         # packets/s
uint64 imu_packets_lost
uint64 imu_packets_total
uint64 imu_packets_lost_total

# --- Point filter (min_range, noise_tag_mask): points dropped before frame building.
float64 points_filtered_range_rate  # points/s closer than min_range (incl. no-returns at 0,0,0)
float64 points_filtered_noise_rate  # points/s with (tag & noise_tag_mask) != 0

# --- Frame building (processing thread -> per-lidar ring buffer)
float64 frame_rate              # frames/s stored in the ring buffer
float64 frame_points_mean
float64 frame_span_ms_mean      # last point time - first point time
float64 frame_span_ms_max
uint64 frames_dropped           # ring buffer full: frame discarded
uint64 frames_dropped_total
uint32 ring_used_max            # max frames waiting in the ring buffer
uint32 ring_capacity

# --- Point cloud publishing
float64 publish_rate            # messages/s
float64 convert_ms_mean         # frame -> PointCloud2/CustomMsg
float64 convert_ms_max
float64 publish_call_ms_mean    # publisher->publish() (serialization, intra-process copy)
float64 publish_call_ms_max
float64 pipeline_ms_mean        # frame stored in the ring buffer -> published
float64 pipeline_ms_max
float64 cloud_age_ms_mean       # host wall clock at publish - last point timestamp. Without time
float64 cloud_age_ms_max        # sync this is the host's own clock; with PTP/GPS it needs the host on the same time base

# --- IMU publishing
float64 imu_publish_rate        # messages/s
uint32 imu_queue_max            # max samples waiting to be published
float64 imu_age_ms_mean         # host wall clock at publish - sample timestamp
float64 imu_age_ms_max
