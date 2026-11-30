# Driver performance metrics, published every metrics_period seconds on livox/metrics.

std_msgs/Header header
float64 window_s                # length of the window these metrics cover

# Raw packet queue (SDK callback -> processing thread), shared by all lidars. Unbounded:
# a growing max means the processing thread can't keep up.
uint32 raw_queue_max
float64 packet_process_us_mean  # decode + frame check per packet (+ frame handoff when a frame is cut)
float64 packet_process_us_max

LidarMetrics[] lidars
