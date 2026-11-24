# Replaces v0.1 GpsConfidence. Never derived from satellite count alone.
Meta meta
uint8 STATE_NOMINAL=0
uint8 STATE_DEGRADED=1
uint8 STATE_UNRELIABLE=2
uint8 STATE_RECOVERING=3
uint8 state
uint8 REASON_GNSS_ABSENT=0
uint8 REASON_GNSS_NOISY=1
uint8 REASON_GNSS_INCONSISTENT=2
uint8 REASON_ODOM_STALE=3
uint8 REASON_ESTIMATOR_RESET=4
uint8 REASON_COVARIANCE_HIGH=5
uint8[] reasons
float32 position_sigma_m               # covariance summary: horizontal 1-sigma
float32 vertical_sigma_m
float32 residual_m                     # GNSS-vs-odometry residual
uint32 reset_count
