Meta meta
string id
uint8 KIND_THERMAL_ANOMALY=0
uint8 KIND_HOT_HAZARD=1
uint8 KIND_STRUCTURE=2
uint8 KIND_LANDMARK=3
uint8 kind
geometry_msgs/Point position
float64[9] covariance                  # row-major 3x3, m^2
float32 confidence                     # policy score in [0,1]
string[] sources
builtin_interfaces/Time first_measurement_time
builtin_interfaces/Time last_measurement_time
uint8 STATUS_NEW=0
uint8 STATUS_MARKED=1
uint8 STATUS_DISMISSED=2
uint8 STATUS_REOBSERVE_REQUESTED=3
uint8 STATUS_REOBSERVED=4
uint8 status
