# Common metadata embedded in most swarm messages. SI units, sim clock, frame_id usually "map" (ENU).
# Measurement, publication, and validity times are SEPARATE fields: relay/republication must
# never change measurement_time (REQ-ENV-4). Evidence, command, sensor freshness and authority
# validity are tracked separately.
uint16 schema_version          # interface schema version of the publisher
string vehicle_id              # logical id of the originating vehicle, e.g. "uav_1"
string mission_id
string frame_id                # e.g. "map"
builtin_interfaces/Time measurement_time   # when the underlying data was measured
builtin_interfaces/Time publication_time   # when this message was published
uint64 sequence                # per-publisher monotonically increasing
builtin_interfaces/Time valid_until        # data is stale after this instant
string[] provenance            # source ids (vehicle ids / sensor ids) that contributed
float32 quality                # policy score in [0,1] (or uncertainty); NOT a calibrated probability
string[] quality_reasons       # reason codes qualifying quality
uint32 authority_term          # leader term under which this message was produced (0 = n/a)
