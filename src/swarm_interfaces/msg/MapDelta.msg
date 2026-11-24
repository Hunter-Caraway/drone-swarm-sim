Meta meta
uint64 base_version
# Export layers per REQ-MAP-1 (occupancy, height, explored, visibility).
uint8 LAYER_OCCUPANCY=0
uint8 LAYER_HEIGHT=1
uint8 LAYER_EXPLORED=2
uint8 LAYER_VISIBILITY=3
uint8 LAYER_THERMAL_HAZARD=4           # [ENG] beyond REQ-MAP-1; supports the thermal theme
uint8 layer
string encoding                        # e.g. "zlib"
uint8[] cells                          # compressed cell payload
