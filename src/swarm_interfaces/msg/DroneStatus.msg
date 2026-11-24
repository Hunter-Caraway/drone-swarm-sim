Meta meta

uint8 ROLE_LEADER=0
uint8 ROLE_SCOUT=1
uint8 role

uint8 PHASE_TAKEOFF=0
uint8 PHASE_MISSION=1
uint8 PHASE_ROLE_TRANSITION=2
uint8 PHASE_RECOVERY=3
uint8 PHASE_LANDING=4
uint8 phase

geometry_msgs/Pose pose        # in meta.frame_id
float32 alt_agl_m              # height above terrain ground plane
float32 energy_fraction        # remaining energy in [0,1]

# Localization confidence (see LocalizationState for the full message)
uint8 loc_state                # LocalizationState.STATE_*
uint8[] loc_reasons            # LocalizationState.REASON_*

LinkState[] links

# Scout link-loss state machine (doc 01 §9.2)
uint8 LL_EXPLORE=0
uint8 LL_LINK_SUSPECT=1
uint8 LL_L1_LOCAL_MAP_RECONNECT=2
uint8 LL_L2_RENDEZVOUS=3
uint8 LL_L3_RETURN_TO_VERIFIED_SAFE_AREA=4
uint8 LL_RECOVERED_ESCORT=5
uint8 LL_CONTINGENCY_FAILED=6
uint8 link_loss_state

# MANUAL_LEADER is an application mode; PX4 stays in Offboard (never PX4 Manual).
uint8 CONTROL_AUTO=0
uint8 CONTROL_MANUAL_LEADER=1
uint8 control_mode

uint8 HEALTH_OK=0
uint8 HEALTH_DEGRADED=1
uint8 HEALTH_CRITICAL=2
uint8 health
string[] health_flags
