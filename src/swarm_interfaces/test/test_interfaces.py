"""AC2 (Python import) and AC4 (interface set / enum match against doc 01 v0.2 section 10).

Fails on any mismatch: missing/extra interface, missing/extra field, wrong constant.
"""
import importlib
import pathlib

from ament_index_python.packages import get_package_share_directory

PKG = 'swarm_interfaces'

# name -> (kind, expected field names, expected constants)
EXPECTED = {
    'Meta': ('msg', ['schema_version', 'vehicle_id', 'mission_id', 'frame_id', 'measurement_time',
                     'publication_time', 'sequence', 'valid_until', 'provenance', 'quality',
                     'quality_reasons', 'authority_term'], {}),
    'LinkState': ('msg', ['peer_id', 'state', 'ratio'], {}),
    'DroneStatus': ('msg', ['meta', 'role', 'phase', 'pose', 'alt_agl_m', 'energy_fraction',
                            'loc_state', 'loc_reasons', 'links', 'link_loss_state',
                            'control_mode', 'health', 'health_flags'], {
        'ROLE_LEADER': 0, 'ROLE_SCOUT': 1,
        'PHASE_TAKEOFF': 0, 'PHASE_MISSION': 1, 'PHASE_ROLE_TRANSITION': 2,
        'PHASE_RECOVERY': 3, 'PHASE_LANDING': 4,
        'LL_EXPLORE': 0, 'LL_LINK_SUSPECT': 1, 'LL_L1_LOCAL_MAP_RECONNECT': 2,
        'LL_L2_RENDEZVOUS': 3, 'LL_L3_RETURN_TO_VERIFIED_SAFE_AREA': 4,
        'LL_RECOVERED_ESCORT': 5, 'LL_CONTINGENCY_FAILED': 6,
        'CONTROL_AUTO': 0, 'CONTROL_MANUAL_LEADER': 1,
        'HEALTH_OK': 0, 'HEALTH_DEGRADED': 1, 'HEALTH_CRITICAL': 2}),
    'SwarmState': ('msg', ['meta', 'leader_id', 'term', 'lease_expiry', 'membership', 'drones'], {}),
    'Heartbeat': ('msg', ['meta', 'role', 'term', 'seq'], {'ROLE_LEADER': 0, 'ROLE_SCOUT': 1}),
    'MissionIntent': ('msg', ['meta', 'explore_radius_m', 'mode', 'priority_structure_ids', 'seq'], {
        'MODE_FRONTIER': 0, 'MODE_STRUCTURE_LED': 1, 'MODE_HOLD': 2}),
    'TaskAssignment': ('msg', ['meta', 'task_id', 'drone_id', 'type', 'goal', 'ref_id',
                               'max_speed_mps', 'min_alt_agl_m', 'max_alt_agl_m'], {
        'TYPE_FRONTIER': 0, 'TYPE_STRUCTURE_PERIMETER': 1, 'TYPE_ENVELOPE_VERIFY': 2,
        'TYPE_REOBSERVE': 3, 'TYPE_HOLD': 4, 'TYPE_RENDEZVOUS': 5,
        'TYPE_RETURN_SAFE_AREA': 6, 'TYPE_ESCORT_LEADER': 7}),
    'ContingencyPlan': ('msg', ['meta', 'drone_id', 'rendezvous_slot', 'return_corridor',
                                'safe_area_slot', 'suspect_ratio', 'heartbeat_loss_s', 't1_s',
                                't2_s', 'reserve_limit'], {}),
    'EvidenceUpdate': ('msg', ['meta', 'category', 'voxel_ids', 'coverage', 'occlusion',
                               'pose_sigma_m'], {
        'CAT_LIDAR_SCOUT': 0, 'CAT_THERMAL_SCOUT': 1, 'CAT_LEADER_DISTANT': 2}),
    'VolumeStatus': ('msg', ['volume_id', 'state', 'reason', 'age_lidar_s', 'age_thermal_s',
                             'age_leader_s'], {
        'STATE_ADMISSIBLE': 0, 'STATE_MISSING_LIDAR': 1, 'STATE_MISSING_THERMAL': 2,
        'STATE_MISSING_LEADER': 3, 'STATE_STALE': 4, 'STATE_REJECTED': 5}),
    'LeaderAdmissibleSpace': ('msg', ['meta', 'version', 'grid_origin', 'cell_size_m',
                                      'z_min_agl_m', 'z_max_agl_m', 'size_x', 'size_y',
                                      'volumes'], {}),
    'MapDelta': ('msg', ['meta', 'base_version', 'layer', 'encoding', 'cells'], {
        'LAYER_OCCUPANCY': 0, 'LAYER_HEIGHT': 1, 'LAYER_EXPLORED': 2,
        'LAYER_VISIBILITY': 3, 'LAYER_THERMAL_HAZARD': 4}),
    'ObservationReport': ('msg', ['meta', 'id', 'kind', 'position', 'covariance', 'confidence',
                                  'sources', 'first_measurement_time', 'last_measurement_time',
                                  'status'], {
        'KIND_THERMAL_ANOMALY': 0, 'KIND_HOT_HAZARD': 1, 'KIND_STRUCTURE': 2, 'KIND_LANDMARK': 3,
        'STATUS_NEW': 0, 'STATUS_MARKED': 1, 'STATUS_DISMISSED': 2,
        'STATUS_REOBSERVE_REQUESTED': 3, 'STATUS_REOBSERVED': 4}),
    'LocalizationState': ('msg', ['meta', 'state', 'reasons', 'position_sigma_m',
                                  'vertical_sigma_m', 'residual_m', 'reset_count'], {
        'STATE_NOMINAL': 0, 'STATE_DEGRADED': 1, 'STATE_UNRELIABLE': 2, 'STATE_RECOVERING': 3,
        'REASON_GNSS_ABSENT': 0, 'REASON_GNSS_NOISY': 1, 'REASON_GNSS_INCONSISTENT': 2,
        'REASON_ODOM_STALE': 3, 'REASON_ESTIMATOR_RESET': 4, 'REASON_COVARIANCE_HIGH': 5}),
    'LinkQuality': ('msg', ['meta', 'from_id', 'to_id', 'ratio', 'latency_ms', 'state'], {
        'STATE_UP': 0, 'STATE_SUSPECT': 1, 'STATE_LOST': 2}),
    'OperatorRequest': ('msg', ['seq', 'type', 'velocity', 'yaw_rate', 'climb_rate', 'drone_id',
                                'intent'], {
        'TYPE_TOGGLE_MODE': 0, 'TYPE_MANUAL_VELOCITY': 1, 'TYPE_HOLD': 2,
        'TYPE_RELEASE_DRONE': 3, 'TYPE_SET_INTENT': 4, 'TYPE_APPOINT_LEADER': 5}),
    'OperatorAck': ('msg', ['seq', 'accepted', 'reason'], {}),
    'VoteRequest': ('msg', ['term', 'candidate', 'rank_path_length_m', 'rank_health_score'], {}),
    'VoteReply': ('msg', ['term', 'voter', 'candidate', 'granted'], {}),
    'LeaseRenew': ('msg', ['term', 'leader_id', 'voter', 'ack', 'lease_expiry'], {}),
    'SafetyEvent': ('msg', ['meta', 'rule_id', 'action', 'detail'], {
        'ACTION_REJECT': 0, 'ACTION_CLAMP': 1, 'ACTION_HOLD': 2, 'ACTION_HOLD_FAILED': 3}),
    'Setpoint': ('msg', ['meta', 'type', 'position', 'yaw', 'velocity', 'yaw_rate',
                         'max_speed_mps'], {'TYPE_POSITION': 0, 'TYPE_VELOCITY': 1}),
    'VehicleCommand': ('msg', ['meta', 'vehicle_id', 'command', 'command_id', 'altitude_m'], {
        'CMD_ARM': 0, 'CMD_DISARM': 1, 'CMD_TAKEOFF': 2, 'CMD_LAND': 3, 'CMD_HOLD': 4}),
    'VehicleCommandAck': ('msg', ['meta', 'vehicle_id', 'command', 'command_id', 'stage',
                                  'detail'], {
        'STAGE_RECEIVED': 0, 'STAGE_REJECTED': 1, 'STAGE_PX4_ACK': 2,
        'STAGE_COMPLETED': 3, 'STAGE_FAILED': 4}),
    'ObservationAction': ('srv', ['observation_id', 'action', 'note'], {
        'ACTION_MARK': 0, 'ACTION_DISMISS': 1, 'ACTION_REQUEST_REOBSERVE': 2}),
    'NavigateTo': ('action', ['goal', 'max_speed_mps', 'tolerance_m'], {}),
}

# Names that must NOT exist (v0.1 interfaces replaced by v0.2).
REMOVED = ['LeaderSafeEnvelope', 'GpsConfidence', 'OperatorCommand']


def _installed_names():
    share = pathlib.Path(get_package_share_directory(PKG))
    out = set()
    for kind in ('msg', 'srv', 'action'):
        d = share / kind
        if d.is_dir():
            out |= {p.stem for p in d.glob('*.' + kind)}
    return out


def test_interface_set_matches_v02():
    assert _installed_names() == set(EXPECTED)
    for name in REMOVED:
        assert name not in _installed_names()


def _cls(name, kind):
    mod = importlib.import_module(f'{PKG}.{kind}')
    return getattr(mod, name)


def test_fields_and_constants():
    for name, (kind, fields, consts) in EXPECTED.items():
        cls = _cls(name, kind)
        if kind == 'msg':
            msg_cls = cls
        elif kind == 'srv':
            msg_cls = cls.Request
        else:
            msg_cls = cls.Goal
        got = list(msg_cls.get_fields_and_field_types().keys())
        if kind == 'msg':
            holder = cls
            assert got == fields, f'{name}: {got} != {fields}'
        for cname, cval in consts.items():
            holder = cls.Request if kind == 'srv' else cls
            assert getattr(holder, cname) == cval, f'{name}.{cname}'
            if kind == 'msg':
                assert cname not in got
        if kind == 'srv':
            assert got == fields, f'{name}: {got} != {fields}'
        if kind == 'action':
            assert got == fields, f'{name}: {got} != {fields}'


def test_navigate_to_infeasible_and_enums_complete():
    res = _cls('NavigateTo', 'action').Result
    assert res.RESULT_INFEASIBLE == 1
    # exact constant sets (no stray extras)
    def consts(cls, prefix):
        return {k for k in dir(cls) if k.startswith(prefix) and k.isupper()}
    assert consts(_cls('DroneStatus', 'msg'), 'CONTROL_') == {'CONTROL_AUTO', 'CONTROL_MANUAL_LEADER'}
    assert consts(_cls('SafetyEvent', 'msg'), 'ACTION_') == {
        'ACTION_REJECT', 'ACTION_CLAMP', 'ACTION_HOLD', 'ACTION_HOLD_FAILED'}
    assert consts(_cls('ObservationAction', 'srv').Request, 'ACTION_') == {
        'ACTION_MARK', 'ACTION_DISMISS', 'ACTION_REQUEST_REOBSERVE'}


def test_control_chain_amend1_exact_constant_sets():
    # WP-02a: exact constant sets for the control-chain messages (no extras, none missing).
    def consts(cls):
        return {k: getattr(cls, k) for k in dir(cls) if k.isupper() and not k.startswith('_')
                and isinstance(getattr(cls, k), int)}
    assert consts(_cls('Setpoint', 'msg')) == {'TYPE_POSITION': 0, 'TYPE_VELOCITY': 1}
    assert consts(_cls('VehicleCommand', 'msg')) == {
        'CMD_ARM': 0, 'CMD_DISARM': 1, 'CMD_TAKEOFF': 2, 'CMD_LAND': 3, 'CMD_HOLD': 4}
    assert consts(_cls('VehicleCommandAck', 'msg')) == {
        'STAGE_RECEIVED': 0, 'STAGE_REJECTED': 1, 'STAGE_PX4_ACK': 2,
        'STAGE_COMPLETED': 3, 'STAGE_FAILED': 4}


def test_dynamic_arrays():
    S = _cls('SwarmState', 'msg')
    s = S()
    s.drones = [_cls('DroneStatus', 'msg')() for _ in range(12)]
    s.membership = [f'uav_{i}' for i in range(12)]
    assert len(s.drones) == 12
