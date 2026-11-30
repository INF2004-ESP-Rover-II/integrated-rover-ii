"""Decode rover mission reports for display; no navigation or command output."""
from dataclasses import dataclass
import json


MISSION_STATES = frozenset({"IDLE", "READY", "EXPLORING", "PAUSED", "COMPLETE", "FAULT"})
LEG_PHASES = frozenset({'NONE', 'SCANNING', 'SELECTING', 'CONFIGURED', 'TURNING', 'APPROACHING', 'HOLDING', 'BRAKING', 'VERIFYING', 'BACKING_UP', 'REACQUIRING', 'SEARCHING_REFERENCE', 'OBSTACLE_VERIFYING', 'COMPLETE', 'CANCELLED', 'ALIGNING', 'WAITING_CAMERA', 'WAITING_INPUT', 'CORRECTING'})
LEG_FIELDS = ('leg_id', 'departure_node', 'next_target_node', 'arrival_reference_node',
              'target_cell', 'direction', 'phase', 'configured')

DFS_REFUSAL_MESSAGES = {
    'START_NODE_NOT_SET': 'Set the start node first, then start DFS.',
    'CURRENT_NODE_UNKNOWN': 'Current position is unknown. Set the physical start node before starting DFS.',
    'NO_LOCKED_TARGET': 'RoboPico has not locked a target yet. Wait for a target, then try Start DFS again.',
    'SENSOR_STALE': 'Sensor Pico data is stale. Wait for fresh sensor data before starting DFS.',
    'FRONT_SENSOR_UNAVAILABLE': 'Front ToF data is unavailable. Restore it before starting DFS.',
    'FRONT_SENSOR_FAULT': 'Front ToF sensor reports a fault or result timeout. Restore sensor health before starting DFS.',
    'CAMERA_STALE_OR_TARGET_LOST': 'The target camera observation is stale or missing. Reacquire the target.',
    'HEADING_UNAVAILABLE': 'A fresh healthy IMU heading is required before starting DFS.',
    'FRONT_BLOCKED': 'The front path is blocked. Clear it before starting DFS.',
    'TARGET_NOT_ALIGNED': 'The target is outside the ±10-degree camera alignment range.',
    'TARGET_ALIGNMENT_TIMEOUT': 'Target alignment timed out. Exploration paused; arrival was not confirmed.',
    'TARGET_ALIGNMENT_LIMIT': 'The target is still misaligned after three correction turns. Exploration paused.',
    'TARGET_ALIGNMENT_TARGET_LOST': 'The locked target could not be reacquired during alignment. Exploration paused.',
    'TARGET_ALIGNMENT_CAMERA_TIMEOUT': 'Fresh camera data did not recover during alignment. Exploration paused.',
    'TARGET_ALIGNMENT_TURN_FAILED': 'The alignment turn stopped before reaching its heading. Exploration paused.',
    'TARGET_ALIGNMENT_MOTOR_REFUSED': 'The motor controller refused the alignment turn. Exploration paused.',
    'TARGET_TOO_CLOSE': 'Target is inside the approach stop range. Arrival has not been confirmed.',
    'SAFETY_LOCKED': 'Safety is locked. Clear the safety fault before starting DFS.',
    'MISSION_NOT_IDLE': 'Reset the mission and confirm the current node before starting DFS.',
    'MOTOR_BUSY': 'Stop the rover before starting DFS.',
    'LINK_LOST': 'RoboPico has no live dashboard link. Reconnect before starting DFS.',
    'MOTOR_REFUSED': 'Motion Control refused the drive. Check safety and heading status.'}
DFS_REFUSAL_MESSAGES.update({
    'DFS_EXITS_UNRESOLVED': 'DFS paused: exits remain unknown, inconsistent or unreachable. The map is not complete.',
    'DFS_TARGET_NOT_VISIBLE': 'DFS paused: no reliable marker is visible in the chosen exit direction.',
    'DFS_INPUT_UNAVAILABLE': 'DFS paused: fresh sensor, heading and link data are required.',
    'DFS_TURN_REFUSED': 'Motion Control refused the next DFS turn.',
    'DFS_TURN_FAILED': 'The DFS turn stopped or timed out before reaching its heading.',
    'DFS_TURN_TIMEOUT': 'The DFS turn did not reach its heading within 60 seconds, including retries.',
    'DFS_TURN_STOPPED': 'Motion Control stopped the DFS turn before reaching its heading.',
    'DFS_TURN_REJECTED': 'Motion Control rejected the DFS turn.',
    'DFS_TURN_LEASE_EXPIRED': 'The DFS turn lease expired; motion was stopped.',
    'DFS_ARRIVAL_MISMATCH': 'DFS arrival did not match the planned stack/parent node.',
    'DFS_STACK_MISMATCH': 'DFS stack/map consistency check failed.',
    'DFS_POSITION_UNKNOWN': 'DFS requires a confirmed current node before choosing an exit.',
    'INVALID_OPENING_THRESHOLD': 'Enter an opening threshold from 401 to 1000 mm.',
    'INVALID_NODE_LIMIT': 'Enter a target node count from 1 to 64, or 0 for all nodes.',
    'STOP_DFS_BEFORE_CONFIG_CHANGE': 'Stop DFS before changing the opening threshold or target node count.',
    'REFERENCE_BASELINE_UNAVAILABLE': 'Target is out of view and no synchronized reference baseline is available.',
    'REFERENCE_NOT_ALIGNED': 'The locked reference is outside the forward alignment limit.',
    'REFERENCE_RANGE_INCONSISTENT': 'Reference range changed inconsistently. Recheck the marker observations.',
    'REFERENCE_GEOMETRY_INCONSISTENT': 'Target/reference observations do not have consistent ordering or alignment.',
    'TRACKING_ID_CHANGED': 'The target/reference identity changed. The approach was cancelled.',
    'GRID_HEADING_UNAVAILABLE': 'The onboard grid direction needs a new confirmed start anchor.',
    'GRID_DIRECTION_NOT_ALIGNED': 'Face a grid direction within 15 degrees before starting.',
    'TARGET_MAP_CONFLICT': 'The planned target conflicts with the onboard map.',
    'MAP_FULL': 'The onboard map has reached its node capacity.',
    'TARGET_CELL_OVERFLOW': 'The planned target lies outside the supported coordinates.',
    'MAP_CHANGED_DURING_LEG': 'The onboard map changed during this travel leg.',
    'ARRIVAL_VERIFICATION_TIMEOUT': 'Stopped, but fresh post-brake observations did not confirm arrival.',
    'ARRIVAL_ESTIMATE_NOT_CONFIRMED': 'Stopped, but the reference estimate did not confirm arrival.',
    'TARGET_OVERSHOOT_UNCONFIRMED': 'The estimated target position was overshot. Arrival is unconfirmed.',
    'ARRIVAL_MAP_COMMIT_FAILED': 'Arrival could not be committed to the onboard map.'})
DFS_REFUSAL_MESSAGES.update({
    'CAMERA_UART_MISSING': 'No camera UART packet has been received.',
    'CAMERA_NO_MARKERS': 'The camera reported no markers in this image.',
    'CAMERA_PROCESSING_STALLED': 'The camera reported stalled image processing.',
    'CAMERA_LOST': 'The camera reported that its image source is lost.',
    'CAMERA_PACKET_STALE': 'The latest camera UART packet exceeded the receive-age limit.',
    'CAMERA_IMAGE_STALE': 'The camera image exceeded the total age limit.',
    'CAMERA_ACCEPTED_IMAGE_STALE': 'No new accepted camera image arrived within the receive-age limit.',
    'CAMERA_IMAGE_UNAVAILABLE': 'No distinct accepted camera image is available.',
    'CAMERA_DATA_UNUSABLE': 'The latest camera input is unusable.',
    'TARGET_NOT_VISIBLE_AT_START': 'The locked target must be visible when starting so RoboPico can capture its reference baseline.',
    'TRACKING_MARKERS_MISSING': 'Neither locked tracking marker is usable in the latest image.',
    'CAMERA_RECOVERY_TIMEOUT': 'Camera recovery timed out while stopped. See the tracking row for the exact input reason and ages.',
    'LEG_TIME_LIMIT': 'The leg reached its overall time limit, including bounded recovery waits.',
    'REAR_SENSOR_UNAVAILABLE': 'Reference recovery stopped: a usable rear ultrasonic reading is required before reversing.',
    'REAR_BLOCKED': 'Reference recovery stopped: rear clearance must exceed 250 mm.',
    'BACKUP_MOTOR_REFUSED': 'Motion Control refused the reference-recovery reverse.',
    'BACKUP_MOTOR_STOPPED': 'The reference-recovery reverse stopped unexpectedly.',
    'ESTIMATED_ARRIVAL_STATE_INVALID': 'The estimated finish could not brake into arrival verification.',
    'BACKUP_LIMIT_REACHED': 'Reverse search used its 1 s limit (no rear sensor) without finding a marker. Stopped; place the rover back on a node.',
    'REFERENCE_REACQUISITION_TIMEOUT': 'The locked reference did not supply enough usable images after recovery. Arrival remains unconfirmed.',
    'REFERENCE_RECOVERY_EXHAUSTED': 'The reference disappeared again after the single reverse attempt. Arrival remains unconfirmed.',
    'SEARCH_FRONT_UNAVAILABLE': 'Slow search paused: front ToF has no usable clearance reading.',
    'SEARCH_FRONT_NOT_CLEAR': 'The measured front distance is below the 600 mm initial search clearance.',
    'SEARCH_MOTOR_REFUSED': 'Motion Control refused the slow reference search.',
    'REFERENCE_SEARCH_LIMIT': 'The slow search reached its 20-second driving limit. Arrival remains unconfirmed.',
    'OBSTACLE_ARRIVAL_NOT_CONFIRMED': 'The front stop did not remain confirmed by fresh ToF samples. Arrival remains unconfirmed.'})


@dataclass(frozen=True)
class DfsReply:
    running: bool
    error: bool
    message: str


def parse_dfs_reply(payload):
    if not isinstance(payload, str):
        raise ValueError('Expected DFS reply')
    kind, separator, code = payload.partition(':')
    if not separator or kind not in {'DFS_ACK', 'DFS_REFUSED', 'DFS_EVENT'} or not 1 <= len(code) <= 64 or any(c not in 'ABCDEFGHIJKLMNOPQRSTUVWXYZ_' for c in code):
        raise ValueError('Invalid DFS reply')
    if kind == 'DFS_ACK':
        if code not in {'STARTED', 'ALREADY_RUNNING', 'STOPPED'}:
            raise ValueError('Invalid DFS acknowledgement')
        running = code != 'STOPPED'
        return DfsReply(running, False, 'Onboard DFS is running: scanning exits and planning travel.' if running else 'DFS stopped.')
    if kind == 'DFS_REFUSED':
        return DfsReply(False, True, DFS_REFUSAL_MESSAGES.get(code, 'RoboPico refused DFS: ' + code))
    if code == 'ARRIVED':
        return DfsReply(False, False, 'RoboPico confirmed arrival at the locked target.')
    if code == 'NODE_ARRIVED':
        return DfsReply(True, False, 'Node reached. RoboPico will check exits and continue DFS.')
    if code == 'TARGET_LOST_AT_NODE':
        return DfsReply(True, False, 'Lost the next marker while lining up on the node; looking again from the same node.')
    if code == 'NODE_ARRIVED_ESTIMATED':
        return DfsReply(True, False, 'Node reached by estimate (markers were out of view, so the camera did not confirm it). DFS continues.')
    if code == 'COMPLETE':
        return DfsReply(False, False, 'DFS complete: all reachable mapped exits have been resolved and explored.')
    if code == 'NODE_LIMIT_REACHED':
        return DfsReply(False, False, 'Mapping complete: target node count reached; unexplored exits may remain.')
    message = {'NEAR_TARGET_UNCONFIRMED': 'Approach stopped near the target. Arrival is not confirmed.',
               'DRIVE_TIME_LIMIT': 'Approach stopped after 3 seconds of driving. Arrival is not confirmed.',
               'CANCELLED': 'Onboard approach cancelled.'}.get(code, DFS_REFUSAL_MESSAGES.get(code, 'Onboard approach stopped: ' + code))
    return DfsReply(False, True, message)


NAV_REFUSAL_MESSAGES = {
    'EXPECTED_NAVIGATE_TO_ID1_TO_255': 'Enter a destination marker ID from 1 to 255.',
    'UNKNOWN_DESTINATION': 'That marker is not on the RoboPico map.',
    'DESTINATION_NOT_CONFIRMED': 'That marker has not been visited (only seen), so it cannot be a destination.',
    'NO_ROUTE': 'No route: the destination is not connected to the current node by driven (traversed) links.',
    'CURRENT_NODE_UNKNOWN': 'RoboPico does not know which node it is on. Stop at a confirmed node first.',
    'MISSION_NOT_IDLE': 'Mission is busy or paused. Stop DFS / press Reset mission, then try again.',
    'ALREADY_RUNNING': 'A DFS or navigation run is already active.',
    'GRID_HEADING_UNAVAILABLE': 'Grid north is unknown. Set the start node and map first.',
    'NAV_NO_ROUTE': 'Navigation stopped: no route left from the current node.',
    'NAV_POSITION_UNKNOWN': 'Navigation stopped: current position unknown.',
    'EXPECTED_SET_CURRENT_ID1_TO_255': 'Enter the marker ID the rover is sitting on (1 to 255).',
    'STOP_AND_CLEAR_SAFETY_FIRST': 'Stop the rover and clear E-STOP before setting its position.',
    'STOP_RUN_FIRST': 'Stop DFS / navigation before setting the current node.',
    'RESET_MISSION_AND_SAFETY_FIRST': 'Mission is in FAULT: press Reset Safety and Reset mission first.',
    'START_NODE_NOT_SET': 'No map yet: set the start node and run DFS first.',
    'UNKNOWN_NODE': 'That marker is not on the RoboPico map.',
    'NODE_NOT_CONFIRMED': 'That node was only seen, not visited, so the rover cannot be placed on it.',
    'MAP_UPDATE_FAILED': 'RoboPico could not update its map position.',
    'NAV_ARRIVAL_MISMATCH': 'Navigation stopped: arrived at an unexpected node too many times.',
}


@dataclass(frozen=True)
class NavReply:
    running: bool
    error: bool
    message: str


def parse_nav_reply(payload):
    """NAV_ACK:STARTED:<goal>:<a>b>c>, NAV_ACK:ALREADY_THERE:<goal>,
    NAV_REFUSED:<reason>, NAV_EVENT:HOP_ARRIVED:<node>, NAV_EVENT:ARRIVED|STOPPED:<detail>."""
    if not isinstance(payload, str):
        raise ValueError('Expected navigation reply')
    parts = payload.split(':')
    kind = parts[0]
    if kind == 'NAV_ACK' and len(parts) >= 3 and parts[1] == 'STARTED':
        route = parts[3] if len(parts) > 3 else ''
        return NavReply(True, False, 'Navigating to %s via %s' % (parts[2], route.replace('>', ' > ') or '--'))
    if kind == 'NAV_ACK' and len(parts) >= 3 and parts[1] == 'CURRENT_SET':
        return NavReply(False, False, 'RoboPico now treats node %s as the current position (map kept).' % parts[2])
    if kind == 'NAV_ACK' and len(parts) >= 3 and parts[1] == 'ALREADY_THERE':
        return NavReply(False, False, 'Already at node %s; no motion needed.' % parts[2])
    if kind == 'NAV_REFUSED' and len(parts) >= 2:
        return NavReply(False, True, NAV_REFUSAL_MESSAGES.get(parts[1], 'RoboPico refused navigation: ' + parts[1]))
    if kind == 'NAV_EVENT' and len(parts) >= 3 and parts[1] == 'HOP_ARRIVED':
        how = ' (by estimate; camera did not confirm)' if len(parts) > 3 and parts[3] == 'ESTIMATED' else ''
        return NavReply(True, False, 'Reached node %s%s; continuing to the destination.' % (parts[2], how))
    if kind == 'NAV_EVENT' and len(parts) >= 3 and parts[1] == 'ARRIVED':
        return NavReply(False, False, 'Destination reached and confirmed.')
    if kind == 'NAV_EVENT' and len(parts) >= 3 and parts[1] == 'STOPPED':
        return NavReply(False, True, NAV_REFUSAL_MESSAGES.get(parts[2], 'Navigation stopped: ' + parts[2]))
    raise ValueError('Invalid navigation reply')


@dataclass(frozen=True)
class DfsTrackingReport:
    leg_id: int
    active: bool
    phase: str
    source: str
    remaining_mm: object
    reference_progress_mm: int
    reference_model_valid: bool
    verification_frames: int
    result: str
    input_reason: str = 'NONE'
    camera_present: bool = False
    camera_status: int = 0
    camera_packet_age_ms: int = 0
    camera_image_age_ms: int = 0
    accepted_image_age_ms: int = 0
    recovery_frames: int = 0
    driving_ms: int = 0
    search_driving_ms: int = 0
    last_target_range_mm: int = 0
    reference_arrival_mm: int = 600
    verification_goal: int = 3
    recovery_marker_id: int = 0
    recovery_marker_mapped: bool = False
    dr_speed_mm_s: int = 0
    arrival_estimated: bool = False
    learned_speed_mm_s: int = 0
    learned_coast_mm: int = 0

    @property
    def change_key(self):
        # Record decisions/counts, not every changing age/distance value.
        return (self.leg_id, self.active, self.phase, self.source, self.reference_model_valid,
                self.verification_frames, self.verification_goal, self.recovery_frames, self.input_reason, self.result,
                self.recovery_marker_id, self.recovery_marker_mapped)

    @property
    def log_text(self):
        if not self.camera_present:
            return self.display_text + ' | camera ages: unavailable/unreported'
        return self.display_text + ' | camera ages: packet=%d ms, image=%d ms, accepted=%d ms' % (
            self.camera_packet_age_ms, self.camera_image_age_ms, self.accepted_image_age_ms)

    @property
    def display_text(self):
        remaining = '--' if self.remaining_mm is None else '~%d mm' % self.remaining_mm
        text = 'Tracking: %s | estimated remaining: %s | reference progress: %d mm | verification: %d/%d | %s' % (
            self.source, remaining, self.reference_progress_mm, self.verification_frames, self.verification_goal, self.result)
        if self.phase == 'ALIGNING':
            text = 'Aligning locked tracking marker (repeating corrections; within ±10° to continue) | ' + text
        if self.phase == 'WAITING_INPUT':
            text = 'Waiting for sensor, heading, link or motor recovery (rover stopped; DFS retained) | ' + text
        if self.phase == 'CORRECTING':
            text = 'Correcting arrival position; target remains unconfirmed | ' + text
        if self.phase == 'WAITING_CAMERA':
            text = 'Waiting for fresh camera observations (rover stopped; DFS retained) | ' + text
        if self.phase == 'BACKING_UP':
            text = 'Reversing slowly; looking for a locked or mapped marker | ' + text
        if self.recovery_marker_id:
            text += ' | recovery marker: %d (%s)' % (self.recovery_marker_id,
                'mapped' if self.recovery_marker_mapped else 'locked marker')
        if self.source == 'REFERENCE':
            text += ' | reference arrival range: %d mm' % self.reference_arrival_mm
        text += (' | speed: %d mm/s measured, coast %d mm' % (self.learned_speed_mm_s, self.learned_coast_mm) if self.learned_speed_mm_s
                 else ' | speed: not calibrated (200 mm/s default)')
        if self.source == 'ESTIMATE':
            text = 'Markers out of view: finishing the leg on time x speed (%d mm/s) | ' % self.dr_speed_mm_s + text
        if self.phase == 'SEARCHING_REFERENCE':
            text += ' | last target range: %d mm | slow search: %.1f/20 s' % (self.last_target_range_mm, self.search_driving_ms / 1000)
        if self.input_reason != 'NONE' or self.phase == 'HOLDING':
            text += ' | input: %s | UART %d ms / image %d ms / accepted %d ms | recovery %d/2' % (
                self.input_reason, self.camera_packet_age_ms, self.camera_image_age_ms,
                self.accepted_image_age_ms, self.recovery_frames)
        return text


def parse_dfs_tracking(payload):
    try:
        value = json.loads(payload) if isinstance(payload, str) else payload
    except (TypeError, ValueError) as error:
        raise ValueError('Invalid tracking JSON') from error
    fields = tuple(DfsTrackingReport.__dataclass_fields__)
    optional = {'input_reason': 'NONE', 'camera_present': False, 'camera_status': 0,
        'camera_packet_age_ms': 0, 'camera_image_age_ms': 0, 'accepted_image_age_ms': 0,
        'recovery_frames': 0, 'driving_ms': 0, 'search_driving_ms': 0, 'last_target_range_mm': 0,
        'reference_arrival_mm': 600, 'verification_goal': 3,
        'recovery_marker_id': 0, 'recovery_marker_mapped': False,
        'dr_speed_mm_s': 0, 'arrival_estimated': False, 'learned_speed_mm_s': 0, 'learned_coast_mm': 0}
    if not isinstance(value, dict) or not (set(fields) - optional.keys()) <= value.keys():
        raise ValueError('Incomplete tracking report')
    value = {**optional, **value}
    for key, low, high in (('leg_id', 0, 0xffffffff), ('reference_progress_mm', -65535, 65535),
                           ('verification_frames', 0, 3), ('camera_status', 0, 255), ('recovery_frames', 0, 2),
                           ('camera_packet_age_ms', 0, 0xffffffff), ('camera_image_age_ms', 0, 0xffffffff),
                           ('accepted_image_age_ms', 0, 0xffffffff), ('driving_ms', 0, 0xffffffff),
                           ('search_driving_ms', 0, 0xffffffff), ('last_target_range_mm', 0, 65535),
                           ('reference_arrival_mm', 1, 65535), ('verification_goal', 2, 3), ('recovery_marker_id', 0, 255),
                           ('dr_speed_mm_s', 0, 65535), ('learned_speed_mm_s', 0, 65535), ('learned_coast_mm', 0, 65535)):
        if type(value[key]) is not int or not low <= value[key] <= high:
            raise ValueError('Invalid tracking value')
    remaining = value['remaining_mm']
    if value['verification_frames'] > value['verification_goal']:
        raise ValueError('Invalid verification count')
    if remaining is not None and (type(remaining) is not int or not -65535 <= remaining <= 65535):
        raise ValueError('Invalid remaining distance')
    if any(type(value[key]) is not bool for key in ('active', 'reference_model_valid', 'camera_present', 'recovery_marker_mapped', 'arrival_estimated')):
        raise ValueError('Invalid tracking flag')
    if not isinstance(value['phase'], str) or value['phase'] not in LEG_PHASES or not isinstance(value['source'], str) or value['source'] not in {'NONE', 'TARGET', 'REFERENCE', 'OBSTACLE', 'ESTIMATE'}:
        raise ValueError('Invalid tracking source/phase')
    if not isinstance(value['result'], str) or not 1 <= len(value['result']) <= 64 or any(c not in 'ABCDEFGHIJKLMNOPQRSTUVWXYZ_' for c in value['result']):
        raise ValueError('Invalid tracking result')
    if not isinstance(value['input_reason'], str) or not 1 <= len(value['input_reason']) <= 64 or any(c not in 'ABCDEFGHIJKLMNOPQRSTUVWXYZ_' for c in value['input_reason']):
        raise ValueError('Invalid tracking input reason')
    return DfsTrackingReport(**{key: value[key] for key in fields})


@dataclass(frozen=True)
class DfsStateReport:
    active: bool
    stage: str
    current_node: int
    depth: int
    direction: str
    expected_node: int
    detail: str
    confirmed_nodes: object = None
    node_limit: int = 0
    mode: str = 'DFS'
    goal: int = 0
    route: str = ''

    @property
    def display_text(self):
        if self.mode == 'NAVIGATE':
            return 'NAV to %s: %s | node: %s | route: %s | next: %s | %s' % (
                self.goal or '--', self.stage, self.current_node or '--', self.route or '--',
                self.expected_node or '--', self.detail)
        progress = '' if self.confirmed_nodes is None else ' | confirmed nodes: %d/%s' % (
            self.confirmed_nodes, self.node_limit or 'all')
        return ('DFS: %s | node: %s | stack depth: %d | direction: %s | expected marker: %s | %s' % (
            self.stage, self.current_node or '--', self.depth, self.direction, self.expected_node or '--', self.detail)) + progress


def parse_dfs_state(payload):
    try:
        value = json.loads(payload) if isinstance(payload, str) else payload
    except (TypeError, ValueError) as error:
        raise ValueError('Invalid DFS state JSON') from error
    fields = tuple(DfsStateReport.__dataclass_fields__)
    required = set(fields) - {'confirmed_nodes', 'node_limit', 'mode', 'goal', 'route'}
    if not isinstance(value, dict) or not required <= value.keys() or type(value['active']) is not bool:
        raise ValueError('Incomplete DFS state')
    if not isinstance(value['stage'], str) or value['stage'] not in {'IDLE','AT_NODE','TURNING','SCANNING','WAIT_TARGET','TRAVELLING','COMPLETE','STOPPED','WAITING_INPUT'}:
        raise ValueError('Invalid DFS stage')
    for key in ('current_node','expected_node','depth'):
        if type(value[key]) is not int or not 0 <= value[key] <= 255:
            raise ValueError('Invalid DFS node/depth')
    if not isinstance(value['direction'], str) or value['direction'] not in {'NORTH','EAST','SOUTH','WEST','UNKNOWN'}:
        raise ValueError('Invalid DFS direction')
    if not isinstance(value['detail'], str) or not 1 <= len(value['detail']) <= 64 or any(c not in 'ABCDEFGHIJKLMNOPQRSTUVWXYZ_' for c in value['detail']):
        raise ValueError('Invalid DFS detail')
    for key in ('confirmed_nodes','node_limit'):
        if key in value and (type(value[key]) is not int or not 0<=value[key]<=64):
            raise ValueError('Invalid DFS node count')
    if 'mode' in value and value['mode'] not in {'DFS', 'NAVIGATE'}:
        raise ValueError('Invalid DFS mode')
    if 'goal' in value and (type(value['goal']) is not int or not 0 <= value['goal'] <= 255):
        raise ValueError('Invalid navigation goal')
    if 'route' in value and (not isinstance(value['route'], str) or len(value['route']) > 260
                             or any(c not in '0123456789>' for c in value['route'])):
        raise ValueError('Invalid navigation route')
    return DfsStateReport(**{key:value[key] for key in fields if key in value})


@dataclass(frozen=True)
class TargetSelectionReport:
    state: str
    request: str
    leg_id: int
    role: str
    direction: object
    marker: object
    confirmations: int
    available: bool
    range_mm: int
    bearing_cdeg: int
    detail: str
    reference_marker: object = None
    reference_confirmations: int = 0
    reference_available: bool = False
    reference_range_mm: int = 0
    reference_bearing_cdeg: int = 0

    @property
    def display_text(self):
        marker = '--' if self.marker is None else str(self.marker)
        observation = ('%d mm, %+.2f°' % (self.range_mm, self.bearing_cdeg / 100)
                       if self.available else 'observation unavailable')
        if self.role == 'AUTOMATIC':
            reference = '--' if self.reference_marker is None else str(self.reference_marker)
            reference_observation = ('%d mm, %+.2f°' % (self.reference_range_mm, self.reference_bearing_cdeg / 100)
                                     if self.reference_available else 'unavailable/unconfirmed')
            return '%s | target %s (%s) | reference %s (%s) | %s' % (
                self.state, marker, observation, reference, reference_observation, self.detail)
        return '%s | %s marker %s | %s | %s' % (self.state, self.role, marker, observation, self.detail)

    @property
    def change_key(self):
        # Measurements can refresh without flooding the command log.
        return (self.state, self.request, self.leg_id, self.role, self.direction,
                self.marker, self.confirmations, self.available, self.detail,
                self.reference_marker, self.reference_confirmations, self.reference_available)


def parse_target_selection(payload):
    try:
        value = json.loads(payload) if isinstance(payload, str) else payload
    except (TypeError, ValueError) as error:
        raise ValueError('Invalid target-selection JSON') from error
    fields = tuple(TargetSelectionReport.__dataclass_fields__)
    optional = {'reference_marker': None, 'reference_confirmations': 0, 'reference_available': False,
                'reference_range_mm': 0, 'reference_bearing_cdeg': 0}
    if not isinstance(value, dict) or not (set(fields) - optional.keys()) <= value.keys():
        raise ValueError('Incomplete target selection')
    value = {**optional, **value}
    for key, choices in (('state', {'NONE', 'WAITING', 'LOCKED', 'TIMED_OUT', 'CANCELLED'}),
                         ('role', {'AUTOMATIC', 'DESTINATION', 'REFERENCE'})):
        if not isinstance(value[key], str) or value[key] not in choices:
            raise ValueError('Invalid selection state/role')
    request = value['request']
    if not isinstance(request, str) or (request and (len(request) != 32 or any(c not in '0123456789abcdef' for c in request))):
        raise ValueError('Invalid selection request')
    if value['direction'] is not None and (not isinstance(value['direction'], str) or value['direction'] not in {'NORTH', 'EAST', 'SOUTH', 'WEST'}):
        raise ValueError('Invalid selection direction')
    if value['marker'] is not None and (type(value['marker']) is not int or not 1 <= value['marker'] <= 255):
        raise ValueError('Invalid selection marker')
    if value['reference_marker'] is not None and (type(value['reference_marker']) is not int or not 1 <= value['reference_marker'] <= 255):
        raise ValueError('Invalid reference marker')
    for key, low, high in (('leg_id', 0, 0xffffffff), ('confirmations', 0, 3),
                           ('range_mm', 0, 65535), ('bearing_cdeg', -32768, 32767),
                           ('reference_confirmations', 0, 3), ('reference_range_mm', 0, 65535),
                           ('reference_bearing_cdeg', -32768, 32767)):
        if type(value[key]) is not int or not low <= value[key] <= high:
            raise ValueError('Invalid selection measurement/identity')
    detail = value['detail']
    if type(value['available']) is not bool or type(value['reference_available']) is not bool or not isinstance(detail, str) or not 1 <= len(detail) <= 64 or any(c not in 'ABCDEFGHIJKLMNOPQRSTUVWXYZ_' for c in detail):
        raise ValueError('Invalid selection availability/detail')
    return TargetSelectionReport(**{key: value[key] for key in fields})


@dataclass(frozen=True)
class TravelLegReport:
    leg_id: int
    departure_node: object
    next_target_node: object
    arrival_reference_node: object
    target_cell: object
    direction: object
    phase: str
    configured: bool

    @property
    def display_fields(self):
        return {'leg_id': str(self.leg_id) if self.leg_id else '--',
                'departure_node': '--' if self.departure_node is None else str(self.departure_node),
                'next_target_node': '--' if self.next_target_node is None else str(self.next_target_node),
                'arrival_reference_node': '--' if self.arrival_reference_node is None else str(self.arrival_reference_node),
                'target_cell': '--' if self.target_cell is None else '(%d, %d)' % self.target_cell,
                'direction': self.direction or 'Unknown', 'phase': self.phase,
                'configured': 'Yes' if self.configured else 'No'}


def parse_travel_leg(value):
    if value is None:
        return None # Older firmware did not report leg storage.
    if not isinstance(value, dict) or not set(LEG_FIELDS) <= value.keys():
        raise ValueError('Incomplete travel leg')
    leg_id = value['leg_id']
    if type(leg_id) is not int or not 0 <= leg_id <= 0xffffffff:
        raise ValueError('Invalid leg ID')
    nodes = []
    for key in ('departure_node', 'next_target_node', 'arrival_reference_node'):
        node = value[key]
        if node is not None and (type(node) is not int or not 1 <= node <= 255):
            raise ValueError('Invalid leg node')
        nodes.append(node)
    cell = value['target_cell']
    if cell is not None:
        if not isinstance(cell, dict) or any(type(cell.get(key)) is not int or not -32768 <= cell[key] <= 32767 for key in ('x', 'y')):
            raise ValueError('Invalid target cell')
        cell = cell['x'], cell['y']
    direction = value['direction']
    if direction is not None and (not isinstance(direction, str) or direction not in {'NORTH', 'EAST', 'SOUTH', 'WEST'}):
        raise ValueError('Invalid leg direction')
    if not isinstance(value['phase'], str) or value['phase'] not in LEG_PHASES or type(value['configured']) is not bool:
        raise ValueError('Invalid leg phase/configured flag')
    return TravelLegReport(leg_id, *nodes, cell, direction, value['phase'], value['configured'])


@dataclass(frozen=True)
class MissionReport:
    state: str
    reason: str
    test_mode: bool
    motion_enabled: bool
    revision: int
    leg: object = None

    @property
    def mode(self):
        if self.test_mode:
            return "Test (stationary)" if not self.motion_enabled else "Test"
        return "Inactive" if self.state in {"IDLE", "FAULT"} and not self.motion_enabled else "Onboard"

    @property
    def display_values(self):
        # Revision/periodic retransmission alone should not create a new log row.
        return self.state, self.reason, self.test_mode, self.motion_enabled, self.leg


def parse_mission_report(value):
    """Accept the existing MISSION_STATE text or telemetry's mission object."""
    if isinstance(value, str):
        parts = value.split()
        if not parts or not parts[0].startswith("MISSION_STATE:"):
            raise ValueError("Expected MISSION_STATE report")
        fields = {}
        for token in parts[1:]:
            key, separator, item = token.partition("=")
            if not separator or key in fields:
                raise ValueError("Invalid mission field")
            fields[key] = item
        if not {"test", "motion", "reason", "revision"} <= fields.keys():
            raise ValueError("Incomplete mission report")
        if fields["test"] not in {"0", "1"} or fields["motion"] not in {"disabled", "enabled"}:
            raise ValueError("Invalid mission flags")
        if not fields["revision"].isascii() or not fields["revision"].isdecimal():
            raise ValueError("Invalid mission revision")
        leg_keys = {'leg_id', 'leg_configured', 'departure_node', 'next_target_node',
                    'arrival_reference_node', 'target_cell', 'direction', 'leg_phase'}
        leg = None
        if leg_keys & fields.keys():
            if not leg_keys <= fields.keys() or fields['leg_configured'] not in {'0', '1'}:
                raise ValueError('Incomplete travel-leg status')
            try:
                cell = None if fields['target_cell'] == 'UNKNOWN' else fields['target_cell'].split(',')
                if cell is not None:
                    if len(cell) != 2:
                        raise ValueError('Invalid target-cell status')
                    cell = {'x': int(cell[0]), 'y': int(cell[1])}
                leg = {'leg_id': int(fields['leg_id']), 'configured': fields['leg_configured'] == '1',
                       'target_cell': cell, 'direction': None if fields['direction'] == 'UNKNOWN' else fields['direction'],
                       'phase': fields['leg_phase']}
                for key in ('departure_node', 'next_target_node', 'arrival_reference_node'):
                    node = int(fields[key])
                    leg[key] = None if node == 0 else node
            except (TypeError, ValueError) as error:
                raise ValueError('Invalid travel-leg status') from error
        value = {
            "state": parts[0][len("MISSION_STATE:"):], "reason": fields["reason"],
            "test_mode": fields["test"] == "1", "motion_enabled": fields["motion"] == "enabled",
            "revision": int(fields["revision"]),
            "leg": leg,
        }
    if not isinstance(value, dict):
        raise ValueError("Expected mission object")
    state, reason = value.get("state"), value.get("reason")
    test, motion, revision = value.get("test_mode"), value.get("motion_enabled"), value.get("revision")
    if not isinstance(state, str) or state not in MISSION_STATES:
        raise ValueError("Invalid mission state")
    if (not isinstance(reason, str) or not 1 <= len(reason) <= 64 or
            any(char not in "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_" for char in reason)):
        raise ValueError("Invalid mission reason")
    if type(test) is not bool or type(motion) is not bool:
        raise ValueError("Invalid mission flags")
    if type(revision) is not int or not 0 <= revision <= 0xffffffff:
        raise ValueError("Invalid mission revision")
    return MissionReport(state, reason, test, motion, revision, parse_travel_leg(value.get('leg')))

CAL_REFUSAL_MESSAGES = {
    'STOP_DFS_FIRST': 'Speed calibration refused: stop DFS/navigation first.',
    'STOP_FIRST': 'Speed calibration refused: stop the rover (and wait for heading zero) first.',
    'SAFETY_LOCKED': 'Speed calibration refused/stopped: safety is latched. Press Reset Safety.',
    'LINK_LOST': 'Speed calibration stopped: laptop link lost.',
    'FRONT_SENSOR_UNAVAILABLE': 'Speed calibration needs a working front ToF reading.',
    'PLACE_WALL_75_TO_100_CM_AHEAD': 'Point the rover straight at a wall 75-100 cm away (front ToF must read 750-1000 mm), then retry.',
    'HEADING_UNAVAILABLE': 'Speed calibration refused: no fresh IMU heading.',
    'FRONT_BLOCKED': 'Speed calibration refused: front is blocked.',
    'MOTOR_REFUSED': 'Speed calibration refused by Motion Control.',
    'MOTOR_STOPPED': 'Speed calibration stopped: the motors stopped (STOP, front guard or lease).',
    'NOT_ENOUGH_DATA': 'Speed calibration failed: not enough ToF readings while driving. Retry from 90-100 cm.',
    'BAD_SPEED': 'Set speed refused: enter 50-1000 mm/s (optional roll-on 0-300 mm, as speed:coast).',
    'SPEED_IMPLAUSIBLE': 'Speed calibration failed: measured speed outside 60-600 mm/s. Check the ToF faces a flat wall.',
}


@dataclass(frozen=True)
class CalReply:
    error: bool
    message: str
    speed_mm_s: int = 0


def build_set_speed_command(text):
    """'280' or '280:40' (mm/s[:roll-on mm]) -> 'SET_SPEED:280[:40]'."""
    parts = str(text).strip().split(':')
    if len(parts) not in (1, 2) or not all(p.strip().isdigit() for p in parts):
        raise ValueError('Enter speed in mm/s, e.g. 280 or 280:40')
    values = [int(p) for p in parts]
    if not 50 <= values[0] <= 1000 or (len(values) == 2 and values[1] > 300):
        raise ValueError('Speed must be 50-1000 mm/s and roll-on 0-300 mm')
    return 'SET_SPEED:' + ':'.join(str(v) for v in values)


def parse_cal_reply(payload):
    """CAL_ACK:STARTED, CAL_ACK:SPEED:<mm/s>:<window ms>:<travel mm>, CAL_ACK:MANUAL:<mm/s>:<coast mm>, CAL_REFUSED:<reason>."""
    if not isinstance(payload, str):
        raise ValueError('Expected calibration reply')
    parts = payload.split(':')
    if parts[0] == 'CAL_ACK' and len(parts) == 2 and parts[1] == 'STARTED':
        return CalReply(False, 'Calibrating speed: driving toward the wall...')
    if parts[0] == 'CAL_ACK' and len(parts) in (5, 6, 7, 9) and parts[1] == 'SPEED' and all(p.isdigit() for p in parts[2:]):
        speed, window, travel = (int(p) for p in parts[2:5])
        coast = ', rolls %d mm after stopping' % int(parts[5]) if len(parts) >= 6 else ''
        if len(parts) >= 7:
            coast += ' (ToF lag %d ms removed)' % int(parts[6])
        if len(parts) == 9:
            used, runs = int(parts[7]), int(parts[8])
            hint = '' if runs >= 3 else ' Run it %d more time%s for a steadier value.' % (3 - runs, '' if runs == 2 else 's')
            return CalReply(False, 'This run: %d mm/s (%d mm in %d ms%s). Using %d mm/s, the median of the last %d run%s.%s'
                            % (speed, travel, window, coast, used, runs, '' if runs == 1 else 's', hint), used)
        return CalReply(False, 'Speed calibrated: %d mm/s (%d mm in %d ms%s). Used for estimated finishes until reboot.'
                        % (speed, travel, window, coast), speed)
    if parts[0] == 'CAL_ACK' and len(parts) == 4 and parts[1] == 'MANUAL' and all(p.isdigit() for p in parts[2:]):
        speed, coast = int(parts[2]), int(parts[3])
        return CalReply(False, 'Speed set by hand: %d mm/s, rolls %d mm after stopping. Used exactly for estimated finishes until Calibrate speed or reboot.'
                        % (speed, coast), speed)
    if parts[0] == 'CAL_REFUSED' and len(parts) == 2:
        return CalReply(True, CAL_REFUSAL_MESSAGES.get(parts[1], 'Speed calibration failed: ' + parts[1]))
    raise ValueError('Invalid calibration reply')
