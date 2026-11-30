/**
 * @file onboard_dfs.h
 * @brief Onboard dfs firmware module.
 */
#ifndef ROVER_ONBOARD_DFS_H
#define ROVER_ONBOARD_DFS_H
#include "onboard_drive.h"

#define DFS_OPEN_DISTANCE_MM 700u
#define DFS_SETTLE_MS 300u
#define DFS_SAMPLE_MS 800u
// First look from the node, then each -10/0/+10/0 scan pose: a sighted
// marker stops the search and gets its own DWELL recheck, so a pose with
// nothing in view only needs long enough for a fresh image.
#define DFS_TARGET_SCAN_DELAY_MS 1000u
#define DFS_TARGET_SCAN_LOOK_MS 1000u
#define DFS_TARGET_SCAN_DWELL_MS 2000u // Recheck of a sighted, unusable marker.
// No next marker in view at a node: reverse first (an overshoot hides it
// below the frame; from the node centre it sits at the bottom edge), in
// short steps with a quick look after each, before any scan turns.
#define DFS_TARGET_SCAN_BACKUP_MS 300u
#define DFS_TARGET_SCAN_BACKUP_PCT 15
#define DFS_TARGET_SCAN_BACKUP_TOTAL_MS 1500u
#define DFS_TARGET_SCAN_BACKUP_DWELL_MS 700u
#define DFS_TURN_RETRY_MS 3000u
#define DFS_TURN_TIMEOUT_MS 60000u
#define DFS_TARGET_SCAN_TURN_TIMEOUT_MS 5000u
// Arrivals at a confirmed node other than the planned next hop that NAVIGATE_TO
// re-plans from before it stops with NAV_ARRIVAL_MISMATCH.
#define DFS_NAV_MAX_REPLANS 3u
// Legs that lost their marker while aligning on the node, before giving up.
#define DFS_MAX_LEG_RETURNS 3u
// Exploring an exit with no usable marker: give the exit up as a dead end
// after this many full -10/0/+10/0 scan cycles, or as soon as the front ToF
// reads it blocked (under the opening distance) on this many fresh samples
// while facing the exit. Backtracking and NAVIGATE_TO never give up a hop.
#define DFS_TARGET_SCAN_GIVE_UP_CYCLES 2u
// Arrived at a node but no next marker in view: an overshoot (straight on) or
// the swing of the turn (turned exit) leaves it too close or off-frame.
// Reverse 1 s, look (ahead, then -10/0/+10/0), reverse 2 s, look; then the
// normal search. Lease-renewed at 15 %. Not at the start of a run.
#define DFS_REVERSE_LADDER_STEPS 2u
#define DFS_REVERSE_LADDER_STEP_MS 1000u // Step k reverses (k + 1) x this.
// NAVIGATE_TO only: the ladder found nothing on a straight-on hop (likely an
// overshoot past the node). Turn round, drive back to the node the last leg
// came from, and re-plan from there. Bounded per navigation.
#define DFS_NAV_MAX_GO_BACKS 2u
#define DFS_FRONT_BLOCKED_SAMPLES 2u
typedef enum
{
    DFS_IDLE,
    DFS_AT_NODE,
    DFS_TURNING,
    DFS_SAMPLING,
    DFS_WAIT_TARGET,
    DFS_TRAVELLING,
    DFS_FINISHED,
    DFS_STOPPED
} dfs_stage_t;
typedef enum
{
    DFS_CHOOSE_EXPLORE,
    DFS_CHOOSE_SCAN,
    DFS_CHOOSE_BACKTRACK,
    DFS_CHOOSE_COMPLETE,
    DFS_CHOOSE_UNRESOLVED,
    DFS_CHOOSE_ERROR
} dfs_choice_kind_t;
typedef struct
{
    dfs_choice_kind_t kind;
    map_direction_t   direction;
    uint8_t           expected_id;
} dfs_choice_t;
typedef struct
{
    onboard_drive_inputs_t drive;
    uint16_t               tof_mm[3];
    uint8_t                fault_mask;
    float                  heading_offset_deg;
} onboard_dfs_inputs_t;
typedef struct
{
    bool            active;
    bool            backtracking;
    dfs_stage_t     stage;
    dfs_stage_t     after_turn;
    uint8_t         stack[ROVER_MAP_CAPACITY];
    uint8_t         scanned[ROVER_MAP_CAPACITY];
    // Exits given up at each stack depth; later ToF samples cannot reopen them.
    uint8_t         dead_ends[ROVER_MAP_CAPACITY];
    uint8_t         seen[32];
    uint8_t         depth;
    uint8_t         expected_id;
    uint8_t         from_node;
    uint8_t         sample_code[4];
    uint8_t         sample_count[4];
    uint16_t        open_distance_mm;
    uint8_t         node_limit; // Zero explores until DFS is exhausted.
    map_direction_t direction;
    map_direction_t exit_retry_direction;
    uint32_t        stage_started_ms;
    uint32_t        ready_ms;
    uint32_t        last_sensor_ms;
    uint32_t        last_renew_ms;
    uint32_t        turn_attempt_started_ms;
    bool            b_turn_retry_waiting;
    bool            b_target_scanning;
    bool            b_target_scan_rotating;
    bool            b_target_scan_backing;
    bool            b_target_scan_backup_done;
    uint16_t        target_scan_backup_ms;
    bool            b_target_scan_marker_hold;
    bool            b_target_camera_waiting;
    uint8_t         leg_returns; // Legs handed back at this node.
    uint32_t        target_camera_wait_started_ms;
    uint8_t         scan_visible_markers[32];
    uint8_t         target_scan_step;
    uint8_t         target_scan_cycles; // Full scan cycles on this exit.
    uint8_t         front_blocked_count;
    bool            b_arrival_known;   // Reached this node by a leg ...
    map_direction_t arrival_direction; // ... travelling this way ...
    uint8_t         arrival_from_node; // ... from this node.
    uint8_t         locked_exits;      // Exits known before this visit: a
                                       // re-scan only fills unknown ones.
    uint8_t         ladder_step;       // Ladder reverses done at this node.
    bool            b_ladder_look;     // A look cycle is owed after a reverse.
    bool            b_ladder_backing;  // The current reverse is a ladder step.
    uint32_t        front_blocked_sensor_ms;
    float           target_scan_goal_deg;
    const char *    detail;
    bool            input_waiting;
    leg_phase_t     input_resume_phase;
    uint32_t        input_wait_started_ms;
    // NAVIGATE_TO: route through confirmed, traversed connections only. The
    // flag stays set after the run ends so reports can name the finished mode.
    bool    navigating;
    uint8_t nav_goal;
    uint8_t nav_route[ROVER_MAP_CAPACITY]; // [0] = current node, then hops.
    uint8_t nav_hops;
    uint8_t nav_replans;
    uint8_t nav_go_backs; // Returns to the previous node in this navigation.
} onboard_dfs_t;

// Reverse before scan turns when no next marker is in view (default on).
void onboard_dfs_set_reverse_first (bool b_enabled);

// Give up an exit with no usable marker and pick another (default on).
void onboard_dfs_set_dead_end_give_up (bool b_enabled);

// Any exit after an arrival, no marker: reverse ladder (default on).
void onboard_dfs_set_reverse_ladder (bool b_enabled);

// NAVIGATE_TO: after a failed ladder on a straight hop, go back to the
// previous node and re-plan (default on).
void onboard_dfs_set_nav_go_back (bool b_enabled);

void onboard_dfs_init (onboard_dfs_t * p_dfs);

// START_DFS suffix: empty, :opening, or :opening:node_limit (0 = unlimited).
// Returns NULL on success; rejects malformed or active-mission changes.
const char * onboard_dfs_configure (onboard_dfs_t * p_dfs,
                                    const char *    p_settings);

const char * onboard_dfs_start (onboard_dfs_t * p_dfs, mission_t * p_mission,
                                const rover_map_t *          p_map,
                                onboard_drive_t *            p_drive,
                                target_selector_t *          p_selection,
                                const onboard_dfs_inputs_t * p_inputs,
                                uint32_t                     now);

// NAVIGATE_TO:<id>. Plans the shortest route (fewest hops, then fewest turns)
// and drives it one adjacent hop at a time with the DFS leg machinery,
// re-planning at every confirmed node. Returns "STARTED", "ALREADY_THERE"
// (no motion) or a refusal reason.
const char * onboard_dfs_navigate (onboard_dfs_t * p_dfs, mission_t * p_mission,
                                   const rover_map_t *          p_map,
                                   onboard_drive_t *            p_drive,
                                   target_selector_t *          p_selection,
                                   const onboard_dfs_inputs_t * p_inputs,
                                   uint8_t goal_id, uint32_t now);

// SET_CURRENT:<id>. Re-localise a stopped rover onto an already visited
// (green) node without clearing the map, e.g. after a failed leg or to start
// navigation from another node. The operator asserts the rover sits on that
// marker facing a grid direction; the existing grid-north frame is kept.
// Returns "ACCEPTED" or a refusal reason; the map is unchanged on refusal.
const char * onboard_dfs_set_current (onboard_dfs_t *     p_dfs,
                                      mission_t *         p_mission,
                                      rover_map_t *       p_map,
                                      onboard_drive_t *   p_drive,
                                      target_selector_t * p_selection,
                                      uint8_t node_id, uint32_t now);

// Writes the remaining planned route as "8>10>6" (empty when none).
size_t onboard_dfs_format_route (const onboard_dfs_t * p_dfs, char * p_out,
                                 size_t capacity);

void onboard_dfs_tick (onboard_dfs_t * p_dfs, mission_t * p_mission,
                       rover_map_t * p_map, onboard_drive_t * p_drive,
                       target_selector_t *          p_selection,
                       const onboard_dfs_inputs_t * p_inputs,
                       const camera_observation_t * p_camera, uint32_t now);

void onboard_dfs_stop (onboard_dfs_t * p_dfs, mission_t * p_mission,
                       const char * p_detail, uint32_t now);

bool onboard_dfs_selecting (const onboard_dfs_t * p_dfs, uint32_t now);

dfs_choice_t onboard_dfs_choose (const onboard_dfs_t * p_dfs,
                                 const rover_map_t *   p_map,
                                 map_direction_t       facing,
                                 bool b_forward_camera_candidate);

bool onboard_dfs_note_arrival (onboard_dfs_t *     p_dfs,
                               const rover_map_t * p_map);

size_t onboard_dfs_format (const onboard_dfs_t * p_dfs,
                           const rover_map_t * p_map, char * p_out,
                           size_t capacity);

#endif

/* End of file. */
