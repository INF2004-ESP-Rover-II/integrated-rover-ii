/* Host tests for NAVIGATE_TO: route planner on the onboard map, and the
 * navigation mode of onboard_dfs driving real onboard_drive/target_selector
 * code with stubbed motors (same harness style as test_onboard_dfs.c). */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "motor_driver.h"
#include "onboard_dfs.h"
#include "route_planner.h"

static uint32_t            now;
static unsigned            drive_starts, turns, stops;
static int                 turn_target;
static motor_auto_status_t motor_status;

motor_error_t motor_auto_drive_leased(int speed, uint16_t lease)
{
    assert(speed && lease);
    drive_starts++;
    motor_status = MOTOR_AUTO_RUNNING;
    return MOTOR_OK;
}
motor_error_t motor_auto_rotate_leased(int heading, uint16_t lease)
{
    assert(heading >= 0 && heading < 360 && lease == ONBOARD_DRIVE_LEASE_MS);
    turns++;
    turn_target  = heading;
    motor_status = MOTOR_AUTO_RUNNING;
    return MOTOR_OK;
}
motor_error_t motor_emergency_stop(void)
{
    stops++;
    motor_status = MOTOR_AUTO_STOPPED;
    return MOTOR_OK;
}
motor_auto_status_t motor_auto_status(void) { return motor_status; }
bool motor_auto_renew_lease(void) { return motor_status == MOTOR_AUTO_RUNNING; }

static rover_map_t          map;
static mission_t            mission;
static onboard_drive_t      drive;
static target_selector_t    selection;
static onboard_dfs_t        dfs;
static onboard_dfs_inputs_t inputs;
static camera_observation_t camera;

static void link(uint8_t a, map_direction_t dir, uint8_t b)
{
    assert(rover_map_set_exit(&map, a, dir, MAP_EXIT_TRAVERSED) == MAP_OK);
    assert(rover_map_set_exit(&map, b, (map_direction_t) (((unsigned) dir + 2u) % 4u),
                              MAP_EXIT_TRAVERSED) == MAP_OK);
}

/* Map from the 27 Nov home run: 8 confirmed nodes, 3 still a blue estimate.
 *   y= 1:  10   6  11
 *   y= 0:   8   5  12
 *   y=-1:  (3) 16   2
 * DFS path 8>10>6>11>12>2>16>5, so 5-8, 5-6, 5-12 were never traversed. */
static void home_run_map(void)
{
    rover_map_init(&map, 7);
    assert(rover_map_start(&map, 8) == MAP_OK);
    static const struct { uint8_t id; int16_t x, y; } nodes[] = {
        {10, 0, 1}, {6, 1, 1}, {11, 2, 1}, {12, 2, 0}, {2, 2, -1}, {16, 1, -1}, {5, 1, 0}};
    for (unsigned i = 0; i < sizeof(nodes) / sizeof(nodes[0]); ++i)
    {
        assert(rover_map_add(&map, nodes[i].id, nodes[i].x, nodes[i].y, true) == MAP_OK);
    }
    link(8, MAP_NORTH, 10); link(10, MAP_EAST, 6); link(6, MAP_EAST, 11);
    link(11, MAP_SOUTH, 12); link(12, MAP_SOUTH, 2); link(2, MAP_WEST, 16);
    link(16, MAP_NORTH, 5);
    /* 5-6 read open from 6 only (5 says blocked); 5-12 open from 5 only. */
    assert(rover_map_set_exit(&map, 6, MAP_SOUTH, MAP_EXIT_OPEN) == MAP_OK);
    assert(rover_map_set_exit(&map, 5, MAP_NORTH, MAP_EXIT_BLOCKED) == MAP_OK);
    assert(rover_map_set_exit(&map, 5, MAP_EAST, MAP_EXIT_OPEN) == MAP_OK);
    assert(rover_map_observe(&map, 3, 0, -1) == MAP_OK);
}

static void expect_route(uint8_t from, uint8_t to, int heading, const uint8_t * ids, unsigned hops)
{
    route_planner_route_t route;
    assert(route_planner_plan(&map, from, to, heading, &route) == ROUTE_PLANNER_OK);
    assert(route.hops == hops);
    for (unsigned i = 0; i <= hops; ++i)
    {
        assert(route.ids[i] == ids[i]);
    }
}

static void test_planner_on_home_run_map(void)
{
    home_run_map();
    static const uint8_t back[] = {5, 16, 2, 12, 11, 6, 10, 8};
    expect_route(5, 8, MAP_SOUTH, back, 7); /* One-sided or unknown links are never used. */
    /* 5-8 never driven, but read open from both ends: now a valid 1-hop link. */
    assert(rover_map_set_exit(&map, 5, MAP_WEST, MAP_EXIT_OPEN) == MAP_OK);
    assert(rover_map_set_exit(&map, 8, MAP_EAST, MAP_EXIT_OPEN) == MAP_OK);
    static const uint8_t direct[] = {5, 8};
    expect_route(5, 8, MAP_WEST, direct, 1);
    static const uint8_t via[] = {10, 8, 5};
    expect_route(10, 5, MAP_SOUTH, via, 2);
    /* Blocked from either end removes it again. */
    assert(rover_map_set_exit(&map, 8, MAP_EAST, MAP_EXIT_BLOCKED) == MAP_OK);
    expect_route(5, 8, MAP_SOUTH, back, 7);
    static const uint8_t mid[] = {12, 11, 6};
    expect_route(12, 6, MAP_NORTH, mid, 2);
    route_planner_route_t route;
    assert(route_planner_plan(&map, 5, 5, MAP_NORTH, &route) == ROUTE_PLANNER_ALREADY_THERE);
    assert(route_planner_plan(&map, 5, 3, MAP_NORTH, &route) == ROUTE_PLANNER_UNKNOWN_TARGET); /* blue */
    assert(route_planner_plan(&map, 5, 99, MAP_NORTH, &route) == ROUTE_PLANNER_UNKNOWN_TARGET);
    /* Break 2-16: 5 is cut off from everything but 16 (5-8 is blocked above). */
    assert(rover_map_set_exit(&map, 2, MAP_WEST, MAP_EXIT_BLOCKED) == MAP_OK);
    assert(route_planner_plan(&map, 5, 8, MAP_NORTH, &route) == ROUTE_PLANNER_NO_ROUTE);
}

static void test_planner_prefers_fewer_turns_on_equal_hops(void)
{
    /* 2x2 square 1(0,0) 2(0,1) 3(1,1) 4(1,0), all linked. 1->3 is two hops
     * either way; facing north, 1>2>3 needs one turn less than 1>4>3. */
    rover_map_init(&map, 1);
    assert(rover_map_start(&map, 1) == MAP_OK);
    assert(rover_map_add(&map, 2, 0, 1, true) == MAP_OK);
    assert(rover_map_add(&map, 3, 1, 1, true) == MAP_OK);
    assert(rover_map_add(&map, 4, 1, 0, true) == MAP_OK);
    link(1, MAP_NORTH, 2); link(2, MAP_EAST, 3); link(1, MAP_EAST, 4); link(4, MAP_NORTH, 3);
    static const uint8_t north_first[] = {1, 2, 3};
    static const uint8_t east_first[]  = {1, 4, 3};
    expect_route(1, 3, MAP_NORTH, north_first, 2);
    expect_route(1, 3, MAP_EAST, east_first, 2);
}

/* ---- Navigation controller --------------------------------------------- */

static void setup_line(void)
{
    now = 1000;
    drive_starts = turns = stops = 0;
    motor_status = MOTOR_AUTO_IDLE;
    rover_map_init(&map, 123);
    assert(rover_map_start(&map, 1) == MAP_OK);
    assert(rover_map_add(&map, 2, 0, 1, true) == MAP_OK);
    assert(rover_map_add(&map, 3, 0, 2, true) == MAP_OK);
    link(1, MAP_NORTH, 2);
    link(2, MAP_NORTH, 3);
    mission_init(&mission, now);
    onboard_drive_init(&drive);
    drive.frame_valid       = true;
    drive.north_heading_deg = 0.0f;
    target_selector_init(&selection);
    onboard_dfs_init(&dfs);
    inputs = (onboard_dfs_inputs_t) {
        .drive = {.stopped = true, .sensor_valid = true, .sensor_received_ms = now,
                  .imu_ok = true, .link_ok = true, .camera_fresh = true,
                  .camera_present = true, .camera_status = VISION_STATUS_OK,
                  .front_mm = 1023},
        .tof_mm = {50, 1023, 50}};
    camera = (camera_observation_t) {
        .generation = 1, .received_ms = now,
        .frame = {.seq = 250, .status = VISION_STATUS_OK, .age_ms = 100, .count = 2,
                  .markers = {{.id = 2, .range_mm = 500, .bearing_cdeg = 100},
                              {.id = 3, .range_mm = 1100, .bearing_cdeg = 150}}}};
}

static void step(uint32_t dt)
{
    now += dt;
    inputs.drive.sensor_received_ms = now;
    camera.received_ms               = now;
    camera.generation++;
    camera.frame.seq++;
    inputs.drive.camera_generation    = camera.generation;
    inputs.drive.camera_status        = camera.frame.status;
    inputs.drive.camera_fresh         = camera.frame.status == VISION_STATUS_OK;
    inputs.drive.camera_packet_age_ms = 0;
    inputs.drive.camera_image_age_ms  = camera.frame.age_ms;
    if (dfs.stage == DFS_TURNING && motor_status == MOTOR_AUTO_RUNNING)
    {
        inputs.drive.heading_deg = fmodf((float) turn_target + 360.0f, 360.0f);
        inputs.drive.stopped     = true;
        motor_status             = MOTOR_AUTO_HEADING_REACHED;
    }
    onboard_dfs_tick(&dfs, &mission, &map, &drive, &selection, &inputs, &camera, now);
    if (drive.active || onboard_dfs_selecting(&dfs, now))
    {
        target_selector_tick(&selection, &mission, &map, &camera, inputs.drive.stopped, now);
    }
    onboard_drive_tick(&drive, &mission, &map, &selection, &inputs.drive, now);
    inputs.drive.stopped = motor_status != MOTOR_AUTO_RUNNING;
}

static const char * navigate(uint8_t goal)
{
    return onboard_dfs_navigate(&dfs, &mission, &map, &drive, &selection, &inputs, goal, now);
}

static void test_navigate_refusals_and_already_there(void)
{
    setup_line();
    assert(!strcmp(navigate(1), "ALREADY_THERE"));
    assert(!dfs.active && mission.state == MISSION_IDLE && turns == 0 && drive_starts == 0);
    assert(!strcmp(navigate(9), "UNKNOWN_DESTINATION"));
    assert(rover_map_add(&map, 4, 1, 0, false) == MAP_OK); /* coordinates only, never arrived */
    assert(!strcmp(navigate(4), "DESTINATION_NOT_CONFIRMED"));
    assert(rover_map_add(&map, 5, -1, 0, true) == MAP_OK); /* confirmed but no traversed link */
    assert(!strcmp(navigate(5), "NO_ROUTE"));
    inputs.drive.safety_latched = true;
    assert(!strcmp(navigate(3), "SAFETY_LOCKED"));
    inputs.drive.safety_latched = false;
    inputs.drive.link_ok        = false;
    assert(!strcmp(navigate(3), "LINK_LOST"));
    assert(!dfs.active && mission.state == MISSION_IDLE && turns == 0 && drive_starts == 0);
}

static void test_navigate_one_hop_arrives_and_completes(void)
{
    setup_line();
    camera.frame.count     = 2;
    camera.frame.markers[1] = (camera_marker_t) {.id = 9, .range_mm = 900, .bearing_cdeg = 150};
    assert(!strcmp(navigate(2), "STARTED"));
    assert(dfs.active && dfs.navigating && mission.state == MISSION_EXPLORING);
    assert(mission.reason == MISSION_REASON_START_NAVIGATION);
    char route[64];
    onboard_dfs_format_route(&dfs, route, sizeof(route));
    assert(!strcmp(route, "1>2"));
    for (unsigned i = 0; i < 80 && !drive.active; ++i) step(100);
    assert(drive.active && dfs.stage == DFS_TRAVELLING && drive_starts == 1);
    assert(mission.leg.next_target_node == 2 && !strcmp(dfs.detail, "NAV_TRAVELLING"));
    camera.frame.count      = 1;
    camera.frame.markers[0] = (camera_marker_t) {.id = 9, .range_mm = 800, .bearing_cdeg = 150};
    step(100);
    camera.frame.markers[0].range_mm = 700; step(100);
    camera.frame.markers[0].range_mm = 650; step(100);
    camera.frame.markers[0].range_mm = 600; step(400); step(100); step(100);
    assert(!drive.active && map.current_node == 2);
    step(100);
    assert(!dfs.active && dfs.stage == DFS_FINISHED && !strcmp(dfs.detail, "NAV_ARRIVED"));
    assert(mission.state == MISSION_COMPLETE && mission.reason == MISSION_REASON_NAV_ARRIVED);
    assert(!mission.dfs_active && map.current_node == 2 && drive_starts == 1);
    char json[768];
    assert(onboard_dfs_format(&dfs, &map, json, sizeof(json)));
    printf("NAV_DONE_JSON:%s\n", json);
    /* COMPLETE allows the next destination straight away. */
    assert(!strcmp(navigate(1), "STARTED") && mission.state == MISSION_EXPLORING);
}

static void test_multi_hop_replans_at_each_node(void)
{
    setup_line();
    assert(!strcmp(navigate(3), "STARTED"));
    char route[64];
    onboard_dfs_format_route(&dfs, route, sizeof(route));
    assert(!strcmp(route, "1>2>3"));
    step(100);
    assert(dfs.expected_id == 2 && dfs.direction == MAP_NORTH);
    /* Confirmed arrival at 2 (as onboard_drive commits it), then the next tick
     * re-plans from 2 and aims at 3 without a ToF exit scan. */
    rover_map_depart(&map);
    assert(rover_map_arrive(&map, 2) == MAP_OK);
    assert(onboard_dfs_note_arrival(&dfs, &map));
    dfs.stage = DFS_AT_NODE;
    step(100);
    assert(dfs.active && dfs.expected_id == 3 && dfs.stage == DFS_WAIT_TARGET);
    assert(!strcmp(dfs.detail, "NAV_SELECTING_TARGET"));
    onboard_dfs_format_route(&dfs, route, sizeof(route));
    assert(!strcmp(route, "2>3"));
    /* Arriving somewhere unplanned but confirmed re-plans a bounded number of times. */
    dfs.expected_id = 3;
    rover_map_depart(&map);
    assert(rover_map_arrive(&map, 1) == MAP_OK);
    for (unsigned i = 0; i < DFS_NAV_MAX_REPLANS; ++i) assert(onboard_dfs_note_arrival(&dfs, &map));
    assert(!onboard_dfs_note_arrival(&dfs, &map));
}

static void test_stop_cancels_navigation(void)
{
    setup_line();
    assert(!strcmp(navigate(3), "STARTED"));
    step(100);
    mission_pause(&mission, MISSION_REASON_OPERATOR_STOP, now);
    step(100);
    assert(!dfs.active && mission.state == MISSION_PAUSED && drive_starts == 0);
    assert(!strcmp(navigate(3), "MISSION_NOT_IDLE")); /* Reset mission first, like DFS. */
}

static const char * set_current(uint8_t id)
{
    return onboard_dfs_set_current(&dfs, &mission, &map, &drive, &selection, id, now);
}

static void test_set_current_relocalises_without_clearing_map(void)
{
    setup_line();
    size_t   count    = map.count;
    uint32_t revision = map.revision;
    /* Refusals leave the map and position untouched. */
    assert(!strcmp(set_current(9), "UNKNOWN_NODE"));
    assert(rover_map_add(&map, 4, 1, 0, false) == MAP_OK);
    assert(!strcmp(set_current(4), "NODE_NOT_CONFIRMED"));
    drive.frame_valid = false;
    assert(!strcmp(set_current(3), "GRID_HEADING_UNAVAILABLE"));
    drive.frame_valid = true;
    assert(map.current_node == 1);
    /* A failed leg leaves the position unknown; the operator re-asserts node 3. */
    rover_map_depart(&map);
    assert(!strcmp(navigate(1), "CURRENT_NODE_UNKNOWN"));
    assert(!strcmp(set_current(3), "ACCEPTED"));
    assert(map.current_node == 3 && map.count == count + 1u && map.revision > revision);
    assert(drive.frame_valid && turns == 0 && drive_starts == 0);
    char route[64];
    assert(!strcmp(navigate(1), "STARTED"));
    onboard_dfs_format_route(&dfs, route, sizeof(route));
    assert(!strcmp(route, "3>2>1"));
    /* Never accepted while a run owns the rover. */
    assert(!strcmp(set_current(2), "STOP_RUN_FIRST") && map.current_node == 3);
    mission_fault(&mission, MISSION_REASON_ESTOP, now);
    dfs.active = false;
    assert(!strcmp(set_current(2), "RESET_MISSION_AND_SAFETY_FIRST"));
}

/* The layout from shortest-path-test-layout.png after a full DFS from 8:
 * DFS drives 8>5>6>11>12>10 and only reads 10-8 open from both ends. */
static void test_ring_layout_uses_loop_closing_link(void)
{
    rover_map_init(&map, 9);
    assert(rover_map_start(&map, 8) == MAP_OK);
    assert(rover_map_add(&map, 5, 0, 1, true) == MAP_OK);
    assert(rover_map_add(&map, 6, 1, 1, true) == MAP_OK);
    assert(rover_map_add(&map, 11, 2, 1, true) == MAP_OK);
    assert(rover_map_add(&map, 12, 2, 0, true) == MAP_OK);
    assert(rover_map_add(&map, 10, 1, 0, true) == MAP_OK);
    link(8, MAP_NORTH, 5); link(5, MAP_EAST, 6); link(6, MAP_EAST, 11);
    link(11, MAP_SOUTH, 12); link(12, MAP_WEST, 10);
    assert(rover_map_set_exit(&map, 10, MAP_NORTH, MAP_EXIT_BLOCKED) == MAP_OK); /* board */
    assert(rover_map_set_exit(&map, 6, MAP_SOUTH, MAP_EXIT_BLOCKED) == MAP_OK);
    static const uint8_t long_way[] = {8, 5, 6, 11, 12, 10};
    expect_route(8, 10, MAP_NORTH, long_way, 5);
    assert(rover_map_set_exit(&map, 10, MAP_WEST, MAP_EXIT_OPEN) == MAP_OK);
    assert(rover_map_set_exit(&map, 8, MAP_EAST, MAP_EXIT_OPEN) == MAP_OK);
    static const uint8_t short_way[] = {8, 10};
    expect_route(8, 10, MAP_NORTH, short_way, 1);
    static const uint8_t second[] = {10, 8, 5};
    expect_route(10, 5, MAP_WEST, second, 2);
}

int main(void)
{
    test_ring_layout_uses_loop_closing_link();
    test_set_current_relocalises_without_clearing_map();
    test_planner_on_home_run_map();
    test_planner_prefers_fewer_turns_on_equal_hops();
    test_navigate_refusals_and_already_there();
    test_navigate_one_hop_arrives_and_completes();
    test_multi_hop_replans_at_each_node();
    test_stop_cancels_navigation();
    printf("Onboard navigation planner and NAVIGATE_TO controller tests passed\n");
    return 0;
}
