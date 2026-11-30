#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "speed_calibration.h"

static speed_cal_t cal;
static speed_cal_inputs_t in;
static uint32_t now;

static void ready(uint16_t front)
{
    now = 10000;
    in = (speed_cal_inputs_t){.front_mm = front, .sensor_received_ms = now, .link_ok = true};
}
/* Drive at speed_mm_s with a ToF sample every 50 ms until it ends; after the
 * motor stop the rover rolls on coast_mm over 150 ms. */
static speed_cal_step_t run_coast(unsigned speed_mm_s, unsigned max_ms, unsigned coast_mm)
{
    in.motor_running = true;
    float front = in.front_mm, roll = 0;
    speed_cal_step_t step = SPEED_CAL_CONTINUE;
    for (unsigned t = 0; t < max_ms; t += 10) {
        now += 10;
        if (in.motor_running)
            front -= (t < 200 ? speed_mm_s / 2.0f : (float)speed_mm_s) * 0.010f;
        else if (roll < coast_mm) { float d = coast_mm / 15.0f; front -= d; roll += d; }
        if (t % 50 == 40) { in.front_mm = (uint16_t)(front + 0.5f); in.sensor_received_ms = now; }
        step = speed_cal_tick(&cal, &in, now);
        if (step == SPEED_CAL_STOP_MOTOR) { in.motor_running = false; continue; }
        if (step != SPEED_CAL_CONTINUE) break;
    }
    return step;
}
static speed_cal_step_t run(unsigned speed_mm_s, unsigned max_ms) { return run_coast(speed_mm_s, max_ms, 0); }
/* Full speed at once (start-up kick); the ToF reports the position lag_ms late. */
static speed_cal_step_t run_lagged(unsigned speed_mm_s, unsigned coast_mm, unsigned lag_ms)
{
    static float history[1000];
    in.motor_running = true;
    float front = in.front_mm, roll = 0;
    speed_cal_step_t step = SPEED_CAL_CONTINUE;
    for (unsigned i = 0; i < 1000; ++i) {
        now += 10;
        if (in.motor_running) front -= speed_mm_s * 0.010f;
        else if (roll < coast_mm) { float d = coast_mm / 15.0f; front -= d; roll += d; }
        history[i] = front;
        unsigned back = lag_ms / 10;
        float seen = i >= back ? history[i - back] : history[0] + speed_mm_s * 0.010f;
        if (i % 5 == 4) { in.front_mm = (uint16_t)(seen + 0.5f); in.sensor_received_ms = now; }
        step = speed_cal_tick(&cal, &in, now);
        if (step == SPEED_CAL_STOP_MOTOR) { in.motor_running = false; continue; }
        if (step != SPEED_CAL_CONTINUE) break;
    }
    return step;
}
static void test_measures_steady_speed_and_ignores_start_up(void)
{
    ready(950); assert(!speed_cal_start(&cal, &in, now));
    assert(run(200, 3000) == SPEED_CAL_SUCCEEDED);
    assert(cal.speed_mm_s >= 190 && cal.speed_mm_s <= 210 && !strcmp(cal.p_result, "OK"));
    assert(cal.window_ms >= 1000 && !cal.active);
    printf("CAL:%u mm/s over %u ms, %u mm\n", cal.speed_mm_s, (unsigned)cal.window_ms, cal.travel_mm);
}
static void test_stops_early_near_the_wall(void)
{
    ready(800); assert(!speed_cal_start(&cal, &in, now));
    assert(run(400, 3000) == SPEED_CAL_SUCCEEDED); // Reaches 450 mm before 1.5 s.
    assert(in.front_mm <= SPEED_CAL_STOP_MM && cal.speed_mm_s >= 380 && cal.speed_mm_s <= 420);
}
static void test_refusals(void)
{
    ready(600); assert(!strcmp(speed_cal_start(&cal, &in, now), "PLACE_WALL_75_TO_100_CM_AHEAD"));
    ready(1023); assert(!strcmp(speed_cal_start(&cal, &in, now), "PLACE_WALL_75_TO_100_CM_AHEAD"));
    ready(0); assert(!strcmp(speed_cal_start(&cal, &in, now), "FRONT_SENSOR_UNAVAILABLE"));
    ready(900); in.front_fault = true; assert(!strcmp(speed_cal_start(&cal, &in, now), "FRONT_SENSOR_UNAVAILABLE"));
    ready(900); in.safety_latched = true; assert(!strcmp(speed_cal_start(&cal, &in, now), "SAFETY_LOCKED"));
    ready(900); in.link_ok = false; assert(!strcmp(speed_cal_start(&cal, &in, now), "LINK_LOST"));
    assert(!cal.active);
}
static void test_failures_while_running(void)
{
    ready(900); assert(!speed_cal_start(&cal, &in, now));
    in.motor_running = false; now += 10;
    assert(speed_cal_tick(&cal, &in, now) == SPEED_CAL_FAILED && !strcmp(cal.p_result, "MOTOR_STOPPED"));
    ready(900); assert(!speed_cal_start(&cal, &in, now));
    assert(run(0, 3000) == SPEED_CAL_FAILED && !strcmp(cal.p_result, "NOT_ENOUGH_DATA")); // Wheels slip / wall not seen.
    ready(900); assert(!speed_cal_start(&cal, &in, now)); in.motor_running = true;
    now += 10; in.link_ok = false;
    assert(speed_cal_tick(&cal, &in, now) == SPEED_CAL_FAILED && !strcmp(cal.p_result, "LINK_LOST"));
    ready(900); assert(!speed_cal_start(&cal, &in, now));
    in.motor_running = true; now += 2000; // No ToF samples at all.
    assert(speed_cal_tick(&cal, &in, now) == SPEED_CAL_FAILED && !strcmp(cal.p_result, "NOT_ENOUGH_DATA"));
}
static void test_measures_roll_on_after_stop(void)
{
    ready(950); assert(!speed_cal_start(&cal, &in, now));
    assert(run_lagged(300, 60, 0) == SPEED_CAL_SUCCEEDED);
    assert(cal.coast_mm >= 50 && cal.coast_mm <= 70 && cal.speed_mm_s >= 285 && cal.speed_mm_s <= 315);
    printf("COAST:%u mm\n", cal.coast_mm);
}
static void test_tof_lag_is_not_counted_as_coast(void)
{
    // 27 Nov: 337 mm/s, raw drop after stop 135 mm, real roll ~55 mm.
    ready(950); assert(!speed_cal_start(&cal, &in, now));
    assert(run_lagged(337, 55, 240) == SPEED_CAL_SUCCEEDED);
    printf("LAG:%u ms, coast %u mm, speed %u\n", cal.lag_ms, cal.coast_mm, cal.speed_mm_s);
    assert(cal.speed_mm_s >= 320 && cal.speed_mm_s <= 350);
    assert(cal.lag_ms >= 200 && cal.lag_ms <= 300);
    assert(cal.coast_mm >= 35 && cal.coast_mm <= 75);
    ready(950); assert(!speed_cal_start(&cal, &in, now));
    assert(run_lagged(300, 40, 0) == SPEED_CAL_SUCCEEDED); // No lag: coast as measured.
    assert(cal.lag_ms <= 60 && cal.coast_mm >= 25 && cal.coast_mm <= 45);
}
static void test_median_of_last_three_calibrations(void)
{
    // 06:39-06:40: three runs gave 352, 273 and 308 mm/s.
    speed_cal_history_t h = {0};
    assert(!speed_cal_history_speed(&h));
    speed_cal_history_add(&h, 352, 60); assert(speed_cal_history_speed(&h) == 352);
    speed_cal_history_add(&h, 273, 27); assert(speed_cal_history_speed(&h) == 313); // two: mean
    speed_cal_history_add(&h, 308, 37);
    assert(speed_cal_history_speed(&h) == 308 && speed_cal_history_coast(&h) == 37);
    speed_cal_history_add(&h, 500, 90); // oldest (352) dropped: 273, 308, 500
    assert(h.count == 3 && speed_cal_history_speed(&h) == 308 && speed_cal_history_coast(&h) == 37);
}
int main(void)
{
    test_measures_steady_speed_and_ignores_start_up();
    test_stops_early_near_the_wall();
    test_measures_roll_on_after_stop();
    test_tof_lag_is_not_counted_as_coast();
    test_median_of_last_three_calibrations();
    test_refusals();
    test_failures_while_running();
    puts("Speed calibration tests passed");
    return 0;
}
