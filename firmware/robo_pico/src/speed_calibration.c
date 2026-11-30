/**
 * @file speed_calibration.c
 * @brief Measure the rover's leg-driving speed with the front ToF.
 */
#include "speed_calibration.h"

#include <stddef.h>

const char *
speed_cal_start (speed_cal_t * p_cal, const speed_cal_inputs_t * p_inputs,
                 uint32_t now)
{
    *p_cal = (speed_cal_t){.p_result = "NOT_STARTED"};
    if (p_inputs->safety_latched)
    {
        return "SAFETY_LOCKED";
    }
    if (!p_inputs->link_ok)
    {
        return "LINK_LOST";
    }
    if (p_inputs->front_fault || !p_inputs->front_mm)
    {
        return "FRONT_SENSOR_UNAVAILABLE";
    }
    if (p_inputs->front_mm < SPEED_CAL_MIN_START_MM ||
        p_inputs->front_mm > SPEED_CAL_MAX_START_MM)
    {
        return "PLACE_WALL_75_TO_100_CM_AHEAD";
    }
    p_cal->active         = true;
    p_cal->started_ms     = now;
    p_cal->start_mm       = p_inputs->front_mm;
    p_cal->last_sample_ms = p_inputs->sensor_received_ms;
    p_cal->p_result       = "RUNNING";
    return NULL;
}

static speed_cal_step_t
speed_cal_fail (speed_cal_t * p_cal, const char * p_reason)
{
    p_cal->active   = false;
    p_cal->p_result = p_reason;
    return SPEED_CAL_FAILED;
}

/** @brief Work out the speed; on success start watching the roll-on. */
static speed_cal_step_t
speed_cal_finish (speed_cal_t * p_cal, uint32_t now)
{
    if (!p_cal->have_first || p_cal->last_ms <= p_cal->first_ms ||
        p_cal->first_mm <= p_cal->last_mm)
    {
        return speed_cal_fail(p_cal, "NOT_ENOUGH_DATA");
    }
    p_cal->window_ms = p_cal->last_ms - p_cal->first_ms;
    p_cal->travel_mm = (uint16_t) (p_cal->first_mm - p_cal->last_mm);
    if (p_cal->window_ms < SPEED_CAL_MIN_WINDOW_MS ||
        p_cal->travel_mm < SPEED_CAL_MIN_TRAVEL_MM)
    {
        return speed_cal_fail(p_cal, "NOT_ENOUGH_DATA");
    }
    uint32_t speed = (uint32_t) p_cal->travel_mm * 1000u / p_cal->window_ms;
    if (speed < SPEED_CAL_MIN_SPEED_MM_S || speed > SPEED_CAL_MAX_SPEED_MM_S)
    {
        p_cal->speed_mm_s =
            (uint16_t) (speed > UINT16_MAX ? UINT16_MAX : speed);
        return speed_cal_fail(p_cal, "SPEED_IMPLAUSIBLE");
    }
    p_cal->speed_mm_s = (uint16_t) speed;
    p_cal->coasting   = true;
    p_cal->stop_ms    = now;
    p_cal->stop_mm = p_cal->min_mm = p_cal->last_sample_mm;
    p_cal->p_result                = "COASTING";
    return SPEED_CAL_STOP_MOTOR;
}

static speed_cal_step_t
speed_cal_coast_tick (speed_cal_t * p_cal, const speed_cal_inputs_t * p_inputs,
                      uint32_t now)
{
    if (p_inputs->sensor_received_ms != p_cal->last_sample_ms &&
        p_inputs->front_mm)
    {
        p_cal->last_sample_ms = p_inputs->sensor_received_ms;
        if (p_inputs->front_mm < p_cal->min_mm)
        {
            p_cal->min_mm = p_inputs->front_mm;
        }
    }
    if ((uint32_t) (now - p_cal->stop_ms) < SPEED_CAL_COAST_MS)
    {
        return SPEED_CAL_CONTINUE;
    }
    // Reporting lag: time until the first drop, less the time the rover needs
    // to actually cover that drop.
    uint32_t lag = 0u;
    if (p_cal->moved_ms)
    {
        uint32_t seen   = p_cal->moved_ms - p_cal->started_ms;
        uint32_t travel = SPEED_CAL_MOVE_MM * 1000u / p_cal->speed_mm_s;
        lag             = seen > travel ? seen - travel : 0u;
        if (lag > SPEED_CAL_MAX_LAG_MS)
        {
            lag = SPEED_CAL_MAX_LAG_MS;
        }
    }
    uint32_t drop   = (uint32_t) (p_cal->stop_mm - p_cal->min_mm);
    uint32_t in_lag = (uint32_t) p_cal->speed_mm_s * lag / 1000u;
    p_cal->lag_ms   = (uint16_t) lag;
    p_cal->coast_mm = (uint16_t) (drop > in_lag ? drop - in_lag : 0u);
    p_cal->active   = false;
    p_cal->coasting = false;
    p_cal->p_result = "OK";
    return SPEED_CAL_SUCCEEDED;
}

speed_cal_step_t
speed_cal_tick (speed_cal_t * p_cal, const speed_cal_inputs_t * p_inputs,
                uint32_t now)
{
    if (!p_cal->active)
    {
        return SPEED_CAL_FAILED;
    }
    if (p_cal->coasting)
    {
        return speed_cal_coast_tick(p_cal, p_inputs, now);
    }
    if (p_inputs->safety_latched)
    {
        return speed_cal_fail(p_cal, "SAFETY_LOCKED");
    }
    if (!p_inputs->link_ok)
    {
        return speed_cal_fail(p_cal, "LINK_LOST");
    }
    if (p_inputs->front_fault)
    {
        return speed_cal_fail(p_cal, "FRONT_SENSOR_UNAVAILABLE");
    }
    if (!p_inputs->motor_running)
    {
        return speed_cal_fail(p_cal, "MOTOR_STOPPED");
    }
    uint32_t elapsed = now - p_cal->started_ms;
    if (p_inputs->sensor_received_ms != p_cal->last_sample_ms &&
        p_inputs->front_mm)
    {
        p_cal->last_sample_ms = p_inputs->sensor_received_ms;
        p_cal->last_sample_mm = p_inputs->front_mm;
        if (!p_cal->moved_ms &&
            p_inputs->front_mm + SPEED_CAL_MOVE_MM <= p_cal->start_mm)
        {
            p_cal->moved_ms = p_inputs->sensor_received_ms;
        }
        uint32_t at = p_inputs->sensor_received_ms - p_cal->started_ms;
        if (at >= SPEED_CAL_SKIP_MS && at <= SPEED_CAL_RUN_MS)
        {
            if (!p_cal->have_first)
            {
                p_cal->have_first = true;
                p_cal->first_ms   = p_inputs->sensor_received_ms;
                p_cal->first_mm   = p_inputs->front_mm;
            }
            p_cal->last_ms = p_inputs->sensor_received_ms;
            p_cal->last_mm = p_inputs->front_mm;
        }
        if (p_inputs->front_mm <= SPEED_CAL_STOP_MM)
        {
            return speed_cal_finish(p_cal, now);
        }
    }
    if (elapsed >= SPEED_CAL_RUN_MS)
    {
        return speed_cal_finish(p_cal, now);
    }
    return SPEED_CAL_CONTINUE;
}

void
speed_cal_history_add (speed_cal_history_t * p_history, uint16_t speed_mm_s,
                       uint16_t coast_mm)
{
    p_history->speed_mm_s[p_history->next] = speed_mm_s;
    p_history->coast_mm[p_history->next]   = coast_mm;
    p_history->next = (uint8_t) ((p_history->next + 1u) % SPEED_CAL_HISTORY);
    if (p_history->count < SPEED_CAL_HISTORY)
    {
        p_history->count++;
    }
}

static uint16_t
median_of (const uint16_t * p_values, uint8_t count)
{
    uint16_t sorted[SPEED_CAL_HISTORY] = {0};
    for (uint8_t index = 0; index < count; ++index)
    {
        uint16_t value = p_values[index];
        uint8_t  slot  = index;
        while (slot > 0u && sorted[slot - 1u] > value)
        {
            sorted[slot] = sorted[slot - 1u];
            slot--;
        }
        sorted[slot] = value;
    }
    if (!count)
    {
        return 0u;
    }
    if (count % 2u)
    {
        return sorted[count / 2u];
    }
    return (uint16_t) (((uint32_t) sorted[count / 2u - 1u] +
                        sorted[count / 2u] + 1u) /
                       2u);
}

uint16_t
speed_cal_history_speed (const speed_cal_history_t * p_history)
{
    return median_of(p_history->speed_mm_s, p_history->count);
}

uint16_t
speed_cal_history_coast (const speed_cal_history_t * p_history)
{
    return median_of(p_history->coast_mm, p_history->count);
}

/* End of file. */
