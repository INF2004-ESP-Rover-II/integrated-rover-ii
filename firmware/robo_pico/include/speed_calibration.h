/**
 * @file speed_calibration.h
 * @brief Measure the rover's leg-driving speed with the front ToF.
 *
 * The rover faces a wall 750-1000 mm away and drives forward at the normal
 * leg power for up to ONBOARD_SPEED_CAL_RUN_MS. Speed is the change in front
 * distance over the steady part of the run (after the start-up kick), so it
 * leaves out both acceleration and coasting. The result becomes the drive's
 * learned speed for the dead-reckoned finish. After the motors stop it keeps
 * reading for SPEED_CAL_COAST_MS to measure how far the rover rolls on. The
 * ToF reports with a delay, so part of that drop is motion from before the
 * stop: the delay is measured at the start (time until the reading first
 * drops) and its distance is taken out.
 */
#ifndef ROVER_SPEED_CALIBRATION_H
#define ROVER_SPEED_CALIBRATION_H

#include <stdbool.h>
#include <stdint.h>

#define SPEED_CAL_MIN_START_MM 750u // ToF reads at most 1023 mm.
#define SPEED_CAL_MAX_START_MM 1000u
#define SPEED_CAL_STOP_MM 450u // Stop early this close to the wall.
#define SPEED_CAL_RUN_MS 1500u // Longest drive.
#define SPEED_CAL_SKIP_MS 400u // Ignore the start-up kick and ramp.
#define SPEED_CAL_MIN_WINDOW_MS 400u
#define SPEED_CAL_MIN_TRAVEL_MM 30u
#define SPEED_CAL_MIN_SPEED_MM_S 60u
#define SPEED_CAL_MAX_SPEED_MM_S 600u
#define SPEED_CAL_COAST_MS 600u // Watch the roll-on after the motors stop.
#define SPEED_CAL_MOVE_MM 15u   // Drop that shows the ToF has seen motion.
#define SPEED_CAL_MAX_LAG_MS 400u

typedef struct
{
    uint16_t front_mm;
    bool     front_fault;
    uint32_t sensor_received_ms;
    bool     safety_latched;
    bool     link_ok;
    bool     motor_running;
} speed_cal_inputs_t;

typedef enum
{
    SPEED_CAL_CONTINUE = 0,
    SPEED_CAL_STOP_MOTOR, // Run measured: stop now, keep ticking for coast.
    SPEED_CAL_SUCCEEDED,
    SPEED_CAL_FAILED
} speed_cal_step_t;

typedef struct
{
    bool         active;
    uint32_t     started_ms;
    uint32_t     last_sample_ms;
    uint16_t     last_sample_mm;
    bool         have_first;
    uint32_t     first_ms;
    uint16_t     first_mm;
    uint32_t     last_ms;
    uint16_t     last_mm;
    uint16_t     speed_mm_s; // Result when SUCCEEDED.
    uint32_t     window_ms;  // Steady-state time measured over.
    uint16_t     travel_mm;  // Distance measured over.
    bool         coasting;
    uint32_t     stop_ms;
    uint16_t     stop_mm;  // Last front reading when the motors stopped.
    uint16_t     min_mm;   // Closest reading while coasting.
    uint16_t     coast_mm; // Roll-on after the motors stopped.
    uint16_t     start_mm; // Front reading before moving.
    uint32_t     moved_ms; // First reading SPEED_CAL_MOVE_MM closer.
    uint16_t     lag_ms;   // ToF reporting lag, taken out of coast_mm.
    const char * p_result; // Refusal / failure code, or "OK".
} speed_cal_t;

#define SPEED_CAL_HISTORY 3u

/** Last few successful calibrations; the median is what the rover uses, so
 * one bad run cannot throw the timed finish off. */
typedef struct
{
    uint16_t speed_mm_s[SPEED_CAL_HISTORY];
    uint16_t coast_mm[SPEED_CAL_HISTORY];
    uint8_t  count;
    uint8_t  next;
} speed_cal_history_t;

/** @brief Record one successful calibration. */
void speed_cal_history_add (speed_cal_history_t * p_history,
                            uint16_t speed_mm_s, uint16_t coast_mm);

/** @brief Median speed / coast of the recorded runs (0 when none). */
uint16_t speed_cal_history_speed (const speed_cal_history_t * p_history);
uint16_t speed_cal_history_coast (const speed_cal_history_t * p_history);

/** @brief Check the start conditions; NULL means accepted (caller drives). */
const char * speed_cal_start (speed_cal_t *              p_cal,
                              const speed_cal_inputs_t * p_inputs,
                              uint32_t                   now);

/** @brief Feed one loop iteration; the caller stops motors unless CONTINUE. */
speed_cal_step_t speed_cal_tick (speed_cal_t *              p_cal,
                                 const speed_cal_inputs_t * p_inputs,
                                 uint32_t                   now);

#endif /* ROVER_SPEED_CALIBRATION_H */

/* End of file. */
