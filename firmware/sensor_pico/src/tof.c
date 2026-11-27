/**
 * @file tof.c
 * @brief Tof firmware module.
 */
#include "tof.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "VL53L1X_api.h"
#include "VL53L1X_platform.h"
#include "VL53L1X_types.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"
#include "sensor_config.h"

// The bundled ToF platform initializes board-default I2C pins. Keep its bus
// separate from the IMU and fail compilation if the configured pins diverge.
#if TOF_SDA_PIN != PICO_DEFAULT_I2C_SDA_PIN ||                                 \
    TOF_SCL_PIN != PICO_DEFAULT_I2C_SCL_PIN
#error "ToF pin config must match the bundled platform's board-default I2C pins"
#endif

#define TOF_DEFAULT_ADDR 0x29
#define TOF_DISTANCE_MODE_LONG 2
#define TOF_TIMING_BUDGET_MS 50
#define TOF_INTERMEASUREMENT_MS 60

// Runtime recovery. A supply dip resets a VL53L1X to its default 0x29 address
// and it stops answering at its assigned one, which used to last until reboot.
// A sensor with this many consecutive I2C errors, or no completed result for
// TOF_SILENT_MS of polling, is held in reset and brought back on its own,
// one at a time, without blocking the main loop for more than a few ms.
#define TOF_ERROR_STREAK_LIMIT 3u
#define TOF_SILENT_MS 400u
#define TOF_POLL_GAP_MS 100u    // Longer gaps (SD writes) are not silence.
#define TOF_RESET_LOW_MS 5u     // XSHUT low time before re-enabling.
#define TOF_BOOT_MS 5u          // Device boot is 1.2 ms maximum.
#define TOF_FIRST_RANGE_MS 300u // First ranging cycle after configuration.
#define TOF_RETRY_MS 1000u      // After a failed attempt (or a dead sensor).
#define TOF_PEERS_ALIVE_MS 150u // Others must be proven at their addresses.
#define TOF_CONFIG_FIRST_REG 0x2Du
#define TOF_CONFIG_LENGTH 91u // 0x2D..0x87, as VL53L1X_SensorInit writes.
#define TOF_VHV_LOOP_BOUND_TWO 0x09u

// Shared with the bundled ULD (defined in VL53L1X_api.c).
extern const uint8_t VL53L1X_DEFAULT_CONFIGURATION[];

typedef enum
{
    TOF_RECOVERY_IDLE = 0,
    TOF_RECOVERY_BOOTING,
    TOF_RECOVERY_FIRST_RANGE
} tof_recovery_stage_t;

static const uint8_t g_sensor_addresses[TOF_SENSOR_COUNT] = {0x30, 0x31, 0x32};
static uint8_t       g_sensor_xshut_pins[TOF_SENSOR_COUNT];
static uint8_t       g_online_mask;

static uint32_t             g_last_result_ms[TOF_SENSOR_COUNT];
static uint32_t             g_reset_since_ms[TOF_SENSOR_COUNT];
static uint32_t             g_next_attempt_ms[TOF_SENSOR_COUNT];
static uint8_t              g_error_streak[TOF_SENSOR_COUNT];
static uint16_t             g_recoveries[TOF_SENSOR_COUNT];
static uint8_t              g_reset_mask; // Held low, awaiting recovery.
static tof_recovery_stage_t g_recovery_stage;
static int                  g_recovery_sensor;
static uint32_t             g_recovery_since_ms;
static uint32_t             g_last_poll_ms;
static bool                 g_b_polled;

// Rate-limit diagnostics per sensor so persistent faults do not flood USB.
static uint32_t g_last_diagnostic_ms[TOF_SENSOR_COUNT];
static uint8_t  g_diagnostic_reported_mask;

static void
report_diagnostic (int sensor, const char * p_stage, int status,
                   unsigned distance)
{
    uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    uint8_t  bit    = (uint8_t) (1u << (uint32_t) (sensor));
    if (((uint32_t) (g_diagnostic_reported_mask) & (uint32_t) (bit)) &&
        (uint32_t) (now_ms - g_last_diagnostic_ms[sensor]) < 2000u)
    {
        return;
    }
    g_diagnostic_reported_mask |= (uint32_t) (bit);
    g_last_diagnostic_ms[sensor]         = now_ms;
    const char * names[TOF_SENSOR_COUNT] = {"L", "F", "R"};
    printf("[TOF DIAG %s] %s status=%d raw_mm=%u\n", names[sensor], p_stage,
           status, distance);
}

static bool
configure_sensor (uint8_t address)
{
    // The API accepts the new address in 8-bit form; subsequent calls use 7-bit
    // form.
    if (VL53L1X_SetI2CAddress(TOF_DEFAULT_ADDR, (uint32_t) (address)
                                                    << (uint32_t) (1)) != 0)
    {
        return false;
    }
    if (VL53L1X_SensorInit(address) != 0)
    {
        return false;
    }
    if (VL53L1X_SetDistanceMode(address, TOF_DISTANCE_MODE_LONG) != 0)
    {
        return false;
    }
    if (VL53L1X_SetTimingBudgetInMs(address, TOF_TIMING_BUDGET_MS) != 0)
    {
        return false;
    }
    if (VL53L1X_SetInterMeasurementInMs(address, TOF_INTERMEASUREMENT_MS) != 0)
    {
        return false;
    }
    if (VL53L1X_StartRanging(address) != 0)
    {
        return false;
    }
    return true;
}

uint8_t
tof_init (const uint8_t xshut_pins[TOF_SENSOR_COUNT])
{
    g_online_mask              = 0;
    g_diagnostic_reported_mask = 0;
    if (xshut_pins == NULL)
    {
        return 0;
    }

    for (int index = 0; index < TOF_SENSOR_COUNT; ++index)
    {
        g_sensor_xshut_pins[index] = xshut_pins[index];
        gpio_init(g_sensor_xshut_pins[index]);
        gpio_put(g_sensor_xshut_pins[index], 0);
        gpio_set_dir(g_sensor_xshut_pins[index], GPIO_OUT);
    }
    sleep_ms(100);

    bool b_platform_ready = false;
    for (int index = 0; index < TOF_SENSOR_COUNT; ++index)
    {
        printf("initialising tof sensor..!\n");

        gpio_put(g_sensor_xshut_pins[index], 1);
        sleep_ms(100);

        // Unlike raw i2c_init(), this also connects the library's I2C pointer.
        // It validates the first sensor while that sensor is at its default
        // address.
        if (!b_platform_ready)
        {
            if (VL53L1X_I2C_Init(TOF_DEFAULT_ADDR, TOF_I2C_PORT) != 0)
            {
                gpio_put(g_sensor_xshut_pins[index], 0);
                continue;
            }
            b_platform_ready = true;
        }

        if (!configure_sensor(g_sensor_addresses[index]))
        {
            // Take a failed device off the bus before starting the next one.
            gpio_put(g_sensor_xshut_pins[index], 0);
            continue;
        }
        printf("ToF sensor initialised 1!\n");
        printf("online_mask = 0x%02X\n", g_online_mask);

        g_online_mask |= (uint32_t) ((uint8_t) (1u << (uint32_t) (index)));
    }

    uint32_t now_ms   = to_ms_since_boot(get_absolute_time());
    g_reset_mask      = 0;
    g_recovery_stage  = TOF_RECOVERY_IDLE;
    g_recovery_sensor = -1;
    g_b_polled        = false;
    for (int index = 0; index < TOF_SENSOR_COUNT; ++index)
    {
        g_last_result_ms[index]  = now_ms;
        g_error_streak[index]    = 0;
        g_recoveries[index]      = 0;
        g_reset_since_ms[index]  = now_ms;
        g_next_attempt_ms[index] = now_ms + TOF_RETRY_MS;
        if (!(g_online_mask & (1u << (unsigned) index)))
        {
            // Failed at boot: its XSHUT is already low. Keep trying.
            g_reset_mask |= (uint8_t) (1u << (unsigned) index);
        }
    }
    return g_online_mask;
}

uint16_t
tof_recovery_count (tof_sensor_t sensor)
{
    return (unsigned) sensor < TOF_SENSOR_COUNT ? g_recoveries[sensor] : 0u;
}

/** @brief Take a sensor off the bus and queue it for recovery. */
static void
hold_in_reset (int sensor, uint32_t now_ms, uint32_t retry_after_ms)
{
    uint8_t bit = (uint8_t) (1u << (unsigned) sensor);
    gpio_put(g_sensor_xshut_pins[sensor], 0);
    g_online_mask &= (uint8_t) ~bit;
    g_reset_mask |= bit;
    g_reset_since_ms[sensor]  = now_ms;
    g_next_attempt_ms[sensor] = now_ms + retry_after_ms;
    g_error_streak[sensor]    = 0;
}

/** @brief A recovery attempt failed: back into reset and retry later. */
static void
recovery_failed (const char * p_stage, uint32_t now_ms)
{
    report_diagnostic(g_recovery_sensor, p_stage, -1, 0);
    hold_in_reset(g_recovery_sensor, now_ms, TOF_RETRY_MS);
    g_recovery_stage  = TOF_RECOVERY_IDLE;
    g_recovery_sensor = -1;
}

/** @brief Every other powered sensor answered recently at its own address. */
static bool
peers_proven_alive (int sensor, uint32_t now_ms)
{
    for (int index = 0; index < TOF_SENSOR_COUNT; ++index)
    {
        // A peer with any error since its last result may have reset to 0x29.
        if (index != sensor && (g_online_mask & (1u << (unsigned) index)) &&
            (g_error_streak[index] != 0 ||
             (uint32_t) (now_ms - g_last_result_ms[index]) >
                 TOF_PEERS_ALIVE_MS))
        {
            return false; // It may be sitting at 0x29 too: wait.
        }
    }
    return true;
}

/** @brief Detect dead sensors and advance at most one recovery per poll. */
static void
service_recovery (uint32_t now_ms)
{
    for (int index = 0; index < TOF_SENSOR_COUNT; ++index)
    {
        if ((g_online_mask & (1u << (unsigned) index)) &&
            (g_error_streak[index] >= TOF_ERROR_STREAK_LIMIT ||
             (uint32_t) (now_ms - g_last_result_ms[index]) > TOF_SILENT_MS))
        {
            report_diagnostic(index, "lost; resetting", 0, 0);
            hold_in_reset(index, now_ms, TOF_RESET_LOW_MS);
        }
    }

    if (g_recovery_stage == TOF_RECOVERY_IDLE)
    {
        for (int index = 0; index < TOF_SENSOR_COUNT; ++index)
        {
            if ((g_reset_mask & (1u << (unsigned) index)) &&
                (int32_t) (now_ms - g_next_attempt_ms[index]) >= 0 &&
                (uint32_t) (now_ms - g_reset_since_ms[index]) >=
                    TOF_RESET_LOW_MS &&
                peers_proven_alive(index, now_ms))
            {
                // Only this sensor can be at 0x29: the others are held low or
                // proven alive at their own addresses.
                gpio_put(g_sensor_xshut_pins[index], 1);
                g_recovery_sensor   = index;
                g_recovery_since_ms = now_ms;
                g_recovery_stage    = TOF_RECOVERY_BOOTING;
                return;
            }
        }
        return;
    }

    int     sensor  = g_recovery_sensor;
    uint8_t address = g_sensor_addresses[sensor];
    if (g_recovery_stage == TOF_RECOVERY_BOOTING)
    {
        if ((uint32_t) (now_ms - g_recovery_since_ms) < TOF_BOOT_MS)
        {
            return;
        }
        if (!peers_proven_alive(sensor, now_ms))
        {
            // A peer failed while this one booted: both may be at 0x29.
            // Never address the bus now; hold this one low and retry soon.
            hold_in_reset(sensor, now_ms, TOF_RESET_LOW_MS);
            g_recovery_stage  = TOF_RECOVERY_IDLE;
            g_recovery_sensor = -1;
            return;
        }
        // The vendor SensorInit waits forever for its first result; do the
        // same writes here and wait for that result across later polls.
        if (VL53L1X_SetI2CAddress(TOF_DEFAULT_ADDR,
                                  (uint8_t) (address << 1u)) != 0 ||
            VL53L1X_WriteMulti(address, TOF_CONFIG_FIRST_REG,
                               (uint8_t *) VL53L1X_DEFAULT_CONFIGURATION,
                               TOF_CONFIG_LENGTH) != 0 ||
            VL53L1X_StartRanging(address) != 0)
        {
            recovery_failed("recovery: no answer", now_ms);
            return;
        }
        g_recovery_since_ms = now_ms;
        g_recovery_stage    = TOF_RECOVERY_FIRST_RANGE;
        return;
    }

    uint8_t ready = 0;
    if (VL53L1X_CheckForDataReady(address, &ready) != 0)
    {
        recovery_failed("recovery: lost again", now_ms);
        return;
    }
    if (!ready)
    {
        if ((uint32_t) (now_ms - g_recovery_since_ms) > TOF_FIRST_RANGE_MS)
        {
            recovery_failed("recovery: no first range", now_ms);
        }
        return;
    }
    if (VL53L1X_ClearInterrupt(address) != 0 ||
        VL53L1X_StopRanging(address) != 0 ||
        VL53L1X_WrByte(address, VL53L1X_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND,
                       TOF_VHV_LOOP_BOUND_TWO) != 0 ||
        VL53L1X_WrByte(address, 0x0B, 0) != 0 ||
        VL53L1X_SetDistanceMode(address, TOF_DISTANCE_MODE_LONG) != 0 ||
        VL53L1X_SetTimingBudgetInMs(address, TOF_TIMING_BUDGET_MS) != 0 ||
        VL53L1X_SetInterMeasurementInMs(address, TOF_INTERMEASUREMENT_MS) !=
            0 ||
        VL53L1X_StartRanging(address) != 0)
    {
        recovery_failed("recovery: configure failed", now_ms);
        return;
    }
    uint8_t bit = (uint8_t) (1u << (unsigned) sensor);
    g_online_mask |= bit;
    g_reset_mask &= (uint8_t) ~bit;
    g_last_result_ms[sensor] = now_ms;
    g_error_streak[sensor]   = 0;
    if (g_recoveries[sensor] < UINT16_MAX)
    {
        g_recoveries[sensor]++;
    }
    const char * names[TOF_SENSOR_COUNT] = {"L", "F", "R"};
    printf("[TOF] %s recovered (#%u)\n", names[sensor],
           (unsigned) g_recoveries[sensor]);
    g_recovery_stage  = TOF_RECOVERY_IDLE;
    g_recovery_sensor = -1;
}

uint8_t
tof_online_mask (void)
{
    return g_online_mask;
}

void
tof_poll (tof_readings_t * p_readings)
{
    if (p_readings == NULL)
    {
        return;
    }
    memset(p_readings, 0, sizeof(*p_readings));

    // A long gap between polls (an SD write) is not the sensors' silence:
    // move every last-result time on by it, before any new result is read.
    uint32_t poll_ms = to_ms_since_boot(get_absolute_time());
    if (g_b_polled && (uint32_t) (poll_ms - g_last_poll_ms) > TOF_POLL_GAP_MS)
    {
        uint32_t gap = poll_ms - g_last_poll_ms;
        for (int index = 0; index < TOF_SENSOR_COUNT; ++index)
        {
            g_last_result_ms[index] += gap;
        }
    }
    g_last_poll_ms = poll_ms;
    g_b_polled     = true;

    for (int index = 0; index < TOF_SENSOR_COUNT; ++index)
    {
        const uint8_t bit = (uint8_t) (1u << (uint32_t) (index));
        if (((uint32_t) (g_online_mask) & (uint32_t) (bit)) == 0)
        {
            continue;
        }

        uint8_t data_ready = 0;

        int status =
            VL53L1X_CheckForDataReady(g_sensor_addresses[index], &data_ready);

        if (status != 0)
        {
            report_diagnostic(index, "ready-read failed", status, 0);
            g_error_streak[index]++;
            continue;
        }
        if (!data_ready)
        {
            continue;
        }

        VL53L1X_Result_t result;
        status = VL53L1X_GetResult(g_sensor_addresses[index], &result);
        if (status != 0)
        {
            report_diagnostic(index, "result-read failed", status, 0);
            g_error_streak[index]++;
            continue;
        }
        status = VL53L1X_ClearInterrupt(g_sensor_addresses[index]);
        if (status != 0)
        {
            report_diagnostic(index, "interrupt-clear failed", status, 0);
            g_error_streak[index]++;
            continue;
        }

        // Any completed result (even a rejected range) proves it is alive.
        g_error_streak[index]   = 0;
        g_last_result_ms[index] = to_ms_since_boot(get_absolute_time());
        p_readings->fresh_mask |= (uint32_t) (bit);
        p_readings->timestamp_ms[index] = to_ms_since_boot(get_absolute_time());
        uint16_t code = tof_result_code(result.status, result.distance);
        if (code == 0)
        {
            report_diagnostic(index, "range rejected", result.status,
                              result.distance);
        }
        if (code != 0)
        {
            p_readings->valid_mask |= (uint32_t) (bit);
            tof_distance_set(&p_readings->distance_bits, (tof_sensor_t) index,
                             code);
        }
    }
    service_recovery(to_ms_since_boot(get_absolute_time()));
}

uint16_t
tof_result_code (uint8_t range_status, uint16_t distance_mm)
{
    if (range_status == 0)
    {
        // Keep 1000 as an exact measured value. 1023 is a category, not 1023
        // mm.
        return distance_mm > TOF_MAX_DISTANCE_MM ? TOF_NO_TARGET_MM
                                                 : distance_mm;
    }
    // Weak signal/out-of-bounds and other warnings/errors do not prove
    // clearance.
    return 0;
}

uint16_t
tof_distance_get (uint32_t packed, tof_sensor_t sensor)
{
    unsigned shift = 10u * (unsigned) sensor;
    return (uint16_t) ((packed >> shift) & TOF_DISTANCE_MASK);
}

void
tof_distance_set (uint32_t * p_packed, tof_sensor_t sensor,
                  uint16_t distance_mm)
{
    unsigned shift = 10u * (unsigned) sensor;

    // Only pack ranges whose status has already been checked by
    // tof_result_code(). Preserve zero/unavailable; successful values beyond 1
    // m use 1023/no-target.

    uint32_t code =
        distance_mm <= TOF_MAX_DISTANCE_MM ? distance_mm : TOF_NO_TARGET_MM;

    // Clear this sensor's field, then insert its new value.
    *p_packed = (*p_packed & ~(TOF_DISTANCE_MASK << shift)) | (code << shift);
}

/* End of file. */
