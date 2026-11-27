/*
 * ToF runtime recovery (sensor Pico): a VL53L1X that browns out falls back to
 * address 0x29 and stops answering at its assigned one. tof_poll() must spot
 * it, hold it in reset, bring it back alone on the bus and re-address it,
 * without ever putting two devices on one address or stalling the loop.
 *
 * gcc -std=c11 -Itests/tof_stubs -Ifirmware/sensor_pico/include
 *     -Ifirmware/sensor_pico/lib/vl53l1x/public/include
 *     tests/test_tof_recovery.c firmware/sensor_pico/src/tof.c
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "VL53L1X_api.h"
#include "pico/stdlib.h"
#include "sensor_config.h"
#include "tof.h"

i2c_inst_t test_tof_i2c;

/* ---- Simulated bus with three sensors ---- */
static uint32_t now;
static const unsigned pins[3] = {TOF_LEFT_XSHUT_PIN, TOF_FRONT_XSHUT_PIN, TOF_RIGHT_XSHUT_PIN};
typedef struct {
    bool powered, ranging, broken, mute;
    uint8_t addr;
    uint32_t next_ready;
} dev_t;
static dev_t devs[3];
static unsigned collisions, xshut_rises[3], ops_this_poll, max_ops_per_poll;

const uint8_t VL53L1X_DEFAULT_CONFIGURATION[91] = {0x00, 0x01};

absolute_time_t get_absolute_time(void) { return now; }
uint32_t to_ms_since_boot(absolute_time_t t) { return t; }
void sleep_ms(uint32_t ms) { now += ms; }
void gpio_init(unsigned pin) { (void)pin; }
void gpio_set_dir(unsigned pin, bool out) { (void)pin; (void)out; }
void gpio_set_function(unsigned pin, unsigned function) { (void)pin; (void)function; }
void gpio_pull_up(unsigned pin) { (void)pin; }
void gpio_put(unsigned pin, bool value)
{
    for (int i = 0; i < 3; ++i) {
        if (pins[i] != pin) continue;
        if (!value) { devs[i].powered = devs[i].ranging = false; devs[i].addr = 0x29; }
        else if (!devs[i].powered) { devs[i].powered = true; devs[i].addr = 0x29; xshut_rises[i]++; }
    }
}
/* The one device answering at an address, or NULL (NACK). */
static dev_t *at(uint16_t addr)
{
    ops_this_poll++;
    dev_t *found = NULL; unsigned n = 0;
    for (int i = 0; i < 3; ++i)
        if (devs[i].powered && !devs[i].broken && devs[i].addr == addr) { found = &devs[i]; n++; }
    if (n > 1) collisions++;
    return found;
}

VL53L1X_Status_t VL53L1X_I2C_Init(uint16_t addr, i2c_inst_t *port) { (void)port; return at(addr) ? 0 : -1; }
VL53L1X_Status_t VL53L1X_SetI2CAddress(uint16_t dev, uint8_t new_address)
{
    dev_t *d = at(dev); if (!d) return -1; d->addr = (uint8_t)(new_address >> 1); return 0;
}
VL53L1X_Status_t VL53L1X_SensorInit(uint16_t dev) { return at(dev) ? 0 : -1; }
VL53L1X_Status_t VL53L1X_WriteMulti(uint16_t addr, uint16_t reg, uint8_t *data, uint32_t count)
{
    assert(reg == 0x2D && count == 91 && data == VL53L1X_DEFAULT_CONFIGURATION);
    return at(addr) ? 0 : -1;
}
VL53L1X_Status_t VL53L1X_WrByte(uint16_t addr, uint16_t index, uint8_t data) { (void)index; (void)data; return at(addr) ? 0 : -1; }
VL53L1X_Status_t VL53L1X_SetDistanceMode(uint16_t dev, uint16_t mode) { (void)mode; return at(dev) ? 0 : -1; }
VL53L1X_Status_t VL53L1X_SetTimingBudgetInMs(uint16_t dev, uint16_t ms) { (void)ms; return at(dev) ? 0 : -1; }
VL53L1X_Status_t VL53L1X_SetInterMeasurementInMs(uint16_t dev, uint32_t ms) { (void)ms; return at(dev) ? 0 : -1; }
VL53L1X_Status_t VL53L1X_StartRanging(uint16_t dev)
{
    dev_t *d = at(dev); if (!d) return -1; d->ranging = true; d->next_ready = now + 60; return 0;
}
VL53L1X_Status_t VL53L1X_StopRanging(uint16_t dev) { dev_t *d = at(dev); if (!d) return -1; d->ranging = false; return 0; }
VL53L1X_Status_t VL53L1X_CheckForDataReady(uint16_t dev, uint8_t *ready)
{
    dev_t *d = at(dev); if (!d) return -1;
    *ready = d->ranging && !d->mute && now >= d->next_ready; return 0;
}
VL53L1X_Status_t VL53L1X_GetResult(uint16_t dev, VL53L1X_Result_t *result)
{
    if (!at(dev)) return -1;
    memset(result, 0, sizeof(*result)); result->status = 0; result->distance = 500; return 0;
}
VL53L1X_Status_t VL53L1X_ClearInterrupt(uint16_t dev) { dev_t *d = at(dev); if (!d) return -1; d->next_ready = now + 60; return 0; }

/* ---- Helpers ---- */
static uint8_t fresh_seen;
static void poll_for(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += 10) {
        now += 10; ops_this_poll = 0;
        tof_readings_t r; tof_poll(&r); fresh_seen |= r.fresh_mask;
        if (ops_this_poll > max_ops_per_poll) max_ops_per_poll = ops_this_poll;
        if (collisions) fprintf(stderr, "COLLISION at t=%u addr? L(%d,%02x) F(%d,%02x) R(%d,%02x)\n", (unsigned)now, devs[0].powered, devs[0].addr, devs[1].powered, devs[1].addr, devs[2].powered, devs[2].addr);
        assert(collisions == 0);
    }
}
static uint8_t pin_bytes[3];
static const uint8_t *pins_as_u8(void) { for (int i = 0; i < 3; ++i) pin_bytes[i] = (uint8_t)pins[i]; return pin_bytes; }
static void boot(bool front_present)
{
    memset(devs, 0, sizeof(devs)); memset(xshut_rises, 0, sizeof(xshut_rises));
    collisions = max_ops_per_poll = 0; now = 100000;
    devs[1].broken = !front_present;
    uint8_t online = tof_init(pins_as_u8());
    (void)online;
}
static void brown_out(int i) { devs[i].addr = 0x29; devs[i].ranging = false; } /* Still powered: XSHUT high. */
static bool ranging_at_own_address(int i) { static const uint8_t a[3] = {0x30, 0x31, 0x32}; return devs[i].powered && devs[i].ranging && devs[i].addr == a[i]; }

/* ---- Tests ---- */
static void healthy_sensors_are_left_alone(void)
{
    boot(true); assert(tof_online_mask() == 7);
    fresh_seen = 0; poll_for(5000);
    assert(fresh_seen == 7 && tof_online_mask() == 7);
    for (int i = 0; i < 3; ++i) assert(tof_recovery_count((tof_sensor_t)i) == 0 && xshut_rises[i] == 1);
}
static void browned_out_sensor_is_readdressed_and_ranges_again(void)
{
    boot(true); poll_for(1000);
    brown_out(0);
    poll_for(60); assert(!(tof_online_mask() & 1)); /* Three NACKs: off the bus. */
    poll_for(500);
    assert(tof_online_mask() == 7 && tof_recovery_count(TOF_LEFT) == 1 && ranging_at_own_address(0));
    fresh_seen = 0; poll_for(500); assert(fresh_seen == 7);
    assert(tof_recovery_count(TOF_FRONT) == 0 && tof_recovery_count(TOF_RIGHT) == 0);
    /* Never more than a handful of bus operations in one poll: no long stall. */
    assert(max_ops_per_poll <= 12);
}
static void left_and_right_failing_together_come_back_one_at_a_time(void)
{
    boot(true); poll_for(1000);
    brown_out(0); brown_out(2);            /* Both now answer at 0x29. */
    poll_for(1500);                        /* A collision would fail poll_for(). */
    assert(tof_online_mask() == 7 && ranging_at_own_address(0) && ranging_at_own_address(2));
    assert(tof_recovery_count(TOF_LEFT) == 1 && tof_recovery_count(TOF_RIGHT) == 1);
}
static void staggered_failures_never_share_an_address(void)
{
    for (uint32_t lag = 0; lag <= 400; lag += 20) {
        boot(true); poll_for(1000);
        brown_out(0); poll_for(lag); brown_out(2);
        poll_for(2500);
        assert(tof_online_mask() == 7 && ranging_at_own_address(0) && ranging_at_own_address(2));
    }
}
static void silent_but_answering_sensor_is_also_recovered(void)
{
    boot(true); poll_for(1000);
    devs[1].mute = true;                   /* Answers, never finishes a range. */
    poll_for(350); assert(tof_online_mask() == 7);
    poll_for(100); assert(!(tof_online_mask() & 2));
    devs[1].mute = false; poll_for(500);
    assert(tof_online_mask() == 7 && tof_recovery_count(TOF_FRONT) == 1);
}
static void dead_sensor_is_retried_about_once_a_second_without_hurting_others(void)
{
    boot(true); poll_for(1000);
    devs[2].broken = true; poll_for(100);
    assert(!(tof_online_mask() & 4));
    unsigned rises = xshut_rises[2];
    fresh_seen = 0; poll_for(10000);
    assert(!(tof_online_mask() & 4) && tof_recovery_count(TOF_RIGHT) == 0);
    assert(xshut_rises[2] - rises >= 8 && xshut_rises[2] - rises <= 11);
    assert((fresh_seen & 3) == 3 && (tof_online_mask() & 3) == 3);
    devs[2].broken = false; poll_for(1500);   /* Plugged back in. */
    assert(tof_online_mask() == 7 && tof_recovery_count(TOF_RIGHT) == 1);
}
static void sensor_missing_at_boot_is_brought_up_later(void)
{
    boot(false); assert(tof_online_mask() == 5);
    poll_for(3000); assert(tof_online_mask() == 5);
    devs[1].broken = false; poll_for(1500);
    assert(tof_online_mask() == 7 && ranging_at_own_address(1));
}
static void long_gap_between_polls_is_not_silence(void)
{
    boot(true); poll_for(1000);
    now += 2000;                           /* An SD-card write blocked the loop. */
    poll_for(20);
    assert(tof_online_mask() == 7);
    for (int i = 0; i < 3; ++i) assert(tof_recovery_count((tof_sensor_t)i) == 0);
}
static void no_first_range_after_reconfigure_retries(void)
{
    boot(true); poll_for(1000);
    brown_out(0); devs[0].mute = true;     /* Re-addressed but never ranges. */
    poll_for(800); assert(!(tof_online_mask() & 1));
    unsigned rises = xshut_rises[0];
    poll_for(1200); assert(xshut_rises[0] > rises); /* Tried again. */
    devs[0].mute = false; poll_for(1500);
    assert(tof_online_mask() == 7 && tof_recovery_count(TOF_LEFT) == 1);
}

int main(void)
{
    healthy_sensors_are_left_alone();
    browned_out_sensor_is_readdressed_and_ranges_again();
    left_and_right_failing_together_come_back_one_at_a_time();
    staggered_failures_never_share_an_address();
    silent_but_answering_sensor_is_also_recovered();
    dead_sensor_is_retried_about_once_a_second_without_hurting_others();
    sensor_missing_at_boot_is_brought_up_later();
    long_gap_between_polls_is_not_silence();
    no_first_range_after_reconfigure_retries();
    puts("ToF recovery tests passed");
    return 0;
}
