/* Host stubs for tof.c recovery tests (tests/test_tof_recovery.c). */
#ifndef TEST_TOF_STDLIB_H
#define TEST_TOF_STDLIB_H
#include <stdbool.h>
#include <stdint.h>
#define PICO_DEFAULT_I2C_SDA_PIN 4
#define PICO_DEFAULT_I2C_SCL_PIN 5
#define GPIO_OUT 1
#define GPIO_FUNC_I2C 3u
typedef uint32_t absolute_time_t;
absolute_time_t get_absolute_time(void);
uint32_t to_ms_since_boot(absolute_time_t t);
void sleep_ms(uint32_t ms);
void gpio_init(unsigned pin);
void gpio_put(unsigned pin, bool value);
void gpio_set_dir(unsigned pin, bool out);
void gpio_set_function(unsigned pin, unsigned function);
void gpio_pull_up(unsigned pin);
#endif
