/* Host stubs for tof.c recovery tests (tests/test_tof_recovery.c). */
#ifndef TEST_TOF_I2C_H
#define TEST_TOF_I2C_H
typedef struct { int unused; } i2c_inst_t;
extern i2c_inst_t test_tof_i2c;
#define i2c0 (&test_tof_i2c)
#endif
