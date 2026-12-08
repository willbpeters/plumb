/* QMI8658 IMU in SyncSample mode, paced by DRDY on INT2.
 *
 * Configuration is the stroke configuration proven by bringup-arduino/
 * imu_stream: 896.8 Hz nominal (906.86 Hz measured on this unit), +-16 g,
 * +-256 dps, gyro low-pass on, FIFO bypassed. What is new is the pacing:
 * the part's own data-ready line, and the lock that makes a slow I2C read
 * safe (datasheet rev A 6.1, 6.3, 13.2). */
#ifndef BOARD_QMI8658_H
#define BOARD_QMI8658_H

#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

/* The full-scale ranges qmi8658_init() configures (CTRL2, CTRL3), for
 * anything that has to record them -- the corpus log's session header. */
#define QMI8658_GYRO_DPS 256u
#define QMI8658_ACCEL_G 16u

#define QMI8658_STATUSINT_AVAIL 0x01u
#define QMI8658_STATUSINT_LOCKED 0x02u

typedef struct {
    uint32_t timestamp; /* 24-bit sample counter */
    int16_t accel[3];
    int16_t gyro[3];
    uint8_t statusint;  /* STATUSINT when Avail was first seen */
    uint8_t polls;      /* STATUSINT reads it took */
    uint32_t status_done_us; /* esp_timer when the STATUSINT read that saw Avail ended */
} qmi8658_sample;

/* Reset, verify and configure the part, leaving DRDY pulsing on INT2. */
esp_err_t qmi8658_init(i2c_master_bus_handle_t bus);

/* One locked read (13.2.3): STATUSINT starts the lock, the burst through GZ_H
 * releases it. ESP_ERR_NOT_FOUND if Avail never came up. */
esp_err_t qmi8658_read_locked(qmi8658_sample *out);

/* Tap test only (parent spec 5.5): 1793.6 Hz nominal, both low-pass filters
 * off, SyncSample off. There is no way back but a reset, so the product
 * configuration is only ever the one qmi8658_init() writes. */
esp_err_t qmi8658_enter_tap_mode(void);

/* Tap mode's read: TIMESTAMP through AZ_H, 11 bytes, no lock. The gyro runs
 * (6DOF at one common ODR is the documented configuration) but is not read:
 * its 6 more bytes do not fit in the period. */
esp_err_t qmi8658_read_tap(uint32_t *timestamp, int16_t accel[3]);

/* The init stage reached: on failure, the stage that failed. */
int qmi8658_init_step(void);

/* The last STATUSINT read during a CTRL9 handshake, -1 if none. */
int qmi8658_ctrl9_status(void);

/* How long the last CTRL9 handshake took, in us; -1 if none ran. */
int32_t qmi8658_ctrl9_us(void);

#endif /* BOARD_QMI8658_H */
