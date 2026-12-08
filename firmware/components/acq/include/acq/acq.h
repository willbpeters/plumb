/* The acquisition task: core 0, highest application priority, woken by the
 * IMU's data-ready edge (parent spec 6.2 as amended, invariant 8). */
#ifndef ACQ_ACQ_H
#define ACQ_ACQ_H

#include <stdint.h>

#include "acq/ring.h"
#include "esp_err.h"

typedef struct {
    uint32_t reads;          /* records pushed or refused */
    uint32_t read_errors;    /* I2C errors; no record */
    uint32_t not_available;  /* woken, but STATUSINT never showed Avail; no record */
    uint32_t unlocked;       /* Avail seen before Locked: waited Data_Lock_Delay */
    uint32_t missed_edges;   /* DRDY edges beyond one per read: the task fell behind */
    uint32_t drdy_timeouts;  /* 100 ms with no edge at all */
} acq_counters;

/* Start the task pinned to core 0 and wait for the IMU to configure. Must be
 * called after board_i2c_init(). */
esp_err_t acq_start(void);

/* The ring the task fills. The app task is its only reader. */
acq_ring *acq_ring_handle(void);

void acq_counters_get(acq_counters *out);

/* ---- Tap test (parent spec 5.5) -------------------------------------------
 *
 * One-way: the acquisition task leaves the stroke configuration for
 * qmi8658_enter_tap_mode() and never returns to it, and the ring stops
 * filling. The caller reboots afterwards. */

typedef struct {
    uint32_t timestamp; /* the sensor's 24-bit sample counter */
    uint32_t edge_us;   /* esp_timer at the DRDY edge */
    int16_t accel[3];   /* raw counts, +-16 g */
    uint8_t edges;      /* DRDY edges since the previous read: 1 unless behind */
    uint8_t late;       /* 1: the next edge came before this read ended, so
                         * the registers may have changed under it */
} acq_tap_sample;

typedef struct {
    esp_err_t mode_result;  /* qmi8658_enter_tap_mode() */
    uint32_t stored;
    uint32_t read_errors;
    uint32_t drdy_timeouts;
    uint32_t read_us_max;   /* edge to the end of the read */
} acq_tap_stats;

/* Switch the IMU to tap mode, fill `out` with `capacity` reads, return. Blocks
 * the caller (not the acquisition task) for capacity / ODR seconds plus the
 * gyro turn-on. Call from a task other than the acquisition task. */
void acq_tap_capture(acq_tap_sample *out, uint32_t capacity, acq_tap_stats *stats);

#endif /* ACQ_ACQ_H */
