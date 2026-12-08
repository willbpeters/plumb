/* The tap test (parent spec 5.5): is the grip mount rigid?
 *
 * Strike the putter head, record the ringdown at the grip, and let the host
 * (analysis/tools/tap_test.py) take its spectrum. A resonance above ~500 Hz
 * means rigid; below ~200 Hz means compliant, and the collet escalation.
 *
 * WHY A SEPARATE MODE. The stroke configuration cannot see it: 906.9 Hz has
 * its Nyquist limit at 453 Hz, below the 500 Hz the spec asks about, and the
 * gyro low-pass sits at ~24 Hz. Tap mode runs the IMU at 1793.6 Hz nominal
 * (Nyquist ~900 Hz) with both filters off.
 *
 * WHY ACCELEROMETER ONLY, WITHOUT THE LOCK. The locked read the stroke path
 * uses costs ~700 us (STATUSINT, then 17 bytes) against a ~550 us period. Up
 * to AZ_H is 11 bytes, ~400 us. Without the lock a read could straddle an
 * update, so every sample records whether the next DRDY edge came before its
 * read ended (`late`), and the sensor's counter is kept so the host can count
 * loss and duplicates rather than trust that there were none.
 *
 * WHY RECORD-THEN-PRINT. Nothing runs beside the capture: no rendering, no
 * touch, no UART traffic. The stroke pipeline is stopped and its 157 KB is the
 * capture buffer. Then the board resets, because the product configuration is
 * only ever the one qmi8658_init() writes at boot.
 */

#include "tap.h"

#include "acq/acq.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "gate.h"
#include "stroke.h"
#include "uart_io.h"

#define TAP_SAMPLES 7300u /* ~4.0 s at this unit's ~1814 Hz */
#define TAP_NOMINAL_HZ 1793.6

void tap_run(void)
{
    gate_arm(); /* no rendering, no touch reads on the shared bus */
    stroke_release();

    uint32_t capacity = TAP_SAMPLES;
    const size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    if (largest / sizeof(acq_tap_sample) < capacity) {
        capacity = (uint32_t)(largest / sizeof(acq_tap_sample));
    }
    acq_tap_sample *buf = heap_caps_malloc(capacity * sizeof(acq_tap_sample),
                                           MALLOC_CAP_INTERNAL);
    if (buf == NULL) {
        uart_io_printf("# tap: FAILED -- no memory (largest block %u B); rebooting\n",
                       (unsigned)largest);
        uart_io_flush();
        esp_restart();
    }

    uart_io_printf("# tap: recording %lu samples (~%.1f s) -- strike the putter head now\n",
                   (unsigned long)capacity, capacity / TAP_NOMINAL_HZ);
    uart_io_flush();

    acq_tap_stats st;
    acq_tap_capture(buf, capacity, &st);

    uart_io_printf("# tap: begin n=%lu read_errors=%lu drdy_timeouts=%lu read_us_max=%lu "
                   "mode=%s odr_nominal_hz=%.1f accel_fs_g=16 lpf=off\n",
                   (unsigned long)st.stored, (unsigned long)st.read_errors,
                   (unsigned long)st.drdy_timeouts, (unsigned long)st.read_us_max,
                   esp_err_to_name(st.mode_result), TAP_NOMINAL_HZ);
    uart_io_printf("# tap: columns timestamp,edge_us,ax,ay,az,edges,late\n");
    for (uint32_t i = 0; i < st.stored; i++) {
        const acq_tap_sample *s = &buf[i];
        uart_io_printf("%lu,%lu,%d,%d,%d,%u,%u\n", (unsigned long)s->timestamp,
                       (unsigned long)s->edge_us, s->accel[0], s->accel[1],
                       s->accel[2], s->edges, s->late);
    }
    uart_io_printf("# tap: end n=%lu; rebooting to the stroke configuration\n",
                   (unsigned long)st.stored);
    uart_io_flush();
    esp_restart();
}
