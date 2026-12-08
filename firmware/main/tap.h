/* The tap test (parent spec 5.5) as a console command. */
#ifndef TAP_H
#define TAP_H

/* Stop the stroke pipeline, switch the IMU to tap mode, record TAP_SECONDS,
 * print every sample, reboot. Does not return. */
void tap_run(void);

#endif /* TAP_H */
