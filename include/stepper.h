#ifndef STEPPER_H
#define STEPPER_H

#include <stdint.h>
#include <stdbool.h>

/* Low-level control of the 8 A4988-driven steppers (motor index 0..NUM_MOTORS-1). */

void stepper_init(void);
void stepper_enable_all(bool enable);          /* true = motors energised */
void stepper_update(void);                     /* call as often as possible if polling-based */

void stepper_set_speed(int motor, float steps_per_s);
void stepper_set_accel(int motor, float steps_per_s2);
void stepper_move_to(int motor, long target_steps);   /* absolute, non-blocking */
void stepper_move_by(int motor, long delta_steps);    /* relative, non-blocking */
bool stepper_is_running(int motor);
bool stepper_all_idle(void);

bool stepper_is_present(int motor);            /* false if this motor has no pins configured */
long stepper_get_position(int motor);          /* current step count */
void stepper_set_zero(int motor);              /* declare current position as 0 */
void stepper_set_position(int motor, long steps); /* declare current position as 'steps'; also stops the motor at once */
void stepper_stop_all(void);                   /* emergency stop */

#endif
