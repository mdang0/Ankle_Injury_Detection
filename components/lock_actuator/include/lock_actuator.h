// LOCK_ACTUATOR_H
#ifndef LOCK_ACTUATOR_H
#define LOCK_ACTUATOR_H

#include <stdlib.h>

typedef struct status_led *status_led_t;
typedef struct lock_actuator *lock_actuator_t;

typedef enum {
    LOCK_STATE_IDLE = 0,
    LOCK_STATE_PULL_IN ,
    LOCK_STATE_HOLD,
    LOCK_STATE_COOLDOWN
} lock_state_t;

typedef struct {
    int gpio_pin;
    uint32_t pull_in_ms;
    uint32_t max_hold_ms;
    uint32_t cooldown_ms;
    uint8_t hold_duty_percent;
} lock_actuator_config_t;

status_led_t status_led_create(int gpio_pin);
void status_led_set(status_led_t led, bool on);
void status_led_destroy(status_led_t led);

lock_actuator_t lock_actuator_create(const lock_actuator_config_t *cfg); //init GPIO + LEDC driver for solenoid
void lock_actuator_destroy(lock_actuator_t actuator);
bool lock_actuator_engage(lock_actuator_t actuator); //returns false if locked or in cooldown
void lock_actuator_release(lock_actuator_t actuator);
void lock_actuator_update(lock_actuator_t actuator); // call once per control loop tick
bool lock_actuator_is_locked(lock_actuator_t actuator); //return true when pawl actively engaged
lock_state_t lock_actuator_get_state(lock_actuator_t actuator);

#endif