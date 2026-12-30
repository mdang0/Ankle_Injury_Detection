// LOCK_ACTUATOR_H
#ifndef LOCK_ACTUATOR_H
#define LOCK_ACTUATOR_H

#include <stdlib.h>

typedef struct status_led *status_led_t;
typedef struct detector *detector_t;

status_led_t status_led_create(int gpio_pin);
void status_led_set(status_led_t led, bool on);
void status_led_destroy(status_led_t led);


#endif