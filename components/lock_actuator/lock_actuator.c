// LOCK_ACTUATOR.C

#include "lock_actuator.h"
#include "driver/gpio.h"
#include <stdlib.h>

struct status_led {
    gpio_num_t pin;
};


status_led_t status_led_create(int gpio_pin) {
    if (!GPIO_IS_VALID_OUTPUT_GPIO(gpio_pin)) return NULL;

    struct status_led *led = malloc(sizeof(struct status_led)); 
    if (led == NULL) return NULL;

    led->pin = (gpio_num_t)gpio_pin;
    gpio_reset_pin(led->pin);
    gpio_set_direction(led->pin, GPIO_MODE_OUTPUT);
    gpio_set_level(led->pin, 0);

    return led;
}

void status_led_set(status_led_t led, bool on){
    if (led) {
        gpio_set_level(led->pin, on ? 1 : 0);
    }
}

void status_led_destroy(status_led_t led) {
    if (led == NULL) return;
    gpio_set_level(led->pin, 0);
    free(led);
}