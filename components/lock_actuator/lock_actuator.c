// LOCK_ACTUATOR.C

#include "lock_actuator.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <stdlib.h>

struct status_led {
    gpio_num_t pin;
};

#define SOL_PWM_FREQ_HZ     20000 // 20 kHz is above human hearing and doesn't whine during PWM hold
#define SOL_PWM_RES         LEDC_TIMER_10_BIT
#define SOL_PWM_MAX_DUTY    ((1<<10) - 1) //1023
#define SOL_LEDC_TIMER      LEDC_TIMER_0
f
#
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