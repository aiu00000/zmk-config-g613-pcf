/* SPDX-License-Identifier: MIT
 * Caps Lock LED (host state) and low battery LED (short blink every 5 s).
 * Both light for half a second at power-on as a wiring check.
 */
#define DT_DRV_COMPAT kbdmod_status_leds

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>

#include <zmk/activity.h>
#include <zmk/battery.h>
#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>

#define HAS_CAPS DT_INST_NODE_HAS_PROP(0, caps_gpios)
#define HAS_LOW DT_INST_NODE_HAS_PROP(0, low_battery_gpios)

#if HAS_CAPS
#include <zmk/events/hid_indicators_changed.h>
#include <zmk/hid_indicators.h>
#endif

#define HID_CAPS_LOCK BIT(1)

static bool self_test_done;

#if HAS_CAPS
static const struct gpio_dt_spec caps_led = GPIO_DT_SPEC_INST_GET(0, caps_gpios);

static void caps_update(void) {
    /* Pins keep their level in deep sleep, so the LED must be off before it. */
    bool on = zmk_activity_get_state() != ZMK_ACTIVITY_SLEEP &&
              (zmk_hid_indicators_get_current_profile() & HID_CAPS_LOCK);
    gpio_pin_set_dt(&caps_led, on);
}
#endif

#if HAS_LOW
static const struct gpio_dt_spec low_led = GPIO_DT_SPEC_INST_GET(0, low_battery_gpios);
static bool low_lit;
#endif

static void led_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(led_work, led_work_handler);

static void led_work_handler(struct k_work *work) {
    if (!self_test_done) {
        self_test_done = true;
#if HAS_CAPS
        caps_update();
#endif
#if HAS_LOW
        gpio_pin_set_dt(&low_led, 0);
        /* Leave time for the first battery reading. */
        k_work_schedule(&led_work, K_SECONDS(10));
#endif
        return;
    }
#if HAS_LOW
    bool active = zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE;
    bool low = zmk_battery_state_of_charge() <= DT_INST_PROP(0, low_battery_percent);

    low_lit = active && low && !low_lit;
    gpio_pin_set_dt(&low_led, low_lit);
    if (low_lit) {
        k_work_schedule(&led_work, K_MSEC(50));
    } else if (active) {
        k_work_schedule(&led_work, low ? K_SECONDS(5) : K_SECONDS(60));
    }
#endif
}

static int status_leds_listener(const zmk_event_t *eh) {
    const struct zmk_activity_state_changed *activity = as_zmk_activity_state_changed(eh);
    const bool sleeping = activity != NULL && activity->state == ZMK_ACTIVITY_SLEEP;

#if HAS_LOW
    if (sleeping) {
        k_work_cancel_delayable(&led_work);
        low_lit = false;
        gpio_pin_set_dt(&low_led, 0);
    } else if (activity != NULL && activity->state == ZMK_ACTIVITY_ACTIVE && self_test_done) {
        k_work_schedule(&led_work, K_SECONDS(1));
    }
#endif
#if HAS_CAPS
    if (self_test_done || sleeping) {
        caps_update();
    }
#endif
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(kbdmod_status_leds, status_leds_listener);
ZMK_SUBSCRIPTION(kbdmod_status_leds, zmk_activity_state_changed);
#if HAS_CAPS
ZMK_SUBSCRIPTION(kbdmod_status_leds, zmk_hid_indicators_changed);
#endif

static int status_leds_init(void) {
#if HAS_CAPS
    gpio_pin_configure_dt(&caps_led, GPIO_OUTPUT_ACTIVE);
#endif
#if HAS_LOW
    gpio_pin_configure_dt(&low_led, GPIO_OUTPUT_ACTIVE);
#endif
    k_work_schedule(&led_work, K_MSEC(500));
    return 0;
}

SYS_INIT(status_leds_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
