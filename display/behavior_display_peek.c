/*
 * Display on demand: with CONFIG_ZMK_DISPLAY_BLANK_ON_IDLE=n the stock code
 * never blanks the display, so this file owns it instead:
 *   - at boot the screen stays on for CONFIG_ZMK_DISPLAY_PEEK_MS, then blanks;
 *   - &disp_peek turns it on for CONFIG_ZMK_DISPLAY_PEEK_MS (a new press
 *     restarts the countdown).
 * While blanked, the SSD1306 is in sleep mode and the 10 ms LVGL tick timer
 * is stopped, same as ZMK's own idle blanking.
 *
 * Reuses two non-static symbols of ZMK v0.3 app/src/display/main.c
 * (display_timer, unblank_display_cb); re-check them on a ZMK upgrade.
 */

#define DT_DRV_COMPAT zmk_behavior_display_peek

#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/display.h>
#include <zephyr/logging/log.h>

#include <drivers/behavior.h>
#include <zmk/behavior.h>
#include <zmk/display.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

#define PEEK_MODE !IS_ENABLED(CONFIG_ZMK_DISPLAY_BLANK_ON_IDLE)

#if PEEK_MODE

extern struct k_timer display_timer;
void unblank_display_cb(struct k_work *work);

static const struct device *display = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));

static void blank_cb(struct k_work *work) {
    if (!zmk_display_is_initialized()) {
        return;
    }
    k_timer_stop(&display_timer);
    display_blanking_on(display);
}

static void unblank_cb(struct k_work *work) {
    if (!zmk_display_is_initialized()) {
        return;
    }
    unblank_display_cb(work);
}

static K_WORK_DELAYABLE_DEFINE(blank_work, blank_cb);
static K_WORK_DEFINE(unblank_work, unblank_cb);

static void display_peek(void) {
    struct k_work_q *q = zmk_display_work_q();

    k_work_submit_to_queue(q, &unblank_work);
    k_work_reschedule_for_queue(q, &blank_work, K_MSEC(CONFIG_ZMK_DISPLAY_PEEK_MS));
}

/* ZMK turns the display on when it initializes; blank it after the peek time */
static int display_peek_boot(void) {
    k_work_schedule_for_queue(zmk_display_work_q(), &blank_work,
                              K_MSEC(CONFIG_ZMK_DISPLAY_PEEK_MS));
    return 0;
}

SYS_INIT(display_peek_boot, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

#else

static void display_peek(void) {}

#endif /* PEEK_MODE */

static int on_keymap_binding_pressed(struct zmk_behavior_binding *binding,
                                     struct zmk_behavior_binding_event event) {
    display_peek();
    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_keymap_binding_released(struct zmk_behavior_binding *binding,
                                      struct zmk_behavior_binding_event event) {
    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api behavior_display_peek_driver_api = {
    .binding_pressed = on_keymap_binding_pressed,
    .binding_released = on_keymap_binding_released,
#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
    .get_parameter_metadata = zmk_behavior_get_empty_param_metadata,
#endif
};

#define DISP_PEEK_INST(n)                                                                          \
    BEHAVIOR_DT_INST_DEFINE(n, NULL, NULL, NULL, NULL, POST_KERNEL,                                \
                            CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                                   \
                            &behavior_display_peek_driver_api);

DT_INST_FOREACH_STATUS_OKAY(DISP_PEEK_INST)

#endif /* DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT) */
