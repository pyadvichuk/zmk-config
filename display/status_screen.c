/*
 * Stock ZMK status screen layout, except the right edge shows both halves'
 * batteries on two lines ("L 97%" over "R 64%"), left-aligned at a fixed x
 * (BATTERY_X) so the L and R line up. The right half's level arrives over the split
 * link and reads "R --" until the first report.
 */

#include <stdio.h>
#include <zephyr/kernel.h>

#include <zmk/battery.h>
#include <zmk/display.h>
#include <zmk/display/status_screen.h>
#include <zmk/display/widgets/layer_status.h>
#include <zmk/display/widgets/output_status.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/usb.h>

static struct zmk_widget_output_status output_status_widget;
static struct zmk_widget_layer_status layer_status_widget;
/* Pixels from the left edge of the 128px-wide panel; "R 100%" is ~42px wide */
#define BATTERY_X 84
#define CHARGE_X (BATTERY_X - 13)

static lv_obj_t *battery_label;
static lv_obj_t *charge_label;

struct battery_levels {
    uint8_t central;
    uint8_t peripheral;
    bool peripheral_known;
    bool usb_present;
};

/* Peripheral reports are events, not a queryable value, so keep the last one */
static uint8_t last_peripheral_level;
static bool peripheral_reported;

static void battery_levels_update_cb(struct battery_levels state) {
    if (battery_label == NULL || charge_label == NULL) {
        return;
    }

    char text[24];
    char right[6] = "--";
    if (state.peripheral_known) {
        snprintf(right, sizeof(right), "%u%%", state.peripheral);
    }
    snprintf(text, sizeof(text), "L %u%%\nR %s", state.central, right);
    lv_label_set_text(battery_label, text);
    lv_label_set_text(charge_label, state.usb_present ? LV_SYMBOL_CHARGE : "");
}

static struct battery_levels battery_levels_get_state(const zmk_event_t *eh) {
    const struct zmk_peripheral_battery_state_changed *pev =
        eh != NULL ? as_zmk_peripheral_battery_state_changed(eh) : NULL;
    if (pev != NULL && pev->source == 0) {
        last_peripheral_level = pev->state_of_charge;
        peripheral_reported = true;
    }

    return (struct battery_levels){
        .central = zmk_battery_state_of_charge(),
        .peripheral = last_peripheral_level,
        .peripheral_known = peripheral_reported,
        .usb_present = zmk_usb_is_powered(),
    };
}

ZMK_DISPLAY_WIDGET_LISTENER(battery_levels, struct battery_levels, battery_levels_update_cb,
                            battery_levels_get_state)

ZMK_SUBSCRIPTION(battery_levels, zmk_battery_state_changed);
ZMK_SUBSCRIPTION(battery_levels, zmk_peripheral_battery_state_changed);
ZMK_SUBSCRIPTION(battery_levels, zmk_usb_conn_state_changed);

lv_obj_t *zmk_display_status_screen() {
    lv_obj_t *screen = lv_obj_create(NULL);

    zmk_widget_output_status_init(&output_status_widget, screen);
    lv_obj_align(zmk_widget_output_status_obj(&output_status_widget), LV_ALIGN_TOP_LEFT, 0, 0);

    /* Two 15px lines of Montserrat 12 fill the 32px-high panel */
    battery_label = lv_label_create(screen);
    lv_obj_set_style_text_font(battery_label, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_line_space(battery_label, 0, LV_PART_MAIN);
    lv_obj_align(battery_label, LV_ALIGN_LEFT_MID, BATTERY_X, 0);

    charge_label = lv_label_create(screen);
    lv_obj_set_style_text_font(charge_label, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_label_set_text(charge_label, "");
    lv_obj_align(charge_label, LV_ALIGN_LEFT_MID, CHARGE_X, 0);
    battery_levels_init();

    zmk_widget_layer_status_init(&layer_status_widget, screen);
    lv_obj_set_style_text_font(zmk_widget_layer_status_obj(&layer_status_widget),
                               lv_theme_get_font_small(screen), LV_PART_MAIN);
    lv_obj_align(zmk_widget_layer_status_obj(&layer_status_widget), LV_ALIGN_BOTTOM_LEFT, 0, 0);

    return screen;
}
