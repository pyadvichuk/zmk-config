/*
 * Boot-time SDA/SCL wiring detection for one I2C device.
 *
 * Probes the device with the bus's normal pinctrl state. If it does not
 * acknowledge, the bus is suspended, its default/sleep pinctrl states are
 * replaced with alternatives that swap SDA and SCL, and the probe is retried.
 * The order that works stays in effect, so the device's own driver (which
 * initialises later) just sees a working bus.
 *
 * Optionally it then waits for a "ready" bit, so the device's driver does not
 * start talking to a chip that is still in its power-on sequence.
 *
 * Runs after ext-power has switched the header's VCC on and before input
 * drivers initialise.
 */

#define DT_DRV_COMPAT zmk_i2c_pin_autodetect

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>

LOG_MODULE_REGISTER(i2c_pin_autodetect, CONFIG_ZMK_LOG_LEVEL);

#define NODE DT_DRV_INST(0)
#define BUS DT_PHANDLE(NODE, i2c_bus)
#define ADDR DT_PROP(NODE, probe_address)

PINCTRL_DT_DEV_CONFIG_DECLARE(BUS);
PINCTRL_DT_STATE_PINS_DEFINE(NODE, swapped_default);
PINCTRL_DT_STATE_PINS_DEFINE(NODE, swapped_sleep);

static const struct pinctrl_state swapped_states[] = {
    PINCTRL_DT_STATE_INIT(swapped_default, PINCTRL_STATE_DEFAULT),
    PINCTRL_DT_STATE_INIT(swapped_sleep, PINCTRL_STATE_SLEEP),
};

enum result { NOT_RUN, FOUND_DEFAULT, FOUND_SWAPPED, NOT_FOUND };
static enum result result;
static uint8_t probe_reply;
static int64_t found_ms, ready_ms = -1;

static int read_cmd(const struct device *bus, uint8_t cmd, uint8_t *val) {
    return i2c_write_read(bus, ADDR, &cmd, 1, val, 1);
}

static bool probe(const struct device *bus) {
    return read_cmd(bus, DT_PROP(NODE, probe_command), &probe_reply) == 0;
}

/* Re-apply pin states: the I2C driver only reads them on PM resume */
static int set_states(const struct device *bus, struct pinctrl_dev_config *cfg,
                      const struct pinctrl_state *states, uint8_t cnt) {
    int ret = pm_device_action_run(bus, PM_DEVICE_ACTION_SUSPEND);
    if (ret < 0 && ret != -EALREADY) {
        return ret;
    }

    ret = pinctrl_update_states(cfg, states, cnt);
    if (ret < 0) {
        return ret;
    }

    ret = pm_device_action_run(bus, PM_DEVICE_ACTION_RESUME);
    if (ret < 0) {
        return ret;
    }

    /* Clock out anything a wrong-order probe left half-finished */
    (void)i2c_recover_bus(bus);
    return 0;
}

#if DT_NODE_HAS_PROP(NODE, init_writes) || DT_NODE_HAS_PROP(NODE, post_init_writes)
/* A chip left asleep (by the previous firmware, or by its own idle timer) NACKs until it wakes */
static int send_writes(const struct device *bus, const uint8_t *writes, size_t len) {
    const int64_t start = k_uptime_get();

    for (size_t i = 0; i < len; i += 2) {
        while (i2c_write(bus, &writes[i], 2, ADDR) < 0) {
            if (k_uptime_get() - start > DT_PROP(NODE, ready_timeout_ms)) {
                LOG_ERR("write %02x %02x never ACKed", writes[i], writes[i + 1]);
                return -EIO;
            }
            k_msleep(5);
        }
    }
    return 0;
}
#endif

#if DT_NODE_HAS_PROP(NODE, init_writes)
BUILD_ASSERT(DT_PROP_LEN(NODE, init_writes) % 2 == 0, "init-writes must be byte pairs");
static const uint8_t init_writes[] = DT_PROP(NODE, init_writes);
#endif

#if DT_NODE_HAS_PROP(NODE, post_init_writes)
BUILD_ASSERT(DT_PROP_LEN(NODE, post_init_writes) % 2 == 0,
             "post-init-writes must be byte pairs");
static const uint8_t post_init_writes[] = DT_PROP(NODE, post_init_writes);
#endif

#if DT_NODE_HAS_PROP(NODE, ready_command)
/* Poll until the device reports it has finished powering up */
static void wait_ready(const struct device *bus) {
    const int64_t start = k_uptime_get();
    uint8_t val;

    while (k_uptime_get() - start < DT_PROP(NODE, ready_timeout_ms)) {
        if (read_cmd(bus, DT_PROP(NODE, ready_command), &val) == 0 &&
            (val & DT_PROP(NODE, ready_mask))) {
            ready_ms = k_uptime_get();
            return;
        }
        k_msleep(5);
    }
}
#endif

static void log_result(void) {
    switch (result) {
    case FOUND_DEFAULT:
    case FOUND_SWAPPED:
        LOG_INF("0x%02x found with %s pin order at %lld ms (reply 0x%02x)", ADDR,
                result == FOUND_DEFAULT ? "the DEFAULT" : "SDA/SCL SWAPPED", found_ms,
                probe_reply);
#if DT_NODE_HAS_PROP(NODE, ready_command)
        if (ready_ms < 0) {
            LOG_WRN("ready bit never set within %d ms", DT_PROP(NODE, ready_timeout_ms));
        } else {
            LOG_INF("ready at %lld ms", ready_ms);
        }
#endif
        break;
    case NOT_FOUND:
        LOG_ERR("0x%02x did not answer in either pin order: check power, GND, "
                "I2C mode and pull-ups",
                ADDR);
        break;
    default:
        break;
    }
}

#if IS_ENABLED(CONFIG_ZMK_I2C_PIN_AUTODETECT_DIAG)
#include <hal/nrf_gpio.h>
#include <zephyr/drivers/gpio.h>

#if DT_NODE_HAS_PROP(NODE, dr_gpios)
static const struct gpio_dt_spec diag_dr = GPIO_DT_SPEC_GET(NODE, dr_gpios);
#endif

/* Unused nice!nano pins that a mis-routed DR line could land on (DR is P0.08) */
static const uint8_t diag_pins[] = {6, 22, 32 + 1, 32 + 2, 32 + 7};

/* Idle level of every pin in the bus's current default state (both should be 1) */
static void diag_lines(struct pinctrl_dev_config *cfg, const char *when) {
    const struct pinctrl_state *st;

    if (pinctrl_lookup_state(cfg, PINCTRL_STATE_DEFAULT, &st) < 0) {
        return;
    }
    for (int i = 0; i < st->pin_cnt; i++) {
        const uint32_t pin = NRF_GET_PIN(st->pins[i]);
        const uint32_t fun = NRF_GET_FUN(st->pins[i]);

        LOG_INF("%s: %s on P%d.%02d reads %d", when, fun == NRF_FUN_TWIM_SDA ? "SDA" : "SCL",
                pin >> 5, pin & 31, nrf_gpio_pin_read(pin));
    }
}

static void diag_scan(const struct device *bus, const char *order) {
    int found = 0;

    for (uint16_t a = 0x08; a < 0x78; a++) {
        uint8_t b;
        if (i2c_read(bus, &b, 1, a) == 0) {
            LOG_INF("scan (%s order): device ACKs at 0x%02x", order, a);
            found++;
        }
    }
    if (!found) {
        LOG_WRN("scan (%s order): nothing ACKs at any address", order);
    }
}

static const struct pinctrl_state *diag_orig;
static uint8_t diag_orig_cnt;

static void diag_both_orders(void) {
    const struct device *bus = DEVICE_DT_GET(BUS);
    struct pinctrl_dev_config *cfg = PINCTRL_DT_DEV_CONFIG_GET(BUS);

    diag_lines(cfg, "default");
    diag_scan(bus, "default");
    set_states(bus, cfg, swapped_states, ARRAY_SIZE(swapped_states));
    diag_lines(cfg, "swapped");
    diag_scan(bus, "swapped");
    set_states(bus, cfg, diag_orig, diag_orig_cnt);
}

/*
 * Every 100 ms for 60 s: the device's status byte (data-ready flag), the DR
 * pin and the spare pins. Logged only when something changes, plus a
 * heartbeat every 10 s.
 */
static void diag_watch_cb(struct k_work *work) {
    static int ticks;
    static int last_status = -2;
    static uint32_t last_pins = UINT32_MAX;
    int status = -1;
    uint32_t pins = 0;

#if DT_NODE_HAS_PROP(NODE, diag_status_command)
    uint8_t val;
    if (result != NOT_FOUND &&
        read_cmd(DEVICE_DT_GET(BUS), DT_PROP(NODE, diag_status_command), &val) == 0) {
        status = val;
    }
#endif
#if DT_NODE_HAS_PROP(NODE, dr_gpios)
    pins = gpio_pin_get_raw(diag_dr.port, diag_dr.pin) ? 1 : 0;
#endif
    for (int i = 0; i < ARRAY_SIZE(diag_pins); i++) {
        pins |= nrf_gpio_pin_read(diag_pins[i]) << (i + 1);
    }

    if (status != last_status || pins != last_pins || ticks % 100 == 0) {
        LOG_INF("status 0x%02x | DR P0.08=%d | spare P0.06=%d P0.22=%d P1.01=%d P1.02=%d "
                "P1.07=%d",
                status & 0xff, pins & 1, (pins >> 1) & 1, (pins >> 2) & 1, (pins >> 3) & 1,
                (pins >> 4) & 1, (pins >> 5) & 1);
        last_status = status;
        last_pins = pins;
    }

    if (++ticks < 600) {
        k_work_schedule(k_work_delayable_from_work(work), K_MSEC(100));
    }
}
static K_WORK_DELAYABLE_DEFINE(diag_watch, diag_watch_cb);
#endif /* CONFIG_ZMK_I2C_PIN_AUTODETECT_DIAG */

/* Boot messages are gone before USB logging connects; repeat the verdict */
static void relog_work_cb(struct k_work *work) {
    log_result();

#if IS_ENABLED(CONFIG_ZMK_I2C_PIN_AUTODETECT_DIAG)
#if DT_NODE_HAS_PROP(NODE, diag_device)
    LOG_INF("trackpad driver %s", device_is_ready(DEVICE_DT_GET(DT_PHANDLE(NODE, diag_device)))
                                       ? "is READY"
                                       : "FAILED to initialise");
#endif
    if (result == NOT_FOUND) {
        diag_both_orders();
    }
    LOG_INF("watching status/DR for 60 s - touch the pad, avoid pressing keys");
    k_work_schedule(&diag_watch, K_NO_WAIT);
#endif
}
static K_WORK_DELAYABLE_DEFINE(relog_work, relog_work_cb);

static int i2c_pin_autodetect_init(void) {
    const struct device *bus = DEVICE_DT_GET(BUS);
    struct pinctrl_dev_config *cfg = PINCTRL_DT_DEV_CONFIG_GET(BUS);
    const struct pinctrl_state *orig_states = cfg->states;
    const uint8_t orig_cnt = cfg->state_cnt;

    if (!device_is_ready(bus)) {
        LOG_ERR("I2C bus not ready");
        return 0;
    }

#if IS_ENABLED(CONFIG_ZMK_I2C_PIN_AUTODETECT_DIAG)
    diag_orig = orig_states;
    diag_orig_cnt = orig_cnt;
#if DT_NODE_HAS_PROP(NODE, dr_gpios)
    gpio_pin_configure_dt(&diag_dr, GPIO_INPUT);
#endif
    for (int i = 0; i < ARRAY_SIZE(diag_pins); i++) {
        nrf_gpio_cfg_input(diag_pins[i], NRF_GPIO_PIN_PULLDOWN);
    }
#endif

    result = NOT_FOUND;
    for (int i = 0; i < DT_PROP(NODE, attempts); i++) {
        if (probe(bus)) {
            result = FOUND_DEFAULT;
            break;
        }

        if (set_states(bus, cfg, swapped_states, ARRAY_SIZE(swapped_states)) < 0) {
            LOG_ERR("Could not switch to swapped pins");
            break;
        }
        if (probe(bus)) {
            result = FOUND_SWAPPED;
            break;
        }

        (void)set_states(bus, cfg, orig_states, orig_cnt);
        /* The device may still be coming out of power-on reset */
        k_msleep(20);
    }

    if (result != NOT_FOUND) {
        found_ms = k_uptime_get();
#if DT_NODE_HAS_PROP(NODE, init_writes)
        (void)send_writes(bus, init_writes, sizeof(init_writes));
#endif
#if DT_NODE_HAS_PROP(NODE, ready_command)
        wait_ready(bus);
#endif
    }

    log_result();
    k_work_schedule(&relog_work, K_SECONDS(CONFIG_ZMK_I2C_PIN_AUTODETECT_RELOG_DELAY_S));
    return 0;
}

SYS_INIT(i2c_pin_autodetect_init, POST_KERNEL, CONFIG_ZMK_I2C_PIN_AUTODETECT_INIT_PRIORITY);

#if DT_NODE_HAS_PROP(NODE, post_init_writes)
/* After every POST_KERNEL driver, so these win over what the device's driver set up */
static int i2c_pin_autodetect_post_init(void) {
    if (result == FOUND_DEFAULT || result == FOUND_SWAPPED) {
        if (send_writes(DEVICE_DT_GET(BUS), post_init_writes, sizeof(post_init_writes)) == 0) {
            LOG_INF("%d post-init write(s) applied", (int)sizeof(post_init_writes) / 2);
        }
    }
    return 0;
}

SYS_INIT(i2c_pin_autodetect_post_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
#endif
