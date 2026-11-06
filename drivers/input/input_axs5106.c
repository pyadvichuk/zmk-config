/*
 * AXS5106L capacitive touch controller as a relative-motion touchpad.
 *
 * The controller needs no init sequence: touch data is read as 14 bytes
 * starting at register 0x01. It does not accept a repeated start between the
 * register write and the read, so the two are separate transfers with a gap.
 */

#define DT_DRV_COMPAT axs_axs5106

#include <stdlib.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(axs5106, CONFIG_INPUT_LOG_LEVEL);

#define AXS_REG_TOUCH 0x01
#define AXS_FRAME_LEN 14
#define AXS_REG_READ_GAP_US 50
#if IS_ENABLED(CONFIG_INPUT_AXS5106_RAW_LOG)
#define AXS_START_DELAY_MS 3000
#else
#define AXS_START_DELAY_MS 200
#endif
#define AXS_ERR_BACKOFF_MS 500

/*
 * Polling runs on its own preemptible queue, not the system workqueue: the
 * EC11 encoder (EC11_TRIGGER_GLOBAL_THREAD) samples its pins from the system
 * workqueue, and ~2 ms I2C reads there made it miss steps.
 */
K_THREAD_STACK_DEFINE(axs5106_stack, CONFIG_INPUT_AXS5106_THREAD_STACK_SIZE);
static struct k_work_q axs5106_work_q;
static bool axs5106_work_q_started;

struct axs5106_config {
    struct i2c_dt_spec i2c;
    struct gpio_dt_spec int_gpio;
    struct gpio_dt_spec reset_gpio;
    uint16_t idle_poll_ms;
    uint16_t touch_poll_ms;
    uint16_t active_hold_ms;
    uint16_t tap_time_ms;
    uint16_t tap_max_move;
};

struct axs5106_data {
    const struct device *dev;
    struct k_work_delayable work;
    struct gpio_callback int_cb;
    bool touching;
    uint16_t last_x, last_y;
    uint32_t travel;
    int64_t down_at;
    int64_t last_touch_at;
    uint32_t err_count;
#if IS_ENABLED(CONFIG_INPUT_AXS5106_RAW_LOG)
    uint8_t prev_frame[AXS_FRAME_LEN];
    int64_t last_heartbeat;
    uint32_t polls;
    bool scanned;
#endif
};

static int axs5106_read_frame(const struct device *dev, uint8_t *buf) {
    const struct axs5106_config *cfg = dev->config;
    uint8_t reg = AXS_REG_TOUCH;
    int ret = i2c_write_dt(&cfg->i2c, &reg, 1);

    if (ret < 0) {
        return ret;
    }
    k_busy_wait(AXS_REG_READ_GAP_US);
    return i2c_read_dt(&cfg->i2c, buf, AXS_FRAME_LEN);
}

#if IS_ENABLED(CONFIG_INPUT_AXS5106_RAW_LOG)
static void axs5106_bus_scan(const struct device *dev) {
    const struct axs5106_config *cfg = dev->config;
    uint8_t dummy;

    int found = 0;

    for (uint16_t addr = 0x08; addr < 0x78; addr++) {
        int64_t start = k_uptime_get();

        if (i2c_read(cfg->i2c.bus, &dummy, 1, addr) == 0) {
            LOG_INF("i2c scan: device at 0x%02x", addr);
            found++;
        } else if (k_uptime_get() - start > 100) {
            /* A NACK returns at once; a slow failure means the bus is held */
            LOG_ERR("i2c scan aborted at 0x%02x: transfer timed out, SDA/SCL stuck?", addr);
            return;
        }
    }
    LOG_INF("i2c scan done: %d device(s)", found);
}

static void axs5106_log_raw(struct axs5106_data *data, const uint8_t *buf) {
    int64_t now = k_uptime_get();

    data->polls++;
    if (memcmp(buf, data->prev_frame, AXS_FRAME_LEN) != 0) {
        LOG_HEXDUMP_INF(buf, AXS_FRAME_LEN, "frame");
        memcpy(data->prev_frame, buf, AXS_FRAME_LEN);
    }
    if (now - data->last_heartbeat >= 1000) {
        LOG_INF("alive: %u polls, %u errors", data->polls, data->err_count);
        data->last_heartbeat = now;
    }
}
#endif

static void axs5106_handle_frame(const struct device *dev, const uint8_t *buf) {
    const struct axs5106_config *cfg = dev->config;
    struct axs5106_data *data = dev->data;
    uint8_t points = buf[1] & 0x0F;

    if (points == 0) {
        if (data->touching && cfg->tap_time_ms > 0 &&
            k_uptime_get() - data->down_at <= cfg->tap_time_ms &&
            data->travel <= cfg->tap_max_move) {
            input_report_key(dev, INPUT_BTN_0, 1, true, K_FOREVER);
            input_report_key(dev, INPUT_BTN_0, 0, true, K_FOREVER);
        }
        data->touching = false;
        return;
    }

    /* Only the first point drives the cursor */
    uint16_t x = ((buf[2] & 0x0F) << 8) | buf[3];
    uint16_t y = ((buf[4] & 0x0F) << 8) | buf[5];

    if (!data->touching) {
        data->touching = true;
        data->travel = 0;
        data->down_at = k_uptime_get();
    } else {
        int16_t dx = x - data->last_x;
        int16_t dy = y - data->last_y;

        if (dx != 0 || dy != 0) {
            data->travel += abs(dx) + abs(dy);
            input_report_rel(dev, INPUT_REL_X, dx, false, K_FOREVER);
            input_report_rel(dev, INPUT_REL_Y, dy, true, K_FOREVER);
        }
    }
    data->last_x = x;
    data->last_y = y;
}

static void axs5106_work_cb(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct axs5106_data *data = CONTAINER_OF(dwork, struct axs5106_data, work);
    const struct device *dev = data->dev;
    const struct axs5106_config *cfg = dev->config;
    uint8_t buf[AXS_FRAME_LEN];

#if IS_ENABLED(CONFIG_INPUT_AXS5106_RAW_LOG)
    if (!data->scanned) {
        data->scanned = true;
        axs5106_bus_scan(dev);
    }
#endif

    int ret = axs5106_read_frame(dev, buf);

    if (ret < 0) {
        if (data->err_count++ % 20 == 0) {
            LOG_WRN("read failed (%d), %u errors so far", ret, data->err_count);
#if IS_ENABLED(CONFIG_INPUT_AXS5106_RAW_LOG)
            /* Re-scan so a capture started late still sees what is on the bus */
            axs5106_bus_scan(dev);
#endif
        }
        data->touching = false;
        k_work_schedule_for_queue(&axs5106_work_q, &data->work, K_MSEC(AXS_ERR_BACKOFF_MS));
        return;
    }

#if IS_ENABLED(CONFIG_INPUT_AXS5106_RAW_LOG)
    axs5106_log_raw(data, buf);
#endif
    axs5106_handle_frame(dev, buf);

    /* Stay fast briefly after lift-off so repositioning the finger has no lag */
    int64_t now = k_uptime_get();

    if (data->touching) {
        data->last_touch_at = now;
    }
    bool active = data->last_touch_at != 0 && now - data->last_touch_at < cfg->active_hold_ms;

    k_work_schedule_for_queue(&axs5106_work_q, &data->work,
                              K_MSEC(active ? cfg->touch_poll_ms : cfg->idle_poll_ms));
}

static void axs5106_int_handler(const struct device *port, struct gpio_callback *cb,
                                uint32_t pins) {
    struct axs5106_data *data = CONTAINER_OF(cb, struct axs5106_data, int_cb);

    /* Pull the next poll forward; while touching we already poll fast */
    if (!data->touching) {
        k_work_reschedule_for_queue(&axs5106_work_q, &data->work, K_NO_WAIT);
    }
}

static int axs5106_init(const struct device *dev) {
    const struct axs5106_config *cfg = dev->config;
    struct axs5106_data *data = dev->data;
    int ret;

    if (!i2c_is_ready_dt(&cfg->i2c)) {
        LOG_ERR("I2C bus not ready");
        return -ENODEV;
    }

    data->dev = dev;
    if (!axs5106_work_q_started) {
        axs5106_work_q_started = true;
        k_work_queue_start(&axs5106_work_q, axs5106_stack, K_THREAD_STACK_SIZEOF(axs5106_stack),
                           CONFIG_INPUT_AXS5106_THREAD_PRIORITY, NULL);
        k_thread_name_set(&axs5106_work_q.thread, "axs5106");
    }
    k_work_init_delayable(&data->work, axs5106_work_cb);

    if (cfg->reset_gpio.port) {
        ret = gpio_pin_configure_dt(&cfg->reset_gpio, GPIO_OUTPUT_ACTIVE);
        if (ret < 0) {
            return ret;
        }
        k_msleep(10);
        gpio_pin_set_dt(&cfg->reset_gpio, 0);
    }

    if (cfg->int_gpio.port) {
        ret = gpio_pin_configure_dt(&cfg->int_gpio, GPIO_INPUT);
        if (ret < 0) {
            return ret;
        }
        gpio_init_callback(&data->int_cb, axs5106_int_handler, BIT(cfg->int_gpio.pin));
        ret = gpio_add_callback(cfg->int_gpio.port, &data->int_cb);
        if (ret < 0) {
            return ret;
        }
        ret = gpio_pin_interrupt_configure_dt(&cfg->int_gpio, GPIO_INT_EDGE_TO_ACTIVE);
        if (ret < 0) {
            return ret;
        }
    }

    /* First read after ext-power (and, for bring-up, USB logging) is up */
    k_work_schedule_for_queue(&axs5106_work_q, &data->work, K_MSEC(AXS_START_DELAY_MS));
    return 0;
}

#define AXS5106_INIT(n)                                                                            \
    static const struct axs5106_config axs5106_config_##n = {                                      \
        .i2c = I2C_DT_SPEC_INST_GET(n),                                                            \
        .int_gpio = GPIO_DT_SPEC_INST_GET_OR(n, int_gpios, {0}),                                   \
        .reset_gpio = GPIO_DT_SPEC_INST_GET_OR(n, reset_gpios, {0}),                               \
        .idle_poll_ms = DT_INST_PROP(n, idle_poll_ms),                                             \
        .touch_poll_ms = DT_INST_PROP(n, touch_poll_ms),                                           \
        .active_hold_ms = DT_INST_PROP(n, active_hold_ms),                                         \
        .tap_time_ms = DT_INST_PROP(n, tap_time_ms),                                               \
        .tap_max_move = DT_INST_PROP(n, tap_max_move),                                             \
    };                                                                                             \
    static struct axs5106_data axs5106_data_##n;                                                   \
    DEVICE_DT_INST_DEFINE(n, axs5106_init, NULL, &axs5106_data_##n, &axs5106_config_##n,           \
                          POST_KERNEL, CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(AXS5106_INIT)
